#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "usb_device.h"
#include "uvc_frame_state.h"

// LCD pins
#define LCD_CS   PA3
#define LCD_RS   PA2
#define LCD_WR   PC15
#define LCD_RD   PC14
#define LCD_RST  PC13
#define LCD_BL   PA8
#define LCD_W    320U
#define LCD_H    240U

// MLX90640 Soft I2C
#define SDA_PORT GPIOA
#define SDA_PIN  15U
#define SCL_PORT GPIOA
#define SCL_PIN  9U
#define MLX_ADDR 0x33U

// XT25F128B SPI1 Flash
#define FLASH_CS          PA4
#define FLASH_SECTOR_SIZE 4096U
#define CFG_FLASH_ADDR    0x000000UL
#define CFG_MAGIC         0x54485233UL
#define IMG_SLOT_SIZE     233472UL
#define IMG_DATA_OFFSET   65536UL
#define MAX_IMG_SLOTS     71U

// Buttons on PA1 resistor ladder
#define PIN_BTN_LADDER    PA1
#define BTN_USB_MIN_DROP  150
#define BTN_SAVE_MAX      1500U
#define BTN_LONG_MS       500UL

// MLX90640 registers
#define MLX_EE_START          0x2400U
#define MLX_EE_WORDS          832U
#define MLX_RAM_START         0x0400U
#define MLX_RAM_TOTAL_WORDS   832U
#define MLX_FRAME_WORDS       768U
#define MLX_STATUS_REG        0x8000U
#define MLX_CTRL1_REG         0x800DU
#define MLX_STATUS_DATA_READY (1U << 3)
#define MLX_STATUS_SUBPAGE    (1U << 0)
#define MLX_TEMP_MIN          -40.0f
#define MLX_TEMP_MAX          300.0f

struct Settings {
  uint32_t magic;
  uint8_t refreshRate;   // 0:0.5Hz 1:1Hz 2:2Hz 3:4Hz 4:8Hz 5:16Hz 6:32Hz 7:64Hz
  uint8_t resolution;    // 0:16b 1:17b 2:18b 3:19b
  uint8_t crosshairMode; // 0:ALL 1:CTR 2:MIN/MAX 3:OFF
  uint8_t palette;       // 0:Rainbow 1:Ironbow 2:WhiteHot 3:Lava
  uint8_t unitF;         // 0:C 1:F
  uint8_t rotation;      // 0:0x60 1:0xA0
  uint8_t hudMode;       // 0:Full 1:Minimal 2:Off
  uint8_t emissivityPct; // 50..100 (default 95)
  uint8_t usbDefault;    // 0:MSC 1:UVC Webcam
  uint8_t scaleLocked;   // 0:Auto 1:Locked
  uint8_t denoise;       // 0:Off 1:On (default 1)
  uint8_t uvcFlip;       // 0:Normal 1:Mirror (default 0)
  uint8_t uvcLowRes;     // 0:320x240 1fps 1:160x120 4fps (default 0)
  uint16_t checksum;
};

enum AppState : uint8_t { APP_LIVE = 0, APP_MENU, APP_GALLERY, APP_USB };
enum BtnEvent : uint8_t { EV_NONE = 0, EV_B1_SHORT, EV_B1_LONG, EV_B2_SHORT, EV_B2_LONG };

struct MlxCal {
  float kVdd, vdd25, kvPTAT, ktPTAT, vPTAT25, alphaPTAT;
  float gainEE, tGC, ksTa, ksTo[4];
  float cpAlpha[2], cpOffset[2], cpKv, cpKta;
  float kv[4], invKtaScale;
  uint8_t resolutionEE;
  float alpha[768];
  int16_t offset[768];
  int16_t kta[768];
  uint8_t badPix[96];
  bool valid;
};

struct UvcUiFrame {
  int16_t temperature[768];
  int32_t minFixed;
  int32_t scaleQ8;
  uint16_t minIdx, maxIdx;
  uint8_t batteryPct;
  uint16_t batteryColor;
  char hudCtr[16], hudParam[40], hudBat[16], hudImg[16], hudMax[10], hudMin[10], hudBot[32];
};

static Settings cfg;
static AppState appState = APP_LIVE;
static MlxCal mlxCal;
static uint16_t ramBuf[MLX_RAM_TOTAL_WORDS];
static uint16_t *rawFrame = ramBuf;
static uint16_t *auxData  = ramBuf + MLX_FRAME_WORDS;
static float toGrid[768];
static uint16_t rgb565Lut[256];
static UvcUiFrame uvcUiFrames[2];
static UvcFrameState uvcFrameState = {};

static uint16_t i2cHighCycles = 80U, i2cLowCycles = 40U;
static bool mlxReady = false, frozen = false;
static volatile bool adcFault = false;
static uint8_t subpageMask = 0;
static int32_t lockedMinFixed = 20 * 16, lockedMaxFixed = 40 * 16;

static uint16_t activeImgCount = 0;
static uint8_t imgSlotUsed[(MAX_IMG_SLOTS + 7U) / 8U];
static volatile uint8_t imgPendingErase[(MAX_IMG_SLOTS + 7U) / 8U];
static volatile bool flashFault = false;

// Button state machine
static uint16_t ladderIdleAdc = 4095U;
static uint8_t btnCur = 0, btnDeb = 0, btnStable = 0;
static uint32_t btnDownMs = 0;
static bool btnLongFired = false;
static BtnEvent pendingEv = EV_NONE;

static const UvcUiFrame &currentUvcUiFrame(void) {
  uint8_t index = (appState == APP_USB && uvcFrameState.streamingLocked)
                    ? uvcFrameState.streamingIndex
                    : uvcFrameState.publishedIndex;
  return uvcUiFrames[index];
}

void uvcStreamFrameBegin(void) { uvcFrameBegin(&uvcFrameState); }
void uvcStreamFrameEnd(void) { uvcFrameEnd(&uvcFrameState); }

static const char * const RR_STR[]    = {"0.5Hz","1Hz","2Hz","4Hz","8Hz","16Hz","32Hz","64Hz"};
static const char * const RES_STR[]   = {"16-bit","17-bit","18-bit","19-bit"};
static const char * const RES_SHORT[] = {"16b","17b","18b","19b"};
static const char * const XH_STR[]    = {"ALL","CENTER","MIN/MAX","OFF"};
static const char * const PAL_STR[]   = {"Rainbow","Ironbow","WhiteHot","Lava"};
static const char * const PAL_SHORT[] = {"RNB","IRN","WHT","LAV"};
static const char * const HUD_STR[]   = {"Full","Minimal","Off"};
static const char * const USB_STR[]   = {"USB MSC","UVC Cam"};

// ---------- Clock Config (72 MHz SYSCLK, 48 MHz USB) ----------
extern "C" void SystemClock_Config(void) {
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};
  RCC_PeriphCLKInitTypeDef pclk = {0};
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState = RCC_HSE_ON;
  osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  osc.HSIState = RCC_HSI_ON;
  osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLMUL = RCC_PLL_MUL9;
  HAL_RCC_OscConfig(&osc);

  clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV2;
  clk.APB2CLKDivider = RCC_HCLK_DIV1;
  HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2);

  pclk.PeriphClockSelection = RCC_PERIPHCLK_USB;
  pclk.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  HAL_RCCEx_PeriphCLKConfig(&pclk);
}

// ---------- ADC & Buttons ----------
static bool adcWaitForClear(uint32_t flag) {
  uint32_t start = millis();
  while (ADC1->CR2 & flag) {
    if ((uint32_t)(millis() - start) >= 100UL) { adcFault = true; return false; }
  }
  return true;
}

static bool adcInitRaw(void) {
  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_ADCPRE) | RCC_CFGR_ADCPRE_DIV6;
  RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
  ADC1->CR1 = 0;
  ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_EXTSEL | ADC_CR2_EXTTRIG;
  delay(2);
  ADC1->CR2 |= ADC_CR2_RSTCAL;
  if (!adcWaitForClear(ADC_CR2_RSTCAL)) return false;
  ADC1->CR2 |= ADC_CR2_CAL;
  return adcWaitForClear(ADC_CR2_CAL);
}

static bool adcReadCh(uint8_t ch, uint16_t *value) {
  if (ch > 9U || value == nullptr) { adcFault = true; return false; }
  ADC1->SMPR2 = (7U << (ch * 3U));
  ADC1->SQR1 = 0; ADC1->SQR3 = ch;
  ADC1->SR &= ~ADC_SR_EOC;
  ADC1->CR2 |= ADC_CR2_ADON | ADC_CR2_SWSTART;
  uint32_t start = millis();
  while (!(ADC1->SR & ADC_SR_EOC)) {
    if ((uint32_t)(millis() - start) >= 10UL) { adcFault = true; return false; }
  }
  *value = (uint16_t)ADC1->DR;
  return true;
}

static bool readBatteryPct(uint8_t *percent) {
  if (percent == nullptr) { adcFault = true; return false; }
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 4U; ++i) {
    uint16_t sample;
    if (!adcReadCh(0, &sample)) return false;
    sum += sample;
  }
  uint16_t raw = (uint16_t)(sum >> 2);
  if (raw <= 2048U) *percent = 0U;
  else if (raw >= 2606U) *percent = 100U;
  else *percent = (uint8_t)(((uint32_t)(raw - 2048U) * 100U) / (2606U - 2048U));
  return true;
}

static void pollButtons(void) {
  uint16_t v;
  if (!adcReadCh(1, &v)) return;
  uint8_t code = (v <= BTN_SAVE_MAX) ? 1U : ((((int)ladderIdleAdc - (int)v) > BTN_USB_MIN_DROP) ? 2U : 0U);
  if (code == btnCur) { if (btnDeb < 3U) btnDeb++; } else { btnCur = code; btnDeb = 1U; }
  if (btnDeb < 2U) return;

  uint32_t now = millis();
  if (btnCur != 0U) {
    if (btnStable == 0U) { btnStable = btnCur; btnDownMs = now; btnLongFired = false; }
    else if (!btnLongFired && (now - btnDownMs) >= BTN_LONG_MS) {
      btnLongFired = true;
      pendingEv = (btnStable == 1U) ? EV_B1_LONG : EV_B2_LONG;
    }
  } else if (btnStable != 0U) {
    if (!btnLongFired) pendingEv = (btnStable == 1U) ? EV_B1_SHORT : EV_B2_SHORT;
    btnStable = 0U;
  }
}

static BtnEvent takeButtonEvent(void) {
  pollButtons();
  BtnEvent ev = pendingEv;
  pendingEv = EV_NONE;
  return ev;
}

// ---------- Fast Math & Font ----------
static inline float fastSqrtf(float x) {
  if (x <= 0.0f) return 0.0f;
  union { float f; uint32_t i; } u = { x };
  u.i = 0x1FBD1DF5U + (u.i >> 1);
  return 0.5f * (u.f + x / u.f);
}

static const uint8_t font5x7[][5] = {
  {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
  {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},
  {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x08,0x2A,0x1C,0x2A,0x08},{0x08,0x08,0x3E,0x08,0x08},
  {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
  {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
  {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
  {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
  {0x00,0x08,0x14,0x22,0x41},{0x14,0x14,0x14,0x14,0x14},{0x41,0x22,0x14,0x08,0x00},{0x02,0x01,0x51,0x09,0x06},
  {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
  {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x01,0x01},{0x3E,0x41,0x41,0x51,0x32},
  {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
  {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x04,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
  {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
  {0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x7F,0x20,0x18,0x20,0x7F},
  {0x63,0x14,0x08,0x14,0x63},{0x03,0x04,0x78,0x04,0x03},{0x61,0x51,0x49,0x45,0x43},{0x00,0x00,0x7F,0x41,0x41},
  {0x02,0x04,0x08,0x10,0x20},{0x41,0x41,0x7F,0x00,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
  {0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},{0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},
  {0x38,0x44,0x44,0x48,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x08,0x7E,0x09,0x01,0x02},{0x08,0x14,0x54,0x54,0x3C},
  {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x44,0x3D,0x00},{0x00,0x7F,0x10,0x28,0x44},
  {0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
  {0x7C,0x14,0x14,0x14,0x08},{0x08,0x14,0x14,0x18,0x7C},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
  {0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
  {0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
  {0x00,0x00,0x7F,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x08,0x08,0x2A,0x1C,0x08}
};
static inline int fontIndex(char ch) { return (ch >= 0x20 && ch <= 0x7E) ? (ch - 0x20) : 0; }

// ---------- Soft I2C (PA15=SDA, PA9=SCL) ----------
static inline void i2cDelayH(void) { for (volatile uint16_t i = 0; i < i2cHighCycles; ++i) __NOP(); }
static inline void i2cDelayL(void) { for (volatile uint16_t i = 0; i < i2cLowCycles;  ++i) __NOP(); }
static inline void sdaHigh(void) { SDA_PORT->BSRR = (1U << SDA_PIN); }
static inline void sdaLow(void)  { SDA_PORT->BRR  = (1U << SDA_PIN); }
static inline void sclHigh(void) { SCL_PORT->BSRR = (1U << SCL_PIN); }
static inline void sclLow(void)  { SCL_PORT->BRR  = (1U << SCL_PIN); }
static inline uint8_t sdaRead(void) { return (SDA_PORT->IDR & (1U << SDA_PIN)) ? 1U : 0U; }

static void i2cInitBus(void) {
  GPIOA->CRH = (GPIOA->CRH & ~((0xFU << 28) | (0xFU << 4))) | (0x7U << 28) | (0x7U << 4);
  sdaHigh(); sclHigh(); i2cDelayH();
}
static inline void i2cStart(void) { sdaHigh(); i2cDelayH(); sclHigh(); i2cDelayH(); sdaLow(); i2cDelayL(); sclLow(); i2cDelayL(); }
static inline void i2cStop(void)  { sdaLow(); i2cDelayL(); sclHigh(); i2cDelayH(); sdaHigh(); i2cDelayH(); }
static inline void i2cWriteBit(uint8_t b) { if (b) { sdaHigh(); i2cDelayH(); } else { sdaLow(); i2cDelayL(); } sclHigh(); i2cDelayH(); sclLow(); i2cDelayL(); }
static inline uint8_t i2cReadBit(void) { sdaHigh(); i2cDelayL(); sclHigh(); i2cDelayH(); uint8_t v = sdaRead(); sclLow(); i2cDelayL(); return v; }
static int i2cWriteByte(uint8_t b) { for (uint8_t i = 0; i < 8; ++i) i2cWriteBit((b >> (7 - i)) & 1U); return (i2cReadBit() == 0U) ? 0 : -1; }
static uint8_t i2cReadByte(uint8_t ack) {
  uint8_t v = 0;
  for (uint8_t i = 0; i < 8; ++i) { v <<= 1; if (i2cReadBit()) v |= 1U; }
  if (ack) sdaLow(); else sdaHigh();
  i2cDelayL(); sclHigh(); i2cDelayH(); sclLow(); i2cDelayL();
  return v;
}
static bool i2cProbeMlx33(void) {
  i2cInitBus(); sdaHigh();
  for (uint8_t i = 0; i < 9U && sdaRead() == 0U; ++i) { sclLow(); i2cDelayL(); sclHigh(); i2cDelayH(); }
  i2cStop(); sdaLow(); i2cDelayL(); sdaHigh(); i2cDelayH();
  if (sdaRead() == 0U) return false;
  i2cStart(); int rc = i2cWriteByte((uint8_t)(MLX_ADDR << 1)); i2cStop();
  return (rc == 0);
}
static int mlxReadWords(uint16_t addr, uint16_t count, uint16_t *out) {
  i2cStart();
  if (i2cWriteByte(MLX_ADDR << 1) || i2cWriteByte(addr >> 8) || i2cWriteByte(addr & 0xFF)) { i2cStop(); return -1; }
  i2cStart();
  if (i2cWriteByte((MLX_ADDR << 1) | 1U)) { i2cStop(); return -1; }
  uint8_t hi = 0; uint16_t n = count * 2U;
  for (uint16_t i = 0; i < n; ++i) {
    uint8_t b = i2cReadByte((i + 1U < n) ? 1U : 0U);
    if ((i & 1U) == 0U) hi = b; else out[i >> 1] = ((uint16_t)hi << 8) | b;
  }
  i2cStop(); return 0;
}
static int mlxWriteWord(uint16_t addr, uint16_t val) {
  i2cStart();
  if (i2cWriteByte(MLX_ADDR << 1) || i2cWriteByte(addr >> 8) || i2cWriteByte(addr & 0xFF) ||
      i2cWriteByte(val >> 8) || i2cWriteByte(val & 0xFF)) { i2cStop(); return -1; }
  i2cStop(); return 0;
}

// ---------- MLX90640 Math & Config ----------
static inline int16_t s16(uint16_t v) { return (int16_t)v; }
static inline int16_t signExtend(uint16_t val, uint8_t bits) {
  uint16_t sb = (uint16_t)(1U << (bits - 1U));
  return (val & sb) ? (int16_t)(val - (uint16_t)(1U << bits)) : (int16_t)val;
}

static void applyMlxConfig(void) {
  uint16_t ctrl = (1U << 12) | ((uint16_t)(cfg.resolution & 3U) << 10) | ((uint16_t)(cfg.refreshRate & 7U) << 7) | 1U;
  mlxWriteWord(MLX_CTRL1_REG, ctrl);
  subpageMask = 0;
}

static bool mlxExtractCal(const uint16_t *ee, MlxCal *c) {
  memset(c->badPix, 0, sizeof(c->badPix));
  c->kVdd = (float)(int8_t)((ee[51] & 0xFF00U) >> 8) * 32.0f;
  if (fabsf(c->kVdd) < 1.0f) return false;
  c->vdd25 = ((float)(int16_t)(ee[51] & 0x00FFU) - 256.0f) * 32.0f - 8192.0f;
  c->vPTAT25 = (float)s16(ee[49]);
  c->kvPTAT  = (float)signExtend((ee[50] & 0xFC00U) >> 10, 6) / 4096.0f;
  c->ktPTAT  = (float)signExtend(ee[50] & 0x03FFU, 10) / 8.0f;
  if (fabsf(c->ktPTAT) < 0.001f) return false;
  c->alphaPTAT = (float)((ee[16] & 0xF000U) >> 12) / 4.0f + 8.0f;
  c->gainEE = (float)s16(ee[48]);
  if (fabsf(c->gainEE) < 1.0f) return false;
  c->resolutionEE = (uint8_t)((ee[56] & 0x3000U) >> 12);
  float kvScaleDiv = powf(2.0f, (float)((ee[56] & 0x0F00U) >> 8));
  c->invKtaScale = 1.0f / powf(2.0f, (float)(((ee[56] & 0x00F0U) >> 4) + 8U));
  int16_t ktaRemShift = (int16_t)(1U << (ee[56] & 0x000FU));
  c->kv[0] = (float)signExtend((ee[52] & 0xF000U) >> 12, 4) / kvScaleDiv;
  c->kv[1] = (float)signExtend((ee[52] & 0x0F00U) >> 8,  4) / kvScaleDiv;
  c->kv[2] = (float)signExtend((ee[52] & 0x00F0U) >> 4,  4) / kvScaleDiv;
  c->kv[3] = (float)signExtend(ee[52] & 0x000FU,         4) / kvScaleDiv;
  int16_t ktaRC[4] = {(int8_t)(ee[54]>>8), (int8_t)ee[54], (int8_t)(ee[55]>>8), (int8_t)ee[55]};
  c->ksTa = (float)(int8_t)(ee[60] >> 8) / 8192.0f;
  c->tGC  = (float)(int8_t)ee[60] / 32.0f;
  float ksToScale = powf(2.0f, (float)((ee[63] & 0x000FU) + 8U));
  c->ksTo[0] = (float)(int8_t)ee[61] / ksToScale;
  c->ksTo[1] = (float)(int8_t)(ee[61] >> 8) / ksToScale;
  c->ksTo[2] = (float)(int8_t)ee[62] / ksToScale;
  c->ksTo[3] = (float)(int8_t)(ee[62] >> 8) / ksToScale;
  uint8_t aExp = (uint8_t)(((ee[32] & 0xF000U) >> 12) + 30U);
  float alphaScaleDiv = powf(2.0f, (float)aExp);
  c->cpAlpha[0] = (float)(ee[57] & 0x03FFU) / powf(2.0f, (float)(aExp - 3U));
  c->cpAlpha[1] = c->cpAlpha[0] * (1.0f + (float)signExtend((ee[57] & 0xFC00U) >> 10, 6) / 128.0f);
  c->cpOffset[0] = (float)signExtend(ee[58] & 0x03FFU, 10);
  c->cpOffset[1] = c->cpOffset[0] + (float)signExtend((ee[58] & 0xFC00U) >> 10, 6);
  c->cpKv  = (float)(int8_t)(ee[59] >> 8) / kvScaleDiv;
  c->cpKta = (float)(int8_t)ee[59] * c->invKtaScale;
  float occRowMul = powf(2.0f, (float)((ee[16] & 0x0F00U) >> 8)), occColMul = powf(2.0f, (float)((ee[16] & 0x00F0U) >> 4)), occRemMul = powf(2.0f, (float)(ee[16] & 0x000FU)), occRef = (float)s16(ee[17]);
  float accRowMul = powf(2.0f, (float)((ee[32] & 0x0F00U) >> 8)), accColMul = powf(2.0f, (float)((ee[32] & 0x00F0U) >> 4)), accRemMul = powf(2.0f, (float)(ee[32] & 0x000FU)), alphaRef = (float)ee[33];
  for (int row = 0; row < 24; ++row) {
    int16_t occRow = signExtend((ee[18 + (row / 4)] >> ((row % 4) * 4)) & 0xFU, 4);
    int16_t accRow = signExtend((ee[34 + (row / 4)] >> ((row % 4) * 4)) & 0xFU, 4);
    for (int col = 0; col < 32; ++col) {
      int idx = row * 32 + col;
      uint16_t pixEe = ee[64 + idx];
      if (pixEe == 0x0000U || (pixEe & 0x0001U)) c->badPix[idx >> 3] |= (uint8_t)(1U << (idx & 7));
      int16_t occCol = signExtend((ee[24 + (col / 4)] >> ((col % 4) * 4)) & 0xFU, 4);
      int16_t accCol = signExtend((ee[40 + (col / 4)] >> ((col % 4) * 4)) & 0xFU, 4);
      c->offset[idx] = (int16_t)(occRef + occRow * occRowMul + occCol * occColMul + signExtend((pixEe & 0xFC00U) >> 10, 6) * occRemMul);
      float aVal = (alphaRef + accRow * accRowMul + accCol * accColMul + signExtend((pixEe & 0x03F0U) >> 4, 6) * accRemMul) / alphaScaleDiv;
      c->alpha[idx] = (isfinite(aVal) && aVal > 1e-12f) ? aVal : 1e-7f;
      c->kta[idx] = (int16_t)(ktaRC[((col & 1) << 1) | (row & 1)] + signExtend((pixEe & 0x000EU) >> 1, 3) * ktaRemShift);
    }
  }
  c->valid = true; return true;
}

static bool mlxWaitAndReadSubpage(uint8_t *outSubpage) {
  uint16_t status = 0;
  for (int attempt = 0; attempt < 600; ++attempt) {
    pollButtons();
    if (pendingEv != EV_NONE) return false;
    if (mlxReadWords(MLX_STATUS_REG, 1, &status) == 0 && status != 0xFFFFU && (status & MLX_STATUS_DATA_READY)) {
      *outSubpage = (uint8_t)(status & MLX_STATUS_SUBPAGE);
      if (mlxReadWords(MLX_RAM_START, MLX_RAM_TOTAL_WORDS, ramBuf) != 0) return false;
      mlxWriteWord(MLX_STATUS_REG, (uint16_t)(status & ~MLX_STATUS_DATA_READY));
      return true;
    }
    for (volatile uint32_t d = 0; d < 2000UL; ++d) __NOP();
  }
  return false;
}

static void mlxCalculateTo(const MlxCal *c, uint8_t subpage, float emissivity) {
  float resCorr = (float)(1U << c->resolutionEE) / (float)(1U << cfg.resolution);
  float vdd = (resCorr * (float)s16(auxData[42]) - c->vdd25) / c->kVdd + 3.3f;
  float dV = vdd - 3.3f;
  float vBE = (float)s16(auxData[0]), vPTAT = (float)s16(auxData[32]);
  float vPTATart = (vPTAT / (vPTAT * c->alphaPTAT + vBE)) * 262144.0f;
  float ta = ((vPTATart / (1.0f + c->kvPTAT * dV) - c->vPTAT25) / c->ktPTAT) + 25.0f;
  float dTa = ta - 25.0f;
  float gainRam = (float)s16(auxData[10]);
  if (fabsf(gainRam) < 1.0f) return;
  float kGain = c->gainEE / gainRam;
  float cpOs = (float)s16(auxData[subpage == 0U ? 8U : 40U]) * kGain - c->cpOffset[subpage] * (1.0f + c->cpKta * dTa) * (1.0f + c->cpKv * dV);
  float tgcCpOs = c->tGC * cpOs, tgcCpAlpha = c->tGC * c->cpAlpha[subpage], invEmiss = 1.0f / emissivity;
  float taK = ta + 273.15f, trK = (ta - 8.0f) + 273.15f;
  float taK4 = (taK * taK) * (taK * taK), trK4 = (trK * trK) * (trK * trK);
  float ta_r = trK4 - (trK4 - taK4) * invEmiss;
  float alphaMul = (1.0f + c->ksTa * dTa) * (1.0f - c->ksTo[1] * 273.15f);
  float ktaMul = c->invKtaScale * dTa;
  float kvF[4] = {1.0f + c->kv[0]*dV, 1.0f + c->kv[1]*dV, 1.0f + c->kv[2]*dV, 1.0f + c->kv[3]*dV};

  for (int row = 0; row < 24; ++row) {
    int rb = row * 32, rBit = row & 1;
    for (int col = (rBit ^ (int)subpage); col < 32; col += 2) {
      int idx = rb + col;
      float ir = (float)s16(rawFrame[idx]) * kGain - (float)c->offset[idx] * (1.0f + (float)c->kta[idx] * ktaMul) * kvF[((col & 1) << 1) | rBit];
      ir = ir * invEmiss - tgcCpOs;
      float denom = (c->alpha[idx] - tgcCpAlpha) * alphaMul;
      if (denom <= 1e-12f) continue;
      float to4 = ir / denom + ta_r;
      float t = (to4 > 0.0f) ? (fastSqrtf(fastSqrtf(to4)) - 273.15f) : MLX_TEMP_MIN;
      toGrid[idx] = (t < MLX_TEMP_MIN) ? MLX_TEMP_MIN : ((t > MLX_TEMP_MAX) ? MLX_TEMP_MAX : t);
    }
  }
}

static int dispTemp(float c) { return cfg.unitF ? (int)roundf(c * 1.8f + 32.0f) : (int)roundf(c); }
static char unitChar(void) { return cfg.unitF ? 'F' : 'C'; }

static void commitThermalFrame(void) {
  int8_t writeIndex = uvcFrameWritableIndex(&uvcFrameState);
  if (writeIndex < 0) return;
  uint8_t readIndex = uvcFrameState.publishedIndex;
  UvcUiFrame &next = uvcUiFrames[(uint8_t)writeIndex];
  const UvcUiFrame &previous = uvcUiFrames[readIndex];

  // 1. Replace factory-flagged bad/outlier pixels with neighbor average
  for (int r = 0; r < 24; ++r) {
    for (int c = 0; c < 32; ++c) {
      int idx = r * 32 + c;
      if (mlxCal.badPix[idx >> 3] & (1U << (idx & 7))) {
        float sum = 0.0f; int cnt = 0;
        if (r > 0)  { sum += toGrid[idx - 32]; cnt++; }
        if (r < 23) { sum += toGrid[idx + 32]; cnt++; }
        if (c > 0)  { sum += toGrid[idx - 1];  cnt++; }
        if (c < 31) { sum += toGrid[idx + 1];  cnt++; }
        if (cnt > 0) toGrid[idx] = sum / (float)cnt;
      }
    }
  }

  // 2. Optional de-checkerboard 5-tap spatial + temporal smoothing
  float minT = MLX_TEMP_MAX, maxT = MLX_TEMP_MIN;
  int minIdx = 0, maxIdx = 0;
  for (int r = 0; r < 24; ++r) {
    for (int c = 0; c < 32; ++c) {
      int idx = r * 32 + c;
      float t = toGrid[idx];
      if (cfg.denoise) {
        float tL = (c > 0)  ? toGrid[idx - 1]  : t;
        float tR = (c < 31) ? toGrid[idx + 1]  : t;
        float tU = (r > 0)  ? toGrid[idx - 32] : t;
        float tD = (r < 23) ? toGrid[idx + 32] : t;
        t = (4.0f * t + tL + tR + tU + tD) * 0.125f;
      }
      if (t < minT) { minT = t; minIdx = idx; }
      if (t > maxT) { maxT = t; maxIdx = idx; }
      int16_t tf = (int16_t)(t * 16.0f);
      next.temperature[idx] = cfg.denoise ? (int16_t)((previous.temperature[idx] + tf) >> 1) : tf;
    }
  }

  int32_t minF = cfg.scaleLocked ? lockedMinFixed : (int32_t)(minT * 16.0f);
  int32_t maxF = cfg.scaleLocked ? lockedMaxFixed : (int32_t)(maxT * 16.0f);
  if (!cfg.scaleLocked) { lockedMinFixed = minF; lockedMaxFixed = maxF; }
  int32_t span = maxF - minF;
  if (span < 64) { int32_t mid = (minF + maxF) >> 1; minF = mid - 32; span = 64; }

  int minI = dispTemp(minT), maxI = dispTemp(maxT);
  int ctrI = dispTemp(toGrid[12 * 32 + 16]);
  uint8_t batPct = previous.batteryPct;
  if (!readBatteryPct(&batPct)) batPct = previous.batteryPct;
  next.minFixed = minF;
  next.scaleQ8 = (255L << 8) / span;
  next.minIdx = (uint16_t)minIdx;
  next.maxIdx = (uint16_t)maxIdx;
  next.batteryPct = batPct;
  next.batteryColor = (batPct >= 50) ? 0x07E0 : ((batPct >= 20) ? 0xFFE0 : 0xF800);

  // Pre-format HUD strings in main loop so UVC ISR never calls snprintf()
  char u = unitChar();
  snprintf(next.hudCtr,   sizeof(next.hudCtr),   "CTR:%3d%c ", ctrI, u);
  snprintf(next.hudParam, sizeof(next.hudParam), "%s %s E:%u%% %s%s  ",
           RR_STR[cfg.refreshRate % 8], RES_SHORT[cfg.resolution % 4],
           cfg.emissivityPct, PAL_SHORT[cfg.palette % 4], cfg.scaleLocked ? " LCK" : "");
  snprintf(next.hudBat,   sizeof(next.hudBat),   "BAT:%3u%% ", batPct);
  snprintf(next.hudImg,   sizeof(next.hudImg),   "IMG:%2u  ",  activeImgCount);
  snprintf(next.hudMax,   sizeof(next.hudMax),   "%3d%c",      maxI, u);
  snprintf(next.hudMin,   sizeof(next.hudMin),   "%3d%c",      minI, u);
  snprintf(next.hudBot,   sizeof(next.hudBot),   "MIN:%d%c MAX:%d%c   ", minI, u, maxI, u);
  __DMB();
  uvcFramePublish(&uvcFrameState, (uint8_t)writeIndex);
}

// ---------- XT25F128B SPI Flash ----------
static void flashSelect(bool sel) { digitalWrite(FLASH_CS, sel ? LOW : HIGH); }
static bool flashFail(void) { flashFault = true; flashSelect(false); return false; }
static bool spi1TxRx(uint8_t d, uint8_t *received) {
  uint32_t timeout = 100000UL;
  while (!(SPI1->SR & SPI_SR_TXE)) if (--timeout == 0) return false;
  *(__IO uint8_t *)&SPI1->DR = d;
  timeout = 100000UL;
  while (!(SPI1->SR & SPI_SR_RXNE)) if (--timeout == 0) return false;
  *received = *(__IO uint8_t *)&SPI1->DR;
  return true;
}
static bool flashWaitBusy(void) {
  uint8_t value;
  flashSelect(true);
  if (!spi1TxRx(0x05, &value)) return flashFail();
  uint32_t start = millis();
  for (;;) {
    if (!spi1TxRx(0x00, &value)) return flashFail();
    if ((value & 0x01U) == 0U) { flashSelect(false); return true; }
    if ((uint32_t)(millis() - start) >= 2000UL) return flashFail();
    delay(1);
  }
}
static bool flashWriteEnable(void) {
  uint8_t value;
  flashSelect(true);
  bool ok = spi1TxRx(0x06, &value);
  flashSelect(false);
  return ok ? true : flashFail();
}
bool flashRead(uint32_t addr, uint8_t *buf, uint32_t len) {
  if (len == 0U) return true;
  if (buf == nullptr || !flashWaitBusy()) return flashFail();
  flashSelect(true);
  uint8_t value;
  if (!spi1TxRx(0x03, &value) ||
      !spi1TxRx((uint8_t)(addr >> 16), &value) ||
      !spi1TxRx((uint8_t)(addr >> 8), &value) ||
      !spi1TxRx((uint8_t)addr, &value)) return flashFail();
  for (uint32_t i = 0; i < len; ++i) {
    if (!spi1TxRx(0x00, &buf[i])) return flashFail();
  }
  flashSelect(false);
  return true;
}
static bool flashEraseSector(uint32_t addr) {
  if (!flashWaitBusy() || !flashWriteEnable()) return false;
  flashSelect(true);
  uint8_t value;
  if (!spi1TxRx(0x20, &value) ||
      !spi1TxRx((uint8_t)(addr >> 16), &value) ||
      !spi1TxRx((uint8_t)(addr >> 8), &value) ||
      !spi1TxRx((uint8_t)addr, &value)) return flashFail();
  flashSelect(false);
  return flashWaitBusy();
}
static bool flashProgramPage(uint32_t addr, const uint8_t *buf, uint32_t len) {
  if (len == 0U) return true;
  if (buf == nullptr || len > 256U || (addr & 0xFFU) + len > 256U) return flashFail();
  if (!flashWaitBusy() || !flashWriteEnable()) return false;
  flashSelect(true);
  uint8_t value;
  if (!spi1TxRx(0x02, &value) ||
      !spi1TxRx((uint8_t)(addr >> 16), &value) ||
      !spi1TxRx((uint8_t)(addr >> 8), &value) ||
      !spi1TxRx((uint8_t)addr, &value)) return flashFail();
  for (uint32_t i = 0; i < len; ++i) {
    if (!spi1TxRx(buf[i], &value)) return flashFail();
  }
  flashSelect(false);
  return flashWaitBusy();
}

bool imageSlotIsUsed(uint16_t slot) { return (slot < MAX_IMG_SLOTS) && ((imgSlotUsed[slot >> 3] & (1U << (slot & 7U))) != 0); }
void imageSlotMarkDeleted(uint16_t slot) {
  if (slot >= MAX_IMG_SLOTS) return;
  uint8_t m = (uint8_t)(1U << (slot & 7U));
  if (imgSlotUsed[slot >> 3] & m) { imgSlotUsed[slot >> 3] &= ~m; if (activeImgCount > 0) activeImgCount--; }
  imgPendingErase[slot >> 3] |= m;
}
static bool processPendingErases(void) {
  for (uint16_t s = 0; s < MAX_IMG_SLOTS; ++s) {
    uint8_t m = (uint8_t)(1U << (s & 7U));
    if (imgPendingErase[s >> 3] & m) {
      if (!flashEraseSector(IMG_DATA_OFFSET + (uint32_t)s * IMG_SLOT_SIZE)) return false;
      imgPendingErase[s >> 3] &= ~m;
    }
  }
  return true;
}
static bool flashScanImageCount(uint16_t *count) {
  memset(imgSlotUsed, 0, sizeof(imgSlotUsed));
  memset((void *)imgPendingErase, 0, sizeof(imgPendingErase));
  if (count == nullptr) return false;
  uint16_t cnt = 0; uint8_t sig[2];
  for (uint16_t s = 0; s < MAX_IMG_SLOTS; ++s) {
    if (!flashRead(IMG_DATA_OFFSET + (uint32_t)s * IMG_SLOT_SIZE, sig, 2)) {
      memset(imgSlotUsed, 0, sizeof(imgSlotUsed));
      *count = 0;
      return false;
    }
    if (sig[0] == 'B' && sig[1] == 'M') { imgSlotUsed[s >> 3] |= (uint8_t)(1U << (s & 7U)); cnt++; }
  }
  *count = cnt;
  return true;
}

// ---------- Persistent Settings ----------
static uint16_t calcCfgCrc(const Settings *s) {
  const uint8_t *p = (const uint8_t *)s; uint16_t sum = 0xA55A;
  for (size_t i = 0; i < offsetof(Settings, checksum); ++i) sum = (uint16_t)((sum << 5) + sum + p[i]);
  return sum;
}
static void setDefaultSettings(void) {
  cfg.magic = CFG_MAGIC; cfg.refreshRate = 3; cfg.resolution = 2; cfg.crosshairMode = 0;
  cfg.palette = 0; cfg.unitF = 0; cfg.rotation = 0; cfg.hudMode = 0;
  cfg.emissivityPct = 95; cfg.usbDefault = 0; cfg.scaleLocked = 0;
  cfg.denoise = 1; cfg.uvcFlip = 0; cfg.uvcLowRes = 0;
  cfg.checksum = calcCfgCrc(&cfg);
}
static bool loadSettings(void) {
  if (!flashRead(CFG_FLASH_ADDR, (uint8_t *)&cfg, sizeof(cfg))) {
    setDefaultSettings();
    return false;
  }
  if (cfg.magic != CFG_MAGIC || cfg.checksum != calcCfgCrc(&cfg)) {
    setDefaultSettings();
  }
  return true;
}
static bool saveSettings(void) {
  cfg.magic = CFG_MAGIC; cfg.checksum = calcCfgCrc(&cfg);
  return flashEraseSector(CFG_FLASH_ADDR) && flashProgramPage(CFG_FLASH_ADDR, (const uint8_t *)&cfg, sizeof(cfg));
}

// ---------- LCD & Palettes ----------
static inline void writeBus(uint16_t val) { GPIOB->ODR = val; GPIOC->BRR = (1U << 15); __NOP(); __NOP(); __NOP(); GPIOC->BSRR = (1U << 15); }
static void writeCmd(uint8_t cmd)   { GPIOA->BRR = (1U << 2); writeBus(cmd); }
static void writeData(uint16_t dat) { GPIOA->BSRR = (1U << 2); writeBus(dat); }
static void setWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
  writeCmd(0x2A); writeData(x0 >> 8); writeData(x0 & 0xFF); writeData(x1 >> 8); writeData(x1 & 0xFF);
  writeCmd(0x2B); writeData(y0 >> 8); writeData(y0 & 0xFF); writeData(y1 >> 8); writeData(y1 & 0xFF);
  writeCmd(0x2C);
}
static void applyLcdRotation(void) {
  GPIOA->BRR = (1U << 3); writeCmd(0x36); writeData(cfg.rotation ? 0xA0U : 0x60U); GPIOA->BSRR = (1U << 3);
}
static void fillRect(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h, uint16_t color) {
  GPIOA->BRR = (1U << 3); setWindow(x0, y0, x0 + w - 1U, y0 + h - 1U); GPIOA->BSRR = (1U << 2);
  GPIOB->ODR = color;
  uint32_t n = (uint32_t)w * (uint32_t)h;
  for (uint32_t i = 0; i < n; ++i) { GPIOC->BRR = (1U << 15); GPIOC->BSRR = (1U << 15); }
  GPIOA->BSRR = (1U << 3);
}
static void drawChar(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg) {
  const uint8_t *g = font5x7[fontIndex(ch)];
  GPIOA->BRR = (1U << 3); setWindow(x, y, x + 5U, y + 6U); GPIOA->BSRR = (1U << 2);
  for (uint8_t r = 0; r < 7U; ++r)
    for (uint8_t c = 0; c < 6U; ++c) writeBus(((c < 5U) && ((g[c] >> r) & 1U)) ? fg : bg);
  GPIOA->BSRR = (1U << 3);
}
static void drawText(uint16_t x, uint16_t y, const char *s, uint16_t fg, uint16_t bg) { while (*s) { drawChar(x, y, *s++, fg, bg); x += 6U; } }
static void drawCrosshair(int cx, int cy, uint16_t color) {
  if (cx < 4) cx = 4; if (cy < 4) cy = 4; if (cx > 315) cx = 315; if (cy > 235) cy = 235;
  fillRect(cx - 4, cy, 9, 1, color); fillRect(cx, cy - 4, 1, 9, color);
}

static void buildPaletteLut(uint8_t pal) {
  for (uint16_t v = 0; v < 256U; ++v) {
    uint8_t r = 0, g = 0, b = 0;
    if (pal == 0) { // Rainbow
      if (v < 51)       { r = 255 - v*5; g = 0; b = 255; }
      else if (v < 102) { r = 0; g = (v-51)*5; b = 255; }
      else if (v < 153) { r = 0; g = 255; b = 255 - (v-102)*5; }
      else if (v < 204) { r = (v-153)*5; g = 255; b = 0; }
      else              { r = 255; g = 255 - (v-204)*5; b = 0; }
    } else if (pal == 1) { // Ironbow
      if (v < 64)       { r = v*2; g = 0; b = v*3; }
      else if (v < 128) { r = 128 + (v-64)*2; g = (v-64); b = 192 - (v-64)*2; }
      else if (v < 192) { r = 255; g = 64 + (v-128)*3; b = 64 - (v-128); }
      else              { r = 255; g = 255; b = (v-192)*4; }
    } else if (pal == 2) { // White-Hot
      r = g = b = (uint8_t)v;
    } else { // Lava
      r = (v < 128) ? (v * 2) : 255;
      g = (v < 64) ? 0 : ((v < 192) ? (v - 64) * 2 : 255);
      b = (v < 192) ? 0 : (v - 192) * 4;
    }
    rgb565Lut[v] = (uint16_t)(((r & 0xF8U) << 8) | ((g & 0xFCU) << 3) | (b >> 3));
  }
}

static void drawVerticalGradientBar(void) {
  if (cfg.hudMode == 2U) return;
  GPIOA->BRR = (1U << 3); setWindow(270, 24, 285, 215); GPIOA->BSRR = (1U << 2);
  for (uint16_t y = 0; y < 192U; ++y) {
    uint16_t c = rgb565Lut[(uint8_t)(255U - (y * 255U) / 191U)];
    for (uint16_t x = 0; x < 16U; ++x) writeBus(c);
  }
  GPIOA->BSRR = (1U << 3);
}

// ---------- Shared Full-UI Scanline Renderers (ISR-Safe: No snprintf) ----------
static void drawTextScanline(uint16_t y, uint16_t *line, uint16_t tx, uint16_t ty, const char *s, uint16_t fg, uint16_t maxW) {
  if (y < ty || y >= ty + 7U) return;
  uint8_t row = (uint8_t)(y - ty);
  while (*s) {
    const uint8_t *g = font5x7[fontIndex(*s++)];
    for (uint8_t col = 0; col < 5U; ++col)
      if (((g[col] >> row) & 1U) && (tx + col < maxW)) line[tx + col] = fg;
    tx += 6U;
  }
}
static void drawCrosshairScanline(uint16_t y, uint16_t *line, int cx, int cy, uint16_t color) {
  if (cx < 4) cx = 4; if (cy < 4) cy = 4; if (cx > 315) cx = 315; if (cy > 235) cy = 235;
  if ((int)y == cy) { for (int x = cx - 4; x <= cx + 4; ++x) line[x] = color; }
  else if ((int)y >= cy - 4 && (int)y <= cy + 4) line[cx] = color;
}

void renderUiScanline(uint16_t y, uint16_t *line565) {
  const UvcUiFrame &frame = currentUvcUiFrame();
  memset(line565, 0, LCD_W * sizeof(uint16_t));
  if (y >= 24 && y < 216) {
    int syAbs = y - 24, row = syAbs >> 3, sy = syAbs & 7, rNext = (row < 23) ? row + 1 : 23, wy0 = 8 - sy;
    const int16_t *r0 = &frame.temperature[row * 32], *r1 = &frame.temperature[rNext * 32];
    uint16_t px = 4;
    if (appState == APP_USB) {
      for (int col = 0; col < 32; ++col) {
        int32_t k = ((r0[31 - col] - frame.minFixed) * frame.scaleQ8) >> 8;
        uint16_t c = rgb565Lut[k < 0 ? 0 : (k > 255 ? 255 : k)];
        for (int sx = 0; sx < 8; ++sx) line565[px++] = c;
      }
    } else {
      for (int col = 0; col < 32; ++col) {
        int sc = 31 - col, sn = (sc > 0) ? sc - 1 : 0;
        int32_t v0 = (r0[sc]*wy0 + r1[sc]*sy) >> 3, v1 = (r0[sn]*wy0 + r1[sn]*sy) >> 3;
        int32_t i0 = (v0 - frame.minFixed) * frame.scaleQ8;
        int32_t dI = (((v1 - frame.minFixed) * frame.scaleQ8) - i0) >> 3, cI = i0;
        for (int sx = 0; sx < 8; ++sx) { int32_t k = cI >> 8; line565[px++] = rgb565Lut[k<0?0:(k>255?255:k)]; cI += dI; }
      }
    }
    if (cfg.hudMode != 2U) {
      uint16_t bc = rgb565Lut[(uint8_t)(255U - (syAbs * 255U) / 191U)];
      for (uint16_t x = 270; x <= 285; ++x) line565[x] = bc;
    }
  }
  if (cfg.crosshairMode == 0 || cfg.crosshairMode == 2) {
    drawCrosshairScanline(y, line565, 4 + (31 - (frame.maxIdx % 32)) * 8 + 4, 24 + (frame.maxIdx / 32) * 8 + 4, 0xF800);
    drawCrosshairScanline(y, line565, 4 + (31 - (frame.minIdx % 32)) * 8 + 4, 24 + (frame.minIdx / 32) * 8 + 4, 0xF81F);
  }
  if (cfg.crosshairMode == 0 || cfg.crosshairMode == 1) {
    drawCrosshairScanline(y, line565, 4 + 128, 24 + 96, 0xFFFF);
  }
  if (cfg.hudMode != 2U) {
    drawTextScanline(y, line565, 4, 2, frame.hudCtr, 0xFFFF, LCD_W);
    drawTextScanline(y, line565, 4, 12, frame.hudParam, 0x07FF, LCD_W);
    if (cfg.hudMode == 0U) {
      drawTextScanline(y, line565, 120, 2, frame.hudBat, frame.batteryColor, LCD_W);
      drawTextScanline(y, line565, 230, 2, frame.hudImg, 0x07E0, LCD_W);
      drawTextScanline(y, line565, 290, 24, frame.hudMax, 0xF800, LCD_W);
      drawTextScanline(y, line565, 290, 208, frame.hudMin, 0xF81F, LCD_W);
      drawTextScanline(y, line565, 4, 224, frame.hudBot, 0xFFFF, LCD_W);
    }
  }
  if (flashFault || adcFault) {
    drawTextScanline(y, line565, 4, 224, flashFault ? "FLASH ERROR" : "ADC ERROR", 0xF800, LCD_W);
  }
  if (appState == APP_USB && cfg.uvcFlip) {
    for (uint16_t x = 0; x < LCD_W / 2U; ++x) {
      uint16_t tmp = line565[x]; line565[x] = line565[LCD_W - 1U - x]; line565[LCD_W - 1U - x] = tmp;
    }
  }
}

void renderUiScanline160(uint16_t y, uint16_t *line565) {
  const UvcUiFrame &frame = currentUvcUiFrame();
  memset(line565, 0, 160U * sizeof(uint16_t));
  if (y >= 12U && y < 108U) {
    int syAbs = y - 12, row = syAbs >> 2;
    const int16_t *r0 = &frame.temperature[row * 32];
    uint16_t px = 2;
    for (int col = 0; col < 32; ++col) {
      int32_t k = ((r0[31 - col] - frame.minFixed) * frame.scaleQ8) >> 8;
      uint16_t c = rgb565Lut[k < 0 ? 0 : (k > 255 ? 255 : k)];
      line565[px++] = c; line565[px++] = c; line565[px++] = c; line565[px++] = c;
    }
    if (cfg.hudMode != 2U) {
      uint16_t bc = rgb565Lut[(uint8_t)(255U - (syAbs * 255U) / 95U)];
      for (uint16_t x = 136; x <= 143; ++x) line565[x] = bc;
    }
  }
  auto xh160 = [&](int cx, int cy, uint16_t col) {
    if (cx < 2) cx = 2; if (cy < 2) cy = 2; if (cx > 157) cx = 157; if (cy > 117) cy = 117;
    if ((int)y == cy) { for (int x = cx - 2; x <= cx + 2; ++x) line565[x] = col; }
    else if ((int)y >= cy - 2 && (int)y <= cy + 2) line565[cx] = col;
  };
  if (cfg.crosshairMode == 0 || cfg.crosshairMode == 2) {
    xh160(2 + (31 - (frame.maxIdx % 32)) * 4 + 2, 12 + (frame.maxIdx / 32) * 4 + 2, 0xF800);
    xh160(2 + (31 - (frame.minIdx % 32)) * 4 + 2, 12 + (frame.minIdx / 32) * 4 + 2, 0xF81F);
  }
  if (cfg.crosshairMode == 0 || cfg.crosshairMode == 1) xh160(2 + 64, 12 + 48, 0xFFFF);

  if (cfg.hudMode != 2U) {
    drawTextScanline(y, line565, 2, 2, frame.hudCtr, 0xFFFF, 160U);
    drawTextScanline(y, line565, 56, 2, frame.hudParam, 0x07FF, 160U);
    if (cfg.hudMode == 0U) {
      drawTextScanline(y, line565, 2, 111, frame.hudBot, 0xFFFF, 160U);
      drawTextScanline(y, line565, 112, 111, frame.hudBat, frame.batteryColor, 160U);
    }
  }
  if (flashFault || adcFault) {
    drawTextScanline(y, line565, 2, 111, flashFault ? "FLASH ERROR" : "ADC ERROR", 0xF800, 160U);
  }
  if (cfg.uvcFlip) {
    for (uint16_t x = 0; x < 80U; ++x) {
      uint16_t tmp = line565[x]; line565[x] = line565[159U - x]; line565[159U - x] = tmp;
    }
  }
}

static uint16_t findFreeImageSlot(void) {
  for (uint16_t s = 0; s < MAX_IMG_SLOTS; ++s) if (!imageSlotIsUsed(s)) return s;
  return 0xFFFFU;
}

static bool saveBmpToFlash(void) {
  uint16_t slot = findFreeImageSlot();
  if (slot == 0xFFFFU) return false;
  uint32_t baseAddr = IMG_DATA_OFFSET + (uint32_t)slot * IMG_SLOT_SIZE;
  for (uint32_t off = 0; off < IMG_SLOT_SIZE; off += FLASH_SECTOR_SIZE) {
    if (!flashEraseSector(baseAddr + off)) return false;
  }

  uint8_t page[256] = {0};
  uint32_t fileSize = 54UL + (uint32_t)LCD_W * (uint32_t)LCD_H * 3UL;
  page[0]=0xFF; page[1]=0xFF; memcpy(&page[2], &fileSize, 4);
  page[10]=54; page[14]=40; page[18]=LCD_W&0xFF; page[19]=LCD_W>>8; page[22]=LCD_H&0xFF; page[23]=LCD_H>>8; page[26]=1; page[28]=24;

  uint16_t line565[LCD_W];
  uint32_t writeAddr = baseAddr, pIdx = 54;
  for (int y = (int)LCD_H - 1; y >= 0; --y) {
    renderUiScanline((uint16_t)y, line565);
    for (uint16_t x = 0; x < LCD_W; ++x) {
      uint16_t c = line565[x];
      uint8_t bgr[3] = {(uint8_t)((c & 0x1F)<<3), (uint8_t)((c >> 3) & 0xFC), (uint8_t)((c >> 8) & 0xF8)};
      for (int k = 0; k < 3; ++k) {
        page[pIdx++] = bgr[k];
        if (pIdx == 256U) {
          if (!flashProgramPage(writeAddr, page, 256U)) return false;
          writeAddr += 256U; pIdx = 0;
        }
      }
    }
  }
  if (pIdx > 0 && !flashProgramPage(writeAddr, page, pIdx)) return false;
  const uint8_t bmpSignature[2] = {'B', 'M'};
  if (!flashProgramPage(baseAddr, bmpSignature, sizeof(bmpSignature))) return false;
  imgSlotUsed[slot >> 3] |= (uint8_t)(1U << (slot & 7U));
  activeImgCount++;
  UvcUiFrame &frame = uvcUiFrames[uvcFrameState.publishedIndex];
  snprintf(frame.hudImg, sizeof(frame.hudImg), "IMG:%2u  ", activeImgCount);
  return true;
}

// ---------- On-Device Gallery ----------
static bool displayBmpFromFlash(uint16_t slot) {
  uint32_t base = IMG_DATA_OFFSET + (uint32_t)slot * IMG_SLOT_SIZE + 54UL;
  uint8_t rowBgr[LCD_W * 3U];
  for (int y = (int)LCD_H - 1; y >= 0; --y) {
    uint32_t fileRow = (uint32_t)((LCD_H - 1) - y);
    if (!flashRead(base + fileRow * LCD_W * 3U, rowBgr, sizeof(rowBgr))) return false;
    GPIOA->BRR = (1U << 3); setWindow(0, (uint16_t)y, LCD_W - 1, (uint16_t)y); GPIOA->BSRR = (1U << 2);
    for (uint16_t x = 0; x < LCD_W; ++x) {
      uint8_t b = rowBgr[x*3], g = rowBgr[x*3+1], r = rowBgr[x*3+2];
      writeBus((uint16_t)(((r & 0xF8U) << 8) | ((g & 0xFCU) << 3) | (b >> 3)));
    }
    GPIOA->BSRR = (1U << 3);
  }
  char hdr[32];
  snprintf(hdr, sizeof(hdr), "IMG_%03u (%u/%u) [B2L:DEL]", slot, (unsigned)activeImgCount, MAX_IMG_SLOTS);
  drawText(4, 2, hdr, 0xFFE0, 0x0000);
  return true;
}

static void runGallery(void) {
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);
  if (activeImgCount == 0) {
    drawText(flashFault ? 105 : 90, 110, flashFault ? "FLASH ERROR" : "NO SAVED IMAGES",
             flashFault ? 0xF800 : 0xFFE0, 0x0000);
    delay(900); appState = APP_LIVE; return;
  }
  int cur = 0;
  while (cur < MAX_IMG_SLOTS && !imageSlotIsUsed(cur)) cur++;
  bool dirty = true;
  while (appState == APP_GALLERY) {
    if (dirty) {
      if (!displayBmpFromFlash((uint16_t)cur)) {
        drawText(105, 115, "FLASH ERROR", 0xF800, 0x0000);
        appState = APP_LIVE;
        break;
      }
      dirty = false;
    }
    BtnEvent ev = takeButtonEvent();
    if (ev == EV_B1_LONG) { appState = APP_LIVE; break; }
    else if (ev == EV_B1_SHORT) { do { cur = (cur + 1) % MAX_IMG_SLOTS; } while (!imageSlotIsUsed(cur)); dirty = true; }
    else if (ev == EV_B2_SHORT) { do { cur = (cur + MAX_IMG_SLOTS - 1) % MAX_IMG_SLOTS; } while (!imageSlotIsUsed(cur)); dirty = true; }
    else if (ev == EV_B2_LONG) {
      drawText(100, 115, "DELETING...", 0xF800, 0x0000);
      imageSlotMarkDeleted((uint16_t)cur);
      if (!processPendingErases()) {
        drawText(105, 115, "FLASH ERROR", 0xF800, 0x0000);
        appState = APP_LIVE;
        break;
      }
      if (activeImgCount == 0) { appState = APP_LIVE; break; }
      while (!imageSlotIsUsed(cur)) cur = (cur + 1) % MAX_IMG_SLOTS;
      dirty = true;
    }
    delay(15);
  }
  commitThermalFrame();
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);
  drawVerticalGradientBar();
}

// ---------- Settings Menu (15 items) ----------
static void drawMenu(uint8_t sel) {
  static const char * const LABELS[15] = {
    "Refresh Rate", "ADC Resolution", "Crosshair", "Palette",
    "Temp Unit", "Rotation", "HUD Overlay", "Emissivity",
    "Temp Scale", "Denoise", "USB Mode", "UVC Res",
    "UVC Flip", "Gallery (View/Del)", "Clear All Images"
  };
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);
  drawText(10, 4, "SETTINGS  [B1:Next B2:Edit Hold:Exit]", 0x07FF, 0x0000);
  char val[24];
  for (uint8_t i = 0; i < 15; ++i) {
    uint16_t fg = (i == sel) ? 0x0000 : 0xFFFF, bg = (i == sel) ? 0x07E0 : 0x0000;
    uint16_t y = 20 + i * 14;
    if (i == sel) fillRect(6, y - 2, 308, 11, bg);
    drawText(10, y, LABELS[i], fg, bg);
    switch (i) {
      case 0: strcpy(val, RR_STR[cfg.refreshRate % 8]); break;
      case 1: strcpy(val, RES_STR[cfg.resolution % 4]); break;
      case 2: strcpy(val, XH_STR[cfg.crosshairMode % 4]); break;
      case 3: strcpy(val, PAL_STR[cfg.palette % 4]); break;
      case 4: strcpy(val, cfg.unitF ? "Fahrenheit" : "Celsius"); break;
      case 5: strcpy(val, cfg.rotation ? "180 deg" : "0 deg"); break;
      case 6: strcpy(val, HUD_STR[cfg.hudMode % 3]); break;
      case 7: snprintf(val, sizeof(val), "%u%%", cfg.emissivityPct); break;
      case 8: strcpy(val, cfg.scaleLocked ? "Locked" : "Auto"); break;
      case 9: strcpy(val, cfg.denoise ? "On" : "Off"); break;
      case 10: strcpy(val, USB_STR[cfg.usbDefault & 1]); break;
      case 11: strcpy(val, cfg.uvcLowRes ? "160x120 4fps" : "320x240 1fps"); break;
      case 12: strcpy(val, cfg.uvcFlip ? "Mirror" : "Normal"); break;
      case 13: snprintf(val, sizeof(val), "%u imgs >", activeImgCount); break;
      case 14: strcpy(val, "[Press B2]"); break;
    }
    drawText(185, y, val, fg, bg);
  }
  if (flashFault) drawText(10, 228, "FLASH ERROR", 0xF800, 0x0000);
}

static void runMenu(void) {
  uint8_t sel = 0; bool dirty = true;
  while (appState == APP_MENU) {
    if (dirty) { drawMenu(sel); dirty = false; }
    BtnEvent ev = takeButtonEvent();
    if (ev == EV_B1_LONG || ev == EV_B2_LONG) {
      if (!saveSettings()) drawText(105, 228, "FLASH ERROR", 0xF800, 0x0000);
      applyMlxConfig(); buildPaletteLut(cfg.palette); applyLcdRotation();
      commitThermalFrame();
      appState = APP_LIVE; break;
    } else if (ev == EV_B1_SHORT) { sel = (sel + 1) % 15; dirty = true; }
    else if (ev == EV_B2_SHORT) {
      switch (sel) {
        case 0: cfg.refreshRate = (cfg.refreshRate + 1) % 8; break;
        case 1: cfg.resolution = (cfg.resolution + 1) % 4; break;
        case 2: cfg.crosshairMode = (cfg.crosshairMode + 1) % 4; break;
        case 3: cfg.palette = (cfg.palette + 1) % 4; break;
        case 4: cfg.unitF ^= 1; break;
        case 5: cfg.rotation ^= 1; applyLcdRotation(); break;
        case 6: cfg.hudMode = (cfg.hudMode + 1) % 3; break;
        case 7: cfg.emissivityPct = (cfg.emissivityPct >= 100) ? 50 : (cfg.emissivityPct + 5); break;
        case 8: cfg.scaleLocked ^= 1; break;
        case 9: cfg.denoise ^= 1; break;
        case 10: cfg.usbDefault ^= 1; break;
        case 11: cfg.uvcLowRes ^= 1; break;
        case 12: cfg.uvcFlip ^= 1; break;
        case 13: appState = APP_GALLERY; return;
        case 14:
          drawText(90, 228, "ERASING ALL...", 0xF800, 0x0000);
          for (uint16_t s = 0; s < MAX_IMG_SLOTS; ++s) if (imageSlotIsUsed(s)) imageSlotMarkDeleted(s);
          if (!processPendingErases()) drawText(105, 228, "FLASH ERROR", 0xF800, 0x0000);
          break;
      }
      dirty = true;
    }
    delay(15);
  }
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);
  drawVerticalGradientBar();
}

// ---------- USB Mode (MSC or UVC Webcam) ----------
static void runUsbMode(void) {
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);
  if (cfg.usbDefault == 0) {
    drawText(75, 95,  "USB MASS STORAGE MODE", 0x07E0, 0x0000);
    drawText(55, 120, "Hold any button to exit", 0xFFFF, 0x0000);
    if (usbStart(USB_MSC)) {
      while (appState == APP_USB) {
        usbPoll();
        BtnEvent ev = takeButtonEvent();
        if (ev == EV_B1_LONG || ev == EV_B2_LONG) appState = APP_LIVE;
      }
      usbStop();
      processPendingErases();
    } else {
      drawText(85, 145, "USB INIT FAILED", 0xF800, 0x0000);
      delay(1000);
      appState = APP_LIVE;
    }
  } else {
    drawText(65, 95,  "USB WEBCAM MODE (UVC)", 0x07FF, 0x0000);
    drawText(55, 120, "Hold any button to exit", 0xFFFF, 0x0000);
    uvcConfigureRes(cfg.uvcLowRes != 0);
    if (usbStart(USB_UVC)) {
      subpageMask = 0;
      while (appState == APP_USB) {
        BtnEvent ev = takeButtonEvent();
        if (ev == EV_B1_LONG || ev == EV_B2_LONG) { appState = APP_LIVE; break; }
        uint8_t sp = 0;
        if (mlxReady && mlxWaitAndReadSubpage(&sp)) {
          mlxCalculateTo(&mlxCal, sp, cfg.emissivityPct / 100.0f);
          subpageMask |= (uint8_t)(1U << (sp & 1U));
          if (subpageMask == 3U) {
            subpageMask = 0;
            commitThermalFrame();
          }
        }
      }
      usbStop();
    } else {
      drawText(85, 145, "USB INIT FAILED", 0xF800, 0x0000);
      delay(1000);
      appState = APP_LIVE;
    }
  }
  GPIOB->CRL = 0x33333333; GPIOB->CRH = 0x33333333;
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);
  drawVerticalGradientBar();
}

// ---------- Setup & Main Loop ----------
void setup() {
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_SWJ_NOJTAG();
  __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();

  pinMode(LCD_CS, OUTPUT);  digitalWrite(LCD_CS, HIGH);
  pinMode(LCD_RS, OUTPUT);  digitalWrite(LCD_RS, HIGH);
  pinMode(LCD_WR, OUTPUT);  digitalWrite(LCD_WR, HIGH);
  pinMode(LCD_RD, OUTPUT);  digitalWrite(LCD_RD, HIGH);
  pinMode(LCD_RST, OUTPUT); digitalWrite(LCD_RST, HIGH);
  pinMode(LCD_BL, OUTPUT);  digitalWrite(LCD_BL, HIGH);
  GPIOB->CRL = 0x33333333; GPIOB->CRH = 0x33333333;

  pinMode(FLASH_CS, OUTPUT); digitalWrite(FLASH_CS, HIGH);
  SPI.begin();
  loadSettings();
  flashScanImageCount(&activeImgCount);

  digitalWrite(LCD_RST, LOW); delay(50); digitalWrite(LCD_RST, HIGH); delay(120);
  GPIOA->BRR = (1U << 3);
  writeCmd(0x11); delay(120);
  writeCmd(0x36); writeData(cfg.rotation ? 0xA0U : 0x60U);
  writeCmd(0x3A); writeData(0x55);
  writeCmd(0x29); delay(20);
  GPIOA->BSRR = (1U << 3);

  buildPaletteLut(cfg.palette);
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);

  pinMode(PA0, INPUT_ANALOG);
  pinMode(PIN_BTN_LADDER, INPUT_ANALOG);
  if (!adcInitRaw()) { drawText(10, 10, "ERR ADC", 0xF800, 0x0000); return; }
  delay(20);
  if (!adcReadCh(1, &ladderIdleAdc)) { drawText(10, 10, "ERR ADC", 0xF800, 0x0000); return; }

  i2cHighCycles = 80U; i2cLowCycles = 40U;
  if (!i2cProbeMlx33()) { drawText(10, 10, "ERR I2C", 0xF800, 0x0000); return; }
  if (mlxReadWords(MLX_EE_START, MLX_EE_WORDS, ramBuf) != 0 || !mlxExtractCal(ramBuf, &mlxCal)) {
    drawText(10, 10, "ERR EE", 0xFFE0, 0x0000); return;
  }
  applyMlxConfig();
  i2cHighCycles = 10U; i2cLowCycles = 2U;
  for (int i = 0; i < 768; ++i) {
    toGrid[i] = 25.0f;
    uvcUiFrames[0].temperature[i] = 25 * 16;
    uvcUiFrames[1].temperature[i] = 25 * 16;
  }
  uvcUiFrames[0].minFixed = uvcUiFrames[1].minFixed = 20 * 16;
  uvcUiFrames[0].scaleQ8 = uvcUiFrames[1].scaleQ8 = (255L << 8) / (20 * 16);
  uvcUiFrames[0].batteryPct = uvcUiFrames[1].batteryPct = 100;
  uvcUiFrames[0].batteryColor = uvcUiFrames[1].batteryColor = 0x07E0;
  commitThermalFrame();
  delay(200);
  drawVerticalGradientBar();
  mlxReady = true;
}

void loop() {
  if (appState == APP_MENU)    { runMenu(); return; }
  if (appState == APP_GALLERY) { runGallery(); return; }
  if (appState == APP_USB)     { runUsbMode(); return; }

  BtnEvent ev = takeButtonEvent();
  if (ev == EV_B2_SHORT) { appState = APP_MENU; return; }
  if (ev == EV_B2_LONG)  { appState = APP_USB;  return; }
  if (ev == EV_B1_LONG)  { frozen = !frozen; drawText(240, 224, frozen ? "HOLD" : "    ", 0xFFE0, 0x0000); }
  if (ev == EV_B1_SHORT) {
    drawText(240, 224, "SAVE", 0x07E0, 0x0000);
    bool ok = saveBmpToFlash();
    drawText(240, 224, ok ? "OK  " : (flashFault ? "ERR " : "FULL"),
             ok ? 0x07E0 : 0xF800, 0x0000);
  }

  if (!mlxReady) { delay(50); return; }

  if (!frozen) {
    uint8_t sp = 0;
    if (!mlxWaitAndReadSubpage(&sp)) return;
    mlxCalculateTo(&mlxCal, sp, cfg.emissivityPct / 100.0f);
    subpageMask |= (uint8_t)(1U << (sp & 1U));
    if (subpageMask != 3U) return;
    subpageMask = 0;
    commitThermalFrame();
  }

  const uint16_t imgX = 4U, imgY = 24U;
  const UvcUiFrame &frame = currentUvcUiFrame();
  int32_t minFixed = frame.minFixed, scaleQ8 = frame.scaleQ8;
  GPIOA->BRR = (1U << 3);
  setWindow(imgX, imgY, imgX + 255U, imgY + 191U);
  GPIOA->BSRR = (1U << 2);
  for (int row = 0; row < 24; ++row) {
    int rNext = (row < 23) ? row + 1 : 23;
    const int16_t *r0 = &frame.temperature[row * 32], *r1 = &frame.temperature[rNext * 32];
    for (int sy = 0; sy < 8; ++sy) {
      int wy0 = 8 - sy;
      for (int col = 0; col < 32; ++col) {
        int sc = 31 - col, sn = (sc > 0) ? sc - 1 : 0;
        int32_t v0 = (r0[sc]*wy0 + r1[sc]*sy) >> 3, v1 = (r0[sn]*wy0 + r1[sn]*sy) >> 3;
        int32_t i0 = (v0 - minFixed) * scaleQ8, dI = (((v1 - minFixed) * scaleQ8) - i0) >> 3, cI = i0;
        for (int sx = 0; sx < 8; ++sx) {
          int32_t k = cI >> 8;
          GPIOB->ODR = rgb565Lut[k<0?0:(k>255?255:k)];
          GPIOC->BRR = (1U << 15); GPIOC->BSRR = (1U << 15);
          cI += dI;
        }
      }
    }
    pollButtons();
  }
  GPIOA->BSRR = (1U << 3);

  if (cfg.crosshairMode == 0 || cfg.crosshairMode == 2) {
    drawCrosshair((int)imgX + (31 - (frame.maxIdx % 32)) * 8 + 4, (int)imgY + (frame.maxIdx / 32) * 8 + 4, 0xF800);
    drawCrosshair((int)imgX + (31 - (frame.minIdx % 32)) * 8 + 4, (int)imgY + (frame.minIdx / 32) * 8 + 4, 0xF81F);
  }
  if (cfg.crosshairMode == 0 || cfg.crosshairMode == 1) {
    drawCrosshair((int)imgX + 128, (int)imgY + 96, 0xFFFF);
  }

  if (cfg.hudMode != 2U) {
    drawText(4, 2, frame.hudCtr, 0xFFFF, 0x0000);
    drawText(4, 12, frame.hudParam, 0x07FF, 0x0000);
    if (cfg.hudMode == 0U) {
      drawText(120, 2, frame.hudBat, frame.batteryColor, 0x0000);
      drawText(230, 2, frame.hudImg, 0x07E0, 0x0000);
      drawText(290, 24, frame.hudMax, 0xF800, 0x0000);
      drawText(290, 208, frame.hudMin, 0xF81F, 0x0000);
      drawText(4, 224, frame.hudBot, 0xFFFF, 0x0000);
    }
  }
  if (flashFault || adcFault) {
    drawText(4, 224, flashFault ? "FLASH ERROR" : "ADC ERROR", 0xF800, 0x0000);
  }
}