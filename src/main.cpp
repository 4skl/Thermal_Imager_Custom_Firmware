#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "usb_device.h"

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
#define MLX_TEMP_Q8_SCALE     256

struct Settings {
  uint32_t magic;
  uint8_t refreshRate;   // MLX subpage rate code; full-image rate is half the configured rate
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
  uint8_t uvcLowRes;     // 0:320x240 4fps 1:160x120 16fps (default 0)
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
  float invAlphaEff[768];
  int16_t offset[768];
  int16_t ktaBase[4], ktaRemShift;
  uint8_t ktaCode[768];
  uint8_t badPix[96];
  bool valid;
};

static Settings cfg;
static AppState appState = APP_LIVE;
static MlxCal mlxCal;
static uint16_t ramBuf[MLX_RAM_TOTAL_WORDS];
static uint16_t *rawFrame = ramBuf;
static uint16_t *auxData  = ramBuf + MLX_FRAME_WORDS;
static int32_t toGridQ8[768];
static int16_t  tFixed[768];
static uint16_t rgb565Lut[256];

// Live UI stats & pre-formatted HUD strings (updated in main loop, read by UVC ISR)
static volatile int32_t uvcMinFixed = 20 * 16;
static volatile int32_t uvcScaleQ8  = (255L << 8) / (20 * 16);
static volatile int uvcMinIdx = 0, uvcMaxIdx = 0;
static volatile int uvcMinI = 20, uvcMaxI = 40, uvcCtrI = 25;
static volatile uint8_t uvcBatPct = 100;
static uint8_t batReadCount = 0;
static char hudCtr[16], hudParam[40], hudBat[16], hudImg[16], hudMax[10], hudMin[10], hudBot[32];
static uint16_t hudBatCol = 0x07E0;

static uint16_t i2cHighCycles = 80U, i2cLowCycles = 40U;
static constexpr uint16_t I2C_RUNTIME_DELAY_CYCLES = 12U;
static bool mlxReady = false, frozen = false;
static bool liveDisplayDirty = true;
static uint8_t subpageMask = 0;
static uint8_t mlxActiveRefreshRate = 3U;
static uint32_t lastThermalImageMs = 0, thermalImagePeriodMs = 0;
static volatile uint32_t mlxReadyWaitUs = 0, mlxSubpageReadUs = 0, mlxCalculateUs = 0;
static volatile uint32_t thermalCommitUs = 0, lcdRenderUs = 0;
static int32_t lockedMinFixed = 20 * 16, lockedMaxFixed = 40 * 16;

static uint16_t activeImgCount = 0;
static uint8_t imgSlotUsed[(MAX_IMG_SLOTS + 7U) / 8U];
static volatile uint8_t imgPendingErase[(MAX_IMG_SLOTS + 7U) / 8U];

// Button state machine
static uint16_t ladderIdleAdc = 4095U;
static uint8_t btnCur = 0, btnDeb = 0, btnStable = 0;
static uint32_t btnDownMs = 0;
static uint32_t lastLiveButtonPollMs = 0;
static bool btnLongFired = false;
static BtnEvent pendingEv = EV_NONE;

static const char * const IMAGE_RATE_STR[] = {"0.25Hz","0.5Hz","1Hz","2Hz","4Hz","8Hz","16Hz","32Hz cap16"};
static const char * const RES_STR[]   = {"16-bit","17-bit","18-bit","19-bit"};
static const char * const RES_SHORT[] = {"16b","17b","18b","19b"};
static const char * const XH_STR[]    = {"ALL","CENTER","MIN/MAX","OFF"};
static const char * const PAL_STR[]   = {"Rainbow","Ironbow","WhiteHot","Lava"};
static const char * const PAL_SHORT[] = {"RNB","IRN","WHT","LAV"};
static const char * const HUD_STR[]   = {"Full","Minimal","Off"};
static const char * const USB_STR[]   = {"USB MSC","UVC Cam"};

// ---------- Clock Config (72 MHz SYSCLK, 48 MHz USB) ----------
extern "C" void SystemClock_Config(void) {
  RCC_OscInitTypeDef osc;
  RCC_ClkInitTypeDef clk;
  RCC_PeriphCLKInitTypeDef pclk;
  memset(&osc, 0, sizeof(osc));
  memset(&clk, 0, sizeof(clk));
  memset(&pclk, 0, sizeof(pclk));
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
static void adcInitRaw(void) {
  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_ADCPRE) | RCC_CFGR_ADCPRE_DIV6;
  RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
  ADC1->CR1 = 0;
  ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_EXTSEL | ADC_CR2_EXTTRIG;
  delay(2);
  ADC1->CR2 |= ADC_CR2_RSTCAL; while (ADC1->CR2 & ADC_CR2_RSTCAL) {}
  ADC1->CR2 |= ADC_CR2_CAL;    while (ADC1->CR2 & ADC_CR2_CAL) {}
}

static uint16_t adcReadCh(uint8_t ch) {
  ADC1->SMPR2 = (7U << (ch * 3U));
  ADC1->SQR1 = 0; ADC1->SQR3 = ch;
  ADC1->SR &= ~ADC_SR_EOC;
  ADC1->CR2 |= ADC_CR2_ADON | ADC_CR2_SWSTART;
  while (!(ADC1->SR & ADC_SR_EOC)) {}
  return (uint16_t)ADC1->DR;
}

static uint8_t readBatteryPct(void) {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 4U; ++i) sum += adcReadCh(0);
  uint16_t raw = (uint16_t)(sum >> 2);
  if (raw <= 3345U) return 0U;
  if (raw >= 3984U) return 100U;
  return (uint8_t)(((uint32_t)(raw - 3345U) * 100U) / (3984U - 3345U));
}

static void pollButtons(void) {
  uint16_t v = adcReadCh(1);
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

static BtnEvent takeButtonEventThrottled(void) {
  uint32_t now = millis();
  if (now - lastLiveButtonPollMs >= 10U) {
    pollButtons();
    lastLiveButtonPollMs = now;
  }
  BtnEvent ev = pendingEv;
  pendingEv = EV_NONE;
  return ev;
}

// ---------- Fast Math & Font ----------
static const uint16_t fourthRootMantissaQ15[65] = {
  32768, 32895, 33021, 33145, 33268, 33390, 33510, 33629, 33747,
  33864, 33979, 34093, 34206, 34318, 34429, 34539, 34648, 34756,
  34862, 34968, 35073, 35177, 35280, 35382, 35483, 35584, 35683,
  35782, 35880, 35977, 36073, 36169, 36264, 36358, 36451, 36544,
  36636, 36727, 36818, 36907, 36997, 37085, 37173, 37261, 37347,
  37434, 37519, 37604, 37689, 37772, 37856, 37938, 38021, 38102,
  38183, 38264, 38344, 38424, 38503, 38582, 38660, 38738, 38815,
  38892, 38968
};
static const uint16_t fourthRootPow2Q15[4] = {
  32768, 38968, 46341, 55109
};

static inline int32_t fastFourthRootTempQ8(float x) {
  union FloatBits { float f; uint32_t u; } value = {x};
  uint32_t exponentBits = (value.u >> 23) & 0xFFU;
  if (exponentBits == 0U) return (int32_t)(MLX_TEMP_MIN * MLX_TEMP_Q8_SCALE);
  if (exponentBits == 0xFFU) return (int32_t)(MLX_TEMP_MAX * MLX_TEMP_Q8_SCALE);

  int32_t exponent = (int32_t)exponentBits - 127;
  int32_t power = exponent / 4;
  int32_t remainder = exponent % 4;
  if (remainder < 0) { remainder += 4; --power; }

  uint32_t fraction = value.u & 0x7FFFFFU;
  uint32_t index = fraction >> 17;
  uint32_t position = fraction & 0x1FFFFU;
  uint32_t delta = fourthRootMantissaQ15[index + 1U] - fourthRootMantissaQ15[index];
  uint32_t rootQ15 = fourthRootMantissaQ15[index] + ((delta * position + 65536U) >> 17);
  uint32_t rootQ16 = (rootQ15 * fourthRootPow2Q15[remainder] + 8192U) >> 14;
  if (rootQ16 >= 131072U) { rootQ16 >>= 1; ++power; }
  if (power < 0) return (int32_t)(MLX_TEMP_MIN * MLX_TEMP_Q8_SCALE);
  if (power >= 10) return (int32_t)(MLX_TEMP_MAX * MLX_TEMP_Q8_SCALE);

  int32_t temperatureQ8 = ((int32_t)(rootQ16 << power) - 17901158L) / 256;
  if (temperatureQ8 < (int32_t)(MLX_TEMP_MIN * MLX_TEMP_Q8_SCALE))
    return (int32_t)(MLX_TEMP_MIN * MLX_TEMP_Q8_SCALE);
  if (temperatureQ8 > (int32_t)(MLX_TEMP_MAX * MLX_TEMP_Q8_SCALE))
    return (int32_t)(MLX_TEMP_MAX * MLX_TEMP_Q8_SCALE);
  return temperatureQ8;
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
static inline __attribute__((always_inline)) void i2cDelayH(void) {
  if (i2cHighCycles == I2C_RUNTIME_DELAY_CYCLES) {
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    return;
  }
  for (uint16_t i = 0; i < i2cHighCycles; ++i) __NOP();
}
static inline __attribute__((always_inline)) void i2cDelayL(void) {
  if (i2cLowCycles == I2C_RUNTIME_DELAY_CYCLES) {
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    return;
  }
  for (uint16_t i = 0; i < i2cLowCycles; ++i) __NOP();
}
static inline void sdaHigh(void) { SDA_PORT->BSRR = (1U << SDA_PIN); }
static inline void sdaLow(void)  { SDA_PORT->BRR  = (1U << SDA_PIN); }
static inline void sclHigh(void) { SCL_PORT->BSRR = (1U << SCL_PIN); }
static inline void sclLow(void)  { SCL_PORT->BRR  = (1U << SCL_PIN); }
static inline __attribute__((always_inline)) uint8_t sdaRead(void) { return (SDA_PORT->IDR & (1U << SDA_PIN)) ? 1U : 0U; }

static void i2cInitBus(void) {
  GPIOA->CRH = (GPIOA->CRH & ~((0xFU << 28) | (0xFU << 4))) | (0x7U << 28) | (0x7U << 4);
  sdaHigh(); sclHigh(); i2cDelayH();
}
static inline void i2cStart(void) { sdaHigh(); i2cDelayH(); sclHigh(); i2cDelayH(); sdaLow(); i2cDelayL(); sclLow(); i2cDelayL(); }
static inline void i2cStop(void)  { sdaLow(); i2cDelayL(); sclHigh(); i2cDelayH(); sdaHigh(); i2cDelayH(); }
static inline void i2cWriteBit(uint8_t b) { if (b) { sdaHigh(); i2cDelayH(); } else { sdaLow(); i2cDelayL(); } sclHigh(); i2cDelayH(); sclLow(); i2cDelayL(); }
static inline __attribute__((always_inline)) uint8_t i2cReadBit(void) { sdaHigh(); i2cDelayL(); sclHigh(); i2cDelayH(); uint8_t v = sdaRead(); sclLow(); i2cDelayL(); return v; }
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

static bool applyMlxConfigAtRefreshRate(uint8_t refreshRate) {
  uint16_t ctrl = (1U << 12) | ((uint16_t)(cfg.resolution & 3U) << 10) | ((uint16_t)(refreshRate & 7U) << 7) | 1U;
  uint16_t readback = 0;
  if (mlxWriteWord(MLX_CTRL1_REG, ctrl) != 0 ||
      mlxReadWords(MLX_CTRL1_REG, 1U, &readback) != 0 ||
      ((readback >> 7) & 7U) != (refreshRate & 7U)) return false;
  mlxActiveRefreshRate = refreshRate & 7U;
  subpageMask = 0;
  lastThermalImageMs = 0;
  thermalImagePeriodMs = 0;
  return true;
}

static bool applyMlxConfig(void) {
  uint8_t liveRefreshRate = (cfg.refreshRate > 6U) ? 6U : cfg.refreshRate;
  return applyMlxConfigAtRefreshRate(liveRefreshRate);
}

static uint8_t mlxRefreshRateForUvcFps(uint32_t fps) {
  uint32_t refreshHz = 1U;
  uint8_t refreshRate = 1U;
  // The MLX90640 needs two subpages for each complete thermal frame.
  while (refreshHz < fps * 2U && refreshRate < 7U) {
    refreshHz <<= 1;
    ++refreshRate;
  }
  return refreshRate;
}

static uint32_t mlxSubpagePeriodMs(void) {
  static const uint16_t periodMs[8] = {2000U, 1000U, 500U, 250U, 125U, 63U, 32U, 16U};
  return periodMs[mlxActiveRefreshRate & 7U];
}

static void recordThermalImage(void) {
  uint32_t now = millis();
  if (lastThermalImageMs != 0U) {
    uint32_t period = now - lastThermalImageMs;
    if (thermalImagePeriodMs == 0U) thermalImagePeriodMs = period;
    else if (period >= thermalImagePeriodMs) thermalImagePeriodMs += (period - thermalImagePeriodMs) / 4U;
    else thermalImagePeriodMs -= (thermalImagePeriodMs - period) / 4U;
  }
  lastThermalImageMs = now;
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
  memcpy(c->ktaBase, ktaRC, sizeof(ktaRC));
  c->ktaRemShift = ktaRemShift;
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
      // Checkerboard layout assigns each pixel to one fixed subpage.
      uint8_t pixelSubpage = (uint8_t)((row ^ col) & 1);
      float alphaEff = aVal - c->tGC * c->cpAlpha[pixelSubpage];
      c->invAlphaEff[idx] = (isfinite(aVal) && aVal > 1e-12f &&
                             isfinite(alphaEff) && alphaEff > 1e-12f)
                                ? 1.0f / alphaEff
                                : 0.0f;
      uint8_t ktaGroup = (uint8_t)(((col & 1) << 1) | (row & 1));
      c->ktaCode[idx] = (uint8_t)((ktaGroup << 3) | ((pixEe >> 1) & 7U));
    }
  }
  c->valid = true; return true;
}

static bool mlxWaitAndReadSubpage(uint8_t *outSubpage) {
  const uint32_t waitStartUs = micros();
  const uint32_t startMs = millis();
  const uint32_t subpagePeriodMs = mlxSubpagePeriodMs();
  uint32_t statusPollMs = subpagePeriodMs / 8U;
  if (statusPollMs < 1U) statusPollMs = 1U;
  if (statusPollMs > 20U) statusPollMs = 20U;
  const uint32_t timeoutMs = subpagePeriodMs * 2U + 100U;
  uint32_t lastStatusPollMs = startMs - statusPollMs;
  uint32_t lastButtonPollMs = startMs - 10U;

  for (;;) {
    uint32_t now = millis();
    if (now - lastButtonPollMs >= 10U) {
      pollButtons();
      lastButtonPollMs = now;
    }
    if (pendingEv != EV_NONE) return false;

    if (now - lastStatusPollMs >= statusPollMs) {
      lastStatusPollMs = now;
      uint16_t status = 0;
      if (mlxReadWords(MLX_STATUS_REG, 1, &status) == 0 && status != 0xFFFFU &&
          (status & MLX_STATUS_DATA_READY)) {
        mlxReadyWaitUs = micros() - waitStartUs;
        *outSubpage = (uint8_t)(status & MLX_STATUS_SUBPAGE);
        uint32_t readStartUs = micros();
        bool readOk = mlxWriteWord(MLX_STATUS_REG, (uint16_t)(status & ~MLX_STATUS_DATA_READY)) == 0 &&
                      mlxReadWords(MLX_RAM_START, MLX_FRAME_WORDS, ramBuf) == 0 &&
                      mlxReadWords(MLX_RAM_START + MLX_FRAME_WORDS, 11U, auxData) == 0 &&
                      mlxReadWords(MLX_RAM_START + MLX_FRAME_WORDS + 32U, 11U, auxData + 32U) == 0;
        mlxSubpageReadUs = micros() - readStartUs;
        if (!readOk) return false;
        return true;
      }
    }

    if (now - startMs >= timeoutMs) return false;
    __WFI();
  }
}

static bool mlxCalculateTo(const MlxCal *c, uint8_t subpage, float emissivity) {
  uint32_t calculateStartUs = micros();
  float resCorr = (float)(1U << c->resolutionEE) / (float)(1U << cfg.resolution);
  float vdd = (resCorr * (float)s16(auxData[42]) - c->vdd25) / c->kVdd + 3.3f;
  float dV = vdd - 3.3f;
  float vBE = (float)s16(auxData[0]), vPTAT = (float)s16(auxData[32]);
  float vPTATart = (vPTAT / (vPTAT * c->alphaPTAT + vBE)) * 262144.0f;
  float ta = ((vPTATart / (1.0f + c->kvPTAT * dV) - c->vPTAT25) / c->ktPTAT) + 25.0f;
  float dTa = ta - 25.0f;
  float gainRam = (float)s16(auxData[10]);
  if (fabsf(gainRam) < 1.0f) {
    mlxCalculateUs = micros() - calculateStartUs;
    return false;
  }
  float kGain = c->gainEE / gainRam;
  float cpOs = (float)s16(auxData[subpage == 0U ? 8U : 40U]) * kGain - c->cpOffset[subpage] * (1.0f + c->cpKta * dTa) * (1.0f + c->cpKv * dV);
  float tgcCpOs = c->tGC * cpOs, invEmiss = 1.0f / emissivity;
  float taK = ta + 273.15f, trK = (ta - 8.0f) + 273.15f;
  float taK4 = (taK * taK) * (taK * taK), trK4 = (trK * trK) * (trK * trK);
  float ta_r = trK4 - (trK4 - taK4) * invEmiss;
  float alphaMul = (1.0f + c->ksTa * dTa) * (1.0f - c->ksTo[1] * 273.15f);
  if (!(alphaMul > 1e-12f)) {
    mlxCalculateUs = micros() - calculateStartUs;
    return false;
  }
  float invAlphaMul = 1.0f / alphaMul;
  float radianceScale = invEmiss * invAlphaMul;
  float tgcScale = tgcCpOs * invAlphaMul;
  float ktaMul = c->invKtaScale * dTa;
  float kvF[4] = {1.0f + c->kv[0]*dV, 1.0f + c->kv[1]*dV, 1.0f + c->kv[2]*dV, 1.0f + c->kv[3]*dV};
  float offsetFactor[32];
  for (uint8_t group = 0; group < 4U; ++group) {
    for (uint8_t remCode = 0; remCode < 8U; ++remCode) {
      int16_t kta = (int16_t)(c->ktaBase[group] +
                              signExtend(remCode, 3U) * c->ktaRemShift);
      offsetFactor[group * 8U + remCode] =
          (1.0f + (float)kta * ktaMul) * kvF[group];
    }
  }

  for (int row = 0; row < 24; ++row) {
    int rb = row * 32, rBit = row & 1;
    for (int col = (rBit ^ (int)subpage); col < 32; col += 2) {
      int idx = rb + col;
      float ir = (float)s16(rawFrame[idx]) * kGain -
                 (float)c->offset[idx] * offsetFactor[c->ktaCode[idx]];
      float invAlphaEff = c->invAlphaEff[idx];
      if (invAlphaEff == 0.0f) continue;
      float to4 = ((ir * radianceScale) - tgcScale) * invAlphaEff + ta_r;
      if (!isfinite(to4)) {
        mlxCalculateUs = micros() - calculateStartUs;
        return false;
      }
      toGridQ8[idx] = (to4 > 0.0f)
          ? fastFourthRootTempQ8(to4)
          : (int32_t)(MLX_TEMP_MIN * MLX_TEMP_Q8_SCALE);
    }
  }
  mlxCalculateUs = micros() - calculateStartUs;
  return true;
}

static int dispTemp(float c) { return cfg.unitF ? (int)roundf(c * 1.8f + 32.0f) : (int)roundf(c); }
static char unitChar(void) { return cfg.unitF ? 'F' : 'C'; }

static void commitThermalFrame(void) {
  uint32_t commitStartUs = micros();
  // 1. Replace factory-flagged bad/outlier pixels with neighbor average
  for (int r = 0; r < 24; ++r) {
    for (int c = 0; c < 32; ++c) {
      int idx = r * 32 + c;
      if (mlxCal.badPix[idx >> 3] & (1U << (idx & 7))) {
        int32_t sum = 0;
        int count = 0;
        if (r > 0)  { sum += toGridQ8[idx - 32]; count++; }
        if (r < 23) { sum += toGridQ8[idx + 32]; count++; }
        if (c > 0)  { sum += toGridQ8[idx - 1];  count++; }
        if (c < 31) { sum += toGridQ8[idx + 1];  count++; }
        if (count > 0) toGridQ8[idx] = sum / count;
      }
    }
  }

  // 2. Optional de-checkerboard 5-tap spatial + temporal smoothing
  int16_t minTf = 32767, maxTf = -32768;
  int32_t minQ8 = MLX_TEMP_MAX * MLX_TEMP_Q8_SCALE;
  int32_t maxQ8 = MLX_TEMP_MIN * MLX_TEMP_Q8_SCALE;
  bool findExtrema = cfg.crosshairMode == 0U || cfg.crosshairMode == 2U;
  int minFIdx = 0, maxFIdx = 0;
  for (int r = 0; r < 24; ++r) {
    for (int c = 0; c < 32; ++c) {
      int idx = r * 32 + c;
      int32_t tQ8 = toGridQ8[idx];
      if (cfg.denoise) {
        int32_t tL = (c > 0)  ? toGridQ8[idx - 1]  : tQ8;
        int32_t tR = (c < 31) ? toGridQ8[idx + 1]  : tQ8;
        int32_t tU = (r > 0)  ? toGridQ8[idx - 32] : tQ8;
        int32_t tD = (r < 23) ? toGridQ8[idx + 32] : tQ8;
        tQ8 = (4 * tQ8 + tL + tR + tU + tD) / 8;
      }
      int16_t tf = (int16_t)(tQ8 / (MLX_TEMP_Q8_SCALE / 16));
      int16_t fixed = cfg.denoise ? (int16_t)((tFixed[idx] + tf) >> 1) : tf;
      tFixed[idx] = fixed;
      int32_t fixedQ8 = (int32_t)fixed * (MLX_TEMP_Q8_SCALE / 16);
      if (fixed < minTf) { minTf = fixed; minQ8 = fixedQ8; }
      if (fixed > maxTf) { maxTf = fixed; maxQ8 = fixedQ8; }
      if (findExtrema) {
        if (fixed < tFixed[minFIdx]) minFIdx = idx;
        if (fixed > tFixed[maxFIdx]) maxFIdx = idx;
      }
    }
  }

  int32_t minF = cfg.scaleLocked ? lockedMinFixed : minTf;
  int32_t maxF = cfg.scaleLocked ? lockedMaxFixed : maxTf;
  if (!cfg.scaleLocked) { lockedMinFixed = minF; lockedMaxFixed = maxF; }
  int32_t span = maxF - minF;
  if (span < 64) { int32_t mid = (minF + maxF) >> 1; minF = mid - 32; span = 64; }

  uvcMinFixed = minF;
  uvcScaleQ8  = (255L << 8) / span;
  if (findExtrema) {
    uvcMinIdx = minFIdx;
    uvcMaxIdx = maxFIdx;
  }

  if (cfg.hudMode != 2U) {
    char u = unitChar();
    uvcCtrI = dispTemp((float)toGridQ8[12 * 32 + 16] / MLX_TEMP_Q8_SCALE);
    snprintf(hudCtr, sizeof(hudCtr), "CTR:%3d%c ", uvcCtrI, u);

    char imageRate[8];
    if (thermalImagePeriodMs == 0U) {
      strcpy(imageRate, "--");
    } else {
      uint32_t hz100 = (100000UL + thermalImagePeriodMs / 2U) / thermalImagePeriodMs;
      if (hz100 < 100U) {
        snprintf(imageRate, sizeof(imageRate), "%lu.%02lu",
                 (unsigned long)(hz100 / 100U), (unsigned long)(hz100 % 100U));
      } else {
        snprintf(imageRate, sizeof(imageRate), "%lu.%lu",
                 (unsigned long)(hz100 / 100U), (unsigned long)((hz100 % 100U) / 10U));
      }
    }
    if (appState == APP_USB && uvcLowRes) {
      snprintf(hudParam, sizeof(hudParam), "FPS:%s %s E%u",
               imageRate, RES_SHORT[cfg.resolution % 4], cfg.emissivityPct);
    } else {
      snprintf(hudParam, sizeof(hudParam), thermalImagePeriodMs == 0U ?
               "ACT:%s %s E:%u%% %s%s  " : "ACT:%sHz %s E:%u%% %s%s  ",
               imageRate, RES_SHORT[cfg.resolution % 4],
               cfg.emissivityPct, PAL_SHORT[cfg.palette % 4], cfg.scaleLocked ? " LCK" : "");
    }

    if (cfg.hudMode == 0U) {
      uvcMinI = dispTemp((float)minQ8 / MLX_TEMP_Q8_SCALE);
      uvcMaxI = dispTemp((float)maxQ8 / MLX_TEMP_Q8_SCALE);
      if (batReadCount++ >= 7U) { uvcBatPct = readBatteryPct(); batReadCount = 0; }
      snprintf(hudBat, sizeof(hudBat), "BAT:%3u%% ", uvcBatPct);
      snprintf(hudImg, sizeof(hudImg), "IMG:%2u  ", activeImgCount);
      snprintf(hudMax, sizeof(hudMax), "%3d%c", uvcMaxI, u);
      snprintf(hudMin, sizeof(hudMin), "%3d%c", uvcMinI, u);
      if (appState == APP_USB && uvcLowRes) {
        snprintf(hudBot, sizeof(hudBot), "MIN:%d MAX:%d", uvcMinI, uvcMaxI);
      } else {
        snprintf(hudBot, sizeof(hudBot), "MIN:%d%c MAX:%d%c   ", uvcMinI, u, uvcMaxI, u);
      }
      hudBatCol = (uvcBatPct >= 50) ? 0x07E0 : ((uvcBatPct >= 20) ? 0xFFE0 : 0xF800);
    }
  }
  thermalCommitUs = micros() - commitStartUs;
}

// ---------- XT25F128B SPI Flash ----------
static void flashSelect(bool sel) { digitalWrite(FLASH_CS, sel ? LOW : HIGH); }
static inline uint8_t spi1TxRx(uint8_t d) {
  while (!(SPI1->SR & SPI_SR_TXE)) {}
  *(__IO uint8_t *)&SPI1->DR = d;
  while (!(SPI1->SR & SPI_SR_RXNE)) {}
  return *(__IO uint8_t *)&SPI1->DR;
}
static void flashWaitBusy(void) { flashSelect(true); spi1TxRx(0x05); while (spi1TxRx(0x00) & 0x01) {} flashSelect(false); }
static void flashWriteEnable(void) { flashSelect(true); spi1TxRx(0x06); flashSelect(false); }
static inline bool spiStatusCheck(void) {
  return (SPI1->SR & (SPI_SR_CRCERR | SPI_SR_MODF | SPI_SR_OVR)) == 0;
}
void flashRead(uint32_t addr, uint8_t *buf, uint32_t len) {
  if (!spiStatusCheck()) return;
  flashWaitBusy(); flashSelect(true);
  spi1TxRx(0x03); spi1TxRx(addr >> 16); spi1TxRx(addr >> 8); spi1TxRx(addr);
  for (uint32_t i = 0; i < len; ++i) buf[i] = spi1TxRx(0x00);
  flashSelect(false);
}
static void flashEraseSector(uint32_t addr) {
  if (!spiStatusCheck()) return;
  flashWaitBusy(); flashWriteEnable(); flashSelect(true);
  spi1TxRx(0x20); spi1TxRx(addr >> 16); spi1TxRx(addr >> 8); spi1TxRx(addr);
  flashSelect(false); flashWaitBusy();
}
static void flashProgramPage(uint32_t addr, const uint8_t *buf, uint32_t len) {
  if (!spiStatusCheck()) return;
  flashWaitBusy(); flashWriteEnable(); flashSelect(true);
  spi1TxRx(0x02); spi1TxRx(addr >> 16); spi1TxRx(addr >> 8); spi1TxRx(addr);
  for (uint32_t i = 0; i < len; ++i) spi1TxRx(buf[i]);
  flashSelect(false); flashWaitBusy();
}

bool imageSlotIsUsed(uint16_t slot) { return (slot < MAX_IMG_SLOTS) && ((imgSlotUsed[slot >> 3] & (1U << (slot & 7U))) != 0); }
void imageSlotMarkDeleted(uint16_t slot) {
  if (slot >= MAX_IMG_SLOTS) return;
  uint8_t m = (uint8_t)(1U << (slot & 7U));
  if (imgSlotUsed[slot >> 3] & m) { imgSlotUsed[slot >> 3] &= ~m; if (activeImgCount > 0) activeImgCount--; }
  imgPendingErase[slot >> 3] |= m;
}
static void processPendingErases(void) {
  for (uint16_t s = 0; s < MAX_IMG_SLOTS; ++s) {
    uint8_t m = (uint8_t)(1U << (s & 7U));
    if (imgPendingErase[s >> 3] & m) {
      flashEraseSector(IMG_DATA_OFFSET + (uint32_t)s * IMG_SLOT_SIZE);
      imgPendingErase[s >> 3] &= ~m;
    }
  }
}
static uint16_t flashScanImageCount(void) {
  memset(imgSlotUsed, 0, sizeof(imgSlotUsed));
  memset((void *)imgPendingErase, 0, sizeof(imgPendingErase));
  uint16_t cnt = 0; uint8_t sig[2];
  for (uint16_t s = 0; s < MAX_IMG_SLOTS; ++s) {
    flashRead(IMG_DATA_OFFSET + (uint32_t)s * IMG_SLOT_SIZE, sig, 2);
    if (sig[0] == 'B' && sig[1] == 'M') { imgSlotUsed[s >> 3] |= (uint8_t)(1U << (s & 7U)); cnt++; }
  }
  return cnt;
}

// ---------- Persistent Settings ----------
static uint16_t calcCfgCrc(const Settings *s) {
  const uint8_t *p = (const uint8_t *)s; uint16_t sum = 0xA55A;
  for (size_t i = 0; i < offsetof(Settings, checksum); ++i) sum = (uint16_t)((sum << 5) + sum + p[i]);
  return sum;
}
static void normalizeSettings(void);

static void loadSettings(void) {
  flashRead(CFG_FLASH_ADDR, (uint8_t *)&cfg, sizeof(cfg));
  if (cfg.magic != CFG_MAGIC || cfg.checksum != calcCfgCrc(&cfg)) {
    cfg.magic = CFG_MAGIC; cfg.refreshRate = 3; cfg.resolution = 2; cfg.crosshairMode = 0;
    cfg.palette = 0; cfg.unitF = 0; cfg.rotation = 0; cfg.hudMode = 0;
    cfg.emissivityPct = 95; cfg.usbDefault = 0; cfg.scaleLocked = 0;
    cfg.denoise = 1; cfg.uvcFlip = 0; cfg.uvcLowRes = 0;
    cfg.checksum = calcCfgCrc(&cfg);
  }
  normalizeSettings();
}

static void normalizeSettings(void) {
  if (cfg.refreshRate > 7U) cfg.refreshRate = 3U;
  if (cfg.resolution > 3U) cfg.resolution = 2U;
  if (cfg.crosshairMode > 3U) cfg.crosshairMode = 0U;
  if (cfg.palette > 3U) cfg.palette = 0U;
  if (cfg.hudMode > 2U) cfg.hudMode = 0U;
  if (cfg.emissivityPct < 50U || cfg.emissivityPct > 100U) cfg.emissivityPct = 95U;
  if (cfg.usbDefault > 1U) cfg.usbDefault = 0U;
  if (cfg.scaleLocked > 1U) cfg.scaleLocked = 0U;
  if (cfg.denoise > 1U) cfg.denoise = 1U;
  if (cfg.uvcFlip > 1U) cfg.uvcFlip = 0U;
  if (cfg.uvcLowRes > 1U) cfg.uvcLowRes = 0U;
  cfg.checksum = calcCfgCrc(&cfg);
}
static void saveSettings(void) {
  cfg.magic = CFG_MAGIC; cfg.checksum = calcCfgCrc(&cfg);
  flashEraseSector(CFG_FLASH_ADDR);
  flashProgramPage(CFG_FLASH_ADDR, (const uint8_t *)&cfg, sizeof(cfg));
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
static void drawTextFixed(uint16_t x, uint16_t y, const char *s, uint16_t charCount, uint16_t fg, uint16_t bg) {
  for (uint16_t i = 0; i < charCount; ++i) {
    char ch = *s;
    if (ch != '\0') ++s;
    else ch = ' ';
    drawChar(x + i * 6U, y, ch, fg, bg);
  }
}
static void drawLiveCrosshair(int cx, int cy, uint16_t color) {
  if (cx < 4) cx = 4;
  if (cy < 4) cy = 4;
  if (cx > 315) cx = 315;
  if (cy > 235) cy = 235;
  fillRect((uint16_t)(cx - 4), (uint16_t)cy, 9U, 1U, color);
  fillRect((uint16_t)cx, (uint16_t)(cy - 4), 1U, 9U, color);
}
static void renderLiveThermal2xBlocks(void) {
  GPIOA->BRR = (1U << 3);
  setWindow(4U, 24U, 259U, 215U);
  GPIOA->BSRR = (1U << 2);
  for (uint16_t row = 0; row < 24U; ++row) {
    uint16_t nextRow = (row < 23U) ? (uint16_t)(row + 1U) : row;
    const int16_t *r0 = &tFixed[row * 32U];
    const int16_t *r1 = &tFixed[nextRow * 32U];
    for (uint16_t sy = 0; sy < 8U; sy += 2U) {
      uint16_t rowColors[128];
      uint16_t outCol = 0;
      uint16_t wy0 = (uint16_t)(8U - sy);
      for (uint16_t col = 0; col < 32U; ++col) {
        uint16_t sc = (uint16_t)(31U - col);
        uint16_t sn = (sc > 0U) ? (uint16_t)(sc - 1U) : 0U;
        int32_t v0 = (r0[sc] * wy0 + r1[sc] * sy) >> 3;
        int32_t v1 = (r0[sn] * wy0 + r1[sn] * sy) >> 3;
        int32_t i0 = (v0 - uvcMinFixed) * uvcScaleQ8;
        int32_t dI = (((v1 - uvcMinFixed) * uvcScaleQ8) - i0) >> 3;
        for (uint16_t sx = 0; sx < 8U; sx += 2U) {
          int32_t k = (i0 + dI * sx) >> 8;
          rowColors[outCol++] = rgb565Lut[k < 0 ? 0 : (k > 255 ? 255 : k)];
        }
      }
      for (uint8_t repeatY = 0; repeatY < 2U; ++repeatY) {
        for (uint16_t block = 0; block < 128U; ++block) {
          GPIOB->ODR = rowColors[block];
          for (uint8_t repeatX = 0; repeatX < 2U; ++repeatX) {
            GPIOC->BRR = (1U << 15);
            GPIOC->BSRR = (1U << 15);
          }
        }
      }
    }
  }
  GPIOA->BSRR = (1U << 3);
}
static void renderLiveCrosshairs(void) {
  if (cfg.crosshairMode == 0U || cfg.crosshairMode == 2U) {
    drawLiveCrosshair(4 + (31 - (uvcMaxIdx % 32)) * 8 + 4,
                      24 + (uvcMaxIdx / 32) * 8 + 4, 0xF800);
    drawLiveCrosshair(4 + (31 - (uvcMinIdx % 32)) * 8 + 4,
                      24 + (uvcMinIdx / 32) * 8 + 4, 0xF81F);
  }
  if (cfg.crosshairMode == 0U || cfg.crosshairMode == 1U)
    drawLiveCrosshair(4 + 128, 24 + 96, 0xFFFF);
}
static void renderLiveHud(void) {
  if (cfg.hudMode == 2U) return;
  drawTextFixed(4U, 2U, hudCtr, sizeof(hudCtr) - 1U, 0xFFFF, 0x0000);
  drawTextFixed(4U, 12U, hudParam, sizeof(hudParam) - 1U, 0x07FF, 0x0000);
  if (cfg.hudMode == 0U) {
    drawTextFixed(120U, 2U, hudBat, sizeof(hudBat) - 1U, hudBatCol, 0x0000);
    drawTextFixed(230U, 2U, hudImg, sizeof(hudImg) - 1U, 0x07E0, 0x0000);
    drawTextFixed(290U, 24U, hudMax, 4U, 0xF800, 0x0000);
    drawTextFixed(290U, 208U, hudMin, 4U, 0xF81F, 0x0000);
    drawTextFixed(4U, 224U, hudBot, sizeof(hudBot) - 1U, 0xFFFF, 0x0000);
  }
}
static void renderLiveLcd(void) {
  renderLiveThermal2xBlocks();
  renderLiveCrosshairs();
  renderLiveHud();
}
static void blitLine(uint16_t y, const uint16_t *line) {
  GPIOA->BRR = (1U << 3);
  setWindow(0, y, LCD_W - 1U, y);
  GPIOA->BSRR = (1U << 2);
  for (uint16_t x = 0; x < LCD_W; ++x) writeBus(line[x]);
  GPIOA->BSRR = (1U << 3);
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
  if (cx < 4) { cx = 4; }
  if (cy < 4) { cy = 4; }
  if (cx > 315) { cx = 315; }
  if (cy > 235) { cy = 235; }
  if ((int)y == cy) { for (int x = cx - 4; x <= cx + 4; ++x) line[x] = color; }
  else if ((int)y >= cy - 4 && (int)y <= cy + 4) line[cx] = color;
}

void renderUiScanline(uint16_t y, uint16_t *line565) {
  memset(line565, 0, LCD_W * sizeof(uint16_t));
  if (y >= 24 && y < 216) {
    int syAbs = y - 24, row = syAbs >> 3, sy = syAbs & 7, rNext = (row < 23) ? row + 1 : 23;
    const int16_t *r0 = &tFixed[row * 32], *r1 = &tFixed[rNext * 32];
    uint16_t px = 4;
    if (appState == APP_USB) {
      int sampleY = sy & ~1, wy0 = 8 - sampleY;
      for (int col = 0; col < 32; ++col) {
        int sc = 31 - col, sn = (sc > 0) ? sc - 1 : 0;
        int32_t v0 = (r0[sc] * wy0 + r1[sc] * sampleY) >> 3;
        int32_t v1 = (r0[sn] * wy0 + r1[sn] * sampleY) >> 3;
        int32_t i0 = (v0 - uvcMinFixed) * uvcScaleQ8;
        int32_t dI = (((v1 - uvcMinFixed) * uvcScaleQ8) - i0) >> 3;
        int32_t cI = i0;
        for (int sx = 0; sx < 8; sx += 2) {
          int32_t k = cI >> 8;
          uint16_t color = rgb565Lut[k < 0 ? 0 : (k > 255 ? 255 : k)];
          line565[px++] = color;
          line565[px++] = color;
          cI += dI * 2;
        }
      }
    } else {
      int wy0 = 8 - sy;
      for (int col = 0; col < 32; ++col) {
        int sc = 31 - col, sn = (sc > 0) ? sc - 1 : 0;
        int32_t v0 = (r0[sc] * wy0 + r1[sc] * sy) >> 3;
        int32_t v1 = (r0[sn] * wy0 + r1[sn] * sy) >> 3;
        int32_t i0 = (v0 - uvcMinFixed) * uvcScaleQ8;
        int32_t dI = (((v1 - uvcMinFixed) * uvcScaleQ8) - i0) >> 3, cI = i0;
        for (int sx = 0; sx < 8; ++sx) {
          int32_t k = cI >> 8;
          line565[px++] = rgb565Lut[k < 0 ? 0 : (k > 255 ? 255 : k)];
          cI += dI;
        }
      }
    }
    if (cfg.hudMode != 2U) {
      uint16_t bc = rgb565Lut[(uint8_t)(255U - (syAbs * 255U) / 191U)];
      for (uint16_t x = 270; x <= 285; ++x) line565[x] = bc;
    }
  }
  if (cfg.crosshairMode == 0 || cfg.crosshairMode == 2) {
    drawCrosshairScanline(y, line565, 4 + (31 - (uvcMaxIdx % 32)) * 8 + 4, 24 + (uvcMaxIdx / 32) * 8 + 4, 0xF800);
    drawCrosshairScanline(y, line565, 4 + (31 - (uvcMinIdx % 32)) * 8 + 4, 24 + (uvcMinIdx / 32) * 8 + 4, 0xF81F);
  }
  if (cfg.crosshairMode == 0 || cfg.crosshairMode == 1) {
    drawCrosshairScanline(y, line565, 4 + 128, 24 + 96, 0xFFFF);
  }
  if (cfg.hudMode != 2U) {
    drawTextScanline(y, line565, 4, 2, hudCtr, 0xFFFF, LCD_W);
    drawTextScanline(y, line565, 4, 12, hudParam, 0x07FF, LCD_W);
    if (cfg.hudMode == 0U) {
      drawTextScanline(y, line565, 120, 2, hudBat, hudBatCol, LCD_W);
      drawTextScanline(y, line565, 230, 2, hudImg, 0x07E0, LCD_W);
      drawTextScanline(y, line565, 290, 24, hudMax, 0xF800, LCD_W);
      drawTextScanline(y, line565, 290, 208, hudMin, 0xF81F, LCD_W);
      drawTextScanline(y, line565, 4, 224, hudBot, 0xFFFF, LCD_W);
    }
  }
  if (appState == APP_USB && cfg.uvcFlip) {
    for (uint16_t x = 0; x < LCD_W / 2U; ++x) {
      uint16_t tmp = line565[x]; line565[x] = line565[LCD_W - 1U - x]; line565[LCD_W - 1U - x] = tmp;
    }
  }
}

void renderUiScanline160(uint16_t y, uint16_t *line565) {
  memset(line565, 0, 160U * sizeof(uint16_t));
  if (y >= 12U && y < 108U) {
    int syAbs = y - 12U, row = syAbs >> 2, sy = ((syAbs & 3) & 2) << 1;
    int rNext = (row < 23) ? row + 1 : 23, wy0 = 8 - sy;
    const int16_t *r0 = &tFixed[row * 32], *r1 = &tFixed[rNext * 32];
    uint16_t px = 2;
    for (int col = 0; col < 32; ++col) {
      int sc = 31 - col, sn = (sc > 0) ? sc - 1 : 0;
      int32_t v0 = (r0[sc] * wy0 + r1[sc] * sy) >> 3;
      int32_t v1 = (r0[sn] * wy0 + r1[sn] * sy) >> 3;
      int32_t i0 = (v0 - uvcMinFixed) * uvcScaleQ8;
      int32_t dI = (((v1 - uvcMinFixed) * uvcScaleQ8) - i0) >> 3;
      int32_t cI = i0;
      for (int sample = 0; sample < 2; ++sample) {
        int32_t k = cI >> 8;
        uint16_t color = rgb565Lut[k < 0 ? 0 : (k > 255 ? 255 : k)];
        line565[px++] = color;
        line565[px++] = color;
        cI += dI * 4;
      }
    }
    if (cfg.hudMode != 2U) {
      uint16_t bc = rgb565Lut[(uint8_t)(255U - (syAbs * 255U) / 95U)];
      for (uint16_t x = 136; x <= 143; ++x) line565[x] = bc;
    }
  }
  auto xh160 = [&](int cx, int cy, uint16_t col) {
    if (cx < 2) { cx = 2; }
    if (cy < 2) { cy = 2; }
    if (cx > 157) { cx = 157; }
    if (cy > 117) { cy = 117; }
    if ((int)y == cy) { for (int x = cx - 2; x <= cx + 2; ++x) line565[x] = col; }
    else if ((int)y >= cy - 2 && (int)y <= cy + 2) line565[cx] = col;
  };
  if (cfg.crosshairMode == 0 || cfg.crosshairMode == 2) {
    xh160(2 + (31 - (uvcMaxIdx % 32)) * 4 + 2, 12 + (uvcMaxIdx / 32) * 4 + 2, 0xF800);
    xh160(2 + (31 - (uvcMinIdx % 32)) * 4 + 2, 12 + (uvcMinIdx / 32) * 4 + 2, 0xF81F);
  }
  if (cfg.crosshairMode == 0 || cfg.crosshairMode == 1) xh160(2 + 64, 12 + 48, 0xFFFF);

  if (cfg.hudMode != 2U) {
    drawTextScanline(y, line565, 2, 2, hudCtr, 0xFFFF, 160U);
    drawTextScanline(y, line565, 56, 2, hudParam, 0x07FF, 160U);
    if (cfg.hudMode == 0U) {
      drawTextScanline(y, line565, 2, 111, hudBot, 0xFFFF, 110U);
      drawTextScanline(y, line565, 112, 111, hudBat, hudBatCol, 160U);
    }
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
  for (uint32_t off = 0; off < IMG_SLOT_SIZE; off += FLASH_SECTOR_SIZE) flashEraseSector(baseAddr + off);

  uint8_t page[256] = {0};
  uint32_t fileSize = 54UL + (uint32_t)LCD_W * (uint32_t)LCD_H * 3UL;
  page[0]='B'; page[1]='M'; memcpy(&page[2], &fileSize, 4);
  page[10]=54; page[14]=40; page[18]=LCD_W&0xFF; page[19]=LCD_W>>8; page[22]=LCD_H&0xFF; page[23]=LCD_H>>8; page[26]=1; page[28]=24;

  uint16_t line565[LCD_W];
  uint32_t writeAddr = baseAddr, pIdx = 54;
  for (int y = (int)LCD_H - 1; y >= 0; --y) {
    renderUiScanline((uint16_t)y, line565);
    for (uint16_t x = 0; x < LCD_W; ++x) {
      uint16_t c = line565[x];
      uint8_t bgr[3] = {(uint8_t)((c & 0x1FU) << 3), (uint8_t)((c >> 3) & 0xFCU), (uint8_t)((c >> 8) & 0xF8U)};
      for (int k = 0; k < 3; ++k) {
        page[pIdx++] = bgr[k];
        if (pIdx == 256U) { flashProgramPage(writeAddr, page, 256U); writeAddr += 256U; pIdx = 0; }
      }
    }
  }
  if (pIdx > 0) flashProgramPage(writeAddr, page, pIdx);
  imgSlotUsed[slot >> 3] |= (uint8_t)(1U << (slot & 7U));
  activeImgCount++;
  snprintf(hudImg, sizeof(hudImg), "IMG:%2u  ", activeImgCount);
  return true;
}

// ---------- On-Device Gallery ----------
static void displayBmpFromFlash(uint16_t slot) {
  uint32_t base = IMG_DATA_OFFSET + (uint32_t)slot * IMG_SLOT_SIZE + 54UL;
  uint8_t rowBgr[LCD_W * 3U];
  for (int y = (int)LCD_H - 1; y >= 0; --y) {
    uint32_t fileRow = (uint32_t)((LCD_H - 1) - y);
    flashRead(base + fileRow * LCD_W * 3U, rowBgr, sizeof(rowBgr));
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
}

static void runGallery(void) {
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);
  if (activeImgCount == 0) {
    drawText(90, 110, "NO SAVED IMAGES", 0xFFE0, 0x0000);
    delay(900); appState = APP_LIVE; liveDisplayDirty = true; return;
  }
  int cur = 0;
  while (cur < (int)MAX_IMG_SLOTS && !imageSlotIsUsed(cur)) cur++;
  bool dirty = true;
  while (appState == APP_GALLERY) {
    if (dirty) { displayBmpFromFlash((uint16_t)cur); dirty = false; }
    BtnEvent ev = takeButtonEventThrottled();
    if (ev == EV_B1_LONG) { appState = APP_LIVE; break; }
    else if (ev == EV_B1_SHORT) { do { cur = (cur + 1) % MAX_IMG_SLOTS; } while (!imageSlotIsUsed(cur)); dirty = true; }
    else if (ev == EV_B2_SHORT) { do { cur = (cur + MAX_IMG_SLOTS - 1) % MAX_IMG_SLOTS; } while (!imageSlotIsUsed(cur)); dirty = true; }
    else if (ev == EV_B2_LONG) {
      drawText(100, 115, "DELETING...", 0xF800, 0x0000);
      imageSlotMarkDeleted((uint16_t)cur); processPendingErases();
      if (activeImgCount == 0) { appState = APP_LIVE; break; }
      while (!imageSlotIsUsed(cur)) cur = (cur + 1) % MAX_IMG_SLOTS;
      dirty = true;
    }
    delay(15);
  }
  commitThermalFrame();
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);
  drawVerticalGradientBar();
  liveDisplayDirty = true;
}

// ---------- Settings Menu (15 items) ----------
static void drawMenu(uint8_t sel) {
  static const char * const LABELS[15] = {
    "Full Image Rate", "ADC Resolution", "Crosshair", "Palette",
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
      case 0: strcpy(val, IMAGE_RATE_STR[cfg.refreshRate % 8]); break;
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
      case 11: strcpy(val, cfg.uvcLowRes ? "160x120 16fps" : "320x240 4fps"); break;
      case 12: strcpy(val, cfg.uvcFlip ? "Mirror" : "Normal"); break;
      case 13: snprintf(val, sizeof(val), "%u imgs >", activeImgCount); break;
      case 14: strcpy(val, "[Press B2]"); break;
    }
    drawText(185, y, val, fg, bg);
  }
}

static void runMenu(void) {
  uint8_t sel = 0; bool dirty = true;
  bool mlxConfigOk = true;
  while (appState == APP_MENU) {
    if (dirty) { drawMenu(sel); dirty = false; }
    BtnEvent ev = takeButtonEvent();
    if (ev == EV_B1_LONG || ev == EV_B2_LONG) {
      saveSettings();
      mlxConfigOk = applyMlxConfig();
      buildPaletteLut(cfg.palette); applyLcdRotation();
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
          processPendingErases(); break;
      }
      dirty = true;
    }
    delay(15);
  }
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);
  drawVerticalGradientBar();
  if (!mlxConfigOk) drawText(4, 224, "ERR SENSOR CONFIG", 0xF800, 0x0000);
  liveDisplayDirty = true;
}

// ---------- USB Mode (MSC or UVC Webcam) ----------
static void runUsbMode(void) {
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);
  if (cfg.usbDefault == 0) {
    drawText(75, 95,  "USB MASS STORAGE MODE", 0x07E0, 0x0000);
    drawText(55, 120, "Hold any button to exit", 0xFFFF, 0x0000);
    if (!usbStart(USB_MSC)) {
      appState = APP_LIVE;
      drawText(4, 224, "ERR USB START", 0xF800, 0x0000);
      liveDisplayDirty = true;
      return;
    }
    while (appState == APP_USB) {
      usbPoll();
      BtnEvent ev = takeButtonEventThrottled();
      if (ev == EV_B1_LONG || ev == EV_B2_LONG) appState = APP_LIVE;
      else __WFI();
    }
    usbStop();
    processPendingErases();
  } else {
    drawText(65, 95,  "USB WEBCAM MODE (UVC)", 0x07FF, 0x0000);
    drawText(55, 120, "Hold any button to exit", 0xFFFF, 0x0000);
    uvcConfigureRes(cfg.uvcLowRes != 0);
    uint32_t streamFps = cfg.uvcLowRes ? UVC_LOWRES_FPS : UVC_HIGHRES_FPS;
    if (!applyMlxConfigAtRefreshRate(mlxRefreshRateForUvcFps(streamFps))) {
      appState = APP_LIVE;
      drawText(4, 224, "ERR SENSOR CONFIG", 0xF800, 0x0000);
      liveDisplayDirty = true;
      return;
    }
    if (!usbStart(USB_UVC)) {
      bool mlxRestoreOk = applyMlxConfig();
      appState = APP_LIVE;
      drawText(4, 224, mlxRestoreOk ? "ERR USB START" : "ERR SENSOR CONFIG", 0xF800, 0x0000);
      liveDisplayDirty = true;
      return;
    }
    subpageMask = 0;
    while (appState == APP_USB) {
      BtnEvent ev = takeButtonEvent();
      if (ev == EV_B1_LONG || ev == EV_B2_LONG) { appState = APP_LIVE; break; }
      uint8_t sp = 0;
      if (mlxReady && mlxWaitAndReadSubpage(&sp)) {
        if (!mlxCalculateTo(&mlxCal, sp, cfg.emissivityPct / 100.0f)) continue;
        subpageMask |= (uint8_t)(1U << (sp & 1U));
        if (subpageMask == 3U) {
          subpageMask = 0;
          recordThermalImage();
          commitThermalFrame();
        }
      }
    }
    usbStop();
    bool mlxRestoreOk = applyMlxConfig();
    GPIOB->CRL = 0x33333333; GPIOB->CRH = 0x33333333;
    fillRect(0, 0, LCD_W, LCD_H, 0x0000);
    drawVerticalGradientBar();
    if (!mlxRestoreOk) drawText(4, 224, "ERR SENSOR CONFIG", 0xF800, 0x0000);
    liveDisplayDirty = true;
    return;
  }
  GPIOB->CRL = 0x33333333; GPIOB->CRH = 0x33333333;
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);
  drawVerticalGradientBar();
  liveDisplayDirty = true;
}

// ---------- Setup & Main Loop ----------
void setup() {
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_SWJ_NOJTAG();
  __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();

  pinMode(PA0, INPUT_ANALOG);
  pinMode(PIN_BTN_LADDER, INPUT_ANALOG);
  adcInitRaw(); delay(20);
  ladderIdleAdc = adcReadCh(1);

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
  activeImgCount = flashScanImageCount();

  digitalWrite(LCD_RST, LOW); delay(50); digitalWrite(LCD_RST, HIGH); delay(120);
  GPIOA->BRR = (1U << 3);
  writeCmd(0x11); delay(120);
  writeCmd(0x36); writeData(cfg.rotation ? 0xA0U : 0x60U);
  writeCmd(0x3A); writeData(0x55);
  writeCmd(0x29); delay(20);
  GPIOA->BSRR = (1U << 3);

  buildPaletteLut(cfg.palette);
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);

  i2cHighCycles = 80U; i2cLowCycles = 40U;
  if (!i2cProbeMlx33()) { drawText(10, 10, "ERR I2C", 0xF800, 0x0000); return; }
  if (mlxReadWords(MLX_EE_START, MLX_EE_WORDS, ramBuf) != 0 || !mlxExtractCal(ramBuf, &mlxCal)) {
    drawText(10, 10, "ERR EE", 0xFFE0, 0x0000); return;
  }
  if (!applyMlxConfig()) { drawText(10, 10, "ERR SENSOR CONFIG", 0xF800, 0x0000); return; }
  i2cHighCycles = I2C_RUNTIME_DELAY_CYCLES;
  i2cLowCycles = I2C_RUNTIME_DELAY_CYCLES;
  for (int i = 0; i < 768; ++i) { toGridQ8[i] = 25 * MLX_TEMP_Q8_SCALE; tFixed[i] = 25 * 16; }
  commitThermalFrame();
  delay(200);
  drawVerticalGradientBar();
  mlxReady = true;
}

void loop() {
  if (appState == APP_MENU)    { runMenu(); return; }
  if (appState == APP_GALLERY) { runGallery(); return; }
  if (appState == APP_USB)     { runUsbMode(); return; }

  BtnEvent ev = takeButtonEventThrottled();
  if (ev == EV_B2_SHORT) { appState = APP_MENU; return; }
  if (ev == EV_B2_LONG)  { appState = APP_USB;  return; }
  if (ev == EV_B1_LONG)  {
    frozen = !frozen;
    if (!frozen) { lastThermalImageMs = 0; thermalImagePeriodMs = 0; }
    drawText(240, 224, frozen ? "HOLD" : "    ", 0xFFE0, 0x0000);
  }
  if (ev == EV_B1_SHORT) {
    drawText(240, 224, "SAVE", 0x07E0, 0x0000);
    bool ok = saveBmpToFlash();
    drawText(240, 224, ok ? "OK  " : "FULL", ok ? 0x07E0 : 0xF800, 0x0000);
  }

  if (!mlxReady) { delay(50); return; }

  bool frameUpdated = liveDisplayDirty;
  if (!frozen) {
    uint8_t sp = 0;
    if (!mlxWaitAndReadSubpage(&sp)) return;
    if (!mlxCalculateTo(&mlxCal, sp, cfg.emissivityPct / 100.0f)) return;
    subpageMask |= (uint8_t)(1U << (sp & 1U));
    if (subpageMask != 3U) return;
    subpageMask = 0;
    recordThermalImage();
    commitThermalFrame();
    frameUpdated = true;
  }
  if (!frameUpdated) { __WFI(); return; }
  liveDisplayDirty = false;

  uint32_t lcdStartUs = micros();
  renderLiveLcd();
  lcdRenderUs = micros() - lcdStartUs;
}
