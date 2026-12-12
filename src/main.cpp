#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

// Clock & PCD status globals visible to usb_msc.h if declared extern there
volatile HAL_StatusTypeDef dbgClkOscStatus  = HAL_OK;
volatile HAL_StatusTypeDef dbgClkSysStatus  = HAL_OK;
volatile HAL_StatusTypeDef dbgClkUsbStatus  = HAL_OK;
volatile HAL_StatusTypeDef dbgPcdInitStatus = HAL_OK;
volatile HAL_StatusTypeDef dbgPcdStartStatus = HAL_OK;

#include "usb_msc.h"

// LCD pins
#define LCD_CS   PA3
#define LCD_RS   PA2
#define LCD_WR   PC15
#define LCD_RD   PC14
#define LCD_RST  PC13
#define LCD_BL   PA8

// Landscape 320x240 (90 deg rotation). If upside-down, change 0x60 to 0xA0.
#define LCD_ROTATION 0x60U
#define LCD_W        320U
#define LCD_H        240U

// MLX90640 Soft I2C
#define SDA_PORT GPIOA
#define SDA_PIN  15U
#define SCL_PORT GPIOA
#define SCL_PIN  9U
#define MLX_ADDR 0x33U

// XT25F128B SPI1 Flash
#define FLASH_CS PA4

// Both user buttons share the PA1 resistor ladder (PA0 is battery sense)
#define PIN_BTN_LADDER PA1
#define BTN_USB_MIN_DROP 150
#define BTN_SAVE_MAX     1500U

// MLX90640 constants & full temperature spec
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

// XT25F128B geometry (57 * 4096 = 233,472 B per 320x240 24-bit BMP)
#define FLASH_SECTOR_SIZE     4096U
#define IMG_SLOT_SIZE         233472UL
#define IMG_DATA_OFFSET       65536UL
#define MAX_IMG_SLOTS         71U

struct MlxCal {
  float kVdd, vdd25, kvPTAT, ktPTAT, vPTAT25, alphaPTAT;
  float gainEE, tGC, ksTa, ksTo[4];
  float cpAlpha[2], cpOffset[2], cpKv, cpKta;
  float kv[4], invKtaScale;
  uint8_t resolutionEE;
  float alpha[768];
  int16_t offset[768];
  int16_t kta[768];
  bool valid;
};

static MlxCal mlxCal;
static uint16_t ramBuf[MLX_RAM_TOTAL_WORDS];
static uint16_t *rawFrame = ramBuf;
static uint16_t *auxData  = ramBuf + MLX_FRAME_WORDS;
static float toGrid[768];
static int16_t tFixed[768];
static uint16_t rgb565Lut[256];
static uint8_t resolutionReg = 2U;
static uint16_t i2cHighCycles = 80U;
static uint16_t i2cLowCycles  = 40U;
static bool mlxReady = false;
static bool usbMode = false;
static uint16_t activeImgCount = 0;
static uint8_t  imgSlotUsed[(MAX_IMG_SLOTS + 7U) / 8U];
static volatile uint8_t imgPendingErase[(MAX_IMG_SLOTS + 7U) / 8U];
static uint8_t lastSubpage = 2U;

// Button state & debounce counters
static uint16_t ladderIdleAdc = 4095U;
static bool usbBtnLatched  = false;
static bool saveBtnLatched = false;
static uint8_t prevBtnCode   = 0U;
static uint8_t btnDebCount   = 0U;
static uint8_t latchedCode   = 0U;

static volatile uint8_t  dbgFlashId[3] = {0, 0, 0};
static volatile uint16_t dbgLadderAdc = 0U;

// ---------- HSE 8 MHz -> PLL x9 = 72 MHz SYSCLK, 48 MHz USB Clock ----------
extern "C" void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9; // 8 MHz * 9 = 72 MHz (use MUL6 for 12 MHz crystal)
  dbgClkOscStatus = HAL_RCC_OscConfig(&RCC_OscInitStruct);

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  dbgClkSysStatus = HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2);

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5; // 72 / 1.5 = 48 MHz
  dbgClkUsbStatus = HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit);
}

// ---------- Direct-Register ADC1 ----------
static void adcInitRaw(void) {
  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_ADCPRE) | RCC_CFGR_ADCPRE_DIV6;
  RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
  ADC1->CR1 = 0;
  ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_EXTSEL | ADC_CR2_EXTTRIG;
  delay(2);
  ADC1->CR2 |= ADC_CR2_RSTCAL;
  while (ADC1->CR2 & ADC_CR2_RSTCAL) {}
  ADC1->CR2 |= ADC_CR2_CAL;
  while (ADC1->CR2 & ADC_CR2_CAL) {}
}

static uint16_t adcReadCh(uint8_t ch) {
  ADC1->SMPR2 = (7U << (ch * 3U));
  ADC1->SQR1 = 0;
  ADC1->SQR3 = ch;
  ADC1->SR &= ~ADC_SR_EOC;
  ADC1->CR2 |= ADC_CR2_ADON | ADC_CR2_SWSTART;
  while (!(ADC1->SR & ADC_SR_EOC)) {}
  return (uint16_t)ADC1->DR;
}

static uint8_t readBatteryPct(void) {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 4U; ++i) sum += adcReadCh(0);
  uint16_t raw = (uint16_t)(sum >> 2);
  // Assuming 1:2 divider on PA0 (Vbat = 3.3V..4.2V -> 1.65V..2.10V -> ADC 2048..2606)
  if (raw <= 2048U) return 0U;
  if (raw >= 2606U) return 100U;
  return (uint8_t)(((uint32_t)(raw - 2048U) * 100U) / (2606U - 2048U));
}

static uint8_t decodeLadderBtn(uint16_t v) {
  if (v <= BTN_SAVE_MAX) return 1U;
  if (((int)ladderIdleAdc - (int)v) > BTN_USB_MIN_DROP) return 2U;
  return 0U;
}

static void pollButtons(void) {
  uint16_t v = adcReadCh(1);
  dbgLadderAdc = v;
  uint8_t code = decodeLadderBtn(v);

  if (code != 0U && code == prevBtnCode) {
    if (btnDebCount < 3U) btnDebCount++;
  } else {
    btnDebCount = 1U;
  }
  prevBtnCode = code;

  if (code != 0U && btnDebCount >= 2U && latchedCode != code) {
    latchedCode = code;
    if (code == 2U) usbBtnLatched  = true;
    if (code == 1U) saveBtnLatched = true;
  } else if (code == 0U) {
    latchedCode = 0U;
    btnDebCount = 0U;
  }
}

// ---------- Fast IEEE-754 sqrtf ----------
static inline float fastSqrtf(float x) {
  if (x <= 0.0f) return 0.0f;
  union { float f; uint32_t i; } u = { x };
  u.i = 0x1FBD1DF5U + (u.i >> 1);
  float y = u.f;
  y = 0.5f * (y + x / y);
  return y;
}

// ---------- Minimal 5x7 Font ----------
static const uint8_t font5x7[][5] = {
  {0x00,0x00,0x00,0x00,0x00}, // 20
  {0x00,0x00,0x5F,0x00,0x00}, // 21
  {0x00,0x07,0x00,0x07,0x00}, // 22
  {0x14,0x7F,0x14,0x7F,0x14}, // 23
  {0x24,0x2A,0x7F,0x2A,0x12}, // 24
  {0x23,0x13,0x08,0x64,0x62}, // 25
  {0x36,0x49,0x55,0x22,0x50}, // 26
  {0x00,0x05,0x03,0x00,0x00}, // 27
  {0x00,0x1C,0x22,0x41,0x00}, // 28
  {0x00,0x41,0x22,0x1C,0x00}, // 29
  {0x08,0x2A,0x1C,0x2A,0x08}, // 2A
  {0x08,0x08,0x3E,0x08,0x08}, // 2B
  {0x00,0x50,0x30,0x00,0x00}, // 2C
  {0x08,0x08,0x08,0x08,0x08}, // 2D
  {0x00,0x60,0x60,0x00,0x00}, // 2E
  {0x20,0x10,0x08,0x04,0x02}, // 2F
  {0x3E,0x51,0x49,0x45,0x3E}, // 30
  {0x00,0x42,0x7F,0x40,0x00}, // 31
  {0x42,0x61,0x51,0x49,0x46}, // 32
  {0x21,0x41,0x45,0x4B,0x31}, // 33
  {0x18,0x14,0x12,0x7F,0x10}, // 34
  {0x27,0x45,0x45,0x45,0x39}, // 35
  {0x3C,0x4A,0x49,0x49,0x30}, // 36
  {0x01,0x71,0x09,0x05,0x03}, // 37
  {0x36,0x49,0x49,0x49,0x36}, // 38
  {0x06,0x49,0x49,0x29,0x1E}, // 39
  {0x00,0x36,0x36,0x00,0x00}, // 3A
  {0x00,0x56,0x36,0x00,0x00}, // 3B
  {0x00,0x08,0x14,0x22,0x41}, // 3C
  {0x14,0x14,0x14,0x14,0x14}, // 3D
  {0x41,0x22,0x14,0x08,0x00}, // 3E
  {0x02,0x01,0x51,0x09,0x06}, // 3F
  {0x32,0x49,0x79,0x41,0x3E}, // 40
  {0x7E,0x11,0x11,0x11,0x7E}, // 41
  {0x7F,0x49,0x49,0x49,0x36}, // 42
  {0x3E,0x41,0x41,0x41,0x22}, // 43
  {0x7F,0x41,0x41,0x22,0x1C}, // 44
  {0x7F,0x49,0x49,0x49,0x41}, // 45
  {0x7F,0x09,0x09,0x01,0x01}, // 46
  {0x3E,0x41,0x41,0x51,0x32}, // 47
  {0x7F,0x08,0x08,0x08,0x7F}, // 48
  {0x00,0x41,0x7F,0x41,0x00}, // 49
  {0x20,0x40,0x41,0x3F,0x01}, // 4A
  {0x7F,0x08,0x14,0x22,0x41}, // 4B
  {0x7F,0x40,0x40,0x40,0x40}, // 4C
  {0x7F,0x02,0x04,0x02,0x7F}, // 4D
  {0x7F,0x04,0x08,0x10,0x7F}, // 4E
  {0x3E,0x41,0x41,0x41,0x3E}, // 4F
  {0x7F,0x09,0x09,0x09,0x06}, // 50
  {0x3E,0x41,0x51,0x21,0x5E}, // 51
  {0x7F,0x09,0x19,0x29,0x46}, // 52
  {0x46,0x49,0x49,0x49,0x31}, // 53
  {0x01,0x01,0x7F,0x01,0x01}, // 54
  {0x3F,0x40,0x40,0x40,0x3F}, // 55
  {0x1F,0x20,0x40,0x20,0x1F}, // 56
  {0x7F,0x20,0x18,0x20,0x7F}, // 57
  {0x63,0x14,0x08,0x14,0x63}, // 58
  {0x03,0x04,0x78,0x04,0x03}, // 59
  {0x61,0x51,0x49,0x45,0x43}, // 5A
  {0x00,0x00,0x7F,0x41,0x41}, // 5B
  {0x02,0x04,0x08,0x10,0x20}, // 5C
  {0x41,0x41,0x7F,0x00,0x00}, // 5D
  {0x04,0x02,0x01,0x02,0x04}, // 5E
  {0x40,0x40,0x40,0x40,0x40}, // 5F
  {0x00,0x01,0x02,0x04,0x00}, // 60
  {0x20,0x54,0x54,0x54,0x78}, // 61
  {0x7F,0x48,0x44,0x44,0x38}, // 62
  {0x38,0x44,0x44,0x44,0x20}, // 63
  {0x38,0x44,0x44,0x48,0x7F}, // 64
  {0x38,0x54,0x54,0x54,0x18}, // 65
  {0x08,0x7E,0x09,0x01,0x02}, // 66
  {0x08,0x14,0x54,0x54,0x3C}, // 67
  {0x7F,0x08,0x04,0x04,0x78}, // 68
  {0x00,0x44,0x7D,0x40,0x00}, // 69
  {0x20,0x40,0x44,0x3D,0x00}, // 6A
  {0x00,0x7F,0x10,0x28,0x44}, // 6B
  {0x00,0x41,0x7F,0x40,0x00}, // 6C
  {0x7C,0x04,0x18,0x04,0x78}, // 6D
  {0x7C,0x08,0x04,0x04,0x78}, // 6E
  {0x38,0x44,0x44,0x44,0x38}, // 6F
  {0x7C,0x14,0x14,0x14,0x08}, // 70
  {0x08,0x14,0x14,0x18,0x7C}, // 71
  {0x7C,0x08,0x04,0x04,0x08}, // 72
  {0x48,0x54,0x54,0x54,0x20}, // 73
  {0x04,0x3F,0x44,0x40,0x20}, // 74
  {0x3C,0x40,0x40,0x20,0x7C}, // 75
  {0x1C,0x20,0x40,0x20,0x1C}, // 76
  {0x3C,0x40,0x30,0x40,0x3C}, // 77
  {0x44,0x28,0x10,0x28,0x44}, // 78
  {0x0C,0x50,0x50,0x50,0x3C}, // 79
  {0x44,0x64,0x54,0x4C,0x44}, // 7A
  {0x00,0x08,0x36,0x41,0x00}, // 7B
  {0x00,0x00,0x7F,0x00,0x00}, // 7C
  {0x00,0x41,0x36,0x08,0x00}, // 7D
  {0x08,0x08,0x2A,0x1C,0x08}, // 7E
  {0x08,0x1C,0x2A,0x08,0x08}, // 7F
};

static int fontIndex(char ch) {
  if (ch >= 0x20 && ch <= 0x7E) return ch - 0x20;
  return 0; // space fallback
}

// ---------- Fast Asymmetric Soft I2C (PA15 = SDA, PA9 = SCL) ----------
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
static inline void i2cStart(void) {
  sdaHigh(); i2cDelayH(); sclHigh(); i2cDelayH(); sdaLow(); i2cDelayL(); sclLow(); i2cDelayL();
}
static inline void i2cStop(void) {
  sdaLow(); i2cDelayL(); sclHigh(); i2cDelayH(); sdaHigh(); i2cDelayH();
}
static inline void i2cWriteBit(uint8_t bit) {
  if (bit) { sdaHigh(); i2cDelayH(); } else { sdaLow(); i2cDelayL(); }
  sclHigh(); i2cDelayH(); sclLow(); i2cDelayL();
}
static inline uint8_t i2cReadBit(void) {
  sdaHigh(); i2cDelayL(); sclHigh(); i2cDelayH();
  uint8_t v = sdaRead();
  sclLow(); i2cDelayL();
  return v;
}
static int i2cWriteByte(uint8_t byte) {
  for (uint8_t i = 0; i < 8; ++i) i2cWriteBit((byte >> (7 - i)) & 1U);
  return (i2cReadBit() == 0U) ? 0 : -1;
}
static uint8_t i2cReadByte(uint8_t sendAck) {
  uint8_t val = 0;
  for (uint8_t i = 0; i < 8; ++i) {
    val <<= 1;
    if (i2cReadBit()) val |= 1U;
  }
  if (sendAck) sdaLow(); else sdaHigh();
  i2cDelayL(); sclHigh(); i2cDelayH(); sclLow(); i2cDelayL();
  return val;
}
static bool i2cProbeMlx33(void) {
  i2cInitBus();
  sdaHigh();
  for (uint8_t i = 0; i < 9U && sdaRead() == 0U; ++i) {
    sclLow(); i2cDelayL(); sclHigh(); i2cDelayH();
  }
  i2cStop();
  sdaLow(); i2cDelayL(); sdaHigh(); i2cDelayH();
  if (sdaRead() == 0U) return false;
  i2cStart();
  int rc = i2cWriteByte((uint8_t)(MLX_ADDR << 1));
  i2cStop();
  return (rc == 0);
}
static int mlxReadWords(uint16_t addr, uint16_t count, uint16_t *out) {
  i2cStart();
  if (i2cWriteByte((uint8_t)(MLX_ADDR << 1)) != 0 ||
      i2cWriteByte((uint8_t)(addr >> 8)) != 0 ||
      i2cWriteByte((uint8_t)(addr & 0xFFU)) != 0) { i2cStop(); return -1; }
  i2cStart();
  if (i2cWriteByte((uint8_t)(MLX_ADDR << 1) | 1U) != 0) { i2cStop(); return -1; }
  uint8_t hi = 0;
  uint16_t nBytes = (uint16_t)(count * 2U);
  for (uint16_t i = 0; i < nBytes; ++i) {
    uint8_t b = i2cReadByte((i + 1U < nBytes) ? 1U : 0U);
    if ((i & 1U) == 0U) hi = b; else out[i >> 1] = ((uint16_t)hi << 8) | b;
  }
  i2cStop();
  return 0;
}
static int mlxWriteWord(uint16_t addr, uint16_t val) {
  i2cStart();
  if (i2cWriteByte((uint8_t)(MLX_ADDR << 1)) != 0 ||
      i2cWriteByte((uint8_t)(addr >> 8)) != 0 ||
      i2cWriteByte((uint8_t)(addr & 0xFFU)) != 0 ||
      i2cWriteByte((uint8_t)(val >> 8)) != 0 ||
      i2cWriteByte((uint8_t)(val & 0xFFU)) != 0) { i2cStop(); return -1; }
  i2cStop();
  return 0;
}

// ---------- MLX90640 Calibration & Math ----------
static inline int16_t s16(uint16_t v) { return (int16_t)v; }
static inline int16_t signExtend(uint16_t val, uint8_t bits) {
  uint16_t signBit = (uint16_t)(1U << (bits - 1U));
  return (val & signBit) ? (int16_t)(val - (uint16_t)(1U << bits)) : (int16_t)val;
}

static bool mlxExtractCal(const uint16_t *ee, MlxCal *c) {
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
  float ktaScaleDiv = powf(2.0f, (float)(((ee[56] & 0x00F0U) >> 4) + 8U));
  c->invKtaScale = 1.0f / ktaScaleDiv;
  int16_t ktaRemShift = (int16_t)(1U << (ee[56] & 0x000FU));

  c->kv[0] = (float)signExtend((ee[52] & 0xF000U) >> 12, 4) / kvScaleDiv;
  c->kv[1] = (float)signExtend((ee[52] & 0x0F00U) >> 8,  4) / kvScaleDiv;
  c->kv[2] = (float)signExtend((ee[52] & 0x00F0U) >> 4,  4) / kvScaleDiv;
  c->kv[3] = (float)signExtend(ee[52] & 0x000FU,         4) / kvScaleDiv;

  int16_t ktaRC[4] = {
    (int8_t)((ee[54] & 0xFF00U) >> 8), (int8_t)(ee[54] & 0x00FFU),
    (int8_t)((ee[55] & 0xFF00U) >> 8), (int8_t)(ee[55] & 0x00FFU)
  };

  c->ksTa = (float)(int8_t)((ee[60] & 0xFF00U) >> 8) / 8192.0f;
  c->tGC  = (float)(int8_t)(ee[60] & 0x00FFU) / 32.0f;

  float ksToScale = powf(2.0f, (float)((ee[63] & 0x000FU) + 8U));
  c->ksTo[0] = (float)(int8_t)(ee[61] & 0x00FFU) / ksToScale;
  c->ksTo[1] = (float)(int8_t)((ee[61] & 0xFF00U) >> 8) / ksToScale;
  c->ksTo[2] = (float)(int8_t)(ee[62] & 0x00FFU) / ksToScale;
  c->ksTo[3] = (float)(int8_t)((ee[62] & 0xFF00U) >> 8) / ksToScale;

  uint8_t aExp = (uint8_t)(((ee[32] & 0xF000U) >> 12) + 30U);
  float alphaScaleDiv = powf(2.0f, (float)aExp);
  c->cpAlpha[0] = (float)(ee[57] & 0x03FFU) / powf(2.0f, (float)(aExp - 3U));
  c->cpAlpha[1] = c->cpAlpha[0] * (1.0f + (float)signExtend((ee[57] & 0xFC00U) >> 10, 6) / 128.0f);
  c->cpOffset[0] = (float)signExtend(ee[58] & 0x03FFU, 10);
  c->cpOffset[1] = c->cpOffset[0] + (float)signExtend((ee[58] & 0xFC00U) >> 10, 6);
  c->cpKv  = (float)(int8_t)((ee[59] & 0xFF00U) >> 8) / kvScaleDiv;
  c->cpKta = (float)(int8_t)(ee[59] & 0x00FFU) * c->invKtaScale;

  float occRowMul = powf(2.0f, (float)((ee[16] & 0x0F00U) >> 8));
  float occColMul = powf(2.0f, (float)((ee[16] & 0x00F0U) >> 4));
  float occRemMul = powf(2.0f, (float)(ee[16] & 0x000FU));
  float occRef    = (float)s16(ee[17]);

  float accRowMul = powf(2.0f, (float)((ee[32] & 0x0F00U) >> 8));
  float accColMul = powf(2.0f, (float)((ee[32] & 0x00F0U) >> 4));
  float accRemMul = powf(2.0f, (float)(ee[32] & 0x000FU));
  float alphaRef  = (float)ee[33];

  for (int row = 0; row < 24; ++row) {
    int16_t occRow = signExtend((ee[18 + (row / 4)] >> ((row % 4) * 4)) & 0x000FU, 4);
    int16_t accRow = signExtend((ee[34 + (row / 4)] >> ((row % 4) * 4)) & 0x000FU, 4);
    for (int col = 0; col < 32; ++col) {
      int idx = row * 32 + col;
      uint16_t pixEe = ee[64 + idx];
      int16_t occCol = signExtend((ee[24 + (col / 4)] >> ((col % 4) * 4)) & 0x000FU, 4);
      int16_t accCol = signExtend((ee[40 + (col / 4)] >> ((col % 4) * 4)) & 0x000FU, 4);
      int16_t pixOff   = signExtend((pixEe & 0xFC00U) >> 10, 6);
      int16_t pixAlpha = signExtend((pixEe & 0x03F0U) >> 4,  6);
      int16_t pixKta   = signExtend((pixEe & 0x000EU) >> 1,  3);

      c->offset[idx] = (int16_t)(occRef + occRow * occRowMul + occCol * occColMul + pixOff * occRemMul);
      float aVal = (alphaRef + accRow * accRowMul + accCol * accColMul + pixAlpha * accRemMul) / alphaScaleDiv;
      c->alpha[idx] = (isfinite(aVal) && aVal > 1e-12f) ? aVal : 1e-7f;
      int rcIdx = ((col & 1) << 1) | (row & 1);
      c->kta[idx] = (int16_t)(ktaRC[rcIdx] + pixKta * ktaRemShift);
    }
  }
  c->valid = true;
  return true;
}

static bool mlxWaitAndReadSubpage(uint8_t *outSubpage) {
  uint16_t status = 0;
  bool gotReady = false;
  for (int attempt = 0; attempt < 200; ++attempt) {
    pollButtons();
    if (usbBtnLatched) return false;
    if (mlxReadWords(MLX_STATUS_REG, 1, &status) == 0 && status != 0xFFFFU && (status & MLX_STATUS_DATA_READY)) {
      gotReady = true;
      break;
    }
    delay(1);
  }
  if (!gotReady) return false;
  *outSubpage = (uint8_t)(status & MLX_STATUS_SUBPAGE);
  if (mlxReadWords(MLX_RAM_START, MLX_RAM_TOTAL_WORDS, ramBuf) != 0) return false;
  mlxWriteWord(MLX_STATUS_REG, (uint16_t)(status & ~MLX_STATUS_DATA_READY));
  return true;
}

static void mlxCalculateTo(const MlxCal *c, uint8_t subpage, float emissivity) {
  float resCorr = (float)(1U << c->resolutionEE) / (float)(1U << resolutionReg);
  float vdd = (resCorr * (float)s16(auxData[42]) - c->vdd25) / c->kVdd + 3.3f;
  float dV = vdd - 3.3f;

  float vBE = (float)s16(auxData[0]);
  float vPTAT = (float)s16(auxData[32]);
  float vPTATart = (vPTAT / (vPTAT * c->alphaPTAT + vBE)) * 262144.0f;
  float ta = ((vPTATart / (1.0f + c->kvPTAT * dV) - c->vPTAT25) / c->ktPTAT) + 25.0f;
  float dTa = ta - 25.0f;

  float gainRam = (float)s16(auxData[10]);
  if (fabsf(gainRam) < 1.0f) return;
  float kGain = c->gainEE / gainRam;

  float cpRaw = (float)s16(auxData[subpage == 0U ? 8U : 40U]);
  float cpOs  = cpRaw * kGain - c->cpOffset[subpage] * (1.0f + c->cpKta * dTa) * (1.0f + c->cpKv * dV);
  float tgcCpOs = c->tGC * cpOs;
  float tgcCpAlpha = c->tGC * c->cpAlpha[subpage];
  float invEmiss = 1.0f / emissivity;

  float taK = ta + 273.15f, trK = (ta - 8.0f) + 273.15f;
  float taK2 = taK * taK, trK2 = trK * trK;
  float taK4 = taK2 * taK2, trK4 = trK2 * trK2;
  float ta_r = trK4 - (trK4 - taK4) * invEmiss;

  float alphaMul = (1.0f + c->ksTa * dTa) * (1.0f - c->ksTo[1] * 273.15f);
  float ktaMul = c->invKtaScale * dTa;
  float kvFactor[4] = {
    1.0f + c->kv[0] * dV, 1.0f + c->kv[1] * dV,
    1.0f + c->kv[2] * dV, 1.0f + c->kv[3] * dV
  };

  for (int row = 0; row < 24; ++row) {
    int rowBase = row * 32;
    int rBit = row & 1;
    int colStart = (rBit ^ (int)subpage);
    for (int col = colStart; col < 32; col += 2) {
      int idx = rowBase + col;
      int rcIdx = ((col & 1) << 1) | rBit;

      float irData = (float)s16(rawFrame[idx]) * kGain;
      irData -= (float)c->offset[idx] * (1.0f + (float)c->kta[idx] * ktaMul) * kvFactor[rcIdx];
      irData = irData * invEmiss - tgcCpOs;

      float denom = (c->alpha[idx] - tgcCpAlpha) * alphaMul;
      if (denom <= 1e-12f) continue;

      float to4 = irData / denom + ta_r;
      float t = (to4 > 0.0f) ? (fastSqrtf(fastSqrtf(to4)) - 273.15f) : MLX_TEMP_MIN;
      if (t < MLX_TEMP_MIN) t = MLX_TEMP_MIN;
      else if (t > MLX_TEMP_MAX) t = MLX_TEMP_MAX;
      toGrid[idx] = t;
    }
  }
}

// ---------- XT25F128B SPI Flash Driver ----------
static void flashSelect(bool sel) { digitalWrite(FLASH_CS, sel ? LOW : HIGH); }

static inline uint8_t spi1TxRx(uint8_t data) {
  while (!(SPI1->SR & SPI_SR_TXE)) {}
  *(__IO uint8_t *)&SPI1->DR = data;
  while (!(SPI1->SR & SPI_SR_RXNE)) {}
  return *(__IO uint8_t *)&SPI1->DR;
}

static void flashWaitBusy(void) {
  flashSelect(true);
  spi1TxRx(0x05);
  while (spi1TxRx(0x00) & 0x01) {}
  flashSelect(false);
}

static void flashWriteEnable(void) {
  flashSelect(true);
  spi1TxRx(0x06);
  flashSelect(false);
}

static void flashReadId(void) {
  flashSelect(true);
  spi1TxRx(0x9F);
  dbgFlashId[0] = spi1TxRx(0x00);
  dbgFlashId[1] = spi1TxRx(0x00);
  dbgFlashId[2] = spi1TxRx(0x00);
  flashSelect(false);
}

void flashRead(uint32_t addr, uint8_t *buf, uint32_t len) {
  flashWaitBusy();
  flashSelect(true);
  spi1TxRx(0x03);
  spi1TxRx((addr >> 16) & 0xFF);
  spi1TxRx((addr >> 8) & 0xFF);
  spi1TxRx(addr & 0xFF);
  for (uint32_t i = 0; i < len; ++i) {
    buf[i] = spi1TxRx(0x00);
  }
  flashSelect(false);
}

static void flashEraseSector(uint32_t addr) {
  flashWaitBusy();
  flashWriteEnable();
  flashSelect(true);
  spi1TxRx(0x20);
  spi1TxRx((addr >> 16) & 0xFF);
  spi1TxRx((addr >> 8) & 0xFF);
  spi1TxRx(addr & 0xFF);
  flashSelect(false);
  flashWaitBusy();
}

static void flashProgramPage(uint32_t addr, const uint8_t *buf, uint32_t len) {
  flashWaitBusy();
  flashWriteEnable();
  flashSelect(true);
  spi1TxRx(0x02);
  spi1TxRx((addr >> 16) & 0xFF);
  spi1TxRx((addr >> 8) & 0xFF);
  spi1TxRx(addr & 0xFF);
  for (uint32_t i = 0; i < len; ++i) spi1TxRx(buf[i]);
  flashSelect(false);
  flashWaitBusy();
}

bool imageSlotIsUsed(uint16_t slot) {
  if (slot >= MAX_IMG_SLOTS) return false;
  return (imgSlotUsed[slot >> 3] & (1U << (slot & 7U))) != 0;
}

void imageSlotMarkDeleted(uint16_t slot) {
  if (slot >= MAX_IMG_SLOTS) return;
  uint8_t mask = (uint8_t)(1U << (slot & 7U));
  if (imgSlotUsed[slot >> 3] & mask) {
    imgSlotUsed[slot >> 3] &= (uint8_t)~mask;
    if (activeImgCount > 0U) activeImgCount--;
    mscImageCount = activeImgCount;
  }
  imgPendingErase[slot >> 3] |= mask;
}

static void processPendingErases(void) {
  for (uint16_t slot = 0; slot < MAX_IMG_SLOTS; ++slot) {
    uint8_t mask = (uint8_t)(1U << (slot & 7U));
    if (imgPendingErase[slot >> 3] & mask) {
      uint32_t addr = IMG_DATA_OFFSET + (uint32_t)slot * IMG_SLOT_SIZE;
      HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
      flashWaitBusy();
      flashWriteEnable();
      flashSelect(true);
      spi1TxRx(0x20);
      spi1TxRx((addr >> 16) & 0xFF);
      spi1TxRx((addr >> 8) & 0xFF);
      spi1TxRx(addr & 0xFF);
      flashSelect(false);
      imgPendingErase[slot >> 3] &= (uint8_t)~mask;
      HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
    }
  }
}

static uint16_t flashScanImageCount(void) {
  memset(imgSlotUsed, 0, sizeof(imgSlotUsed));
  memset((void *)imgPendingErase, 0, sizeof(imgPendingErase));
  uint16_t count = 0;
  uint8_t sig[2];
  for (uint16_t slot = 0; slot < MAX_IMG_SLOTS; ++slot) {
    flashRead(IMG_DATA_OFFSET + (uint32_t)slot * IMG_SLOT_SIZE, sig, 2);
    if (sig[0] == 'B' && sig[1] == 'M') {
      imgSlotUsed[slot >> 3] |= (uint8_t)(1U << (slot & 7U));
      count++;
    }
  }
  return count;
}

// ---------- LCD Helpers ----------
static inline void writeBus(uint16_t val) {
  GPIOB->ODR = val;
  GPIOC->BRR = (1U << 15);
  __NOP();
  __NOP();
  __NOP();
  GPIOC->BSRR = (1U << 15);
}
static void writeCmd(uint8_t cmd)   { GPIOA->BRR = (1U << 2); writeBus(cmd); }
static void writeData(uint16_t dat) { GPIOA->BSRR = (1U << 2); writeBus(dat); }

static void setWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
  writeCmd(0x2A); writeData(x0 >> 8); writeData(x0 & 0xFFU); writeData(x1 >> 8); writeData(x1 & 0xFFU);
  writeCmd(0x2B); writeData(y0 >> 8); writeData(y0 & 0xFFU); writeData(y1 >> 8); writeData(y1 & 0xFFU);
  writeCmd(0x2C);
}

static void fillRect(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h, uint16_t color) {
  GPIOA->BRR = (1U << 3);
  setWindow(x0, y0, x0 + w - 1U, y0 + h - 1U);
  GPIOA->BSRR = (1U << 2);
  GPIOB->ODR = color;
  uint32_t n = (uint32_t)w * (uint32_t)h;
  for (uint32_t i = 0; i < n; ++i) { GPIOC->BRR = (1U << 15); GPIOC->BSRR = (1U << 15); }
  GPIOA->BSRR = (1U << 3);
}

static void drawChar(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg) {
  const uint8_t *glyph = font5x7[fontIndex(ch)];
  GPIOA->BRR = (1U << 3);
  setWindow(x, y, x + 5U, y + 6U);
  GPIOA->BSRR = (1U << 2);
  for (uint8_t row = 0; row < 7U; ++row) {
    for (uint8_t col = 0; col < 6U; ++col) {
      bool on = (col < 5U) && ((glyph[col] >> row) & 1U);
      writeBus(on ? fg : bg);
    }
  }
  GPIOA->BSRR = (1U << 3);
}

static void drawText(uint16_t x, uint16_t y, const char *s, uint16_t fg, uint16_t bg) {
  while (*s) { drawChar(x, y, *s++, fg, bg); x += 6U; }
}

static void drawCrosshair(int cx, int cy, uint16_t color) {
  if (cx < 4) cx = 4;
  if (cy < 4) cy = 4;
  if (cx > (int)LCD_W - 5) cx = (int)LCD_W - 5;
  if (cy > (int)LCD_H - 5) cy = (int)LCD_H - 5;
  fillRect((uint16_t)(cx - 4), (uint16_t)cy, 9U, 1U, color);
  fillRect((uint16_t)cx, (uint16_t)(cy - 4), 1U, 9U, color);
}

// Magenta (0) -> Blue (51) -> Cyan (102) -> Green (153) -> Yellow (204) -> Red (255)
static void initColormapLut(void) {
  for (uint16_t v = 0; v < 256U; ++v) {
    uint8_t r = 0, g = 0, b = 0;
    if (v < 51)       { r = (uint8_t)(255U - v * 5U); g = 0; b = 255; }
    else if (v < 102) { r = 0; g = (uint8_t)((v - 51U) * 5U); b = 255; }
    else if (v < 153) { r = 0; g = 255; b = (uint8_t)(255U - (v - 102U) * 5U); }
    else if (v < 204) { r = (uint8_t)((v - 153U) * 5U); g = 255; b = 0; }
    else              { r = 255; g = (uint8_t)(255U - (v - 204U) * 5U); b = 0; }
    rgb565Lut[v] = (uint16_t)(((r & 0xF8U) << 8) | ((g & 0xFCU) << 3) | (b >> 3));
  }
}

static void drawVerticalGradientBar(void) {
  GPIOA->BRR = (1U << 3);
  setWindow(270, 24, 285, 215);
  GPIOA->BSRR = (1U << 2);
  for (uint16_t y = 0; y < 192U; ++y) {
    uint16_t c = rgb565Lut[(uint8_t)(255U - (y * 255U) / 191U)];
    for (uint16_t x = 0; x < 16U; ++x) writeBus(c);
  }
  GPIOA->BSRR = (1U << 3);
}

// ---------- Full-Screen 320x240 Save BMP ----------
static void drawTextScanline(uint16_t y, uint16_t *line, uint16_t tx, uint16_t ty, const char *s, uint16_t fg) {
  if (y < ty || y >= ty + 7U) return;
  uint8_t row = (uint8_t)(y - ty);
  while (*s) {
    const uint8_t *glyph = font5x7[fontIndex(*s++)];
    for (uint8_t col = 0; col < 5U; ++col) {
      if ((glyph[col] >> row) & 1U) {
        uint16_t px = tx + col;
        if (px < LCD_W) line[px] = fg;
      }
    }
    tx += 6U;
  }
}

static void drawCrosshairScanline(uint16_t y, uint16_t *line, int cx, int cy, uint16_t color) {
  if (cx < 4) cx = 4;
  if (cy < 4) cy = 4;
  if (cx > (int)LCD_W - 5) cx = (int)LCD_W - 5;
  if (cy > (int)LCD_H - 5) cy = (int)LCD_H - 5;
  if ((int)y == cy) {
    for (int x = cx - 4; x <= cx + 4; ++x) line[x] = color;
  } else if ((int)y >= cy - 4 && (int)y <= cy + 4) {
    line[cx] = color;
  }
}

static void renderScreenScanline(uint16_t y, uint16_t *line, int32_t minFixed, int32_t scaleQ8,
                                 int minIdx, int maxIdx, int minI, int maxI, int ctrI,
                                 uint16_t imgCnt, uint8_t batPct) {
  memset(line, 0, LCD_W * sizeof(uint16_t));

  if (y >= 24U && y < 216U) {
    uint16_t syAbs = y - 24U;
    int row = (int)(syAbs >> 3);
    int sy  = (int)(syAbs & 7U);
    int rNext = (row < 23) ? row + 1 : 23;
    int wy0 = 8 - sy;
    const int16_t *r0 = &tFixed[row * 32];
    const int16_t *r1 = &tFixed[rNext * 32];
    uint16_t px = 4U;
    for (int col = 0; col < 32; ++col) {
      int srcCol  = 31 - col;
      int srcNext = (srcCol > 0) ? srcCol - 1 : 0;
      int32_t v0 = (r0[srcCol]  * wy0 + r1[srcCol]  * sy) >> 3;
      int32_t v1 = (r0[srcNext] * wy0 + r1[srcNext] * sy) >> 3;
      int32_t idx0 = (v0 - minFixed) * scaleQ8;
      int32_t idx1 = (v1 - minFixed) * scaleQ8;
      int32_t dIdx = (idx1 - idx0) >> 3;
      int32_t cIdx = idx0;
      for (int sx = 0; sx < 8; ++sx) {
        int32_t k = cIdx >> 8;
        if (k < 0) k = 0; else if (k > 255) k = 255;
        line[px++] = rgb565Lut[k];
        cIdx += dIdx;
      }
    }

    uint16_t barColor = rgb565Lut[(uint8_t)(255U - (syAbs * 255U) / 191U)];
    for (uint16_t x = 270U; x <= 285U; ++x) line[x] = barColor;
  }

  drawCrosshairScanline(y, line, 4 + (31 - (maxIdx % 32)) * 8 + 4, 24 + (maxIdx / 32) * 8 + 4, 0xF800);
  drawCrosshairScanline(y, line, 4 + (31 - (minIdx % 32)) * 8 + 4, 24 + (minIdx / 32) * 8 + 4, 0xF81F);
  drawCrosshairScanline(y, line, 4 + 128, 24 + 96, 0xFFFF);

  char buf[24];
  snprintf(buf, sizeof(buf), "CTR:%dC  ", ctrI);
  drawTextScanline(y, line, 4, 8, buf, 0xFFFF);
  uint16_t batCol = (batPct >= 50U) ? 0x07E0U : ((batPct >= 20U) ? 0xFFE0U : 0xF800U);
  snprintf(buf, sizeof(buf), "BAT:%3u%% ", (unsigned)batPct);
  drawTextScanline(y, line, 120, 8, buf, batCol);
  snprintf(buf, sizeof(buf), "IMG:%u  ", (unsigned)imgCnt);
  drawTextScanline(y, line, 230, 8, buf, 0x07E0);
  snprintf(buf, sizeof(buf), "%3dC", maxI);
  drawTextScanline(y, line, 290, 24, buf, 0xF800);
  snprintf(buf, sizeof(buf), "%3dC", minI);
  drawTextScanline(y, line, 290, 208, buf, 0xF81F);
  snprintf(buf, sizeof(buf), "MIN:%dC  MAX:%dC   ", minI, maxI);
  drawTextScanline(y, line, 4, 224, buf, 0xFFFF);
}

static uint16_t findFreeImageSlot(void) {
  for (uint16_t slot = 0; slot < MAX_IMG_SLOTS; ++slot) {
    if (!imageSlotIsUsed(slot)) return slot;
  }
  return 0U;
}

static void saveBmpToFlash(int32_t minFixed, int32_t scaleQ8,
                           int minIdx, int maxIdx, int minI, int maxI, int ctrI, uint8_t batPct) {
  uint16_t slot = findFreeImageSlot();
  uint32_t baseAddr = IMG_DATA_OFFSET + (uint32_t)slot * IMG_SLOT_SIZE;
  for (uint32_t off = 0; off < IMG_SLOT_SIZE; off += FLASH_SECTOR_SIZE) {
    flashEraseSector(baseAddr + off);
  }

  uint8_t page[256];
  memset(page, 0, sizeof(page));
  uint32_t fileSize = 54UL + (uint32_t)LCD_W * (uint32_t)LCD_H * 3UL;
  page[0] = 'B'; page[1] = 'M';
  memcpy(&page[2], &fileSize, 4);
  page[10] = 54; page[14] = 40;
  page[18] = (uint8_t)(LCD_W & 0xFFU); page[19] = (uint8_t)(LCD_W >> 8);
  page[22] = (uint8_t)(LCD_H & 0xFFU); page[23] = (uint8_t)(LCD_H >> 8);
  page[26] = 1;  page[28] = 24;

  uint16_t line565[LCD_W];
  uint32_t writeAddr = baseAddr;
  uint32_t pIdx = 54;
  for (int y = (int)LCD_H - 1; y >= 0; --y) {
    renderScreenScanline((uint16_t)y, line565, minFixed, scaleQ8, minIdx, maxIdx, minI, maxI, ctrI, activeImgCount, batPct);
    for (uint16_t x = 0; x < LCD_W; ++x) {
      uint16_t c565 = line565[x];
      uint8_t bgr[3] = {
        (uint8_t)((c565 & 0x1F) << 3),
        (uint8_t)((c565 >> 3) & 0xFC),
        (uint8_t)((c565 >> 8) & 0xF8)
      };
      for (int k = 0; k < 3; ++k) {
        page[pIdx++] = bgr[k];
        if (pIdx == 256U) {
          flashProgramPage(writeAddr, page, 256U);
          writeAddr += 256U;
          pIdx = 0;
        }
      }
    }
  }
  if (pIdx > 0) flashProgramPage(writeAddr, page, pIdx);
  if (!imageSlotIsUsed(slot)) {
    imgSlotUsed[slot >> 3] |= (uint8_t)(1U << (slot & 7U));
    activeImgCount++;
  }
}

void setup() {
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_SWJ_NOJTAG();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  pinMode(PA0, INPUT_ANALOG);
  pinMode(PIN_BTN_LADDER, INPUT_ANALOG);
  adcInitRaw();
  delay(20);
  ladderIdleAdc = adcReadCh(1);

  pinMode(LCD_CS, OUTPUT);  digitalWrite(LCD_CS, HIGH);
  pinMode(LCD_RS, OUTPUT);  digitalWrite(LCD_RS, HIGH);
  pinMode(LCD_WR, OUTPUT);  digitalWrite(LCD_WR, HIGH);
  pinMode(LCD_RD, OUTPUT);  digitalWrite(LCD_RD, HIGH);
  pinMode(LCD_RST, OUTPUT); digitalWrite(LCD_RST, HIGH);
  pinMode(LCD_BL, OUTPUT);  digitalWrite(LCD_BL, HIGH);
  GPIOB->CRL = 0x33333333;
  GPIOB->CRH = 0x33333333;

  digitalWrite(LCD_RST, LOW);  delay(50);
  digitalWrite(LCD_RST, HIGH); delay(120);

  GPIOA->BRR = (1U << 3);
  writeCmd(0x11); delay(120);
  writeCmd(0x36); writeData(LCD_ROTATION);
  writeCmd(0x3A); writeData(0x55);
  writeCmd(0x29); delay(20);
  GPIOA->BSRR = (1U << 3);

  initColormapLut();
  fillRect(0, 0, LCD_W, LCD_H, 0x0000);

  pinMode(FLASH_CS, OUTPUT);
  digitalWrite(FLASH_CS, HIGH);
  SPI.begin();
  flashReadId();
  activeImgCount = flashScanImageCount();

  // Safe I2C speed for EEPROM read
  i2cHighCycles = 80U;
  i2cLowCycles  = 40U;
  if (!i2cProbeMlx33()) {
    drawText(10, 10, "ERR I2C", 0xF800, 0x0000);
    return;
  }
  if (mlxReadWords(MLX_EE_START, MLX_EE_WORDS, ramBuf) != 0 || !mlxExtractCal(ramBuf, &mlxCal)) {
    drawText(10, 10, "ERR EE", 0xFFE0, 0x0000);
    return;
  }

  // Chess mode (Bit 12=1), 18-bit (11:10=10), 4 Hz (9:7=011), subpages (Bit 0=1)
  mlxWriteWord(MLX_CTRL1_REG, 0x1981U);
  resolutionReg = 2U;

  // Fast asymmetric I2C for RAM reads
  i2cHighCycles = 18U;
  i2cLowCycles  = 4U;

  for (int i = 0; i < 768; ++i) toGrid[i] = 25.0f;
  delay(200);
  drawVerticalGradientBar();
  mlxReady = true;
}

void loop() {
  pollButtons();

  if (usbBtnLatched) {
    usbBtnLatched = false;
    btnDebCount = 0U;
    usbMode = !usbMode;
    fillRect(0, 0, LCD_W, LCD_H, 0x0000);
    if (usbMode) {
      drawText(100, 100, "USB MSC MODE", 0x07E0, 0x0000);
      usbMscStart(activeImgCount);
    } else {
      usbMscStop();
      processPendingErases();
      lastSubpage = 2U;
      drawVerticalGradientBar();
    }
    return;
  }

  if (usbMode) {
    processPendingErases();
    char dbg[64];
    uint32_t sysMhz = HAL_RCC_GetSysClockFreq() / 1000000UL;
    snprintf(dbg, sizeof(dbg), "CLK:%luM O:%u C:%u U:%u  ",
             (unsigned long)sysMhz,
             (unsigned)dbgClkOscStatus,
             (unsigned)dbgClkSysStatus,
             (unsigned)dbgClkUsbStatus);
    drawText(5, 5, dbg, 0xFFE0, 0x0000);

    snprintf(dbg, sizeof(dbg), "PCD:%u USBST:%u IMG:%u   ",
             (unsigned)hpcd.State,
             (unsigned)mscStartStatus,
             (unsigned)mscImageCount);
    drawText(5, 17, dbg, 0x07FF, 0x0000);

    volatile uint32_t *NVIC_ISER = (volatile uint32_t *)0xE000E100;
    uint32_t pa12Cfg = (GPIOA->CRH >> 16) & 0xFU;
    uint8_t dp = (GPIOA->IDR & (1U << 12)) ? 1U : 0U;
    uint8_t dm = (GPIOA->IDR & (1U << 11)) ? 1U : 0U;
    snprintf(dbg, sizeof(dbg), "IRQ20:%s CRH12:%lX DP:%u DM:%u ",
             ((*NVIC_ISER & 0x00100000UL) ? "ON" : "OFF"),
             (unsigned long)pa12Cfg,
             (unsigned)dp,
             (unsigned)dm);
    drawText(5, 29, dbg, 0xFFE0, 0x0000);

    snprintf(dbg, sizeof(dbg), "RST:%lu STP:%lu CMD:%lu CFG:%u ",
             (unsigned long)mscDbgResets,
             (unsigned long)mscDbgSetups,
             (unsigned long)mscDbgCmds,
             (unsigned)mscDbgConfigured);
    drawText(5, 41, dbg, 0x07E0, 0x0000);

    snprintf(dbg, sizeof(dbg), "CNTR:%04X ISTR:%04X BLK:%lu ",
             (unsigned)USB->CNTR,
             (unsigned)USB->ISTR,
             (unsigned long)mscDbgReadBlocks);
    drawText(5, 53, dbg, 0xFFFF, 0x0000);

    delay(100);
    return;
  }
  if (!mlxReady) {
    delay(100);
    return;
  }

  uint8_t subpage = 0;
  if (!mlxWaitAndReadSubpage(&subpage)) {
    pollButtons();
    if (!usbBtnLatched) drawText(270, 224, "ERR", 0xF800, 0x0000);
    return;
  }

  mlxCalculateTo(&mlxCal, subpage, 0.95f);
  pollButtons();

  float minT = MLX_TEMP_MAX, maxT = MLX_TEMP_MIN;
  int minIdx = 0, maxIdx = 0;
  for (int i = 0; i < 768; ++i) {
    float t = toGrid[i];
    if (t < minT) { minT = t; minIdx = i; }
    if (t > maxT) { maxT = t; maxIdx = i; }
    tFixed[i] = (int16_t)(t * 16.0f);
  }

  int32_t minFixed = (int32_t)(minT * 16.0f);
  int32_t maxFixed = (int32_t)(maxT * 16.0f);
  int32_t spanFixed = maxFixed - minFixed;
  if (spanFixed < 64) {
    int32_t mid = (minFixed + maxFixed) >> 1;
    minFixed = mid - 32;
    spanFixed = 64;
  }
  int32_t scaleQ8 = (255L << 8) / spanFixed;

  // Fast 8x integer bilinear upscale (256x192, horizontally un-mirrored)
  const uint16_t imgX = 4U, imgY = 24U;
  GPIOA->BRR = (1U << 3);
  setWindow(imgX, imgY, imgX + 255U, imgY + 191U);
  GPIOA->BSRR = (1U << 2);
  for (int row = 0; row < 24; ++row) {
    int rNext = (row < 23) ? row + 1 : 23;
    const int16_t *r0 = &tFixed[row * 32];
    const int16_t *r1 = &tFixed[rNext * 32];
    for (int sy = 0; sy < 8; ++sy) {
      int wy0 = 8 - sy;
      for (int col = 0; col < 32; ++col) {
        int srcCol  = 31 - col;
        int srcNext = (srcCol > 0) ? srcCol - 1 : 0;
        int32_t v0 = (r0[srcCol]  * wy0 + r1[srcCol]  * sy) >> 3;
        int32_t v1 = (r0[srcNext] * wy0 + r1[srcNext] * sy) >> 3;

        int32_t idx0 = (v0 - minFixed) * scaleQ8;
        int32_t idx1 = (v1 - minFixed) * scaleQ8;
        int32_t dIdx = (idx1 - idx0) >> 3;
        int32_t cIdx = idx0;

        for (int sx = 0; sx < 8; ++sx) {
          int32_t k = cIdx >> 8;
          if (k < 0) k = 0; else if (k > 255) k = 255;
          GPIOB->ODR  = rgb565Lut[k];
          GPIOC->BRR  = (1U << 15);
          GPIOC->BSRR = (1U << 15);
          cIdx += dIdx;
        }
      }
    }
    pollButtons();
  }
  GPIOA->BSRR = (1U << 3);

  // Hot spot (Red), Cold spot (Magenta), Center (White)
  drawCrosshair((int)imgX + (31 - (maxIdx % 32)) * 8 + 4, (int)imgY + (maxIdx / 32) * 8 + 4, 0xF800);
  drawCrosshair((int)imgX + (31 - (minIdx % 32)) * 8 + 4, (int)imgY + (minIdx / 32) * 8 + 4, 0xF81F);
  drawCrosshair((int)imgX + 128, (int)imgY + 96, 0xFFFF);

  // Clean landscape HUD
  char buf[24];
  uint8_t batPct = readBatteryPct();
  uint16_t batCol = (batPct >= 50U) ? 0x07E0U : ((batPct >= 20U) ? 0xFFE0U : 0xF800U);
  int minI = (int)roundf(minT), maxI = (int)roundf(maxT), ctrI = (int)roundf(toGrid[12 * 32 + 16]);
  snprintf(buf, sizeof(buf), "CTR:%dC  ", ctrI); drawText(4,   8, buf, 0xFFFF, 0x0000);
  snprintf(buf, sizeof(buf), "BAT:%3u%% ", (unsigned)batPct); drawText(120, 8, buf, batCol, 0x0000);
  snprintf(buf, sizeof(buf), "IMG:%u  ", (unsigned)activeImgCount); drawText(230, 8, buf, 0x07E0, 0x0000);
  snprintf(buf, sizeof(buf), "%3dC", maxI); drawText(290, 24,  buf, 0xF800, 0x0000);
  snprintf(buf, sizeof(buf), "%3dC", minI); drawText(290, 208, buf, 0xF81F, 0x0000);
  snprintf(buf, sizeof(buf), "MIN:%dC  MAX:%dC   ", minI, maxI); drawText(4, 224, buf, 0xFFFF, 0x0000);

  if (saveBtnLatched) {
    saveBtnLatched = false;
    btnDebCount = 0U;
    drawText(240, 224, "SAVE", 0x07E0, 0x0000);
    saveBmpToFlash(minFixed, scaleQ8, minIdx, maxIdx, minI, maxI, ctrI, batPct);
    drawText(240, 224, "OK  ", 0x07E0, 0x0000);
  }
}