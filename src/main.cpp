#include <Arduino.h>
#include <math.h>
#include <stdint.h>

#define LCD_CS   PA3
#define LCD_RS   PA2
#define LCD_WR   PC15
#define LCD_RD   PC14
#define LCD_RST  PC13
#define LCD_BL   PA8

// I2C wiring (external pull-ups detected on PA15 and PA9)
// If the screen stays Red, swap SDA_PIN (9U) and SCL_PIN (15U).
#define SDA_PORT GPIOA
#define SDA_PIN  15U
#define SCL_PORT GPIOA
#define SCL_PIN  9U
#define MLX_ADDR 0x33U

#define MLX_EE_START          0x2400U
#define MLX_EE_WORDS          832U
#define MLX_RAM_START         0x0400U
#define MLX_RAM_TOTAL_WORDS   832U
#define MLX_FRAME_WORDS       768U
#define MLX_STATUS_REG        0x8000U
#define MLX_CTRL1_REG         0x800DU
#define MLX_STATUS_DATA_READY (1U << 3)
#define MLX_STATUS_SUBPAGE    (1U << 0)

struct MlxCal {
  float kVdd;
  float vdd25;
  float kvPTAT;
  float ktPTAT;
  float vPTAT25;
  float alphaPTAT;
  float gainEE;
  float tGC;
  float ksTa;
  float ksTo[4];
  float cpAlpha[2];
  float cpOffset[2];
  float cpKv;
  float cpKta;
  float kv[4];        // [0]=RO_CO, [1]=RE_CO, [2]=RO_CE, [3]=RE_CE
  float ktaScaleDiv;  // 2^ktaScale1
  uint8_t resolutionEE;
  float alpha[768];
  int16_t offset[768];
  int16_t kta[768];   // numerator before dividing by 2^ktaScale1
  bool valid;
};

static MlxCal mlxCal;
static uint16_t ramBuf[MLX_RAM_TOTAL_WORDS];
static uint16_t *rawFrame = ramBuf;
static uint16_t *auxData  = ramBuf + MLX_FRAME_WORDS;
static float toGrid[768];
static uint8_t resolutionReg = 2U;
static bool mlxReady = false;

// Debug helpers (inspect with gdb: p dbgCtrl1 / p dbgStatus)
static volatile uint16_t dbgCtrl1 = 0xFFFFU;
static volatile uint16_t dbgStatus = 0xFFFFU;

static inline void i2cDelay(void) {
  for (volatile uint16_t i = 0; i < 80U; ++i) {
    __NOP();
  }
}

static inline void sdaHigh(void) { SDA_PORT->BSRR = (1U << SDA_PIN); }
static inline void sdaLow(void)  { SDA_PORT->BRR  = (1U << SDA_PIN); }
static inline void sclHigh(void) { SCL_PORT->BSRR = (1U << SCL_PIN); }
static inline void sclLow(void)  { SCL_PORT->BRR  = (1U << SCL_PIN); }

static inline uint8_t sdaRead(void) {
  return (SDA_PORT->IDR & (1U << SDA_PIN)) ? 1U : 0U;
}

static void restoreLcdBusPins(void) {
  GPIOB->CRL = 0x33333333;
  GPIOB->CRH = 0x33333333;
}

static void i2cActivateBus(void) {
  // PA15 (CRH [31:28]) and PA9 (CRH [7:4]) -> 50 MHz open-drain (0x7)
  GPIOA->CRH = (GPIOA->CRH & ~((0xFU << 28) | (0xFU << 4))) | (0x7U << 28) | (0x7U << 4);
  sdaHigh();
  sclHigh();
  i2cDelay();
}

static void i2cReleaseBus(void) {
  sdaHigh();
  sclHigh();
  i2cDelay();
}

static void i2cStart(void) {
  // Raise SDA before SCL so repeated START does not generate a STOP
  sdaHigh();
  i2cDelay();
  sclHigh();
  i2cDelay();
  sdaLow();
  i2cDelay();
  sclLow();
  i2cDelay();
}

static void i2cStop(void) {
  sdaLow();
  i2cDelay();
  sclHigh();
  i2cDelay();
  sdaHigh();
  i2cDelay();
}

static void i2cWriteBit(uint8_t bit) {
  if (bit) {
    sdaHigh();
  } else {
    sdaLow();
  }
  i2cDelay();
  sclHigh();
  i2cDelay();
  sclLow();
  i2cDelay();
}

static uint8_t i2cReadBit(void) {
  sdaHigh();
  i2cDelay();
  sclHigh();
  i2cDelay();
  uint8_t v = sdaRead();
  sclLow();
  i2cDelay();
  return v;
}

static int i2cWriteByte(uint8_t byte) {
  for (uint8_t i = 0; i < 8; ++i) {
    i2cWriteBit((byte >> (7 - i)) & 1U);
  }
  uint8_t ack = i2cReadBit();
  return (ack == 0U) ? 0 : -1;
}

static uint8_t i2cReadByte(uint8_t sendAck) {
  uint8_t val = 0;
  for (uint8_t i = 0; i < 8; ++i) {
    if (i2cReadBit()) {
      val |= (uint8_t)(1U << (7 - i));
    }
  }
  if (sendAck) {
    sdaLow();
  } else {
    sdaHigh();
  }
  i2cDelay();
  sclHigh();
  i2cDelay();
  sclLow();
  i2cDelay();
  return val;
}

static bool i2cProbeMlx33(void) {
  i2cActivateBus();
  sdaLow();
  i2cDelay();
  sdaHigh();
  i2cDelay();
  if (sdaRead() == 0U) {
    i2cReleaseBus();
    return false;
  }
  i2cStart();
  int rc = i2cWriteByte((uint8_t)(MLX_ADDR << 1) | 0x00U);
  i2cStop();
  i2cReleaseBus();
  return (rc == 0);
}

static int mlxReadWords(uint16_t addr, uint16_t count, uint16_t *out) {
  i2cActivateBus();
  i2cStart();
  if (i2cWriteByte((uint8_t)(MLX_ADDR << 1) | 0x00U) != 0 ||
      i2cWriteByte((uint8_t)(addr >> 8)) != 0 ||
      i2cWriteByte((uint8_t)(addr & 0xFFU)) != 0) {
    i2cStop();
    i2cReleaseBus();
    return -1;
  }

  i2cStart();
  if (i2cWriteByte((uint8_t)(MLX_ADDR << 1) | 0x01U) != 0) {
    i2cStop();
    i2cReleaseBus();
    return -1;
  }

  uint8_t hiByte = 0;
  uint16_t nBytes = (uint16_t)(count * 2U);
  for (uint16_t i = 0; i < nBytes; ++i) {
    uint8_t b = i2cReadByte((i + 1U < nBytes) ? 1U : 0U);
    if ((i & 1U) == 0U) {
      hiByte = b;
    } else {
      out[i / 2U] = ((uint16_t)hiByte << 8) | b;
    }
  }

  i2cStop();
  i2cReleaseBus();
  return 0;
}

static int mlxReadWordsChunked(uint16_t startAddr, uint16_t totalWords, uint16_t *dst) {
  const uint16_t chunk = 32U;
  for (uint16_t off = 0; off < totalWords; off += chunk) {
    uint16_t n = chunk;
    if ((uint16_t)(off + n) > totalWords) {
      n = (uint16_t)(totalWords - off);
    }
    if (mlxReadWords((uint16_t)(startAddr + off), n, dst + off) != 0) {
      return -1;
    }
  }
  return 0;
}

static int mlxWriteWord(uint16_t addr, uint16_t val) {
  i2cActivateBus();
  i2cStart();
  if (i2cWriteByte((uint8_t)(MLX_ADDR << 1) | 0x00U) != 0 ||
      i2cWriteByte((uint8_t)(addr >> 8)) != 0 ||
      i2cWriteByte((uint8_t)(addr & 0xFFU)) != 0 ||
      i2cWriteByte((uint8_t)(val >> 8)) != 0 ||
      i2cWriteByte((uint8_t)(val & 0xFFU)) != 0) {
    i2cStop();
    i2cReleaseBus();
    return -1;
  }
  i2cStop();
  i2cReleaseBus();
  return 0;
}

static inline int16_t s16(uint16_t v) { return (int16_t)v; }

static inline int16_t signExtend(uint16_t val, uint8_t bits) {
  uint16_t signBit = (uint16_t)(1U << (bits - 1U));
  return (val & signBit) ? (int16_t)(val - (uint16_t)(1U << bits)) : (int16_t)val;
}

static bool mlxExtractCal(const uint16_t *ee, MlxCal *c) {
  // VDD parameters (0x2433 = ee[51])
  int8_t kvddRaw = (int8_t)((ee[51] & 0xFF00U) >> 8);
  c->kVdd = (float)kvddRaw * 32.0f;
  if (fabsf(c->kVdd) < 1.0f) return false;

  int16_t vdd25Raw = (int16_t)(ee[51] & 0x00FFU);
  c->vdd25 = ((float)vdd25Raw - 256.0f) * 32.0f - 8192.0f;

  // Ta parameters (0x2431 = ee[49], 0x2432 = ee[50], 0x2410 = ee[16])
  c->vPTAT25 = (float)s16(ee[49]);
  c->kvPTAT  = (float)signExtend((ee[50] & 0xFC00U) >> 10, 6) / 4096.0f;
  c->ktPTAT  = (float)signExtend(ee[50] & 0x03FFU, 10) / 8.0f;
  if (fabsf(c->ktPTAT) < 0.001f) return false;

  c->alphaPTAT = (float)((ee[16] & 0xF000U) >> 12) / 4.0f + 8.0f;

  // Gain (0x2430 = ee[48])
  c->gainEE = (float)s16(ee[48]);
  if (fabsf(c->gainEE) < 1.0f) return false;

  // Resolution & scales (0x2438 = ee[56])
  c->resolutionEE = (uint8_t)((ee[56] & 0x3000U) >> 12);
  uint8_t kvScale   = (uint8_t)((ee[56] & 0x0F00U) >> 8);
  uint8_t ktaScale1 = (uint8_t)(((ee[56] & 0x00F0U) >> 4) + 8U);
  uint8_t ktaScale2 = (uint8_t)(ee[56] & 0x000FU);
  float kvScaleDiv  = powf(2.0f, (float)kvScale);
  c->ktaScaleDiv    = powf(2.0f, (float)ktaScale1);

  // Kv_avg (0x2434 = ee[52])
  c->kv[0] = (float)signExtend((ee[52] & 0xF000U) >> 12, 4) / kvScaleDiv;
  c->kv[1] = (float)signExtend((ee[52] & 0x0F00U) >> 8,  4) / kvScaleDiv;
  c->kv[2] = (float)signExtend((ee[52] & 0x00F0U) >> 4,  4) / kvScaleDiv;
  c->kv[3] = (float)signExtend(ee[52] & 0x000FU,         4) / kvScaleDiv;

  // Kta_avg (0x2436 = ee[54], 0x2437 = ee[55])
  int16_t ktaRC[4];
  ktaRC[0] = (int8_t)((ee[54] & 0xFF00U) >> 8);
  ktaRC[1] = (int8_t)(ee[54] & 0x00FFU);
  ktaRC[2] = (int8_t)((ee[55] & 0xFF00U) >> 8);
  ktaRC[3] = (int8_t)(ee[55] & 0x00FFU);

  // KsTa & TGC (0x243C = ee[60])
  c->ksTa = (float)(int8_t)((ee[60] & 0xFF00U) >> 8) / 8192.0f;
  c->tGC  = (float)(int8_t)(ee[60] & 0x00FFU) / 32.0f;

  // KsTo (0x243D = ee[61], 0x243E = ee[62], 0x243F = ee[63])
  float ksToScale = powf(2.0f, (float)((ee[63] & 0x000FU) + 8U));
  c->ksTo[0] = (float)(int8_t)(ee[61] & 0x00FFU) / ksToScale;
  c->ksTo[1] = (float)(int8_t)((ee[61] & 0xFF00U) >> 8) / ksToScale;
  c->ksTo[2] = (float)(int8_t)(ee[62] & 0x00FFU) / ksToScale;
  c->ksTo[3] = (float)(int8_t)((ee[62] & 0xFF00U) >> 8) / ksToScale;

  // Compensation pixel (0x2439..0x243B = ee[57..59])
  uint8_t alphaScaleExp = (uint8_t)(((ee[32] & 0xF000U) >> 12) + 30U);
  float alphaScaleDiv   = powf(2.0f, (float)alphaScaleExp);
  float cpAlphaScaleDiv = powf(2.0f, (float)(alphaScaleExp - 3U));

  c->cpAlpha[0] = (float)(ee[57] & 0x03FFU) / cpAlphaScaleDiv;
  int16_t cpRatio = signExtend((ee[57] & 0xFC00U) >> 10, 6);
  c->cpAlpha[1] = c->cpAlpha[0] * (1.0f + (float)cpRatio / 128.0f);

  c->cpOffset[0] = (float)signExtend(ee[58] & 0x03FFU, 10);
  c->cpOffset[1] = c->cpOffset[0] + (float)signExtend((ee[58] & 0xFC00U) >> 10, 6);

  c->cpKv  = (float)(int8_t)((ee[59] & 0xFF00U) >> 8) / kvScaleDiv;
  c->cpKta = (float)(int8_t)(ee[59] & 0x00FFU) / c->ktaScaleDiv;

  // Offset & sensitivity scales (0x2410 = ee[16], 0x2411 = ee[17], 0x2420 = ee[32], 0x2421 = ee[33])
  float occRowMul = powf(2.0f, (float)((ee[16] & 0x0F00U) >> 8));
  float occColMul = powf(2.0f, (float)((ee[16] & 0x00F0U) >> 4));
  float occRemMul = powf(2.0f, (float)(ee[16] & 0x000FU));
  float occRef    = (float)s16(ee[17]);

  float accRowMul = powf(2.0f, (float)((ee[32] & 0x0F00U) >> 8));
  float accColMul = powf(2.0f, (float)((ee[32] & 0x00F0U) >> 4));
  float accRemMul = powf(2.0f, (float)(ee[32] & 0x000FU));
  float alphaRef  = (float)ee[33];

  int16_t ktaRemShift = (int16_t)(1U << ktaScale2);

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

      float off = occRef + occRow * occRowMul + occCol * occColMul + pixOff * occRemMul;
      c->offset[idx] = (int16_t)off;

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

  for (int attempt = 0; attempt < 150; ++attempt) {
    if (mlxReadWords(MLX_STATUS_REG, 1, &status) == 0) {
      dbgStatus = status;
      if (status != 0xFFFFU && (status & MLX_STATUS_DATA_READY)) {
        gotReady = true;
        break;
      }
    }
    delay(5);
  }

  if (!gotReady) {
    return false;
  }

  *outSubpage = (uint8_t)(status & MLX_STATUS_SUBPAGE);

  // Read RAM BEFORE clearing the Data Ready flag (Datasheet Fig. 7)
  if (mlxReadWordsChunked(MLX_RAM_START, MLX_RAM_TOTAL_WORDS, ramBuf) != 0) {
    return false;
  }

  uint16_t cleared = (uint16_t)(status & ~MLX_STATUS_DATA_READY);
  mlxWriteWord(MLX_STATUS_REG, cleared);
  return true;
}

static void mlxCalculateTo(const MlxCal *c, uint8_t subpage, float emissivity) {
  float resCorr = powf(2.0f, (float)c->resolutionEE) / powf(2.0f, (float)resolutionReg);

  float vddRaw = (float)s16(auxData[42]); // 0x072A
  float vdd    = (resCorr * vddRaw - c->vdd25) / c->kVdd + 3.3f;
  float dV     = vdd - 3.3f;

  float vBE   = (float)s16(auxData[0]);  // 0x0700
  float vPTAT = (float)s16(auxData[32]); // 0x0720
  float vPTATart = (vPTAT / (vPTAT * c->alphaPTAT + vBE)) * 262144.0f;
  float ta = ((vPTATart / (1.0f + c->kvPTAT * dV) - c->vPTAT25) / c->ktPTAT) + 25.0f;
  float dTa = ta - 25.0f;

  float gainRam = (float)s16(auxData[10]); // 0x070A
  if (fabsf(gainRam) < 1.0f) return;
  float kGain = c->gainEE / gainRam;

  float cpRaw  = (float)s16(auxData[subpage == 0U ? 8U : 40U]); // 0x0708 or 0x0728
  float cpOs   = cpRaw * kGain - c->cpOffset[subpage] * (1.0f + c->cpKta * dTa) * (1.0f + c->cpKv * dV);

  float tr   = ta - 8.0f;
  float taK  = ta + 273.15f;
  float trK  = tr + 273.15f;
  float taK4 = taK * taK * taK * taK;
  float trK4 = trK * trK * trK * trK;
  float ta_r = trK4 - (trK4 - taK4) / emissivity;

  float ksTo2 = c->ksTo[1];
  float ksTo2Factor = 1.0f - ksTo2 * 273.15f;

  for (int row = 0; row < 24; ++row) {
    for (int col = 0; col < 32; ++col) {
      // Chess pattern: update only the pixels measured in this subpage
      if (((row ^ col) & 1) != (int)subpage) {
        continue;
      }

      int idx = row * 32 + col;
      int rcIdx = ((col & 1) << 1) | (row & 1);
      float kta = (float)c->kta[idx] / c->ktaScaleDiv;
      float kv  = c->kv[rcIdx];

      float irData = (float)s16(rawFrame[idx]) * kGain;
      irData -= (float)c->offset[idx] * (1.0f + kta * dTa) * (1.0f + kv * dV);
      irData /= emissivity;
      irData -= c->tGC * cpOs;

      float alphaComp = (c->alpha[idx] - c->tGC * c->cpAlpha[subpage]) * (1.0f + c->ksTa * dTa);
      if (alphaComp <= 1e-12f) continue;

      float a3 = alphaComp * alphaComp * alphaComp;
      float sxArg = a3 * irData + a3 * alphaComp * ta_r;
      float sx = (sxArg > 0.0f) ? (ksTo2 * sqrtf(sqrtf(sxArg))) : 0.0f;

      float denom = alphaComp * ksTo2Factor + sx;
      if (fabsf(denom) < 1e-12f) continue;

      float to4 = irData / denom + ta_r;
      toGrid[idx] = (to4 > 0.0f) ? (sqrtf(sqrtf(to4)) - 273.15f) : -40.0f;
    }
  }
}

static inline void writeBus(uint16_t val) {
  GPIOB->ODR  = val;
  GPIOC->BRR  = (1U << 15);
  GPIOC->BSRR = (1U << 15);
}

static void writeCmd(uint8_t cmd) {
  GPIOA->BRR = (1U << 2);
  writeBus(cmd);
}

static void writeData(uint16_t data) {
  GPIOA->BSRR = (1U << 2);
  writeBus(data);
}

static void setWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
  writeCmd(0x2A);
  writeData(x0 >> 8); writeData(x0 & 0xFFU);
  writeData(x1 >> 8); writeData(x1 & 0xFFU);

  writeCmd(0x2B);
  writeData(y0 >> 8); writeData(y0 & 0xFFU);
  writeData(y1 >> 8); writeData(y1 & 0xFFU);

  writeCmd(0x2C);
}

static void fillScreen(uint16_t color) {
  restoreLcdBusPins();
  GPIOA->BRR = (1U << 3); // LCD_CS LOW
  setWindow(0, 0, 239, 319);
  GPIOA->BSRR = (1U << 2);
  GPIOB->ODR  = color;
  for (uint32_t i = 0; i < 240UL * 320UL; ++i) {
    GPIOC->BRR  = (1U << 15);
    GPIOC->BSRR = (1U << 15);
  }
  GPIOA->BSRR = (1U << 3); // LCD_CS HIGH
}

static void fillRectFast(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h, uint16_t color) {
  setWindow(x0, y0, x0 + w - 1U, y0 + h - 1U);
  GPIOA->BSRR = (1U << 2);
  GPIOB->ODR  = color;
  uint32_t count = (uint32_t)w * (uint32_t)h;
  for (uint32_t i = 0; i < count; ++i) {
    GPIOC->BRR  = (1U << 15);
    GPIOC->BSRR = (1U << 15);
  }
}

static uint16_t heatToRgb565(uint8_t v) {
  uint8_t r = 0, g = 0, b = 0;
  if (v < 64) {
    r = 0;
    g = (uint8_t)(v * 4);
    b = 255;
  } else if (v < 128) {
    r = 0;
    g = 255;
    b = (uint8_t)((127 - v) * 4);
  } else if (v < 192) {
    r = (uint8_t)((v - 128) * 4);
    g = 255;
    b = 0;
  } else {
    r = 255;
    g = (uint8_t)((255 - v) * 4);
    b = 0;
  }
  return (uint16_t)(((r & 0xF8U) << 8) | ((g & 0xFCU) << 3) | (b >> 3));
}

void setup() {
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_SWJ_NOJTAG();

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  pinMode(LCD_CS, OUTPUT);  digitalWrite(LCD_CS, HIGH);
  pinMode(LCD_RS, OUTPUT);  digitalWrite(LCD_RS, HIGH);
  pinMode(LCD_WR, OUTPUT);  digitalWrite(LCD_WR, HIGH);
  pinMode(LCD_RD, OUTPUT);  digitalWrite(LCD_RD, HIGH);
  pinMode(LCD_RST, OUTPUT); digitalWrite(LCD_RST, HIGH);
  pinMode(LCD_BL, OUTPUT);  digitalWrite(LCD_BL, HIGH);

  restoreLcdBusPins();

  digitalWrite(LCD_RST, LOW);  delay(50);
  digitalWrite(LCD_RST, HIGH); delay(120);

  GPIOA->BRR = (1U << 3); // LCD_CS LOW
  writeCmd(0x11); delay(120);
  writeCmd(0x36); writeData(0x00);
  writeCmd(0x3A); writeData(0x55);
  writeCmd(0x29); delay(20);
  GPIOA->BSRR = (1U << 3); // LCD_CS HIGH

  delay(100);

  if (!i2cProbeMlx33()) {
    fillScreen(0xF800); // Red = no ACK at 0x33
    return;
  }

  fillScreen(0x07E0); // Green = 0x33 ACKed

  // Reuse ramBuf (832 words) for the one-time EEPROM read to save 1.6 KB SRAM
  if (mlxReadWordsChunked(MLX_EE_START, MLX_EE_WORDS, ramBuf) != 0) {
    fillScreen(0x001F); // Blue = I2C NACK during EEPROM read
    return;
  }
  if (!mlxExtractCal(ramBuf, &mlxCal)) {
    fillScreen(0xFFE0); // Yellow = EEPROM read ACKed, but calibration data invalid
    return;
  }

  uint16_t ctrl1 = 0;
  if (mlxReadWords(MLX_CTRL1_REG, 1, &ctrl1) == 0) {
    dbgCtrl1 = ctrl1;
    // Bit 12 = 1 (Chess mode), bits 9:7 = 0b011 (4 Hz), bit 3 = 0 (toggle), bit 2 = 0 (no hold), bit 0 = 1 (subpages)
    ctrl1 = (uint16_t)(ctrl1 & ~((0x7U << 7) | (1U << 3) | (1U << 2)));
    ctrl1 = (uint16_t)(ctrl1 | (1U << 12) | (0x3U << 7) | (1U << 0));
    resolutionReg = (uint8_t)((ctrl1 & 0x0C00U) >> 10);
    mlxWriteWord(MLX_CTRL1_REG, ctrl1);
    dbgCtrl1 = ctrl1;
  }

  for (int i = 0; i < 768; ++i) {
    toGrid[i] = 25.0f;
  }

  // Wait for first valid subpage after POR/config change
  delay(600);
  fillScreen(0x0000);
  mlxReady = true;
}

void loop() {
  if (!mlxReady) {
    delay(500);
    return;
  }

  uint8_t subpage = 0;
  if (!mlxWaitAndReadSubpage(&subpage)) {
    return;
  }

  mlxCalculateTo(&mlxCal, subpage, 0.95f);

  float minT = 1000.0f;
  float maxT = -1000.0f;
  for (int i = 0; i < 768; ++i) {
    if (toGrid[i] < minT) minT = toGrid[i];
    if (toGrid[i] > maxT) maxT = toGrid[i];
  }

  // Keep a minimum 4 C span so uniform scenes don't amplify noise
  float span = maxT - minT;
  if (span < 4.0f) {
    float mid = 0.5f * (minT + maxT);
    minT = mid - 2.0f;
    span = 4.0f;
  }

  const uint16_t cellW = 7U;
  const uint16_t cellH = 13U;
  const uint16_t offsetX = 8U;
  const uint16_t offsetY = 4U;

  GPIOA->BRR = (1U << 3); // LCD_CS LOW

  for (uint16_t row = 0; row < 24U; ++row) {
    for (uint16_t col = 0; col < 32U; ++col) {
      float norm = (toGrid[row * 32U + col] - minT) / span;
      if (norm < 0.0f) norm = 0.0f;
      if (norm > 1.0f) norm = 1.0f;
      uint16_t color = heatToRgb565((uint8_t)(norm * 255.0f));
      fillRectFast(offsetX + col * cellW, offsetY + row * cellH, cellW, cellH, color);
    }
  }

  GPIOA->BSRR = (1U << 3); // LCD_CS HIGH
}