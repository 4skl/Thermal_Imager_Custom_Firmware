#include <Arduino.h>
#include <math.h>
#include <stdint.h>

#define LCD_CS   PA3
#define LCD_RS   PA2
#define LCD_WR   PC15
#define LCD_RD   PC14
#define LCD_RST  PC13
#define LCD_BL   PA8

// Confirmed board wiring: SDA = PB3 (GPIOB pin 3), SCL = PA9 (GPIOA pin 9)
#define SDA_PORT GPIOB
#define SDA_PIN  3U
#define SCL_PORT GPIOA
#define SCL_PIN  9U
#define MLX_ADDR 0x33U

#define MLX_EE_START         0x2400U
#define MLX_EE_WORDS         832U
#define MLX_EE_CHUNK_WORDS   32U
#define MLX_FRAME_START      0x0400U
#define MLX_FRAME_WORDS      768U
#define MLX_AUX_START        0x0700U
#define MLX_AUX_WORDS        64U
#define MLX_STATUS_REG       0x8000U
#define MLX_CTRL1_REG        0x800DU
#define MLX_CTRL1_DATA_READY (1U << 3)
#define MLX_CTRL1_SUBPAGE    (1U << 0)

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
  float ct[4];
  float alphaScale;
  float alpha[768];
  int16_t offset[768];
  int8_t kta[768];
  int8_t kv[768];
  bool valid;
};

static MlxCal mlxCal;
static uint16_t rawFrame[768];
static uint16_t auxData[64];
static float toGrid[768];
static bool mlxReady = false;

static inline void i2cDelay(void) {
  for (volatile uint16_t i = 0; i < 160U; ++i) {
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
  GPIOB->CRL = (GPIOB->CRL & ~(0xFU << 12)) | (0x7U << 12);
  GPIOA->CRL = (GPIOA->CRL & ~(0xFU << 4)) | (0x7U << 4);
  sdaHigh();
  sclHigh();
  i2cDelay();
}

static void i2cReleaseBus(void) {
  sdaHigh();
  sclHigh();
  i2cDelay();
  restoreLcdBusPins();
}

static void i2cStart(void) {
  sdaHigh();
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

static int i2cWriteByte(uint8_t byte) {
  for (uint8_t bit = 0; bit < 8; ++bit) {
    if (byte & 0x80U) {
      sdaHigh();
    } else {
      sdaLow();
    }
    i2cDelay();
    sclHigh();
    i2cDelay();
    sclLow();
    i2cDelay();
    byte <<= 1;
  }

  sdaHigh();
  i2cDelay();
  sclHigh();
  i2cDelay();
  uint8_t ack = sdaRead();
  sclLow();
  i2cDelay();
  return (ack == 0U) ? 0 : -1;
}

static uint8_t i2cReadByte(uint8_t sendAck) {
  uint8_t val = 0;
  sdaHigh();
  for (uint8_t bit = 0; bit < 8; ++bit) {
    val <<= 1;
    i2cDelay();
    sclHigh();
    i2cDelay();
    if (sdaRead()) {
      val |= 0x01U;
    }
    sclLow();
    i2cDelay();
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
  sdaHigh();
  i2cDelay();
  return val;
}

static bool i2cProbeMlx33(void) {
  i2cActivateBus();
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

  for (uint16_t i = 0; i < count; ++i) {
    uint8_t msb = i2cReadByte(1);
    uint8_t last = (i + 1U == count) ? 1U : 0U;
    uint8_t lsb = i2cReadByte(last ? 0 : 1);
    out[i] = ((uint16_t)msb << 8) | lsb;
  }

  i2cStop();
  i2cReleaseBus();
  return 0;
}

static int mlxReadEeChunked(uint16_t *out) {
  for (uint16_t offset = 0; offset < MLX_EE_WORDS; offset += MLX_EE_CHUNK_WORDS) {
    uint16_t n = MLX_EE_CHUNK_WORDS;
    if ((uint16_t)(offset + n) > MLX_EE_WORDS) {
      n = (uint16_t)(MLX_EE_WORDS - offset);
    }
    if (mlxReadWords((uint16_t)(MLX_EE_START + offset), n, out + offset) != 0) {
      return -1;
    }
    delay(2);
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

static int8_t s8(uint8_t v) { return (int8_t)v; }
static int16_t s16(uint16_t v) { return (int16_t)v; }

static float safeFloat(float v, float fallback) {
  return isfinite(v) ? v : fallback;
}

static bool mlxExtractCal(const uint16_t *ee, MlxCal *c) {
  int16_t kvdd = (int16_t)(ee[51] & 0xFF00U) >> 8;
  c->kVdd = safeFloat((float)kvdd * 32.0f, 0.0f);

  int16_t vdd25Raw = (int16_t)(ee[52] & 0x00FFU);
  c->vdd25 = safeFloat(((float)vdd25Raw - 256.0f) - 8192.0f, -8192.0f);

  float kvPTATRaw = (float)((int16_t)(ee[50] & 0xFC00U) >> 10);
  if (kvPTATRaw > 31.0f) kvPTATRaw -= 64.0f;
  c->kvPTAT = safeFloat(kvPTATRaw / 4096.0f, 0.0f);

  float ktPTATRaw = (float)(ee[50] & 0x03FFU);
  if (ktPTATRaw > 511.0f) ktPTATRaw -= 1024.0f;
  c->ktPTAT = safeFloat(ktPTATRaw / 8.0f, 20.0f);
  if (fabsf(c->ktPTAT) < 0.001f) c->ktPTAT = 20.0f;

  c->vPTAT25 = safeFloat((float)s16(ee[49]), 1000.0f);

  float alphaPTATRaw = (float)((ee[16] & 0xF000U) >> 12);
  c->alphaPTAT = safeFloat(alphaPTATRaw / 4.0f + 8.0f, 8.0f);

  c->gainEE = safeFloat((float)s16(ee[48]), 6500.0f);
  if (fabsf(c->gainEE) < 1.0f) c->gainEE = 6500.0f;

  int16_t tgcRaw = (int16_t)(ee[60] & 0x03FFU);
  if (tgcRaw > 511) tgcRaw -= 1024;
  c->tGC = safeFloat((float)tgcRaw / 32.0f, 0.0f);

  int16_t ksTaRaw = (int16_t)((ee[60] & 0xFC00U) >> 10);
  if (ksTaRaw > 31) ksTaRaw -= 64;
  c->ksTa = safeFloat((float)ksTaRaw / 8192.0f, 0.0f);

  c->alphaScale = safeFloat(powf(2.0f, (float)((ee[32] & 0xF000U) >> 12) + 30.0f),
                            1.07374182e9f);
  float alphaRef = safeFloat(
      (float)ee[33] / powf(2.0f, (float)((ee[32] & 0x0F00U) >> 8)), 1.0f);

  int16_t occRowScale = (int16_t)((ee[16] & 0x0F00U) >> 8);
  int16_t occColScale = (int16_t)((ee[16] & 0x00F0U) >> 4);
  int16_t occRemScale = (int16_t)(ee[16] & 0x000FU);
  int16_t occRef = s16(ee[17]);

  int16_t ktaScale1 = (int16_t)((ee[56] & 0x00F0U) >> 4) + 8;
  int16_t ktaScale2 = (int16_t)(ee[56] & 0x000FU);
  int16_t kvScale = (int16_t)((ee[56] & 0x0F00U) >> 8);
  uint16_t alphaScale2 = (ee[32] & 0x00F0U) >> 4;

  for (int row = 0; row < 24; ++row) {
    uint16_t rowOffReg = ee[18 + (row / 4)];
    int16_t rowOff = (int16_t)((rowOffReg >> ((row % 4) * 4)) & 0x000FU);
    if (rowOff > 7) rowOff -= 16;

    uint16_t rowKtaReg = ee[24 + (row / 2)];
    int16_t rowKta = (int16_t)((rowKtaReg >> ((row % 2) * 8)) & 0x00FFU);
    if (rowKta > 127) rowKta -= 256;

    for (int col = 0; col < 32; ++col) {
      int idx = row * 32 + col;

      uint16_t colOffReg = ee[34 + (col / 4)];
      int16_t colOff = (int16_t)((colOffReg >> ((col % 4) * 4)) & 0x000FU);
      if (colOff > 7) colOff -= 16;

      uint16_t pixEe = ee[64 + idx];
      int16_t pixOff = (int16_t)((pixEe & 0xFC00U) >> 10);
      if (pixOff > 31) pixOff -= 64;

      float off = (float)occRef +
                  (float)rowOff * powf(2.0f, (float)occRowScale) +
                  (float)colOff * powf(2.0f, (float)occColScale) +
                  (float)pixOff * powf(2.0f, (float)occRemScale);
      c->offset[idx] = isfinite(off) ? (int16_t)off : 0;

      int16_t pixKta = (int16_t)((pixEe & 0x000EU) >> 1);
      if (pixKta > 3) pixKta -= 8;
      float ktaVal = ((float)rowKta * powf(2.0f, (float)ktaScale1) +
                      (float)pixKta * powf(2.0f, (float)ktaScale2)) /
                     powf(2.0f, (float)ktaScale2);
      if (!isfinite(ktaVal)) ktaVal = 0.0f;
      if (ktaVal > 127.0f) ktaVal = 127.0f;
      if (ktaVal < -128.0f) ktaVal = -128.0f;
      c->kta[idx] = (int8_t)ktaVal;

      int16_t kvRow = (int16_t)((ee[52] & 0xF000U) >> 12);
      if (kvRow > 7) kvRow -= 16;
      int16_t kvCol = (int16_t)((ee[52] & 0x0F00U) >> 8);
      if (kvCol > 7) kvCol -= 16;
      int16_t kvAvg = ((row % 2 == 0) ? kvRow : 0) + ((col % 2 == 0) ? kvCol : 0);
      float kvVal = (float)kvAvg / powf(2.0f, (float)kvScale);
      if (!isfinite(kvVal)) kvVal = 0.0f;
      if (kvVal > 127.0f) kvVal = 127.0f;
      if (kvVal < -128.0f) kvVal = -128.0f;
      c->kv[idx] = (int8_t)kvVal;

      uint16_t pixAlpha = (pixEe & 0x03F0U) >> 4;
      float aVal = (alphaRef + (float)pixAlpha * powf(2.0f, (float)alphaScale2)) /
                   c->alphaScale;
      c->alpha[idx] = (isfinite(aVal) && aVal > 1e-12f) ? aVal : 1e-6f;
    }
  }

  c->ct[0] = -40.0f;
  c->ct[1] = 0.0f;
  c->ct[2] = 72.0f;
  c->ct[3] = 300.0f;

  int16_t ksTo2Raw = s8((uint8_t)(ee[61] & 0x00FFU));
  float ksToScale = powf(2.0f, (float)((ee[63] & 0x000FU) + 8));
  if (!isfinite(ksToScale) || ksToScale < 1.0f) ksToScale = 65536.0f;
  c->ksTo[0] = safeFloat((float)s8((uint8_t)(ee[61] >> 8)) / ksToScale, 0.0f);
  c->ksTo[1] = safeFloat((float)ksTo2Raw / ksToScale, 0.0f);
  c->ksTo[2] = safeFloat((float)s8((uint8_t)(ee[62] & 0x00FFU)) / ksToScale, 0.0f);
  c->ksTo[3] = safeFloat((float)s8((uint8_t)(ee[62] >> 8)) / ksToScale, 0.0f);

  c->valid = true;
  return true;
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

static bool mlxWaitAndReadSubpage(uint8_t *outSubpage) {
  static uint8_t lastSubpage = 0;
  uint16_t status = 0;
  bool gotReady = false;

  for (int attempt = 0; attempt < 120; ++attempt) {
    if (mlxReadWords(MLX_STATUS_REG, 1, &status) == 0) {
      if (status != 0xFFFFU && (status & MLX_CTRL1_DATA_READY)) {
        gotReady = true;
        break;
      }
    }
    delay(5);
  }

  if (gotReady) {
    *outSubpage = (uint8_t)(status & MLX_CTRL1_SUBPAGE);
    uint16_t cleared = (uint16_t)((status & ~MLX_CTRL1_DATA_READY) | (*outSubpage & 0x1U));
    mlxWriteWord(MLX_STATUS_REG, cleared);
  } else {
    // Fallback: alternate subpage and read RAM anyway so display doesn't stall on yellow
    lastSubpage ^= 1U;
    *outSubpage = lastSubpage;
  }

  if (mlxReadWordsChunked(MLX_FRAME_START, MLX_FRAME_WORDS, rawFrame) != 0) {
    return false;
  }
  if (mlxReadWordsChunked(MLX_AUX_START, MLX_AUX_WORDS, auxData) != 0) {
    return false;
  }
  return true;
}

static float medianOf768(const float *arr) {
  float sample[96];
  for (int i = 0; i < 96; ++i) {
    float v = arr[i * 8];
    sample[i] = isfinite(v) ? v : 25.0f;
  }
  for (int i = 0; i < 96; ++i) {
    for (int j = i + 1; j < 96; ++j) {
      if (sample[j] < sample[i]) {
        float tmp = sample[i];
        sample[i] = sample[j];
        sample[j] = tmp;
      }
    }
  }
  return sample[48];
}

static void mlxComputeTo(uint8_t subpage, float emissivity) {
  float vdd = ((float)s16(auxData[32]) - mlxCal.vdd25) / 1.0f;
  if (fabsf(mlxCal.kVdd) > 0.001f) {
    vdd = ((float)s16(auxData[32]) * mlxCal.kVdd + mlxCal.vdd25) / mlxCal.kVdd;
  }
  float dV = safeFloat(vdd / 100.0f, 0.0f);

  float ptat = (float)s16(auxData[26]);
  float denom = ptat * mlxCal.alphaPTAT + (float)s16(auxData[0]);
  float ptatArt = (fabsf(denom) > 1e-6f)
                      ? safeFloat((ptat / denom) * powf(2.0f, 18.0f), 1000.0f)
                      : 1000.0f;
  float ta = safeFloat(
      ((ptatArt / (1.0f + mlxCal.kvPTAT * dV) - mlxCal.vPTAT25) / mlxCal.ktPTAT) +
          25.0f,
      25.0f);
  float tr = ta - 8.0f;

  float aux0 = (float)s16(auxData[0]);
  float gain = (fabsf(aux0) > 1.0f) ? safeFloat(mlxCal.gainEE / aux0, 1.0f) : 1.0f;
  if (gain <= 0.0f) gain = 1.0f;

  float tak4 = powf(ta + 273.15f, 4.0f);
  float trk4 = powf(tr + 273.15f, 4.0f);
  float taTr = trk4 - (trk4 - tak4) / emissivity;

  for (int row = 0; row < 24; ++row) {
    for (int col = 0; col < 32; ++col) {
      int idx = row * 32 + col;
      uint8_t pixSubpage = (uint8_t)(((row % 2) * 2) + (col % 2));
      if ((pixSubpage & 0x01U) != subpage) {
        continue;
      }

      float ir = (float)s16(rawFrame[idx]) * gain;
      float vComp = ir - (float)mlxCal.offset[idx] *
                           (1.0f + mlxCal.kta[idx] * (ta - 25.0f) / 1024.0f) *
                           (1.0f + mlxCal.kv[idx] * dV / 1024.0f);
      float alphaComp = mlxCal.alpha[idx] *
                        (1.0f + mlxCal.ksTa * (ta - 25.0f));
      if (!isfinite(alphaComp) || alphaComp < 1e-12f) alphaComp = 1e-12f;

      float rad = vComp / (alphaComp * emissivity) + taTr;
      if (rad > 0.0f) {
        float toK = sqrtf(sqrtf(rad)) - 273.15f;
        if (isfinite(toK) && toK > -50.0f && toK < 400.0f) {
          toGrid[idx] = toK;
        }
      }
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
  setWindow(0, 0, 239, 319);
  GPIOA->BSRR = (1U << 2);
  GPIOB->ODR  = color;
  for (uint32_t i = 0; i < 240UL * 320UL; ++i) {
    GPIOC->BRR  = (1U << 15);
    GPIOC->BSRR = (1U << 15);
  }
}

static void fillRect(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h, uint16_t color) {
  restoreLcdBusPins();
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

  digitalWrite(LCD_CS, LOW);
  writeCmd(0x11); delay(120);
  writeCmd(0x36); writeData(0x00);
  writeCmd(0x3A); writeData(0x55);
  writeCmd(0x29); delay(20);

  delay(100);

  if (!i2cProbeMlx33()) {
    fillScreen(0xF800); // Red = no ACK at 0x33
    return;
  }

  fillScreen(0x07E0); // Green = 0x33 ACKed

  static uint16_t eeBuf[MLX_EE_WORDS];
  if (mlxReadEeChunked(eeBuf) != 0 || !mlxExtractCal(eeBuf, &mlxCal)) {
    fillScreen(0x001F); // Blue = chunked EEPROM read failed
    return;
  }

  uint16_t ctrl1 = 0;
  if (mlxReadWords(MLX_CTRL1_REG, 1, &ctrl1) == 0) {
    // Clear sleep bit (bit 12), set 4 Hz refresh rate (bits 9:7 = 0b011)
    ctrl1 = (uint16_t)((ctrl1 & ~(1U << 12)) & ~(0x7U << 7));
    ctrl1 = (uint16_t)(ctrl1 | (0x3U << 7));
    if (mlxWriteWord(MLX_CTRL1_REG, ctrl1) != 0) {
      delay(5);
      mlxWriteWord(MLX_CTRL1_REG, ctrl1);
    }
  }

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
    delay(20);
    return;
  }

  mlxComputeTo(subpage, 0.95f);

  float med = medianOf768(toGrid);
  float minT = med - 2.0f;
  float maxT = med + 6.0f;
  float span = maxT - minT;
  if (span < 2.0f) {
    span = 2.0f;
  }

  const uint16_t cellW = 7U;
  const uint16_t cellH = 13U;
  const uint16_t offsetX = 8U;
  const uint16_t offsetY = 4U;

  restoreLcdBusPins();
  digitalWrite(LCD_CS, LOW);
  for (uint16_t row = 0; row < 24U; ++row) {
    for (uint16_t col = 0; col < 32U; ++col) {
      float t = toGrid[row * 32U + col];
      if (!isfinite(t)) {
        t = med;
      }
      float norm = (t - minT) / span;
      if (norm < 0.0f) norm = 0.0f;
      if (norm > 1.0f) norm = 1.0f;
      uint16_t color = heatToRgb565((uint8_t)(norm * 255.0f));
      fillRect(offsetX + col * cellW, offsetY + row * cellH, cellW, cellH, color);
    }
  }
}