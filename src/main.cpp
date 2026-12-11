#include <Arduino.h>

#define LCD_CS   PA3
#define LCD_RS   PA2
#define LCD_WR   PC15
#define LCD_RD   PC14
#define LCD_RST  PC13
#define LCD_BL   PA8

static inline void writeBus(uint16_t val) {
  GPIOB->ODR  = val;
  GPIOC->BRR  = (1U << 15); // WR LOW
  GPIOC->BSRR = (1U << 15); // WR HIGH
}

static void writeCmd(uint8_t cmd) {
  GPIOA->BRR = (1U << 2);   // RS LOW (command)
  writeBus(cmd);
}

static void writeData(uint16_t data) {
  GPIOA->BSRR = (1U << 2);  // RS HIGH (data)
  writeBus(data);
}

static void setWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
  writeCmd(0x2A);
  writeData(x0 >> 8);
  writeData(x0 & 0xFF);
  writeData(x1 >> 8);
  writeData(x1 & 0xFF);

  writeCmd(0x2B);
  writeData(y0 >> 8);
  writeData(y0 & 0xFF);
  writeData(y1 >> 8);
  writeData(y1 & 0xFF);

  writeCmd(0x2C);
}

static void fillScreen(uint16_t color) {
  setWindow(0, 0, 239, 319);
  GPIOA->BSRR = (1U << 2); // RS HIGH (data)
  GPIOB->ODR  = color;
  for (uint32_t i = 0; i < 240UL * 320UL; ++i) {
    GPIOC->BRR  = (1U << 15);
    GPIOC->BSRR = (1U << 15);
  }
}

void setup() {
  // Keep SWD (PA13/PA14) active while freeing PB3, PB4, PA15
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_SWJ_NOJTAG();

  pinMode(LCD_CS, OUTPUT);  digitalWrite(LCD_CS, HIGH);
  pinMode(LCD_RS, OUTPUT);  digitalWrite(LCD_RS, HIGH);
  pinMode(LCD_WR, OUTPUT);  digitalWrite(LCD_WR, HIGH);
  pinMode(LCD_RD, OUTPUT);  digitalWrite(LCD_RD, HIGH);
  pinMode(LCD_RST, OUTPUT); digitalWrite(LCD_RST, HIGH);
  pinMode(LCD_BL, OUTPUT);  digitalWrite(LCD_BL, HIGH);

  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIOB->CRL = 0x33333333;
  GPIOB->CRH = 0x33333333;

  digitalWrite(LCD_RST, LOW);  delay(50);
  digitalWrite(LCD_RST, HIGH); delay(120);

  digitalWrite(LCD_CS, LOW);
  writeCmd(0x11); delay(120);      // Sleep Out
  writeCmd(0x36); writeData(0x00); // MADCTL
  writeCmd(0x3A); writeData(0x55); // 16-bit RGB565
  writeCmd(0x29); delay(20);       // Display ON
}

void loop() {
  fillScreen(0xF800); delay(1000); // Red
  fillScreen(0x07E0); delay(1000); // Green
  fillScreen(0x001F); delay(1000); // Blue
  fillScreen(0xFFFF); delay(1000); // White
}