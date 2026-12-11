#pragma once
#include <Arduino.h>
#include <stdint.h>
#include <string.h>

// Callback provided by main.cpp to read raw bytes from XT25F128B
extern void flashRead(uint32_t addr, uint8_t *buf, uint32_t len);

#define MSC_IMG_DATA_OFFSET  65536UL
#define MSC_IMG_SLOT_SIZE    16384UL
#define MSC_BMP_FILE_SIZE    (54UL + 64UL * 48UL * 3UL) // 9270 bytes
#define MSC_TOTAL_SECTORS    32768UL                    // 16 MB virtual FAT16
#define MSC_SECTOR_SIZE      512U

static PCD_HandleTypeDef hpcd;
static uint16_t mscImageCount = 0;
static volatile bool mscActive = false;

// USB Descriptors (FS Device, 1 MSC Interface, Bulk IN 0x81 / Bulk OUT 0x01)
static const uint8_t usbDevDesc[18] = {
  18, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 64,
  0x83, 0x04, 0x20, 0x57, 0x00, 0x01, 0x01, 0x02, 0x03, 0x01
};

static const uint8_t usbCfgDesc[32] = {
  9, 0x02, 32, 0, 1, 1, 0, 0x80, 50,
  9, 0x04, 0, 0, 2, 0x08, 0x06, 0x50, 0,
  7, 0x05, 0x81, 0x02, 64, 0, 0,
  7, 0x05, 0x01, 0x02, 64, 0, 0
};

static const uint8_t usbStrLang[4]  = {4, 0x03, 0x09, 0x04};
static const uint8_t usbStrMfg[16]  = {16, 0x03, 'T',0,'h',0,'e',0,'r',0,'m',0,'a',0,'l',0};
static const uint8_t usbStrProd[18] = {18, 0x03, 'M',0,'L',0,'X',0,'9',0,'0',0,'6',0,'4',0,'0',0};
static const uint8_t usbStrSer[10]  = {10, 0x03, '0',0,'0',0,'0',0,'1',0};

// BOT / SCSI state
enum BotState : uint8_t { BOT_IDLE, BOT_DATA_IN, BOT_DATA_OUT, BOT_CSW };
static volatile BotState botState = BOT_IDLE;
static uint8_t  ep1OutBuf[64];
static uint8_t  ep1InBuf[64];
static uint8_t  sectorBuf[512];
static uint8_t  cswBuf[13];
static uint32_t curLba = 0;
static uint32_t remBlocks = 0;
static uint16_t secOff = 0;
static uint8_t  pendingAddr = 0;
static uint8_t  zeroByte = 0;

// Virtual FAT16 sector generator (LBA 0 = Boot, 1..4 = FAT, 5..36 = Root Dir, 37+ = Images)
static void mscBuildSector(uint32_t lba, uint8_t *buf) {
  memset(buf, 0, 512);
  if (lba == 0) {
    // FAT16 Boot Sector (16 KB clusters = 32 sectors/cluster -> 1 cluster per BMP)
    buf[0] = 0xEB; buf[1] = 0x3C; buf[2] = 0x90;
    memcpy(&buf[3], "THERMAL ", 8);
    buf[11] = 0x00; buf[12] = 0x02; // 512 B/sector
    buf[13] = 32;                   // 32 sectors/cluster (16 KB)
    buf[14] = 1;                    // 1 reserved sector
    buf[16] = 1;                    // 1 FAT
    buf[17] = 0x00; buf[18] = 0x02; // 512 root entries (32 sectors)
    buf[19] = (uint8_t)(MSC_TOTAL_SECTORS & 0xFF);
    buf[20] = (uint8_t)(MSC_TOTAL_SECTORS >> 8);
    buf[21] = 0xF8;
    buf[22] = 4;                    // 4 sectors/FAT
    buf[24] = 32; buf[26] = 2;
    buf[38] = 0x29;
    memcpy(&buf[43], "THERMALCAM ", 11);
    memcpy(&buf[54], "FAT16   ", 8);
    buf[510] = 0x55; buf[511] = 0xAA;
  } else if (lba >= 1 && lba <= 4) {
    uint16_t *fat = (uint16_t *)buf;
    uint32_t baseCluster = (lba - 1) * 256U;
    for (uint32_t i = 0; i < 256U; ++i) {
      uint32_t c = baseCluster + i;
      if (c == 0) fat[i] = 0xFFF8;
      else if (c == 1) fat[i] = 0xFFFF;
      else if (c >= 2 && c < 2U + mscImageCount) fat[i] = 0xFFFF; // 1 cluster = EOF
    }
  } else if (lba >= 5 && lba <= 36) {
    uint32_t baseIdx = (lba - 5) * 16U;
    for (uint32_t i = 0; i < 16U; ++i) {
      uint32_t idx = baseIdx + i;
      if (idx >= mscImageCount) break;
      uint8_t *e = &buf[i * 32U];
      e[0] = 'I'; e[1] = 'M'; e[2] = 'G'; e[3] = '_';
      e[4] = '0' + (idx / 100U) % 10U;
      e[5] = '0' + (idx / 10U) % 10U;
      e[6] = '0' + (idx % 10U);
      e[7] = ' '; e[8] = 'B'; e[9] = 'M'; e[10] = 'P';
      e[11] = 0x01; // Read-only attribute
      uint16_t cluster = (uint16_t)(2U + idx);
      e[26] = (uint8_t)(cluster & 0xFF);
      e[27] = (uint8_t)(cluster >> 8);
      uint32_t fsz = MSC_BMP_FILE_SIZE;
      memcpy(&e[28], &fsz, 4);
    }
  } else {
    uint32_t rel = lba - 37UL;
    uint32_t slot = rel / 32UL;
    uint32_t offInSlot = (rel % 32UL) * 512UL;
    if (slot < mscImageCount) {
      flashRead(MSC_IMG_DATA_OFFSET + slot * MSC_IMG_SLOT_SIZE + offInSlot, buf, 512);
    }
  }
}

static void mscSendCsw(uint32_t tag, uint8_t status) {
  cswBuf[0] = 'U'; cswBuf[1] = 'S'; cswBuf[2] = 'B'; cswBuf[3] = 'S';
  memcpy(&cswBuf[4], &tag, 4);
  memset(&cswBuf[8], 0, 4);
  cswBuf[12] = status;
  botState = BOT_CSW;
  HAL_PCD_EP_Transmit(&hpcd, 0x81, cswBuf, 13);
}

static void mscHandleCbw(const uint8_t *cbw) {
  if (cbw[0] != 'U' || cbw[1] != 'S' || cbw[2] != 'B' || cbw[3] != 'C') return;
  uint32_t tag;
  memcpy(&tag, &cbw[4], 4);
  uint8_t cmd = cbw[15];

  switch (cmd) {
    case 0x00: // TEST UNIT READY
    case 0x1E: // PREVENT ALLOW MEDIUM REMOVAL
      mscSendCsw(tag, 0);
      break;
    case 0x12: { // INQUIRY
      static const uint8_t inq[36] = {
        0x00, 0x80, 0x02, 0x02, 31, 0, 0, 0,
        'T','h','e','r','m','a','l',' ',
        'X','T','2','5','F','1','2','8','B',' ',' ',' ',' ',' ',' ',' ',
        '1','.','0',' '
      };
      memcpy(ep1InBuf, inq, 36);
      memcpy(&cswBuf[4], &tag, 4);
      botState = BOT_DATA_IN;
      remBlocks = 0;
      HAL_PCD_EP_Transmit(&hpcd, 0x81, ep1InBuf, 36);
      break;
    }
    case 0x25: { // READ CAPACITY (10)
      uint32_t lastLba = MSC_TOTAL_SECTORS - 1UL;
      ep1InBuf[0] = lastLba >> 24; ep1InBuf[1] = lastLba >> 16;
      ep1InBuf[2] = lastLba >> 8;  ep1InBuf[3] = lastLba & 0xFF;
      ep1InBuf[4] = 0; ep1InBuf[5] = 0; ep1InBuf[6] = 0x02; ep1InBuf[7] = 0x00;
      memcpy(&cswBuf[4], &tag, 4);
      botState = BOT_DATA_IN;
      remBlocks = 0;
      HAL_PCD_EP_Transmit(&hpcd, 0x81, ep1InBuf, 8);
      break;
    }
    case 0x1A: { // MODE SENSE (6) — report Write Protected (0x80)
      ep1InBuf[0] = 0x03; ep1InBuf[1] = 0x00; ep1InBuf[2] = 0x80; ep1InBuf[3] = 0x00;
      memcpy(&cswBuf[4], &tag, 4);
      botState = BOT_DATA_IN;
      remBlocks = 0;
      HAL_PCD_EP_Transmit(&hpcd, 0x81, ep1InBuf, 4);
      break;
    }
    case 0x03: { // REQUEST SENSE
      memset(ep1InBuf, 0, 18);
      ep1InBuf[0] = 0x70; ep1InBuf[7] = 10;
      memcpy(&cswBuf[4], &tag, 4);
      botState = BOT_DATA_IN;
      remBlocks = 0;
      HAL_PCD_EP_Transmit(&hpcd, 0x81, ep1InBuf, 18);
      break;
    }
    case 0x28: { // READ (10)
      curLba = ((uint32_t)cbw[17] << 24) | ((uint32_t)cbw[18] << 16) |
               ((uint32_t)cbw[19] << 8)  | cbw[20];
      remBlocks = ((uint32_t)cbw[22] << 8) | cbw[23];
      memcpy(&cswBuf[4], &tag, 4);
      if (remBlocks == 0) { mscSendCsw(tag, 0); break; }
      mscBuildSector(curLba, sectorBuf);
      secOff = 64;
      botState = BOT_DATA_IN;
      HAL_PCD_EP_Transmit(&hpcd, 0x81, sectorBuf, 64);
      break;
    }
    default:
      mscSendCsw(tag, 1);
      break;
  }
}

// HAL PCD Callbacks
extern "C" void HAL_PCD_ResetCallback(PCD_HandleTypeDef *p) {
  HAL_PCD_EP_Open(p, 0x00, 64, EP_TYPE_CTRL);
  HAL_PCD_EP_Open(p, 0x80, 64, EP_TYPE_CTRL);
  HAL_PCD_EP_Open(p, 0x81, 64, EP_TYPE_BULK);
  HAL_PCD_EP_Open(p, 0x01, 64, EP_TYPE_BULK);
  botState = BOT_IDLE;
  HAL_PCD_EP_Receive(p, 0x01, ep1OutBuf, 64);
}

extern "C" void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *p) {
  uint8_t *s = (uint8_t *)p->Setup;
  uint8_t bmReq = s[0], bReq = s[1];
  uint16_t wVal = (uint16_t)(s[2] | (s[3] << 8));
  uint16_t wLen = (uint16_t)(s[6] | (s[7] << 8));

  if ((bmReq & 0x60) == 0x20 && bReq == 0xFE) { // MSC GET_MAX_LUN
    zeroByte = 0;
    HAL_PCD_EP_Transmit(p, 0x80, &zeroByte, 1);
    return;
  }
  if ((bmReq & 0x60) == 0x20 && bReq == 0xFF) { // MSC BOT Reset
    botState = BOT_IDLE;
    HAL_PCD_EP_Transmit(p, 0x80, nullptr, 0);
    return;
  }

  switch (bReq) {
    case 0x05: // SET_ADDRESS
      pendingAddr = (uint8_t)(wVal & 0x7F);
      HAL_PCD_EP_Transmit(p, 0x80, nullptr, 0);
      break;
    case 0x06: { // GET_DESCRIPTOR
      const uint8_t *ptr = nullptr;
      uint16_t len = 0;
      uint8_t type = (uint8_t)(wVal >> 8), idx = (uint8_t)(wVal & 0xFF);
      if (type == 1)      { ptr = usbDevDesc; len = sizeof(usbDevDesc); }
      else if (type == 2) { ptr = usbCfgDesc; len = sizeof(usbCfgDesc); }
      else if (type == 3) {
        if (idx == 0)      { ptr = usbStrLang; len = sizeof(usbStrLang); }
        else if (idx == 1) { ptr = usbStrMfg;  len = sizeof(usbStrMfg); }
        else if (idx == 2) { ptr = usbStrProd; len = sizeof(usbStrProd); }
        else               { ptr = usbStrSer;  len = sizeof(usbStrSer); }
      }
      if (ptr) {
        if (len > wLen) len = wLen;
        HAL_PCD_EP_Transmit(p, 0x80, (uint8_t *)ptr, len);
      } else {
        HAL_PCD_EP_SetStall(p, 0x80);
      }
      break;
    }
    case 0x09: // SET_CONFIGURATION
      HAL_PCD_EP_Transmit(p, 0x80, nullptr, 0);
      HAL_PCD_EP_Receive(p, 0x01, ep1OutBuf, 64);
      break;
    default:
      HAL_PCD_EP_Transmit(p, 0x80, nullptr, 0);
      break;
  }
}

extern "C" void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *p, uint8_t epnum) {
  if (epnum == 0) {
    if (pendingAddr) { HAL_PCD_SetAddress(p, pendingAddr); pendingAddr = 0; }
    HAL_PCD_EP_Receive(p, 0x00, nullptr, 0);
    return;
  }
  if (epnum == 1) {
    if (botState == BOT_DATA_IN) {
      if (remBlocks > 0) {
        if (secOff < 512) {
          uint16_t off = secOff;
          secOff += 64;
          HAL_PCD_EP_Transmit(p, 0x81, &sectorBuf[off], 64);
          return;
        }
        remBlocks--;
        curLba++;
        if (remBlocks > 0) {
          mscBuildSector(curLba, sectorBuf);
          secOff = 64;
          HAL_PCD_EP_Transmit(p, 0x81, sectorBuf, 64);
          return;
        }
      }
      uint32_t tag;
      memcpy(&tag, &cswBuf[4], 4);
      mscSendCsw(tag, 0);
    } else if (botState == BOT_CSW) {
      botState = BOT_IDLE;
      HAL_PCD_EP_Receive(p, 0x01, ep1OutBuf, 64);
    }
  }
}

extern "C" void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *p, uint8_t epnum) {
  if (epnum == 1 && botState == BOT_IDLE) {
    mscHandleCbw(ep1OutBuf);
  }
}

extern "C" void USB_LP_CAN1_RX0_IRQHandler(void) {
  HAL_PCD_IRQHandler(&hpcd);
}

static void usbMscStart(uint16_t imageCount) {
  mscImageCount = imageCount;
  // Pulse PA12 (USB_DP) LOW for 50 ms so host re-enumerates
  pinMode(PA12, OUTPUT);
  digitalWrite(PA12, LOW);
  delay(50);
  pinMode(PA12, INPUT);

  RCC->CFGR &= ~RCC_CFGR_USBPRE; // 72 MHz / 1.5 = 48 MHz USB clock
  __HAL_RCC_USB_CLK_ENABLE();
  hpcd.Instance = USB;
  hpcd.Init.dev_endpoints = 8;
  hpcd.Init.speed = PCD_SPEED_FULL;
  hpcd.Init.ep0_mps = EP_MPS_64;
  hpcd.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd.Init.low_power_enable = DISABLE;
  HAL_PCD_Init(&hpcd);

  HAL_PCDEx_PMAConfig(&hpcd, 0x00, PCD_SNG_BUF, 0x40);
  HAL_PCDEx_PMAConfig(&hpcd, 0x80, PCD_SNG_BUF, 0x80);
  HAL_PCDEx_PMAConfig(&hpcd, 0x81, PCD_SNG_BUF, 0xC0);
  HAL_PCDEx_PMAConfig(&hpcd, 0x01, PCD_SNG_BUF, 0x100);

  HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
  HAL_PCD_Start(&hpcd);
  mscActive = true;
}

static void usbMscStop(void) {
  if (!mscActive) return;
  HAL_PCD_Stop(&hpcd);
  HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
  __HAL_RCC_USB_CLK_DISABLE();
  pinMode(PA12, OUTPUT);
  digitalWrite(PA12, LOW); // disconnect from host
  mscActive = false;
}