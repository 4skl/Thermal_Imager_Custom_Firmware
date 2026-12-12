#pragma once
#include <Arduino.h>
#include <stdint.h>
#include <string.h>

extern void flashRead(uint32_t addr, uint8_t *buf, uint32_t len);
extern bool imageSlotIsUsed(uint16_t slot);
extern void imageSlotMarkDeleted(uint16_t slot);

#define MSC_IMG_DATA_OFFSET  65536UL
#define MSC_IMG_SLOT_SIZE    233472UL
#define MSC_BMP_FILE_SIZE    (54UL + 320UL * 240UL * 3UL)
#define MSC_MAX_IMAGES       71U

#define MSC_SECTOR_SIZE       512U
#define MSC_TOTAL_SECTORS     36864UL
#define MSC_SEC_PER_CLUS      4U
#define MSC_FAT_SECTORS       36U
#define MSC_FAT1_LBA          1UL
#define MSC_FAT2_LBA          (MSC_FAT1_LBA + MSC_FAT_SECTORS)
#define MSC_ROOT_LBA          (MSC_FAT2_LBA + MSC_FAT_SECTORS)
#define MSC_ROOT_SECTORS      32UL
#define MSC_DATA_LBA          (MSC_ROOT_LBA + MSC_ROOT_SECTORS)
#define MSC_CLUS_PER_SLOT     114U
#define MSC_CLUS_PER_FILE     113U
#define MSC_SECTORS_PER_SLOT  456U
#define MSC_FAT_DATE          0x5C21U
#define MSC_FAT_TIME          0x6000U

enum UsbRunMode : uint8_t { USB_OFF = 0, USB_MSC = 1, USB_CDC = 2 };

#ifdef MSC_DP_PULLUP_PIN
  #ifndef MSC_DP_PULLUP_ON_LEVEL
    #define MSC_DP_PULLUP_ON_LEVEL HIGH
  #endif
  static inline void usbPullup(bool on) {
    pinMode(MSC_DP_PULLUP_PIN, OUTPUT);
    digitalWrite(MSC_DP_PULLUP_PIN, on ? MSC_DP_PULLUP_ON_LEVEL : (MSC_DP_PULLUP_ON_LEVEL ? LOW : HIGH));
  }
#else
  static inline void usbPullup(bool on) {
    if (on) { pinMode(PA11, INPUT); pinMode(PA12, INPUT); }
    else    { pinMode(PA12, OUTPUT); digitalWrite(PA12, LOW); }
  }
#endif

static PCD_HandleTypeDef hpcd;
static volatile UsbRunMode usbRunMode = USB_OFF;
static volatile uint8_t usbConfig = 0;
static volatile bool cdcTxBusy = false;
static volatile bool mscNeedSector = false;

static const uint8_t *ep0TxPtr = nullptr;
static uint16_t ep0TxRem = 0;

enum BotState : uint8_t { BOT_IDLE, BOT_DATA_IN, BOT_DATA_OUT, BOT_CSW, BOT_STALLED, BOT_FATAL };
static volatile BotState botState = BOT_IDLE;

static uint8_t ep1OutBuf[64], ep1InBuf[64], sectorBuf[MSC_SECTOR_SIZE], cswBuf[16], ep0Buf[8];
static uint32_t cbwTag = 0, cbwDataLen = 0, sentBytes = 0;
static bool cbwDirIn = true, readActive = false, writeActive = false;
static uint32_t curLba = 0, remBlocks = 0, writeOffset = 0;
static uint8_t stalledEp = 0, senseKey = 0, senseAsc = 0, senseAscq = 0;
static uint8_t cdcLineCoding[7] = {0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08}; // 115200 8N1

static inline void uPut16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static inline void uPut32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static inline void uPut32BE(uint8_t *p, uint32_t v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; }
static inline uint32_t uGet32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static inline uint32_t uGet32BE(const uint8_t *p) { return ((uint32_t)p[0]<<24) | ((uint32_t)p[1]<<16) | ((uint32_t)p[2]<<8) | p[3]; }

// --- Descriptors ---
static const uint8_t mscDevDesc[18] = {
  18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x83, 0x04, 0x20, 0x57, 0x00, 0x01, 1, 2, 3, 1
};
static const uint8_t mscCfgDesc[32] = {
  9, 2, 32, 0, 1, 1, 0, 0x80, 50,
  9, 4, 0, 0, 2, 0x08, 0x06, 0x50, 0,
  7, 5, 0x81, 0x02, 64, 0, 0,
  7, 5, 0x01, 0x02, 64, 0, 0
};
static const uint8_t cdcDevDesc[18] = {
  18, 1, 0x00, 0x02, 0x02, 0, 0, 64, 0x83, 0x04, 0x40, 0x57, 0x00, 0x01, 1, 2, 3, 1
};
static const uint8_t cdcCfgDesc[67] = {
  9, 2, 67, 0, 2, 1, 0, 0x80, 50,
  9, 4, 0, 0, 1, 0x02, 0x02, 0x01, 0,
  5, 0x24, 0x00, 0x10, 0x01,
  5, 0x24, 0x01, 0x00, 0x01,
  4, 0x24, 0x02, 0x02,
  5, 0x24, 0x06, 0x00, 0x01,
  7, 5, 0x82, 0x03, 8, 0, 16,
  9, 4, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
  7, 5, 0x01, 0x02, 64, 0, 0,
  7, 5, 0x81, 0x02, 64, 0, 0
};

static const uint8_t usbStrLang[4]  = {4, 3, 0x09, 0x04};
static const uint8_t usbStrMfg[16]  = {16, 3, 'T',0,'h',0,'e',0,'r',0,'m',0,'a',0,'l',0};
static const uint8_t usbStrProd[18] = {18, 3, 'M',0,'L',0,'X',0,'9',0,'0',0,'6',0,'4',0,'0',0};
static uint8_t usbStrSer[26];

static void usbBuildSerial(void) {
  const volatile uint32_t *uid = (const volatile uint32_t *)0x1FFFF7E8UL;
  uint32_t a = uid[0] + uid[2], b = uid[1];
  static const char hexd[] = "0123456789ABCDEF";
  usbStrSer[0] = sizeof(usbStrSer); usbStrSer[1] = 3;
  for (int i = 0; i < 8; ++i) { usbStrSer[2 + 2*i] = hexd[(a >> (28 - 4*i)) & 0xF]; usbStrSer[3 + 2*i] = 0; }
  for (int i = 0; i < 4; ++i) { usbStrSer[18 + 2*i] = hexd[(b >> (12 - 4*i)) & 0xF]; usbStrSer[19 + 2*i] = 0; }
}

// --- Virtual FAT16 ---
static void mscBuildSector(uint32_t lba, uint8_t *buf) {
  memset(buf, 0, MSC_SECTOR_SIZE);
  if (lba == 0) {
    buf[0] = 0xEB; buf[1] = 0x3C; buf[2] = 0x90;
    memcpy(&buf[3], "THERMAL ", 8);
    uPut16(&buf[11], MSC_SECTOR_SIZE); buf[13] = MSC_SEC_PER_CLUS;
    uPut16(&buf[14], 1); buf[16] = 2; uPut16(&buf[17], 512);
    uPut16(&buf[19], (uint16_t)MSC_TOTAL_SECTORS); buf[21] = 0xF8;
    uPut16(&buf[22], MSC_FAT_SECTORS); uPut16(&buf[24], 63); uPut16(&buf[26], 255);
    buf[36] = 0x80; buf[38] = 0x29; uPut32(&buf[39], 0x4C4D5854UL);
    memcpy(&buf[43], "THERMALCAM ", 11); memcpy(&buf[54], "FAT16   ", 8);
    buf[510] = 0x55; buf[511] = 0xAA;
  } else if (lba < MSC_ROOT_LBA) {
    uint32_t base = ((lba - MSC_FAT1_LBA) % MSC_FAT_SECTORS) * 256U;
    for (uint32_t i = 0; i < 256U; ++i) {
      uint32_t c = base + i; uint16_t v = 0;
      if (c == 0) v = 0xFFF8;
      else if (c == 1) v = 0xFFFF;
      else {
        uint32_t slot = (c - 2U) / MSC_CLUS_PER_SLOT, w = (c - 2U) % MSC_CLUS_PER_SLOT;
        if (slot < MSC_MAX_IMAGES && imageSlotIsUsed((uint16_t)slot)) {
          if (w + 1U < MSC_CLUS_PER_FILE) v = (uint16_t)(c + 1U);
          else if (w + 1U == MSC_CLUS_PER_FILE) v = 0xFFFF;
        }
      }
      uPut16(&buf[i * 2U], v);
    }
  } else if (lba < MSC_DATA_LBA) {
    uint32_t baseEntry = (lba - MSC_ROOT_LBA) * 16U;
    for (uint32_t i = 0; i < 16U; ++i) {
      uint32_t e = baseEntry + i; uint8_t *p = &buf[i * 32U];
      if (e == 0) { memcpy(p, "THERMALCAM ", 11); p[11] = 0x08; uPut16(&p[22], MSC_FAT_TIME); uPut16(&p[24], MSC_FAT_DATE); continue; }
      uint32_t idx = e - 1U;
      if (idx >= MSC_MAX_IMAGES) break;
      if (!imageSlotIsUsed((uint16_t)idx)) { p[0] = 0xE5; continue; }
      p[0]='I'; p[1]='M'; p[2]='G'; p[3]='_';
      p[4]='0'+(idx/100U)%10U; p[5]='0'+(idx/10U)%10U; p[6]='0'+(idx%10U);
      p[7]=' '; p[8]='B'; p[9]='M'; p[10]='P'; p[11]=0x20;
      uPut16(&p[14], MSC_FAT_TIME); uPut16(&p[16], MSC_FAT_DATE); uPut16(&p[18], MSC_FAT_DATE);
      uPut16(&p[22], MSC_FAT_TIME); uPut16(&p[24], MSC_FAT_DATE);
      uPut16(&p[26], (uint16_t)(2U + idx * MSC_CLUS_PER_SLOT));
      uPut32(&p[28], MSC_BMP_FILE_SIZE);
    }
  } else {
    uint32_t rel = lba - MSC_DATA_LBA, slot = rel / MSC_SECTORS_PER_SLOT, off = (rel % MSC_SECTORS_PER_SLOT) * MSC_SECTOR_SIZE;
    if (slot < MSC_MAX_IMAGES && imageSlotIsUsed((uint16_t)slot) && off < MSC_BMP_FILE_SIZE) {
      uint32_t n = MSC_BMP_FILE_SIZE - off;
      if (n > MSC_SECTOR_SIZE) n = MSC_SECTOR_SIZE;
      flashRead(MSC_IMG_DATA_OFFSET + slot * MSC_IMG_SLOT_SIZE + off, buf, n);
    }
  }
}

static void mscProcessWriteSector(uint32_t lba, const uint8_t *buf) {
  if (lba >= MSC_ROOT_LBA && lba < MSC_DATA_LBA) {
    uint32_t baseEntry = (lba - MSC_ROOT_LBA) * 16U;
    for (uint32_t i = 0; i < 16U; ++i) {
      uint32_t e = baseEntry + i;
      if (e == 0) continue;
      uint32_t idx = e - 1U;
      if (idx >= MSC_MAX_IMAGES) break;
      const uint8_t *p = &buf[i * 32U];
      if (imageSlotIsUsed((uint16_t)idx) && (p[0] == 0xE5 || p[0] == 0x00)) imageSlotMarkDeleted((uint16_t)idx);
    }
  }
}

// --- EP0 / BOT helpers ---
static void ep0SendNext(void) {
  uint16_t chunk = (ep0TxRem > 64U) ? 64U : ep0TxRem;
  HAL_PCD_EP_Transmit(&hpcd, 0x80, (uint8_t *)ep0TxPtr, chunk);
  ep0TxPtr += chunk;
  ep0TxRem -= chunk;
}
static inline void ep0Send(const uint8_t *p, uint16_t len, uint16_t wLen) {
  if (len > wLen) len = wLen;
  ep0TxPtr = p;
  ep0TxRem = len;
  ep0SendNext();
}
static inline void ep0Ack(void)   { ep0TxRem = 0; HAL_PCD_EP_Transmit(&hpcd, 0x80, nullptr, 0); }
static inline void ep0Stall(void) { ep0TxRem = 0; HAL_PCD_EP_SetStall(&hpcd, 0x80); }

static void mscSendCsw(uint8_t status) {
  uint32_t res = (sentBytes < cbwDataLen) ? (cbwDataLen - sentBytes) : 0;
  cswBuf[0]='U'; cswBuf[1]='S'; cswBuf[2]='B'; cswBuf[3]='S';
  uPut32(&cswBuf[4], cbwTag); uPut32(&cswBuf[8], res); cswBuf[12] = status;
  botState = BOT_CSW;
  HAL_PCD_EP_Transmit(&hpcd, 0x81, cswBuf, 13);
}
static void mscFail(uint8_t key, uint8_t asc, uint8_t ascq) {
  senseKey = key; senseAsc = asc; senseAscq = ascq;
  sentBytes = 0; readActive = writeActive = false; mscNeedSector = false;
  if (cbwDataLen == 0) { mscSendCsw(1); return; }
  stalledEp = cbwDirIn ? 0x81 : 0x01; botState = BOT_STALLED;
  HAL_PCD_EP_SetStall(&hpcd, stalledEp);
}
static void mscSendData(const uint8_t *src, uint32_t n, uint32_t alloc) {
  if (n > alloc) n = alloc;
  if (n > cbwDataLen) n = cbwDataLen;
  if (!cbwDirIn || cbwDataLen == 0 || n == 0) { sentBytes = 0; mscSendCsw(2); return; }
  memcpy(ep1InBuf, src, n); sentBytes = n; readActive = false; botState = BOT_DATA_IN;
  HAL_PCD_EP_Transmit(&hpcd, 0x81, ep1InBuf, n);
}
static void mscHandleCbw(const uint8_t *cbw, uint32_t len) {
  if (len != 31 || memcmp(cbw, "USBC", 4) != 0) {
    botState = BOT_FATAL;
    HAL_PCD_EP_SetStall(&hpcd, 0x81);
    HAL_PCD_EP_SetStall(&hpcd, 0x01);
    return;
  }
  cbwTag = uGet32(&cbw[4]); cbwDataLen = uGet32(&cbw[8]); cbwDirIn = (cbw[12] & 0x80) != 0;
  const uint8_t *cb = &cbw[15];
  sentBytes = 0; readActive = writeActive = false; mscNeedSector = false;
  if ((cbw[13] & 0x0F) != 0) { mscFail(5, 0x25, 0); return; }
  switch (cb[0]) {
    case 0x00: case 0x1B: case 0x1E: case 0x2F: case 0x35: case 0x04: mscSendCsw(0); break;
    case 0x12: {
      static const uint8_t inq[36] = {0,0x80,2,2,31,0,0,0,'T','h','e','r','m','a','l',' ','M','L','X','9','0','6','4','0',' ','C','a','m',' ',' ',' ',' ','1','.','0','0'};
      mscSendData(inq, 36, cb[4]); break;
    }
    case 0x03: {
      uint8_t sd[18] = {0x70,0,senseKey,0,0,0,0,10,0,0,0,0,senseAsc,senseAscq,0,0,0,0};
      senseKey = senseAsc = senseAscq = 0; mscSendData(sd, 18, cb[4]); break;
    }
    case 0x25: { uint8_t rc[8]; uPut32BE(&rc[0], MSC_TOTAL_SECTORS - 1UL); uPut32BE(&rc[4], MSC_SECTOR_SIZE); mscSendData(rc, 8, 8); break; }
    case 0x23: { uint8_t rf[12] = {0,0,0,8,0,0,0,0,2,0,2,0}; uPut32BE(&rf[4], MSC_TOTAL_SECTORS); mscSendData(rf, 12, 12); break; }
    case 0x1A: { static const uint8_t ms[4] = {3,0,0,0}; mscSendData(ms, 4, cb[4]); break; }
    case 0x5A: { static const uint8_t ms[8] = {0,6,0,0,0,0,0,0}; mscSendData(ms, 8, ((uint32_t)cb[7]<<8)|cb[8]); break; }
    case 0x28: case 0xA8: {
      uint32_t lba = uGet32BE(&cb[2]), blks = (cb[0]==0x28) ? (((uint32_t)cb[7]<<8)|cb[8]) : uGet32BE(&cb[6]);
      if (blks == 0) { mscSendCsw(0); break; }
      if (lba >= MSC_TOTAL_SECTORS || blks > MSC_TOTAL_SECTORS - lba) { mscFail(5, 0x21, 0); break; }
      curLba = lba; remBlocks = blks; readActive = true; botState = BOT_DATA_IN;
      mscNeedSector = true;
      break;
    }
    case 0x2A: case 0xAA: {
      uint32_t lba = uGet32BE(&cb[2]), blks = (cb[0]==0x2A) ? (((uint32_t)cb[7]<<8)|cb[8]) : uGet32BE(&cb[6]);
      if (blks == 0) { mscSendCsw(0); break; }
      curLba = lba; remBlocks = blks; writeOffset = 0; writeActive = true; botState = BOT_DATA_OUT;
      HAL_PCD_EP_Receive(&hpcd, 0x01, ep1OutBuf, 64); break;
    }
    default: mscFail(5, 0x20, 0); break;
  }
}

// --- HAL PCD Callbacks ---
extern "C" void HAL_PCD_ResetCallback(PCD_HandleTypeDef *p) {
  usbConfig = 0; botState = BOT_IDLE; cdcTxBusy = false; ep0TxRem = 0; mscNeedSector = false;
  HAL_PCD_EP_Open(p, 0x00, 64, EP_TYPE_CTRL);
  HAL_PCD_EP_Open(p, 0x80, 64, EP_TYPE_CTRL);
}

extern "C" void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *p) {
  const uint8_t *s = (const uint8_t *)p->Setup;
  uint8_t bmReq = s[0], bReq = s[1];
  uint16_t wVal = s[2] | (s[3] << 8), wIdx = s[4] | (s[5] << 8), wLen = s[6] | (s[7] << 8);

  if ((bmReq & 0x60) == 0x20) {
    if (usbRunMode == USB_MSC) {
      if (bmReq == 0xA1 && bReq == 0xFE) { ep0Buf[0] = 0; ep0Send(ep0Buf, 1, wLen); }
      else if (bmReq == 0x21 && bReq == 0xFF) {
        botState = BOT_IDLE; readActive = false; mscNeedSector = false;
        HAL_PCD_EP_ClrStall(p, 0x81); HAL_PCD_EP_ClrStall(p, 0x01);
        HAL_PCD_EP_Receive(p, 0x01, ep1OutBuf, 64);
        ep0Ack();
      } else ep0Stall();
    } else if (usbRunMode == USB_CDC) {
      if (bReq == 0x21) ep0Send(cdcLineCoding, 7, wLen);
      else if (bReq == 0x20) { HAL_PCD_EP_Receive(p, 0x00, cdcLineCoding, 7); ep0Ack(); }
      else ep0Ack();
    }
    return;
  }
  if ((bmReq & 0x60) != 0x00) { ep0Stall(); return; }

  switch (bReq) {
    case 0x00: ep0Buf[0] = 0; ep0Buf[1] = 0; ep0Send(ep0Buf, 2, wLen); break;
    case 0x01:
      if ((bmReq & 0x1F) == 2 && wVal == 0 && usbRunMode == USB_MSC && botState != BOT_FATAL) {
        HAL_PCD_EP_ClrStall(p, (uint8_t)wIdx);
        if (botState == BOT_STALLED && (uint8_t)wIdx == stalledEp) mscSendCsw(1);
        else if (botState == BOT_IDLE && (uint8_t)wIdx == 0x01) HAL_PCD_EP_Receive(p, 0x01, ep1OutBuf, 64);
      }
      ep0Ack(); break;
    case 0x03: ep0Ack(); break;
    case 0x05: HAL_PCD_SetAddress(p, (uint8_t)(wVal & 0x7F)); ep0Ack(); break;
    case 0x06: {
      const uint8_t *ptr = nullptr; uint16_t len = 0;
      uint8_t type = wVal >> 8, idx = wVal & 0xFF;
      if (type == 1) { ptr = (usbRunMode == USB_CDC) ? cdcDevDesc : mscDevDesc; len = 18; }
      else if (type == 2 && idx == 0) { ptr = (usbRunMode == USB_CDC) ? cdcCfgDesc : mscCfgDesc; len = (usbRunMode == USB_CDC) ? sizeof(cdcCfgDesc) : sizeof(mscCfgDesc); }
      else if (type == 3) {
        if (idx == 0) { ptr = usbStrLang; len = sizeof(usbStrLang); }
        else if (idx == 1) { ptr = usbStrMfg; len = sizeof(usbStrMfg); }
        else if (idx == 2) { ptr = usbStrProd; len = sizeof(usbStrProd); }
        else if (idx == 3) { ptr = usbStrSer; len = sizeof(usbStrSer); }
      }
      if (ptr) ep0Send(ptr, len, wLen); else ep0Stall();
      break;
    }
    case 0x08: ep0Buf[0] = usbConfig; ep0Send(ep0Buf, 1, wLen); break;
    case 0x09:
      usbConfig = (uint8_t)(wVal & 0xFF);
      if (usbConfig == 1) {
        HAL_PCD_EP_Open(p, 0x81, 64, EP_TYPE_BULK);
        HAL_PCD_EP_Open(p, 0x01, 64, EP_TYPE_BULK);
        if (usbRunMode == USB_CDC) HAL_PCD_EP_Open(p, 0x82, 8, EP_TYPE_INTR);
        botState = BOT_IDLE; readActive = false; cdcTxBusy = false; mscNeedSector = false;
        HAL_PCD_EP_Receive(p, 0x01, ep1OutBuf, 64);
      }
      ep0Ack(); break;
    default: ep0Stall(); break;
  }
}

extern "C" void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *p, uint8_t epnum) {
  if (epnum == 0) {
    if (ep0TxRem > 0) ep0SendNext();
    else HAL_PCD_EP_Receive(p, 0x00, nullptr, 0);
    return;
  }
  if (epnum != 1) return;
  if (usbRunMode == USB_CDC) { cdcTxBusy = false; return; }
  if (botState == BOT_DATA_IN) {
    if (readActive) {
      sentBytes += MSC_SECTOR_SIZE; remBlocks--; curLba++;
      if (remBlocks > 0) { mscNeedSector = true; return; }
      readActive = false;
    }
    mscSendCsw(0);
  } else if (botState == BOT_CSW) {
    botState = BOT_IDLE;
    HAL_PCD_EP_Receive(p, 0x01, ep1OutBuf, 64);
  }
}

extern "C" void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *p, uint8_t epnum) {
  if (epnum != 1) return;
  if (usbRunMode == USB_CDC) { HAL_PCD_EP_Receive(p, 0x01, ep1OutBuf, 64); return; }
  uint32_t rxLen = HAL_PCD_EP_GetRxCount(p, 0x01);
  if (botState == BOT_IDLE) mscHandleCbw(ep1OutBuf, rxLen);
  else if (botState == BOT_DATA_OUT && writeActive) {
    uint32_t space = MSC_SECTOR_SIZE - writeOffset, copyN = (rxLen > space) ? space : rxLen;
    memcpy(sectorBuf + writeOffset, ep1OutBuf, copyN);
    writeOffset += copyN; sentBytes += copyN;
    if (writeOffset >= MSC_SECTOR_SIZE) { mscProcessWriteSector(curLba, sectorBuf); writeOffset = 0; curLba++; remBlocks--; }
    if (remBlocks > 0) HAL_PCD_EP_Receive(p, 0x01, ep1OutBuf, 64);
    else { writeActive = false; mscSendCsw(0); }
  }
}

extern "C" void USB_LP_CAN1_RX0_IRQHandler(void) { HAL_PCD_IRQHandler(&hpcd); }

static bool usbStart(UsbRunMode mode) {
  if (usbRunMode != USB_OFF) return true;
  usbRunMode = mode; usbConfig = 0; botState = BOT_IDLE; cdcTxBusy = false; ep0TxRem = 0; mscNeedSector = false;
  usbBuildSerial();

  uint32_t sys = HAL_RCC_GetSysClockFreq();
  RCC->CFGR &= ~((1UL << 22) | (1UL << 23));
  if (sys == 48000000UL) RCC->CFGR |= (1UL << 22);
  else if (sys != 72000000UL) { usbRunMode = USB_OFF; return false; }

  usbPullup(false);
  delay(150);
  __HAL_RCC_USB_CLK_ENABLE();
  __HAL_RCC_USB_FORCE_RESET(); delayMicroseconds(5); __HAL_RCC_USB_RELEASE_RESET(); delayMicroseconds(5);

  memset(&hpcd, 0, sizeof(hpcd));
  hpcd.Instance = USB;
  hpcd.Init.dev_endpoints = 8;
  hpcd.Init.speed = PCD_SPEED_FULL;
  hpcd.Init.ep0_mps = EP_MPS_64;
  hpcd.Init.phy_itface = PCD_PHY_EMBEDDED;
  if (HAL_PCD_Init(&hpcd) != HAL_OK) { __HAL_RCC_USB_CLK_DISABLE(); usbRunMode = USB_OFF; return false; }

  HAL_PCDEx_PMAConfig(&hpcd, 0x00, PCD_SNG_BUF, 0x040);
  HAL_PCDEx_PMAConfig(&hpcd, 0x80, PCD_SNG_BUF, 0x080);
  HAL_PCDEx_PMAConfig(&hpcd, 0x81, PCD_SNG_BUF, 0x0C0);
  HAL_PCDEx_PMAConfig(&hpcd, 0x01, PCD_SNG_BUF, 0x100);
  HAL_PCDEx_PMAConfig(&hpcd, 0x82, PCD_SNG_BUF, 0x140);

  HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
  HAL_PCD_Start(&hpcd);
  usbPullup(true);
  return true;
}

static void usbStop(void) {
  if (usbRunMode == USB_OFF) return;
  HAL_PCD_Stop(&hpcd);
  HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
  __HAL_RCC_USB_CLK_DISABLE();
  usbPullup(false);
  usbRunMode = USB_OFF;
  usbConfig = 0;
  cdcTxBusy = false;
  ep0TxRem = 0;
  mscNeedSector = false;
}

static void usbMscPoll(void) {
  if (usbRunMode == USB_MSC && mscNeedSector) {
    mscNeedSector = false;
    mscBuildSector(curLba, sectorBuf);
    HAL_PCD_EP_Transmit(&hpcd, 0x81, sectorBuf, MSC_SECTOR_SIZE);
  }
}

static void usbCdcWriteBlocking(const uint8_t *data, uint32_t len) {
  if (usbRunMode != USB_CDC || usbConfig != 1) return;
  while (len > 0) {
    uint32_t chunk = (len > 64U) ? 64U : len;
    uint32_t t0 = millis();
    while (cdcTxBusy && (millis() - t0 < 30U)) {}
    if (cdcTxBusy) return;
    memcpy(ep1InBuf, data, chunk);
    cdcTxBusy = true;
    HAL_PCD_EP_Transmit(&hpcd, 0x81, ep1InBuf, chunk);
    data += chunk; len -= chunk;
  }
}

static void usbCdcSendThermalFrame(const int16_t *tFixed768) {
  static const uint8_t hdr[4] = {0xAA, 0x55, 0x01, 0x00};
  usbCdcWriteBlocking(hdr, 4);
  usbCdcWriteBlocking((const uint8_t *)tFixed768, 768U * 2U);
}