#pragma once
#include <Arduino.h>
#include <stdint.h>
#include <string.h>

extern bool flashRead(uint32_t addr, uint8_t *buf, uint32_t len);
extern bool imageSlotIsUsed(uint16_t slot);
extern void imageSlotMarkDeleted(uint16_t slot);
extern void renderUiScanline(uint16_t y, uint16_t *line565);
extern void renderUiScanline160(uint16_t y, uint16_t *line565);
extern void uvcStreamFrameBegin(void);
extern void uvcStreamFrameEnd(void);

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

// UVC 1.1 Uncompressed YUY2 (320x240 @ 1 fps or native 160x120 @ 4 fps)
#define UVC_MAX_W        320U
#define UVC_PKT_MAX      162U // 2B header + 160B payload (80 px)
#define UVC_PAYLOAD_MAX  160U

enum UsbRunMode : uint8_t { USB_OFF = 0, USB_MSC = 1, USB_UVC = 2 };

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
static volatile bool mscNeedSector = false;

static const uint8_t *ep0TxPtr = nullptr;
static uint16_t ep0TxRem = 0;

// MSC state
enum BotState : uint8_t { BOT_IDLE, BOT_DATA_IN, BOT_DATA_OUT, BOT_CSW, BOT_STALLED, BOT_FATAL };
static volatile BotState botState = BOT_IDLE;
static uint8_t ep1OutBuf[64], ep1InBuf[64], sectorBuf[MSC_SECTOR_SIZE], cswBuf[16], ep0Buf[8];
static uint32_t cbwTag = 0, cbwDataLen = 0, sentBytes = 0;
static bool cbwDirIn = true, readActive = false, writeActive = false;
static uint32_t curLba = 0, remBlocks = 0, writeOffset = 0;
static uint8_t stalledEp = 0, senseKey = 0, senseAsc = 0, senseAscq = 0;

// UVC state
static volatile bool uvcStreaming = false;
static bool     uvcLowRes = false;
static uint16_t uvcW = 320U, uvcH = 240U;
static uint32_t uvcFrameBytes = 320UL * 240UL * 2UL;
static uint8_t  uvcPktBuf[UVC_PKT_MAX];
static uint16_t uvcLine565[UVC_MAX_W];
static uint8_t  uvcYuy2Line[UVC_MAX_W * 2U];
static int16_t  uvcCachedY = -1;
static uint32_t uvcBytePos = 0;
static uint8_t  uvcFid = 0;
static uint16_t uvcControlLength = 0;
static bool     uvcControlPending = false;
static bool     uvcEndpointOpen = false;
static uint8_t  uvcProbe[34] = {
  0x00, 0x00,             // bmHint
  0x01,                   // bFormatIndex
  0x01,                   // bFrameIndex
  0x80, 0x96, 0x98, 0x00, // dwFrameInterval = 10,000,000 (1 fps)
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x58, 0x02, 0x00, // dwMaxVideoFrameSize = 153,600
  UVC_PKT_MAX, 0x00, 0x00, 0x00, // dwMaxPayloadTransferSize = 162
  0x00, 0x6C, 0xDC, 0x02, // dwClockFrequency (48 MHz)
  0x00, 0x00, 0x00, 0x00
};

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

static const uint8_t uvcDevDesc[18] = {
  18, 1, 0x00, 0x02, 0xEF, 0x02, 0x01, 64, 0x83, 0x04, 0x41, 0x57, 0x00, 0x01, 1, 2, 3, 1
};
static uint8_t uvcCfgDesc[167] = {
  // Configuration (9)
  9, 2, 167, 0, 2, 1, 0, 0x80, 50,
  // IAD (8)
  8, 11, 0, 2, 0x0E, 0x03, 0x00, 2,
  // VC Interface 0 (9)
  9, 4, 0, 0, 0, 0x0E, 0x01, 0x00, 2,
  // VC Header (13) - total VC = 39
  13, 0x24, 0x01, 0x10, 0x01, 39, 0, 0x00, 0x6C, 0xDC, 0x02, 1, 1,
  // VC Input Terminal: Camera (17)
  17, 0x24, 0x02, 1, 0x01, 0x02, 0, 0, 0,0, 0,0, 0,0, 2, 0,0,
  // VC Output Terminal: USB Streaming (9)
  9, 0x24, 0x03, 2, 0x01, 0x01, 0, 1, 0,
  // VS Interface 1 Alt 0 (9)
  9, 4, 1, 0, 0, 0x0E, 0x02, 0x00, 0,
  // VS Input Header (14) - total VS = 77
  14, 0x24, 0x01, 1, 77, 0, 0x81, 0, 2, 0, 0, 0, 1, 0,
  // VS Uncompressed Format: YUY2 (27)
  27, 0x24, 0x04, 1, 1,
  'Y','U','Y','2', 0x00,0x00, 0x10,0x00, 0x80,0x00, 0x00,0xAA,0x00,0x38,0x9B,0x71,
  16, 1, 0, 0, 0, 0,
  // VS Uncompressed Frame (30, starts at byte 115 — patched by uvcConfigureRes)
  30, 0x24, 0x05, 1, 0,
  320 & 0xFF, 320 >> 8, 240 & 0xFF, 240 >> 8,
  0x00, 0xC0, 0x12, 0x00, // minBitRate = 1,228,800
  0x00, 0xC0, 0x12, 0x00, // maxBitRate = 1,228,800
  0x00, 0x58, 0x02, 0x00, // maxVideoFrameBufSize = 153,600
  0x80, 0x96, 0x98, 0x00, // defaultFrameInterval = 10,000,000 (1 fps)
  1,                      // bFrameIntervalType = 1 discrete
  0x80, 0x96, 0x98, 0x00, // dwFrameInterval[0]
  // VS Color Matching (6)
  6, 0x24, 0x0D, 1, 1, 4,
  // VS Interface 1 Alt 1 (9)
  9, 4, 1, 1, 1, 0x0E, 0x02, 0x00, 0,
  // Isochronous IN EP 0x81 (7)
  7, 5, 0x81, 0x05, UVC_PKT_MAX, 0x00, 1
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

static void uvcConfigureRes(bool lowRes) {
  uvcLowRes = lowRes;
  uvcW = lowRes ? 160U : 320U;
  uvcH = lowRes ? 120U : 240U;
  uvcFrameBytes = (uint32_t)uvcW * (uint32_t)uvcH * 2UL;
  uint32_t interval = lowRes ? 2500000UL : 10000000UL; // 4 fps vs 1 fps

  uPut16(&uvcCfgDesc[115 + 5],  uvcW);
  uPut16(&uvcCfgDesc[115 + 7],  uvcH);
  uPut32(&uvcCfgDesc[115 + 17], uvcFrameBytes);
  uPut32(&uvcCfgDesc[115 + 21], interval);
  uPut32(&uvcCfgDesc[115 + 26], interval);

  uPut32(&uvcProbe[4],  interval);
  uPut32(&uvcProbe[18], uvcFrameBytes);
}

static void uvcApplyProbeSettings(void) {
  uint32_t interval = uvcLowRes ? 2500000UL : 10000000UL;
  uvcProbe[2] = 1;
  uvcProbe[3] = 1;
  uPut32(&uvcProbe[4], interval);
  uPut32(&uvcProbe[18], uvcFrameBytes);
  uPut32(&uvcProbe[22], UVC_PKT_MAX);
  uPut32(&uvcProbe[26], 48000000UL);
}

// --- UVC YUY2 Full-UI Packet Builder (Cached Line + Run-Skipping) ---
static inline void uvcRgb565ToYuv(uint16_t c, uint8_t &Y, uint8_t &U, uint8_t &V) {
  int r = (c >> 8) & 0xF8, g = (c >> 3) & 0xFC, b = (c << 3) & 0xF8;
  int y = ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16;
  int u = ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128;
  int v = ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128;
  Y = (uint8_t)(y < 0 ? 0 : (y > 255 ? 255 : y));
  U = (uint8_t)(u < 0 ? 0 : (u > 255 ? 255 : u));
  V = (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
}

static uint16_t uvcBuildNextPacket(void) {
  if (uvcBytePos == 0U) uvcStreamFrameBegin();
  uint32_t rem = uvcFrameBytes - uvcBytePos;
  uint32_t pay = (rem > UVC_PAYLOAD_MAX) ? UVC_PAYLOAD_MAX : rem;
  bool eof = (uvcBytePos + pay >= uvcFrameBytes);
  uvcPktBuf[0] = 2; // bHeaderLength
  uvcPktBuf[1] = 0x80U | (uvcFid & 1U) | (eof ? 0x02U : 0x00U); // EOH | FID | EOF

  uint32_t pxIdx = uvcBytePos >> 1;
  uint16_t y = (uint16_t)(pxIdx / uvcW);
  uint16_t x = (uint16_t)(pxIdx % uvcW);

  if ((int16_t)y != uvcCachedY) {
    if (uvcLowRes) renderUiScanline160(y, uvcLine565);
    else           renderUiScanline(y, uvcLine565);
    uint16_t prevC = 0xFFFF;
    uint8_t py = 16, pu = 128, pv = 128;
    for (uint16_t i = 0; i < uvcW; i += 2U) {
      uint16_t c0 = uvcLine565[i], c1 = uvcLine565[i + 1U];
      if (c0 != prevC) { uvcRgb565ToYuv(c0, py, pu, pv); prevC = c0; }
      uint8_t y0 = py, u0 = pu, v0 = pv;
      if (c1 != prevC) { uvcRgb565ToYuv(c1, py, pu, pv); prevC = c1; }
      uvcYuy2Line[i * 2U]      = y0;
      uvcYuy2Line[i * 2U + 1U] = u0;
      uvcYuy2Line[i * 2U + 2U] = py;
      uvcYuy2Line[i * 2U + 3U] = v0;
    }
    uvcCachedY = (int16_t)y;
  }

  memcpy(&uvcPktBuf[2], &uvcYuy2Line[x * 2U], pay);

  uvcBytePos += pay;
  if (eof) {
    uvcBytePos = 0; uvcCachedY = -1; uvcFid ^= 1U;
    uvcStreamFrameEnd();
  }
  return (uint16_t)(2U + pay);
}

static void uvcSendNextInIsr(PCD_HandleTypeDef *p) {
  if (!uvcStreaming) return;
  uint16_t len = uvcBuildNextPacket();
  HAL_PCD_EP_Transmit(p, 0x81, uvcPktBuf, len);
}

// --- Virtual FAT16 ---
static bool mscBuildSector(uint32_t lba, uint8_t *buf) {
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
      if (!flashRead(MSC_IMG_DATA_OFFSET + slot * MSC_IMG_SLOT_SIZE + off, buf, n)) return false;
    }
  }
  return true;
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

// --- EP0 & BOT helpers ---
static void ep0SendNext(void) {
  uint16_t chunk = (ep0TxRem > 64U) ? 64U : ep0TxRem;
  HAL_PCD_EP_Transmit(&hpcd, 0x80, (uint8_t *)ep0TxPtr, chunk);
  ep0TxPtr += chunk; ep0TxRem -= chunk;
}
static inline void ep0Send(const uint8_t *p, uint16_t len, uint16_t wLen) {
  if (len > wLen) len = wLen;
  ep0TxPtr = p; ep0TxRem = len; ep0SendNext();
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
  sentBytes = 0; readActive = writeActive = false;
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
    botState = BOT_FATAL; HAL_PCD_EP_SetStall(&hpcd, 0x81); HAL_PCD_EP_SetStall(&hpcd, 0x01); return;
  }
  cbwTag = uGet32(&cbw[4]); cbwDataLen = uGet32(&cbw[8]); cbwDirIn = (cbw[12] & 0x80) != 0;
  const uint8_t *cb = &cbw[15];
  sentBytes = 0; readActive = writeActive = false;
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
      mscNeedSector = true; break;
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
  usbConfig = 0; botState = BOT_IDLE; ep0TxRem = 0; mscNeedSector = false;
  uvcStreaming = false; uvcCachedY = -1; uvcControlPending = false; uvcEndpointOpen = false;
  uvcStreamFrameEnd();
  HAL_PCD_EP_Open(p, 0x00, 64, EP_TYPE_CTRL);
  HAL_PCD_EP_Open(p, 0x80, 64, EP_TYPE_CTRL);
}

extern "C" void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *p) {
  const uint8_t *s = (const uint8_t *)p->Setup;
  uint8_t bmReq = s[0], bReq = s[1];
  uint16_t wVal = s[2] | (s[3] << 8), wIdx = s[4] | (s[5] << 8), wLen = s[6] | (s[7] << 8);
  uvcControlPending = false;

  if ((bmReq & 0x60) == 0x20) {
    if (usbRunMode == USB_MSC) {
      if (bmReq == 0xA1 && bReq == 0xFE) { ep0Buf[0] = 0; ep0Send(ep0Buf, 1, wLen); }
      else if (bmReq == 0x21 && bReq == 0xFF) {
        botState = BOT_IDLE; readActive = false; mscNeedSector = false;
        HAL_PCD_EP_ClrStall(p, 0x81); HAL_PCD_EP_ClrStall(p, 0x01);
        HAL_PCD_EP_Receive(p, 0x01, ep1OutBuf, 64); ep0Ack();
      } else ep0Stall();
    } else if (usbRunMode == USB_UVC) {
      if ((wIdx & 0xFF) == 1 && ((wVal >> 8) == 1 || (wVal >> 8) == 2)) {
        if (bReq == 0x01) { // SET_CUR (Probe/Commit)
          if (wLen != 26U && wLen != 34U) { ep0Stall(); return; }
          uvcControlLength = wLen;
          uvcControlPending = true;
          HAL_PCD_EP_Receive(p, 0x00, uvcProbe, uvcControlLength);
        } else if (bReq == 0x81 || bReq == 0x82 || bReq == 0x83 || bReq == 0x87) { // GET_CUR/MIN/MAX/DEF
          ep0Send(uvcProbe, 34, wLen);
        } else if (bReq == 0x85) { // GET_LEN
          ep0Buf[0] = 34; ep0Buf[1] = 0; ep0Send(ep0Buf, 2, wLen);
        } else if (bReq == 0x86) { // GET_INFO
          ep0Buf[0] = 0x03; ep0Send(ep0Buf, 1, wLen);
        } else ep0Stall();
      } else ep0Stall();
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
      if (type == 1) { ptr = (usbRunMode == USB_UVC) ? uvcDevDesc : mscDevDesc; len = 18; }
      else if (type == 2 && idx == 0) { ptr = (usbRunMode == USB_UVC) ? uvcCfgDesc : mscCfgDesc; len = (usbRunMode == USB_UVC) ? sizeof(uvcCfgDesc) : sizeof(mscCfgDesc); }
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
        if (usbRunMode == USB_MSC) {
          HAL_PCD_EP_Open(p, 0x81, 64, EP_TYPE_BULK);
          HAL_PCD_EP_Open(p, 0x01, 64, EP_TYPE_BULK);
          botState = BOT_IDLE; readActive = false; mscNeedSector = false;
          HAL_PCD_EP_Receive(p, 0x01, ep1OutBuf, 64);
        } else if (usbRunMode == USB_UVC) {
          if (uvcEndpointOpen) {
            HAL_PCD_EP_Close(p, 0x81);
            uvcEndpointOpen = false;
          }
          uvcStreaming = false; uvcCachedY = -1;
          uvcStreamFrameEnd();
        }
      } else if (usbRunMode == USB_UVC) {
        uvcStreaming = false;
        uvcStreamFrameEnd();
        if (uvcEndpointOpen) {
          HAL_PCD_EP_Close(p, 0x81);
          uvcEndpointOpen = false;
        }
      }
      ep0Ack(); break;
    case 0x0B: // SET_INTERFACE
      if (usbRunMode == USB_UVC && wIdx == 1) {
        if (wVal == 1) {
          if (!uvcEndpointOpen) {
            HAL_PCD_EP_Open(p, 0x81, UVC_PKT_MAX, EP_TYPE_ISOC);
            uvcEndpointOpen = true;
          }
          uvcStreaming = true;
        } else {
          uvcStreaming = false;
          uvcStreamFrameEnd();
          if (uvcEndpointOpen) {
            HAL_PCD_EP_Close(p, 0x81);
            uvcEndpointOpen = false;
          }
        }
        uvcBytePos = 0; uvcFid = 0; uvcCachedY = -1;
        if (uvcStreaming) uvcSendNextInIsr(p);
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
  if (usbRunMode == USB_UVC) {
    uvcSendNextInIsr(p);
    return;
  }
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

extern "C" void HAL_PCD_ISOINIncompleteCallback(PCD_HandleTypeDef *p, uint8_t epnum) {
  if (usbRunMode == USB_UVC && epnum == 1 && uvcStreaming) uvcSendNextInIsr(p);
}

extern "C" void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *p, uint8_t epnum) {
  if (epnum == 0) {
    if (uvcControlPending) {
      uint32_t rxLen = HAL_PCD_EP_GetRxCount(p, 0x00);
      uvcControlPending = false;
      if (rxLen != uvcControlLength) {
        HAL_PCD_EP_SetStall(p, 0x00);
        return;
      }
      uvcApplyProbeSettings();
    }
    ep0Ack(); return;
  }
  if (epnum != 1 || usbRunMode != USB_MSC) return;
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
  usbRunMode = mode; usbConfig = 0; botState = BOT_IDLE;
  ep0TxRem = 0; mscNeedSector = false;
  uvcStreaming = false; uvcCachedY = -1; uvcControlPending = false; uvcEndpointOpen = false;
  uvcStreamFrameEnd();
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
  if (HAL_PCD_Init(&hpcd) != HAL_OK) {
    __HAL_RCC_USB_CLK_DISABLE();
    usbPullup(false);
    usbRunMode = USB_OFF;
    return false;
  }

  if (mode == USB_UVC) {
    HAL_PCDEx_PMAConfig(&hpcd, 0x00, PCD_SNG_BUF, 0x020);
    HAL_PCDEx_PMAConfig(&hpcd, 0x80, PCD_SNG_BUF, 0x060);
    HAL_PCDEx_PMAConfig(&hpcd, 0x81, PCD_DBL_BUF, (0x0A0UL << 16) | 0x150UL);
  } else {
    HAL_PCDEx_PMAConfig(&hpcd, 0x00, PCD_SNG_BUF, 0x040);
    HAL_PCDEx_PMAConfig(&hpcd, 0x80, PCD_SNG_BUF, 0x080);
    HAL_PCDEx_PMAConfig(&hpcd, 0x81, PCD_SNG_BUF, 0x0C0);
    HAL_PCDEx_PMAConfig(&hpcd, 0x01, PCD_SNG_BUF, 0x100);
  }

  HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
  if (HAL_PCD_Start(&hpcd) != HAL_OK) {
    HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
    HAL_PCD_DeInit(&hpcd);
    __HAL_RCC_USB_CLK_DISABLE();
    usbPullup(false);
    usbRunMode = USB_OFF;
    return false;
  }
  usbPullup(true);
  return true;
}

static void usbStop(void) {
  if (usbRunMode == USB_OFF) return;
  HAL_PCD_Stop(&hpcd);
  HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
  __HAL_RCC_USB_CLK_DISABLE();
  usbPullup(false);
  usbRunMode = USB_OFF; usbConfig = 0; ep0TxRem = 0;
  mscNeedSector = false; uvcStreaming = false; uvcCachedY = -1; uvcControlPending = false; uvcEndpointOpen = false;
  uvcStreamFrameEnd();
}

static void usbPoll(void) {
  if (usbRunMode == USB_MSC && mscNeedSector) {
    mscNeedSector = false;
    if (!mscBuildSector(curLba, sectorBuf)) { mscFail(3, 0x11, 0); return; }
    HAL_PCD_EP_Transmit(&hpcd, 0x81, sectorBuf, MSC_SECTOR_SIZE);
  }
}