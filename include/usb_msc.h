#pragma once
// ============================================================================
//  USB Mass Storage (Bulk-Only Transport) for GD32F103 / STM32F103 (USB FS)
//  Exposes the BMP images stored in the XT25F128B SPI flash as a read-only
//  virtual FAT16 volume (IMG_000.BMP, IMG_001.BMP, ...).
//
//  Hardware requirements (the firmware can NOT fix these):
//   * HSE crystal running, sysclk = 72 MHz (or 48 MHz) so that USB gets 48 MHz
//   * USB D-  = PA11, D+ = PA12
//   * A 1.5 kOhm pull-up from D+ to 3V3. The F103/GD32F103 has NO internal one.
//       - fixed resistor to 3V3 : nothing to do (PA12 low pulse = "unplug")
//       - resistor switched by a GPIO : add to platformio.ini
//             -D MSC_DP_PULLUP_PIN=PB9      (your pin)
//             -D MSC_DP_PULLUP_ON_LEVEL=LOW (only if active low, default HIGH)
//   * USB-C receptacle: 5.1 kOhm from CC1 and from CC2 to GND, otherwise a
//     C-to-C cable never makes the host power VBUS / look for a device.
// ============================================================================
#include <Arduino.h>
#include <stdint.h>
#include <string.h>

// Provided by main.cpp: raw read of the XT25F128B & slot tracking
extern void flashRead(uint32_t addr, uint8_t *buf, uint32_t len);
extern bool imageSlotIsUsed(uint16_t slot);
extern void imageSlotMarkDeleted(uint16_t slot);

// ---------------------------------------------------------------------------
//  Flash image layout (must match main.cpp: IMG_DATA_OFFSET / IMG_SLOT_SIZE)
// ---------------------------------------------------------------------------
#define MSC_IMG_DATA_OFFSET  65536UL
#define MSC_IMG_SLOT_SIZE    233472UL                      // 57 * 4096 B sectors
#define MSC_BMP_FILE_SIZE    (54UL + 320UL * 240UL * 3UL)  // 230,454 bytes
#define MSC_MAX_IMAGES       71U                           // (16 MB - 64 KB) / 233,472 B = 71 slots

// ---------------------------------------------------------------------------
//  Virtual FAT16 geometry
//
//  A volume is FAT16 only if it has >= 4085 clusters (otherwise every OS
//  treats it as FAT12). 4 sectors/cluster over 36864 sectors -> 9189 clusters.
//
//   LBA 0        boot sector
//   LBA 1..36    FAT #1  (36 sectors)
//   LBA 37..72   FAT #2  (copy)
//   LBA 73..104  root directory (512 entries)
//   LBA 105..    data, cluster 2 = LBA 105
//
//  Each 228 KB flash slot = 114 clusters (456 sectors); a BMP (230,454 B) uses 113 clusters.
//  File i starts at cluster 2 + 114*i = LBA 105 + 456*i.
// ---------------------------------------------------------------------------
#define MSC_SECTOR_SIZE       512U
#define MSC_TOTAL_SECTORS     36864UL
#define MSC_SEC_PER_CLUS      4U
#define MSC_FAT_SECTORS       36U
#define MSC_FAT1_LBA          1UL
#define MSC_FAT2_LBA          (MSC_FAT1_LBA + MSC_FAT_SECTORS)
#define MSC_ROOT_LBA          (MSC_FAT2_LBA + MSC_FAT_SECTORS)      // 73
#define MSC_ROOT_SECTORS      32UL
#define MSC_DATA_LBA          (MSC_ROOT_LBA + MSC_ROOT_SECTORS)     // 105
#define MSC_CLUS_PER_SLOT     (MSC_IMG_SLOT_SIZE / (MSC_SEC_PER_CLUS * MSC_SECTOR_SIZE))      // 114
#define MSC_CLUS_PER_FILE     113U
#define MSC_SECTORS_PER_SLOT  (MSC_IMG_SLOT_SIZE / MSC_SECTOR_SIZE)                           // 456

static_assert(MSC_BMP_FILE_SIZE <= MSC_CLUS_PER_FILE * MSC_SEC_PER_CLUS * MSC_SECTOR_SIZE, "BMP does not fit its clusters");
static_assert(MSC_CLUS_PER_FILE <= MSC_CLUS_PER_SLOT, "file larger than slot");

// FAT date/time shown by the OS: 2026-01-01 12:00:00
#define MSC_FAT_DATE  0x5C21U
#define MSC_FAT_TIME  0x6000U

// ---------------------------------------------------------------------------
//  Optional switchable D+ pull-up
// ---------------------------------------------------------------------------
#ifdef MSC_DP_PULLUP_PIN
  #ifndef MSC_DP_PULLUP_ON_LEVEL
    #define MSC_DP_PULLUP_ON_LEVEL HIGH
  #endif
  static inline void mscPullup(bool on) {
    pinMode(MSC_DP_PULLUP_PIN, OUTPUT);
    digitalWrite(MSC_DP_PULLUP_PIN, on ? MSC_DP_PULLUP_ON_LEVEL : (MSC_DP_PULLUP_ON_LEVEL ? LOW : HIGH));
  }
#else
  // Fixed external 1.5k to 3V3: pulling D+ low emulates an unplug.
  static inline void mscPullup(bool on) {
    if (on) {
      pinMode(PA11, INPUT);
      pinMode(PA12, INPUT);
    } else {
      pinMode(PA12, OUTPUT);
      digitalWrite(PA12, LOW);
    }
  }
#endif

// ---------------------------------------------------------------------------
//  State (all USB logic runs inside the USB interrupt)
// ---------------------------------------------------------------------------
static PCD_HandleTypeDef hpcd;
static uint16_t mscImageCount = 0;
static volatile bool mscActive = false;

// Diagnostics, readable from main.cpp
static volatile uint32_t mscDbgResets = 0;     // bus resets seen (0 => host never saw the device)
static volatile uint32_t mscDbgSetups = 0;     // control requests seen
static volatile uint32_t mscDbgCmds = 0;       // SCSI commands seen
static volatile uint32_t mscDbgReadBlocks = 0; // 512-byte blocks sent to host
static volatile uint8_t  mscDbgLastCmd = 0;
static volatile bool     mscDbgConfigured = false;
static volatile uint8_t  mscStartStatus = 0;   // 0 ok, 1 unsupported sysclk, 2 clock not HSE-PLL (warning), 3 HAL init failed

enum BotState : uint8_t { BOT_IDLE, BOT_DATA_IN, BOT_DATA_OUT, BOT_CSW, BOT_STALLED, BOT_FATAL };
static volatile BotState botState = BOT_IDLE;

static uint8_t  ep1OutBuf[64];
static uint8_t  ep1InBuf[64];
static uint8_t  sectorBuf[MSC_SECTOR_SIZE];
static uint8_t  cswBuf[16];                    // padded: HAL copies in 16-bit units
static uint8_t  ep0Buf[4];

static uint32_t cbwTag = 0, cbwDataLen = 0, sentBytes = 0;
static bool     cbwDirIn = true;
static bool     readActive = false;
static bool     writeActive = false;
static uint32_t curLba = 0, remBlocks = 0, writeOffset = 0;
static uint8_t  stalledEp = 0;
static uint8_t  usbConfig = 0;
static uint8_t  senseKey = 0, senseAsc = 0, senseAscq = 0;

// ---------------------------------------------------------------------------
//  Little helpers
// ---------------------------------------------------------------------------
static inline void mscPut16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void mscPut32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static inline void mscPut32BE(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }
static inline uint32_t mscGet32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static inline uint32_t mscGet32BE(const uint8_t *p) { return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]; }

// ---------------------------------------------------------------------------
//  Virtual FAT16 sector generator
// ---------------------------------------------------------------------------
static void mscBuildSector(uint32_t lba, uint8_t *buf) {
  memset(buf, 0, MSC_SECTOR_SIZE);

  if (lba == 0) {                                   // ---- boot sector ----
    buf[0] = 0xEB; buf[1] = 0x3C; buf[2] = 0x90;
    memcpy(&buf[3], "THERMAL ", 8);
    mscPut16(&buf[11], MSC_SECTOR_SIZE);
    buf[13] = MSC_SEC_PER_CLUS;
    mscPut16(&buf[14], 1);                          // reserved sectors
    buf[16] = 2;                                    // number of FATs
    mscPut16(&buf[17], 512);                        // root entries
    mscPut16(&buf[19], (uint16_t)MSC_TOTAL_SECTORS);
    buf[21] = 0xF8;                                 // fixed disk media
    mscPut16(&buf[22], MSC_FAT_SECTORS);
    mscPut16(&buf[24], 63);                         // sectors/track
    mscPut16(&buf[26], 255);                        // heads
    buf[36] = 0x80;
    buf[38] = 0x29;
    mscPut32(&buf[39], 0x4C4D5854UL);               // volume serial
    memcpy(&buf[43], "THERMALCAM ", 11);
    memcpy(&buf[54], "FAT16   ", 8);
    buf[510] = 0x55; buf[511] = 0xAA;

  } else if (lba < MSC_ROOT_LBA) {                  // ---- FAT #1 / FAT #2 ----
    uint32_t fatSec = (lba - MSC_FAT1_LBA) % MSC_FAT_SECTORS;
    uint32_t base = fatSec * (MSC_SECTOR_SIZE / 2U);
    for (uint32_t i = 0; i < MSC_SECTOR_SIZE / 2U; ++i) {
      uint32_t c = base + i;
      uint16_t v = 0;                               // free
      if (c == 0)      v = 0xFFF8;
      else if (c == 1) v = 0xFFFF;
      else {
        uint32_t slot = (c - 2U) / MSC_CLUS_PER_SLOT;
        uint32_t w    = (c - 2U) % MSC_CLUS_PER_SLOT;
        if (slot < MSC_MAX_IMAGES && imageSlotIsUsed((uint16_t)slot)) {
          if (w + 1U < MSC_CLUS_PER_FILE) v = (uint16_t)(c + 1U);   // next cluster of the chain
          else if (w + 1U == MSC_CLUS_PER_FILE) v = 0xFFFF;         // end of chain
        }
      }
      mscPut16(&buf[i * 2U], v);
    }

  } else if (lba < MSC_DATA_LBA) {                  // ---- root directory ----
    uint32_t baseEntry = (lba - MSC_ROOT_LBA) * 16U;
    for (uint32_t i = 0; i < 16U; ++i) {
      uint32_t e = baseEntry + i;
      uint8_t *p = &buf[i * 32U];
      if (e == 0) {                                 // volume label
        memcpy(p, "THERMALCAM ", 11);
        p[11] = 0x08;
        mscPut16(&p[22], MSC_FAT_TIME);
        mscPut16(&p[24], MSC_FAT_DATE);
        continue;
      }
      uint32_t idx = e - 1U;
      if (idx >= MSC_MAX_IMAGES) break;
      if (!imageSlotIsUsed((uint16_t)idx)) {
        p[0] = 0xE5;                                // deleted/free slot; keep scanning
        continue;
      }
      p[0] = 'I'; p[1] = 'M'; p[2] = 'G'; p[3] = '_';
      p[4] = (uint8_t)('0' + (idx / 100U) % 10U);
      p[5] = (uint8_t)('0' + (idx / 10U) % 10U);
      p[6] = (uint8_t)('0' + (idx % 10U));
      p[7] = ' '; p[8] = 'B'; p[9] = 'M'; p[10] = 'P';
      p[11] = 0x20;                                 // archive (writable/deletable)
      mscPut16(&p[14], MSC_FAT_TIME); mscPut16(&p[16], MSC_FAT_DATE);
      mscPut16(&p[18], MSC_FAT_DATE);
      mscPut16(&p[22], MSC_FAT_TIME); mscPut16(&p[24], MSC_FAT_DATE);
      mscPut16(&p[26], (uint16_t)(2U + idx * MSC_CLUS_PER_SLOT));
      mscPut32(&p[28], MSC_BMP_FILE_SIZE);
    }

  } else {                                          // ---- data area ----
    uint32_t rel  = lba - MSC_DATA_LBA;
    uint32_t slot = rel / MSC_SECTORS_PER_SLOT;
    uint32_t off  = (rel % MSC_SECTORS_PER_SLOT) * MSC_SECTOR_SIZE;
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
      if (imageSlotIsUsed((uint16_t)idx) && (p[0] == 0xE5 || p[0] == 0x00)) {
        imageSlotMarkDeleted((uint16_t)idx);
      }
    }
  }
}

// ---------------------------------------------------------------------------
//  USB descriptors (Full speed, 1 interface: MSC / SCSI / Bulk-Only)
// ---------------------------------------------------------------------------
static const uint8_t usbDevDesc[18] = {
  0x12, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, // bLength=18, bType=Device, bcdUSB=2.00, class/subclass/proto=0 (at interface), maxPacket=64
  0x83, 0x04, 0x20, 0x57, 0x00, 0x01, 0x01, 0x02, // VID=0x0483, PID=0x5720, bcdDevice=1.00, iMfc=1, iProd=2
  0x03, 0x01                                   // iSerial=3, bNumConfigs=1
};

static const uint8_t usbCfgDesc[32] = {
  0x09, 0x02, 0x20, 0x00, 0x01, 0x01, 0x00, 0x80, 0x32, // config: bLength=9, wTotalLength=32, 1 interface, bus powered, 100 mA
  0x09, 0x04, 0x00, 0x00, 0x02, 0x08, 0x06, 0x50, 0x00, // interface: MSC(0x08), SCSI transparent(0x06), BOT(0x50), iInterface=0
  0x07, 0x05, 0x81, 0x02, 0x40, 0x00, 0x00,                   // EP1 IN  bulk 64
  0x07, 0x05, 0x01, 0x02, 0x40, 0x00, 0x00                    // EP1 OUT bulk 64
};

static const uint8_t usbStrLang[4]  = {4, 0x03, 0x09, 0x04};
static const uint8_t usbStrMfg[16]  = {16, 0x03, 'T',0,'h',0,'e',0,'r',0,'m',0,'a',0,'l',0};
static const uint8_t usbStrProd[18] = {18, 0x03, 'M',0,'L',0,'X',0,'9',0,'0',0,'6',0,'4',0,'0',0};
static uint8_t usbStrSer[2 + 12 * 2];                         // built from the chip UID (12 hex chars, as BOT requires)

static void mscBuildSerial(void) {
  const volatile uint32_t *uid = (const volatile uint32_t *)0x1FFFF7E8UL;
  uint32_t a = uid[0] + uid[2], b = uid[1];
  static const char hexd[] = "0123456789ABCDEF";
  char hex[12];
  for (int i = 0; i < 8; ++i) hex[i] = hexd[(a >> (28 - 4 * i)) & 0xF];
  for (int i = 0; i < 4; ++i) hex[8 + i] = hexd[(b >> (12 - 4 * i)) & 0xF];
  usbStrSer[0] = sizeof(usbStrSer);
  usbStrSer[1] = 0x03;
  for (int i = 0; i < 12; ++i) { usbStrSer[2 + 2 * i] = (uint8_t)hex[i]; usbStrSer[3 + 2 * i] = 0; }
}

// ---------------------------------------------------------------------------
//  Control endpoint helpers
// ---------------------------------------------------------------------------
static inline void ep0Send(const uint8_t *p, uint16_t len, uint16_t wLen) {
  if (len > wLen) len = wLen;
  HAL_PCD_EP_Transmit(&hpcd, 0x80, (uint8_t *)p, len);
}
static inline void ep0Ack(void)   { HAL_PCD_EP_Transmit(&hpcd, 0x80, nullptr, 0); }
static inline void ep0Stall(void) { HAL_PCD_EP_SetStall(&hpcd, 0x80); }

// ---------------------------------------------------------------------------
//  Bulk-Only Transport + SCSI
// ---------------------------------------------------------------------------
static void mscSendCsw(uint8_t status) {
  uint32_t residue = (sentBytes < cbwDataLen) ? (cbwDataLen - sentBytes) : 0;
  cswBuf[0] = 'U'; cswBuf[1] = 'S'; cswBuf[2] = 'B'; cswBuf[3] = 'S';
  mscPut32(&cswBuf[4], cbwTag);
  mscPut32(&cswBuf[8], residue);
  cswBuf[12] = status;
  botState = BOT_CSW;
  HAL_PCD_EP_Transmit(&hpcd, 0x81, cswBuf, 13);
}

// Command failed: set sense data, STALL the data pipe the host is waiting on
// (if there is a data phase) and send the CSW once the host clears the halt.
static void mscFail(uint8_t key, uint8_t asc, uint8_t ascq) {
  senseKey = key; senseAsc = asc; senseAscq = ascq;
  sentBytes = 0;
  readActive = false;
  writeActive = false;
  if (cbwDataLen == 0) { mscSendCsw(1); return; }
  stalledEp = cbwDirIn ? 0x81 : 0x01;
  botState = BOT_STALLED;
  HAL_PCD_EP_SetStall(&hpcd, stalledEp);
}

// Invalid CBW: both bulk pipes stay halted until Bulk-Only Mass Storage Reset
static void mscFatal(void) {
  botState = BOT_FATAL;
  HAL_PCD_EP_SetStall(&hpcd, 0x81);
  HAL_PCD_EP_SetStall(&hpcd, 0x01);
}

static void mscSendData(const uint8_t *src, uint32_t n, uint32_t alloc) {
  if (n > alloc) n = alloc;
  if (n > cbwDataLen) n = cbwDataLen;
  if (!cbwDirIn || cbwDataLen == 0 || n == 0) { sentBytes = 0; mscSendCsw(2); return; }  // phase error
  memcpy(ep1InBuf, src, n);
  sentBytes = n;
  readActive = false;
  botState = BOT_DATA_IN;
  HAL_PCD_EP_Transmit(&hpcd, 0x81, ep1InBuf, n);
}

static void mscStartRead(uint32_t lba, uint32_t blocks) {
  if (blocks == 0) { mscSendCsw(0); return; }
  if (lba >= MSC_TOTAL_SECTORS || blocks > MSC_TOTAL_SECTORS - lba) { mscFail(0x05, 0x21, 0x00); return; }   // LBA out of range
  if (!cbwDirIn || cbwDataLen != blocks * MSC_SECTOR_SIZE) { mscFail(0x05, 0x24, 0x00); return; }
  curLba = lba; remBlocks = blocks;
  readActive = true;
  botState = BOT_DATA_IN;
  mscDbgReadBlocks += blocks;
  mscBuildSector(curLba, sectorBuf);
  HAL_PCD_EP_Transmit(&hpcd, 0x81, sectorBuf, MSC_SECTOR_SIZE);     // HAL splits it into 64-byte packets
}

static void mscStartWrite(uint32_t lba, uint32_t blocks) {
  if (blocks == 0) { mscSendCsw(0); return; }
  if (lba >= MSC_TOTAL_SECTORS || blocks > MSC_TOTAL_SECTORS - lba) { mscFail(0x05, 0x21, 0x00); return; }
  if (cbwDirIn || cbwDataLen != blocks * MSC_SECTOR_SIZE) { mscFail(0x05, 0x24, 0x00); return; }
  curLba = lba; remBlocks = blocks; writeOffset = 0;
  writeActive = true;
  botState = BOT_DATA_OUT;
  HAL_PCD_EP_Receive(&hpcd, 0x01, ep1OutBuf, 64);
}

static void mscHandleCbw(const uint8_t *cbw, uint32_t len) {
  if (len != 31 || memcmp(cbw, "USBC", 4) != 0) { mscFatal(); return; }
  cbwTag = mscGet32(&cbw[4]);
  cbwDataLen = mscGet32(&cbw[8]);
  cbwDirIn = (cbw[12] & 0x80) != 0;
  uint8_t lun = cbw[13] & 0x0F;
  uint8_t cbLen = cbw[14] & 0x1F;
  if (cbLen < 1 || cbLen > 16) { mscFatal(); return; }
  const uint8_t *cb = &cbw[15];
  sentBytes = 0;
  readActive = false;
  writeActive = false;
  mscDbgCmds++;
  mscDbgLastCmd = cb[0];

  if (lun != 0) { mscFail(0x05, 0x25, 0x00); return; }              // LOGICAL UNIT NOT SUPPORTED

  switch (cb[0]) {
    case 0x00:   // TEST UNIT READY
    case 0x1B:   // START STOP UNIT
    case 0x1E:   // PREVENT ALLOW MEDIUM REMOVAL
    case 0x2F:   // VERIFY(10)
    case 0x35:   // SYNCHRONIZE CACHE(10)
      mscSendCsw(0);
      break;

    case 0x12: { // INQUIRY
      static const uint8_t inq[36] = {
        0x00, 0x80, 0x02, 0x02, 31, 0x00, 0x00, 0x00,
        'T','h','e','r','m','a','l',' ',
        'T','h','e','r','m','a','l',' ','C','a','m','e','r','a',' ',' ',
        '1','.','0','0'
      };
      if ((cb[1] & 0x01) || cb[2] != 0) { mscFail(0x05, 0x24, 0x00); break; }   // no VPD pages
      mscSendData(inq, sizeof(inq), cb[4]);
      break;
    }

    case 0x03: { // REQUEST SENSE
      uint8_t sd[18];
      memset(sd, 0, sizeof(sd));
      sd[0] = 0x70; sd[2] = senseKey; sd[7] = 10; sd[12] = senseAsc; sd[13] = senseAscq;
      senseKey = senseAsc = senseAscq = 0;
      mscSendData(sd, sizeof(sd), cb[4]);
      break;
    }

    case 0x25: { // READ CAPACITY(10)
      uint8_t rc[8];
      mscPut32BE(&rc[0], MSC_TOTAL_SECTORS - 1UL);
      mscPut32BE(&rc[4], MSC_SECTOR_SIZE);
      mscSendData(rc, sizeof(rc), 8);
      break;
    }

    case 0x23: { // READ FORMAT CAPACITIES (Windows asks for it)
      uint8_t rf[12] = {0, 0, 0, 8};
      mscPut32BE(&rf[4], MSC_TOTAL_SECTORS);
      rf[8] = 0x02;                                                  // formatted media
      rf[9] = 0x00; rf[10] = (MSC_SECTOR_SIZE >> 8) & 0xFF; rf[11] = MSC_SECTOR_SIZE & 0xFF;
      mscSendData(rf, sizeof(rf), 12);
      break;
    }

    case 0x1A: { // MODE SENSE(6): header only, writable
      static const uint8_t ms[4] = {0x03, 0x00, 0x00, 0x00};
      mscSendData(ms, sizeof(ms), cb[4]);
      break;
    }

    case 0x5A: { // MODE SENSE(10)
      static const uint8_t ms[8] = {0x00, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      mscSendData(ms, sizeof(ms), ((uint32_t)cb[7] << 8) | cb[8]);
      break;
    }

    case 0x28:   // READ(10)
      mscStartRead(mscGet32BE(&cb[2]), ((uint32_t)cb[7] << 8) | cb[8]);
      break;

    case 0xA8:   // READ(12)
      mscStartRead(mscGet32BE(&cb[2]), mscGet32BE(&cb[6]));
      break;

    case 0x2A:   // WRITE(10)
      mscStartWrite(mscGet32BE(&cb[2]), ((uint32_t)cb[7] << 8) | cb[8]);
      break;

    case 0xAA:   // WRITE(12)
      mscStartWrite(mscGet32BE(&cb[2]), mscGet32BE(&cb[6]));
      break;

    case 0x04:   // FORMAT UNIT
      mscSendCsw(0);
      break;

    default:
      mscFail(0x05, 0x20, 0x00);                                     // INVALID COMMAND OPERATION CODE
      break;
  }
}

static void mscOpenBulkEndpoints(PCD_HandleTypeDef *p) {
  HAL_PCD_EP_Open(p, 0x81, 64, EP_TYPE_BULK);
  HAL_PCD_EP_Open(p, 0x01, 64, EP_TYPE_BULK);
  botState = BOT_IDLE;
  readActive = false;
  senseKey = senseAsc = senseAscq = 0;
  HAL_PCD_EP_Receive(p, 0x01, ep1OutBuf, 64);
}

static void mscBotReset(void) {
  botState = BOT_IDLE;
  readActive = false;
  if (usbConfig == 1) {
    HAL_PCD_EP_ClrStall(&hpcd, 0x81);
    HAL_PCD_EP_ClrStall(&hpcd, 0x01);
    HAL_PCD_EP_Receive(&hpcd, 0x01, ep1OutBuf, 64);
  }
}

static void mscClearHalt(uint8_t ep) {
  if (usbConfig != 1) return;
  if (botState == BOT_FATAL) return;            // stays halted until Mass Storage Reset
  HAL_PCD_EP_ClrStall(&hpcd, ep);
  if (botState == BOT_STALLED && ep == stalledEp) mscSendCsw(1);      // status phase of the failed command
  else if (botState == BOT_IDLE && ep == 0x01) HAL_PCD_EP_Receive(&hpcd, 0x01, ep1OutBuf, 64);
}

// ---------------------------------------------------------------------------
//  HAL PCD callbacks (strong definitions override the HAL's weak ones)
// ---------------------------------------------------------------------------
extern "C" void HAL_PCD_ResetCallback(PCD_HandleTypeDef *p) {
  mscDbgResets++;
  usbConfig = 0;
  mscDbgConfigured = false;
  botState = BOT_IDLE;
  HAL_PCD_EP_Open(p, 0x00, 64, EP_TYPE_CTRL);
  HAL_PCD_EP_Open(p, 0x80, 64, EP_TYPE_CTRL);
}

extern "C" void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *p) {
  const uint8_t *s = (const uint8_t *)p->Setup;
  uint8_t  bmReq = s[0], bReq = s[1];
  uint16_t wVal = (uint16_t)(s[2] | (s[3] << 8));
  uint16_t wIdx = (uint16_t)(s[4] | (s[5] << 8));
  uint16_t wLen = (uint16_t)(s[6] | (s[7] << 8));
  mscDbgSetups++;

  // ---- class requests (Mass Storage BOT) ----
  if ((bmReq & 0x60) == 0x20) {
    if (bmReq == 0xA1 && bReq == 0xFE) {                // GET MAX LUN
      ep0Buf[0] = 0;
      ep0Send(ep0Buf, 1, wLen);
    } else if (bmReq == 0x21 && bReq == 0xFF) {         // BULK-ONLY MASS STORAGE RESET
      mscBotReset();
      ep0Ack();
    } else {
      ep0Stall();
    }
    return;
  }
  if ((bmReq & 0x60) != 0x00) { ep0Stall(); return; }   // vendor requests: none

  // ---- standard requests ----
  switch (bReq) {
    case 0x00: { // GET_STATUS
      ep0Buf[0] = 0; ep0Buf[1] = 0;
      if ((bmReq & 0x1F) == 2) {                        // endpoint: halt bit
        uint8_t ep = (uint8_t)wIdx;
        bool halted = (botState == BOT_FATAL && (ep == 0x81 || ep == 0x01)) ||
                      (botState == BOT_STALLED && ep == stalledEp);
        ep0Buf[0] = halted ? 1 : 0;
      }
      ep0Send(ep0Buf, 2, wLen);
      break;
    }
    case 0x01: // CLEAR_FEATURE
      if ((bmReq & 0x1F) == 2 && wVal == 0) { mscClearHalt((uint8_t)wIdx); ep0Ack(); }
      else if ((bmReq & 0x1F) == 0) ep0Ack();           // device features: accepted, ignored
      else ep0Stall();
      break;
    case 0x03: // SET_FEATURE
      if ((bmReq & 0x1F) == 2 && wVal == 0) {
        if ((uint8_t)wIdx == 0x81 || (uint8_t)wIdx == 0x01) HAL_PCD_EP_SetStall(p, (uint8_t)wIdx);
        ep0Ack();
      } else if ((bmReq & 0x1F) == 0) ep0Ack();
      else ep0Stall();
      break;
    case 0x05: // SET_ADDRESS (HAL applies it after the status stage completes)
      HAL_PCD_SetAddress(p, (uint8_t)(wVal & 0x7F));
      ep0Ack();
      break;
    case 0x06: { // GET_DESCRIPTOR
      const uint8_t *ptr = nullptr;
      uint16_t len = 0;
      uint8_t type = (uint8_t)(wVal >> 8), idx = (uint8_t)(wVal & 0xFF);
      if (type == 1)                { ptr = usbDevDesc; len = sizeof(usbDevDesc); }
      else if (type == 2 && idx == 0) { ptr = usbCfgDesc; len = sizeof(usbCfgDesc); }
      else if (type == 3) {
        if (idx == 0)      { ptr = usbStrLang; len = sizeof(usbStrLang); }
        else if (idx == 1) { ptr = usbStrMfg;  len = sizeof(usbStrMfg); }
        else if (idx == 2) { ptr = usbStrProd; len = sizeof(usbStrProd); }
        else if (idx == 3) { ptr = usbStrSer;  len = sizeof(usbStrSer); }
      }
      if (ptr) ep0Send(ptr, len, wLen);                 // all descriptors are < 64 bytes and not multiples of 64: no ZLP needed
      else     ep0Stall();                              // incl. device qualifier / BOS: correct for a full-speed-only device
      break;
    }
    case 0x08: // GET_CONFIGURATION
      ep0Buf[0] = usbConfig;
      ep0Send(ep0Buf, 1, wLen);
      break;
    case 0x09: // SET_CONFIGURATION
      if ((wVal & 0xFF) == 1) {
        usbConfig = 1;
        mscDbgConfigured = true;
        mscOpenBulkEndpoints(p);
        ep0Ack();
      } else if ((wVal & 0xFF) == 0) {
        usbConfig = 0;
        mscDbgConfigured = false;
        ep0Ack();
      } else {
        ep0Stall();
      }
      break;
    case 0x0A: // GET_INTERFACE
      ep0Buf[0] = 0;
      ep0Send(ep0Buf, 1, wLen);
      break;
    case 0x0B: // SET_INTERFACE
      if (wVal == 0) ep0Ack(); else ep0Stall();
      break;
    default:
      ep0Stall();
      break;
  }
}

extern "C" void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *p, uint8_t epnum) {
  if (epnum == 0) {
    HAL_PCD_EP_Receive(p, 0x00, nullptr, 0);            // arm status stage / next SETUP
    return;
  }
  if (epnum != 1) return;

  if (botState == BOT_DATA_IN) {
    if (readActive) {                                   // one 512-byte block fully sent
      sentBytes += MSC_SECTOR_SIZE;
      remBlocks--;
      curLba++;
      if (remBlocks > 0) {
        mscBuildSector(curLba, sectorBuf);
        HAL_PCD_EP_Transmit(p, 0x81, sectorBuf, MSC_SECTOR_SIZE);
        return;
      }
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
  uint32_t rxLen = HAL_PCD_EP_GetRxCount(p, 0x01);
  if (botState == BOT_IDLE) {
    mscHandleCbw(ep1OutBuf, rxLen);
  } else if (botState == BOT_DATA_OUT && writeActive) {
    uint32_t space = MSC_SECTOR_SIZE - writeOffset;
    uint32_t copyN = (rxLen > space) ? space : rxLen;
    memcpy(sectorBuf + writeOffset, ep1OutBuf, copyN);
    writeOffset += copyN;
    sentBytes += copyN;
    if (writeOffset >= MSC_SECTOR_SIZE) {
      mscProcessWriteSector(curLba, sectorBuf);
      writeOffset = 0;
      curLba++;
      remBlocks--;
    }
    if (remBlocks > 0) {
      HAL_PCD_EP_Receive(p, 0x01, ep1OutBuf, 64);
    } else {
      writeActive = false;
      mscSendCsw(0);
    }
  }
  // anything else (stray data while halted) is dropped; the pipe is re-armed by the halt/reset handling
}

extern "C" void USB_LP_CAN1_RX0_IRQHandler(void) {
  HAL_PCD_IRQHandler(&hpcd);
}

// ---------------------------------------------------------------------------
//  Start / stop
// ---------------------------------------------------------------------------
// USB needs exactly 48 MHz. 72 MHz / 1.5 or 48 MHz / 1.
// (GD32F103: USBDPSC = RCU_CFG0[23:22], 00 = /1.5, 01 = /1  -- same encoding as STM32 USBPRE on bit 22)
static uint8_t mscSetupUsbClock(void) {
  uint32_t sys = HAL_RCC_GetSysClockFreq();
  uint32_t cfgr = RCC->CFGR & ~((1UL << 22) | (1UL << 23));
  if (sys == 72000000UL)      { /* /1.5 */ }
  else if (sys == 48000000UL) { cfgr |= (1UL << 22); }
  else return 1;
  RCC->CFGR = cfgr;
  bool hse = (RCC->CR & RCC_CR_HSERDY) && (RCC->CFGR & RCC_CFGR_PLLSRC) &&
             ((RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_PLL);
  return hse ? 0 : 2;                                   // GD32 datasheet: the USB 48 MHz must come from the PLL fed by the HSE crystal
}

static bool usbMscStart(uint16_t imageCount) {
  if (mscActive) return true;
  mscStartStatus = 0xFF;   // sentinel: start attempted but status not yet set
  mscImageCount = (imageCount > MSC_MAX_IMAGES) ? MSC_MAX_IMAGES : imageCount;
  mscDbgResets = mscDbgSetups = mscDbgCmds = mscDbgReadBlocks = 0;
  mscDbgLastCmd = 0;
  mscDbgConfigured = false;
  usbConfig = 0;
  botState = BOT_IDLE;
  senseKey = senseAsc = senseAscq = 0;
  mscBuildSerial();

  uint8_t clk = mscSetupUsbClock();
  mscStartStatus = clk;
  if (clk == 1) return false;

  mscPullup(false);                                     // host sees a disconnect...
  delay(150);

  __HAL_RCC_USB_CLK_ENABLE();
  __HAL_RCC_USB_FORCE_RESET();
  delayMicroseconds(5);
  __HAL_RCC_USB_RELEASE_RESET();
  delayMicroseconds(5);

  memset(&hpcd, 0, sizeof(hpcd));
  hpcd.Instance = USB;
  hpcd.Init.dev_endpoints = 8;
  hpcd.Init.speed = PCD_SPEED_FULL;
  hpcd.Init.ep0_mps = EP_MPS_64;
  hpcd.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd.Init.low_power_enable = DISABLE;
  hpcd.Init.battery_charging_enable = DISABLE;
  if (HAL_PCD_Init(&hpcd) != HAL_OK) {
    __HAL_RCC_USB_CLK_DISABLE();
    mscPullup(true);
    mscStartStatus = 3;
    return false;
  }

  // Packet memory: 8 endpoints x 8 bytes of buffer table = 0x40, then 4 x 64-byte buffers
  HAL_PCDEx_PMAConfig(&hpcd, 0x00, PCD_SNG_BUF, 0x040);
  HAL_PCDEx_PMAConfig(&hpcd, 0x80, PCD_SNG_BUF, 0x080);
  HAL_PCDEx_PMAConfig(&hpcd, 0x81, PCD_SNG_BUF, 0x0C0);
  HAL_PCDEx_PMAConfig(&hpcd, 0x01, PCD_SNG_BUF, 0x100);

  HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
  HAL_PCD_Start(&hpcd);
  mscActive = true;

  mscPullup(true);                                      // ...then D+ goes high: host starts enumeration
  return true;
}

static void usbMscStop(void) {
  if (!mscActive) return;
  mscActive = false;
  HAL_PCD_Stop(&hpcd);                                  // powers the USB macrocell down
  HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
  __HAL_RCC_USB_CLK_DISABLE();
  mscPullup(false);                                     // host sees the device disappear
}