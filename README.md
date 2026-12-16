# Thermal_Imager_Custom_Firmware

Custom firmware for the **GD32F1-based thermal imager** (STM32F103C8-family MCU, Arduino framework via PlatformIO).

The firmware drives a 320x240 LCD, reads an MLX90640 thermal sensor, stores captured images in external SPI flash, and exposes the device over USB as either a **mass-storage** (MSC) host or a **webcam** (UVC).

## Features

### Display

- 320x240 LCD driven through a bit-banged parallel LCD controller interface (custom `writeCmd`/`writeData`/`setWindow` helpers).
- Built-in 5x7 font and RGB565 color palette LUTs (Rainbow, Ironbow, WhiteHot, Lava).
- Crosshair overlay modes (ALL / CENTER / MIN-MAX / OFF), 0 deg / 180 deg rotation, HUD overlay modes (Full / Minimal / Off).
- The live LCD maps all 32x24 samples through 4x spatial interpolation into 2x2 display blocks, and updates only the thermal image and HUD; static margins and palette bar are left untouched to reduce LCD bus work. UVC retains its full interpolated renderer.

### Thermal sensing (MLX90640)

- MLX90640 on a software I2C bus (bit-banged, address 0x33).
- Calibration (832 words) read from the sensor EEPROM; two 768-word subpages are consumed to build each 768-pixel thermal image. The full-image rate is half the sensor subpage refresh rate.
- The settings menu selects the nominal full-image rate; the live HUD reports the measured rate of completed thermal images.
- In UVC mode the HUD's `FPS:` value is the measured rate of completed thermal images; it can be below the USB stream rate while frames repeat the latest sensor image.
- Live mode caps the 32 Hz target at a 16 Hz sensor full-image setting to avoid subpage aliasing on the MCU; UVC configures the sensor for twice the selected stream rate so both subpages can produce each full thermal image.
- Min/max tracking, center-pixel readout, emissivity setting (50..100 %), optional denoise (3x3 box filter + temporal smoothing), Celsius/Fahrenheit toggle, auto/locked temperature scale.
- The committed temperature grid uses Q8 fixed-point values (1/256 deg C) for bad-pixel repair, smoothing, and extrema tracking, reducing per-frame float work while retaining sub-centidegree precision.
- Crosshair MIN/MAX positions are derived from the fixed-point grid (tFixed) extrema, matching the rendered values.
- Battery percentage is cached; it is re-read from the battery ADC at most once every 8 committed frames.

### Images

- Up to 71 images, each a BMP (54-byte file header + 320x240x3 pixels) stored in the XT25F128B SPI flash (SPI1, CS = PA4).
- Slots are 233472 bytes; image data starts at flash offset 0x10000.
- Image flash helpers (`flashRead`, `flashEraseSector`, `flashProgramPage`) abort early if the SPI status indicates an error (CRCERR/MODF/OVR).
- Save with B1 short; browse in the on-device gallery; delete with B2 long in the gallery or "Clear All Images" in the settings menu.

### Settings

- 15 settings persisted in flash (magic 0x54485233, CRC-checked). Defaults: 2 Hz full-image rate (4 Hz sensor subpage refresh), 18-bit resolution, crosshair ALL, Rainbow palette, Celsius, 0 deg, Full HUD, 95% emissivity, MSC USB, auto scale, denoise on, normal UVC, 320x240 @ 4 fps.
- Settings menu: B1 short cycles the selection, B2 short edits the value, hold exits and saves.

### USB

- MSC mode: virtual FAT16 (volume "THERMALCAM") exposing the saved images as `IMG_000.BMP`, `IMG_001.BMP`, ...
- UVC mode: UVC 1.1, uncompressed YUY2 over USB bulk, 320x240 @ 4 fps or 160x120 @ 16 fps, with optional mirroring.

## Hardware

| Function | Pin | Notes |
|---|---|---|
| LCD control | CS PA3, RS PA2, WR PC15, RD PC14, RST PC13, BL PA8 | 320x240 LCD |
| MLX90640 I2C | SDA PA15, SCL PA9 | Software I2C, device address 0x33 |
| Image flash | CS PA4 | XT25F128B on SPI1 |
| Buttons | PA1 | Two-button resistor ladder (ADC1 channel 1) |
| Battery | ADC1 channel 0 | Battery percentage in HUD |
| USB D+/D- | PA11 / PA12 | PCD USB peripheral |
| Pull-up | PB9 | Configured via `MSC_DP_PULLUP_PIN`/`MSC_DP_PULLUP_ON_LEVEL` |

## Controls

| Input | Live mode | Menu | Gallery | USB mode |
|---|---|---|---|---|
| B1 short | Save current frame as BMP to flash | Cycle setting selection | Next image | Exit |
| B1 long | Toggle freeze (hold thermal updates) | Exit (save settings) | Exit | Exit |
| B2 short | Open settings menu | Edit selected setting | Previous image | Exit |
| B2 long | Open USB mode (MSC or UVC) | - | Delete current image | Exit (hold any button) |

- Long-press threshold: 500 ms. B1 fires when the ADC is below `BTN_SAVE_MAX` (1500); B2 fires when the ADC drop from idle exceeds `BTN_USB_MIN_DROP` (150).
- Button polling: buttons are polled by `takeButtonEvent()` each loop iteration, plus while waiting for an MLX subpage in `mlxWaitAndReadSubpage()`; there is no duplicate polling in the main loop.

## Settings menu

15 items, cycled with B1 short, edited with B2 short:

1. Full Image Rate: 0.25Hz, 0.5Hz, 1Hz, 2Hz, 4Hz, 8Hz, 16Hz, 32Hz
2. ADC Resolution: 16-bit, 17-bit, 18-bit, 19-bit
3. Crosshair: ALL, CENTER, MIN/MAX, OFF
4. Palette: Rainbow, Ironbow, WhiteHot, Lava
5. Temp Unit: Celsius / Fahrenheit
6. Rotation: 0 deg / 180 deg
7. HUD Overlay: Full, Minimal, Off
8. Emissivity: 50..100% (step 5)
9. Temp Scale: Auto / Locked
10. Denoise: On / Off
11. USB Mode: USB MSC / UVC Cam
12. UVC Res: 320x240 @ 4 fps / 160x120 @ 16 fps
13. UVC Flip: Normal / Mirror
14. Gallery: view saved images
15. Clear All Images: press B2 to erase all

## USB interfaces

### MSC mode (USB mass storage)

- Standard USB mass storage (PCD) with 512-byte sectors.
- A virtual FAT16 filesystem is built on the fly: boot sector ("THERMALCAM", FAT16), FATs, root directory, and the image data area.
- Each used image slot appears as `IMG_000.BMP`, `IMG_001.BMP`, ... with size 54 + 320*240*3 bytes.

### UVC mode (USB webcam)

- UVC 1.1, uncompressed YUY2.
- Frame interval: 2,500,000 (4 fps for 320x240); 625,000 (16 fps for 160x120), in 100 ns units.
- The sensor refresh is temporarily set to twice the selected stream frame rate (two sensor subpages per full image), then restored to its configured rate when UVC stops.
- UVC uses the same MLX calculation and frame commit as live mode. The 320x240 raster matches the live interpolation; 160x120 uses a lighter two-sample interpolation for throughput.
- Bulk endpoint on streaming alternate setting 0: 64-byte USB packets carry UVC payload transfers of up to 1282 bytes (2-byte header + 1280 image bytes) from an SRAM buffer. UVC endpoint 1 uses two PMA buffers serviced by a GD32-specific packet refill path; frame starts are paced from USB SOF timing.
- The uncompressed YUY2 stream includes a color-matching descriptor for its BT.601 YUV matrix.
- Emitted frames are the LCD-rendered images (including HUD overlays), produced by the scanline render functions; UVC Flip mirrors the frame.

## Storage layout

- Configuration block at flash address 0x000000 (magic 0x54485233, CRC-checked).
- Image area at offset 0x10000: 71 slots of 233472 bytes.
- Slot usage is detected from the "BM" signature at each slot start; deleted slots are erased lazily.

## Build and flash

`platformio.ini` uses the `gd32f103c8` environment:

- platform: ststm32, board: genericSTM32F103C8, framework: arduino
- upload protocol: blackmagic, upload port: 192.168.4.1:2345
- debug tool: blackmagic, debug port: 192.168.4.1:2345

Build (and flash, since upload uses BlackMagic):

```sh
pio run -e gd32f103c8
```

## ESP32 BlackMagic probe (flashing and debugging)

Flashing and debugging use the BlackMagic protocol through an ESP32-based probe (project: `/home/mediolivier/Projects/Thermal_Imager_Hack/esp32_blackmagic`). The probe runs a WiFi soft AP (SSID `blackmagic`, password `sesam1234`) and listens on TCP port 2345.

Setup:

1. Build and flash the probe from its own directory:
   ```sh
   cd /home/mediolivier/Projects/Thermal_Imager_Hack/esp32_blackmagic
   pio run -e esp32dev
   ```
   Notes: the probe is developed for ESP32-C3/S3; if the build fails, set `board = esp32s3-qio` or disable the ESP watchdog (menuconfig: Component config → ESP System Settings → Initialize Task Watchdog Timer on startup).
2. Connect the PC to the probe's WiFi AP (SSID `blackmagic`, password `sesam1234`). The probe's AP IP is `192.168.4.1`.
3. From the firmware project, `pio run -e gd32f103c8` flashes the firmware via BlackMagic to `192.168.4.1:2345` (this is the upload configured in `platformio.ini`).
4. Debug with the PlatformIO debug configuration (`debug_tool = blackmagic`, `debug_port = 192.168.4.1:2345`) or manually in gdb:
   ```sh
   arm-none-eabi-gdb .pio/build/gd32f103c8/firmware.elf
   target extended-remote 192.168.4.1:2345
   ```
   Then `monitor swd_scan`, `attach 1`, and `load .pio/build/gd32f103c8/firmware.elf` (see the session log below).

## Debugging and recovery

The GD32 is addressed over the BlackMagic protocol at `192.168.4.1:2345`. GDB helper scripts (run from the project directory):

- `catch_and_flash.py` - scans for the GD32 (`monitor swd_scan`), attaches, disables the watchdogs, and flashes `stock_firmware.hex` (stock firmware recovery).
- `dump_g32.py` - dumps the 64 KB stock firmware to `stock_firmware.bin` (incremental; reset the device between chunks).
- `restore_gd32.py` - attaches and flashes `stock_firmware.hex`.
- `auto_scan.py.gdb` - GDB command file to scan for and attach to the GD32.

Debug configurations are also available in `.vscode/launch.json` (PlatformIO debug).

### GDB session example

A typical session against the GD32 over BlackMagic:

```gdb
target extended-remote 192.168.4.1:2345
Remote debugging using 192.168.4.1:2345
(gdb) monitor connect_rst disable
Assert nRST during connect: disabled
(gdb) monitor swd_scan
Target voltage: not supported on this platform.
Available Targets:
No. Att Driver
 1      GD32F1 M3
(gdb) attach 1
Attaching to Remote target
⚠️ warning: No executable has been specified and target does not support
determining executable automatically.  Try using the "file" command.
[Switching to thread 1 (Thread 1)]
0x08003b7e in ?? ()
(gdb) load .pio/build/gd32f103c8/firmware.elf
Loading section .isr_vector, size 0x10c lma 0x8000000
Loading section .text, size 0x9000 lma 0x800010c
Loading section .rodata, size 0xb58 lma 0x800910c
Loading section .init_array, size 0x10 lma 0x8009c64
Loading section .fini_array, size 0x8 lma 0x8009c74
Loading section .data, size 0xd0 lma 0x8009c7c
Start address 0x08007a24, load size 40268
Transfer rate: 1 KB/sec, 894 bytes/write.
(gdb) continue
Continuing.
```

## Files

- `src/main.cpp` - application logic (LCD, MLX90640, images, settings, menu/gallery, USB modes).
- `include/usb_device.h` - USB device implementation (PCD MSC + UVC, virtual FAT16, YUY2 streaming).
- `platformio.ini` - PlatformIO configuration.
- `catch_and_flash.py`, `dump_g32.py`, `restore_gd32.py`, `auto_scan.py.gdb` - GDB helpers.
- `stock_firmware.bin`, `stock_firmware.hex`, `stock.asm` - stock firmware artifacts.
- `include/`, `lib/`, `test/` - PlatformIO template directories.
