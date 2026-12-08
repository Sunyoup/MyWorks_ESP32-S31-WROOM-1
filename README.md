# MyWorks_ESP32-S31-WROOM-1

Experiments with the **ESP32-S31-WROOM-1** module, hand-soldered onto boards that were designed for the ESP32-S3-WROOM-1.
All examples are ESP-IDF v6.1 projects (ESP32-S31 is a *preview* target).

```
idf.py --preview set-target esp32s31
idf.py --preview build
python -m esptool --chip esp32s31 -p <port> -b 921600 --no-stub write-flash @build/flash_args
```
`--no-stub` is needed with the current esptool for ESP32-S31.

---

## 1. ESP32-S31-WROOM-1 on an ESP32-S3 DevKit

<img src="Devkit_S31.jpg" width="320" alt="ESP32-S31-WROOM-1 on an ESP32-S3-DevKitC style board">

The ESP32-S31 is a dual-core RISC-V SoC with Wi-Fi 6 (2.4 GHz only), Bluetooth LE 5.4 and IEEE 802.15.4.
The module used here is **N16R16V** (16 MB flash, 16 MB Octal PSRAM, run at 250 MHz).

The ESP32-S31-WROOM-1 has the same size and edge-pin layout as the ESP32-S3-WROOM-1, so it can replace the S3 module on an ESP32-S3-DevKitC style board. Things to know:

- **GPIO numbers differ.** The header silkscreen shows S3 numbers. The same pads are other GPIOs on the S31 (e.g. S3 IO4 → S31 GPIO2).
- **Inner pads.** The S31 has 20 extra GPIO pads (GPIO8–19, 48–53, USB HS D+/D−) around the center GND pad. Cover them with Kapton tape and solder only the GND pad and the edge pins.
- **Strapping pins.** BOOT is GPIO61 (the S3 IO0 position). GPIO36 selects VDD_SPI and must not be low at boot. GPIO60 must be high for UART download mode (low → USB-only download).
- **USB.** The S3 IO19/IO20 positions become the S31 USB-Serial-JTAG (GPIO33/34): flashing, logs and JTAG work through the DevKit's "USB" port. The USB OTG/Host controller is only on the inner HS pads, so it is not usable on this board.
- `pad_test` checks every pad for shorts after soldering.

## 2. S31 DevKit + NT35510 4.0" display

<img src="Devkit_S31_NT35510.jpg" width="640" alt="S31 DevKit driving a 4.0 inch NT35510 display">

A 4.0" 800×480 NT35510 display (MAR4018, Arduino Mega shield) on a perfboard, driven over a 16-bit Intel 8080 bus with `esp_lcd` (PCLK 26.67 MHz), plus an XPT2046 resistive touch.
The wiring is shared with an ESP32-S3 DevKit (same header positions), with two changes so that the S31 USB-JTAG pins stay free: D12 moved from header "19" to "21", and T_IRQ from "20" to "8". Touch MISO moved from "13" to "9" to avoid the S31 GPIO36 strapping pin.

- The S31 output edges are fast. A **~59 Ω series resistor on WR** removed ringing that corrupted fast-changing pixels (e.g. white text on black).

## 3. Waveshare ESP32-S3-Touch-LCD-7 with an ESP32-S31-WROOM-1

<img src="Fix485_01.jpg" width="640" alt="Waveshare ESP32-S3-Touch-LCD-7 with the S31 module">

The ESP32-S3-WROOM-1 on a Waveshare ESP32-S3-Touch-LCD-7 (VER1.1) was replaced with an ESP32-S31-WROOM-1.
Board: 7" 800×480 RGB LCD (16-bit RGB565), GT911 touch, CH422G I/O expander (backlight, resets, SD CS, USB/CAN select), TF card, RS485, CAN, I2C header, CH343 USB-UART.

Changes needed:

- **Remove R104** (10 kΩ pull-down on the S3 IO45 position = S31 GPIO60). Otherwise UART auto-download enters USB-only download mode.
- **RS485 fix (board design issue, also on the S3).** The SP3485 (U6) is powered from 5 V, and its RO output drives GPIO15 (S31 GPIO0) directly at about 4.9 V. U6 pin 8 was lifted and connected to 3.3 V (the 3V3 end of R74). RO is now 3.3 V and RS485 still works at 115200 bps.

<img src="Fix485_02.jpg" width="480" alt="SP3485 VCC moved to 3.3 V">

Verified on the S31: RGB LCD (PCLK 20 MHz, ~49 Hz), GT911 multi-touch, SD card, RS485/Modbus, **CAN FD 2 Mbps** (500 k / 2 M, data-phase sample point 70 %), Wi-Fi 6 scan, WS2812 on the sensor header.

## 4. Examples

| Folder | Board | Description |
|---|---|---|
| `hello_world` | S31 DevKit | ESP-IDF hello_world, first bring-up |
| `pad_test` | S31 DevKit | Solder check: reads every pad with pull-up/pull-down to find shorts |
| `ESP32S31_NT35510_Jet` | S31 DevKit + NT35510 | Jet 3D renderer demo, drag to rotate |
| `ESP32S31_RGB7_Test` | 7" board | Test modes (`TEST_MODE`): RGB patterns, touch, SD, WS2812, RS485 echo, Modbus relay, CAN FD, Wi-Fi scan |
| `MovingIcons_RGB7_S31` | 7" board | 100 rotating/zooming sprites, **40 FPS** (S3 + LovyanGFX: ~10 FPS) |
| `ESP32S31_RGB7_LVGL` | 7" board | LVGL 9.3 with touch, `lv_demo_widgets` / `lv_demo_benchmark` (avg **38 FPS**) |
| `ESP32S31_RGB7_Jet` | 7" board | Jet 3D demo, **49 FPS**, one-finger rotate and two-finger pinch zoom |
| `ESP32S31_RGB7_RelayUI` | 7" board | Modbus RTU 4-channel relay control (below) |

**ESP32S31_RGB7_RelayUI**

<img src="ModbusRTU_4channel_Relay.jpg" width="320" alt="Modbus RTU 4-channel relay module">

- Controls a Modbus RTU 4-channel relay module over RS485 (9600 8N1, address 1). Write with function 0x05. Read with 0x01/0x02 in units of **8** (this module returns a malformed reply when asked for 4).
- LVGL touch screen: relay buttons show the state actually read back, input LEDs, ALL ON/OFF.
- Wi-Fi STA setup with the LVGL touch keyboard (scan list, SSID/password stored in NVS, disconnect).
- Web server: the URL is shown in the screen corner. The web page and the touch screen stay in sync in real time over a WebSocket.
- Relay names can be edited with the touch keyboard (Rename button or long press) and are shown on the web page too.

## License

MIT (see `LICENSE`), except folders that have their own LICENSE file:
`ESP32S31_NT35510_Jet/` and `ESP32S31_RGB7_Jet/` are GPL-3.0, and their `components/Jet/` ([CubeCoders Jet](https://github.com/CubeCoders/Jet)) is AGPL-3.0.
`hello_world` is the ESP-IDF example. MovingIcons is ported from a LovyanGFX example sketch.
