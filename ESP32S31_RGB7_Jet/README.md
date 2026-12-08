# ESP32S31_RGB7_Jet

This is an application of CubeCoders' Jet (https://github.com/CubeCoders/Jet) 3D rendering library,
ported from ESP32S31_NT35510_Jet to the Waveshare ESP32-S3-Touch-LCD-7 with an ESP32-S31-WROOM-1.

## Hardware

- Waveshare ESP32-S3-Touch-LCD-7 (VER1.1), module replaced with ESP32-S31-WROOM-1 (N16R16V)
- 7" 800x480 RGB LCD, 16-bit RGB565, PCLK 20MHz (~49 Hz refresh)
- GT911 capacitive multi-touch, CH422G I/O expander (backlight, resets)
- Pin assignment: see `main/lcd_port.c`

## Features

- 3D objects (plane, cube, sphere) are rotating, 49 FPS (refresh-rate limited).
- The driver's two PSRAM frame buffers are used directly by Jet and swapped at frame end (no tearing).
- One-finger drag rotates the camera, two-finger pinch zooms (logic from FNK0104N_Jet).

## Instruction

Tested with ESP-IDF v6.1 (ESP32-S31 is a preview target).

```
idf.py --preview set-target esp32s31
idf.py --preview build
idf.py --preview -p /dev/ttyACM0 flash monitor
```

`JetConfig.hpp` in the project root is the configuration used for this project and is already
copied to `components/Jet/src/`.

## License

This project is open-source and released under the **GNU General Public License v3.0 (GPL-3.0)** for non-commercial and educational purposes.

### Component Licenses & Attributions

* **Jet 3D Engine**: Created by [CubeCoders](https://cubecoders.com/).
  * The `components/Jet` directory is subject to the original licensing terms set by CubeCoders.
  * **Commercial Use Notice**: According to CubeCoders' licensing terms, if you plan to use this software or its Jet engine component for commercial purposes, you are required to either release your source code under a compatible open-source license or purchase a commercial license from the original author.
