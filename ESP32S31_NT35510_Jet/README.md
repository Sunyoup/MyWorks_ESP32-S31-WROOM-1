# ESP32S31_NT35510_Jet

This is an application of CubeCoders' Jet (https://github.com/CubeCoders/Jet) 3D rendering library,
ported from FNK0104S_Jet (ESP32-S3 + ST7796 SPI) to ESP32-S31 + NT35510 16-bit parallel display.

## Hardware

- ESP32-S31-WROOM-1 (N16R16V) soldered on an ESP32-S3-DevKitC-1 style board
- 4.0" NT35510 800x480 display module (MAR4018), 16-bit Intel 8080 bus, PCLK 26.67MHz
- XPT2046 resistive touch (single point)
- Pin assignment: same header positions as the ESP32-S3 DevKit, renumbered to ESP32-S31 GPIOs
  (see `main/lcd_port.c`)

## Features

- 3D objects (plane, cube, sphere) are rotating.
- The camera viewpoint can be moved using touch and drag.
  (Pinch zoom of the original is removed because XPT2046 supports only one touch point.)

## Instruction

Tested with ESP-IDF v6.1 (ESP32-S31 is a preview target).

```
idf.py --preview set-target esp32s31
idf.py --preview build
idf.py --preview -p /dev/ttyUSB0 flash monitor
```

`JetConfig.hpp` in the project root is the configuration used for this project and is already
copied to `components/Jet/src/`.

## License

This project is open-source and released under the **GNU General Public License v3.0 (GPL-3.0)** for non-commercial and educational purposes.

### Component Licenses & Attributions

* **Jet 3D Engine**: Created by [CubeCoders](https://cubecoders.com/).
  * The `components/Jet` directory is subject to the original licensing terms set by CubeCoders.
  * **Commercial Use Notice**: According to CubeCoders' licensing terms, if you plan to use this software or its Jet engine component for commercial purposes, you are required to either release your source code under a compatible open-source license or purchase a commercial license from the original author.
