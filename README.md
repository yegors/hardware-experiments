# Hardware projects

| Project | Hardware and workflow |
| --- | --- |
| [Phaser radar](projects/phaser-radar/README.md) | Analog Devices CN0566 Phaser, PlutoSDR, and Raspberry Pi. Python for processing, calibration, and the GUI. |
| [Ghetto GNC](projects/ghetto-gnc/README.md) | Experimental flight display with ESP32/BNO085 attitude and heading, a DA40 NG simulator, air-data tapes, GPS guidance, and laser-height callouts. |

Each project owns its source, dependencies, build and run commands, and design notes under `projects/<name>/`. Store third-party datasheets, imported examples, and reference data under [`references/`](references/README.md). Put utilities used across projects in `tools/` and keep hardware-specific scripts with their project.

## Toolchains

Use the Arduino CLI already bundled with Arduino IDE for Arduino sketches. The [Ghetto GNC compass profile](projects/ghetto-gnc/firmware/BNO085_Compass/sketch.yaml) pins the board, ESP32 core, and libraries. The [project guide](projects/ghetto-gnc/README.md) gives commands for compiling, flashing, and opening serial output. The IDE can still open the sketch for interactive work. [Arduino CLI build profiles](https://docs.arduino.cc/arduino-cli/sketch-project-file/)

For a new target, start with the board vendor's examples and choose its toolchain in that project's README. Elecrow publishes both Arduino and ESP-IDF examples for the 5-inch ESP32-P4. Use the vendor display example to establish a working baseline when that target is brought up. PlatformIO is an option for projects whose boards and frameworks it supports. [Elecrow board guide](https://www.elecrow.com/wiki/CrowPanel_Advanced_5inch_ESP32-P4_HMI_AI_Display_800x480_IPS_Touch_Screen_with_WiFi_6.html) · [ESP-IDF CLI](https://docs.espressif.com/projects/esp-idf/en/stable/esp32p4/api-guides/tools/idf-py.html) · [PlatformIO Core CLI](https://docs.platformio.org/en/latest/core/index.html)
