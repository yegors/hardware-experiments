# Hardware projects

| Project | Hardware and workflow |
| --- | --- |
| [Phaser radar](projects/phaser-radar/README.md) | Analog Devices CN0566 Phaser, PlutoSDR, and Raspberry Pi. Python for processing, calibration, and the GUI. |
| [Ghetto GNC](projects/ghetto-gnc/README.md) | A 5-inch ESP32-P4 cabin display and wireless sensor pod with live attitude, barometric altitude and laser AGL. A DA40 NG simulator previews airspeed and navigation. |

Each project owns its source, dependencies, build and run commands, and design notes under `projects/<name>/`. Store third-party datasheets, imported examples, and reference data under [`references/`](references/README.md). Put utilities used across projects in `tools/` and keep hardware-specific scripts with their project.

## Toolchains

Use the Arduino CLI bundled with Arduino IDE for Arduino sketches. Ghetto GNC pins the board, ESP32 core and libraries per target. Follow its [build and bench guide](projects/ghetto-gnc/docs/bring-up.md) to compile, flash and check the cabin panel and sensor pod. [Arduino CLI build profiles](https://docs.arduino.cc/arduino-cli/sketch-project-file/)

For a new target, start with the board vendor's examples and document the chosen toolchain in the project README.
