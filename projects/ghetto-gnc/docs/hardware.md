# Bench hardware and wiring

## Cabin

The cabin unit is the Elecrow CrowPanel Advanced 5-inch DHE04005D (800 × 480, ESP32-P4). Power and program it at **USB-C UART0**. Disconnect power before moving sensor cables. [Cabin photo wiring guide](wiring/CrowPanel5-cabin-sensor-wiring.png) · [Scalable diagram](wiring/CrowPanel5-cabin-sensor-wiring.svg)

| Panel connector | Connections |
| --- | --- |
| UART1, selector set to UART1 | RX1 → BNO085 SDA, TX1 → BNO085 SCL, 3V3 → VIN, GND → GND. Jumper the IMU’s own 3Vo to P1 and leave P0 open. This selects full UART mode. |
| I2C1 | 3V3 → BMP580 VIN, GND → GND, SDA → SDA and SCL → SCL. The spare four-pin screen cable connects the panel to the BMP580. A STEMMA QT cable daisy-chains the VEML7700. |

Mount the IMU with +X forward and +Z up as a starting orientation. Set the final mounting reference in **Settings → Alignment**. The cabin chain needs no separate hub. [BNO085 pin functions](https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085/pinouts)

## Sensor pod

Use the ELEGOO ESP32 and a 30-row breadboard, powered from USB or a USB bank. With USB facing row 1, the board occupies **A1–A15 and I1–I15**. Install the low-profile B-column jumpers before seating the board. The drawing labels both ends of all ten jumpers. [Full-size pod breadboard diagram](wiring/USB-VIN-pod-layout.png)

| Connection | Bench wiring |
| --- | --- |
| BMP585 static pressure | QT hub in C21–C24, ordered VIN, GND, SCL, SDA. Use 3.3 V, D22 for SCL and D21 for SDA. Connect the ported BMP585 to any hub socket with an intact QT cable. |
| LR1200E2 | Original six-position, 0.8 mm JST SUR harness. Five connections are used, as listed below. Verify pin numbering by continuity from the keyed plug. |
| Future pitot | Rows A26–A29 are reserved for the Matek lead. Confirm supply and I²C signal levels for the delivered unit before wiring. |

| Laser pin | Signal | Breadboard | ESP32 connection |
| --- | --- | --- | --- |
| 1 | GND | J25 | GND |
| 2 | VCC | J26 | USB-fed VIN |
| 3 | NC | — | Insulate any loose lead |
| 4 | TXD, laser output | J27 | RX2 / GPIO16 |
| 5 | RXD, laser input | J28 | TX2 / GPIO17 |
| 6 | SW-SHOT, enable | J29 | 3V3 |

Before mating the harness, measure I26 relative to I25 for about 5 V and G29 relative to I25 for about 3.3 V. Disconnect USB to seat the plug. On this board the meter read **4.85 V at VIN with the laser connected**. Startup transients and the power budget with the future pitot installed still need measurement. [ERDI interface](https://erdilrf.com/docs/models/lr1200e2/)

## Planned additions

The pod will carry the Matek differential-pressure sensor and pitot-static plumbing. Its BMP585 measures absolute static pressure. The cabin is the intended location for the GEPRC M10 Nano GNSS receiver, with the NEO-F10N and ANN-MB5 antenna as a possible later combination. Bench checkout of either receiver and any aircraft installation are pending.
