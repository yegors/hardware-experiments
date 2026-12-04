# Ghetto GNC

Ghetto GNC is a bench prototype of a primary flight display for a Diamond DA40 NG. The 5-inch touchscreen runs the instruments and reads attitude and cabin pressure locally. A separately powered wireless pod measures distance to the surface in its laser beam and samples static pressure. The intended package adds pitot airspeed at the pod and GNSS position and ground track in the cabin.

## What works today

| Function | Source | Bench status |
| --- | --- | --- |
| Attitude, heading, turn and G | Cabin BNO085 | Live. The heading ribbon identifies its reference and calibration quality. |
| Altimeter and vertical speed | Cabin BMP580 | Live. Tap the barometric setting above the altitude tape to change it. The VEML7700 also reports light in diagnostics. |
| Height above ground (AGL) | Pod LR1200E2 laser + cabin attitude | Live. Sensors shows raw metres. The main display shows filtered vertical feet and flags excessive tilt or loss of return. |
| Pod static pressure and link | Ported BMP585 + ESP32 Wi-Fi | Live pressure and temperature. The cabin remembers the paired pod and reconnects when it powers up. |
| Indicated airspeed | Planned Matek ASPD-4525 and pitot-static probe | Raw diagnostic reader implemented. Installation, calibration and live IAS are pending. |
| Navigation | Planned GEPRC M10 Nano in the cabin | Position, ground track and Direct-To can be exercised in the simulator. Receiver integration is pending. |

The DA40 NG simulator runs on the touchscreen without the pod. The Windows visualizer provides a separate desktop preview and accepts USB telemetry from an ESP32 IMU bench sketch. The 3.5-inch CrowPanel is on hand. The hardware-tested display target is the 5-inch ESP32-P4.

**Last bench check · 2026-12-04.** Both boards ran together over Wi-Fi. A 7.8 m hallway return produced 21 ft on the panel at approximately 16° roll and 29.5° pitch. The hallway test exercised the full data path. In-flight accuracy, pod alignment and performance over real terrain still need validation.

## Screens

| Live cabin display · 21 ft AGL | Raw pod diagnostics · 8.1 m laser return |
| --- | --- |
| [![Live cabin attitude display](docs/screens/live.png)](docs/screens/live.png) | [![Raw laser return and pod static pressure](docs/screens/pod-sensors.png)](docs/screens/pod-sensors.png) |

These are separate captures from the 5-inch panel during the hallway test. The simulator below previews the airspeed and GPS indications planned for the complete system.

[![DA40 NG touchscreen simulator showing IAS, altitude, AGL and GPS](docs/screens/sim-flight.png)](docs/screens/sim-flight.png)

<details>
<summary>View setup, diagnostics, warnings and navigation screens</summary>

The equipment screen was captured on the panel. The other examples use the current CrowPanel or Windows renderer with sample inputs. Select any image for full resolution.

| Alignment | Compass calibration |
| --- | --- |
| [![Alignment](docs/screens/alignment.png)](docs/screens/alignment.png) | [![Compass calibration](docs/screens/compass.png)](docs/screens/compass.png) |
| **Cabin motion**<br>[![Cabin motion](docs/screens/motion.png)](docs/screens/motion.png) | **Cabin pressure and light**<br>[![Cabin pressure and light](docs/screens/air-light.png)](docs/screens/air-light.png) |
| **Equipment status**<br>[![Equipment status](docs/screens/equipment.png)](docs/screens/equipment.png) | **Discover a pod**<br>[![Discover a pod](docs/screens/discovery.png)](docs/screens/discovery.png) |
| **Paired pod**<br>[![Paired pod](docs/screens/paired.png)](docs/screens/paired.png) | **Display settings**<br>[![Display settings](docs/screens/display.png)](docs/screens/display.png) |
| **Altimeter setting**<br>[![Altimeter setting](docs/screens/altimeter.png)](docs/screens/altimeter.png) | **Simulator controls**<br>[![Simulator controls](docs/screens/simulator.png)](docs/screens/simulator.png) |
| **Simulated speed and bank alerts**<br>[![Simulated speed and bank alerts](docs/screens/speed-alert.png)](docs/screens/speed-alert.png) | **Simulator Direct-To keypad**<br>[![Simulator Direct-To keypad](docs/screens/direct-to.png)](docs/screens/direct-to.png) |
| **Windows lateral guidance**<br>[![Windows lateral guidance](docs/screens/desktop-direct.png)](docs/screens/desktop-direct.png) | **Windows waypoint editor**<br>[![Windows waypoint editor](docs/screens/desktop-keypad.png)](docs/screens/desktop-keypad.png) |

</details>

## Start here

- **Assemble the bench** — [Cabin connectors, pod breadboard and harness pinout](docs/hardware.md).
- **Build or test** — [Flash the two boards, identify ports and check live readings](docs/bring-up.md).
- **Use the panel** — [Pair the pod, align the IMU, set pressure and try the simulator](docs/panel.md).
- **Investigate a range reading** — [Raw frames, timing, AGL filtering and validity flags](docs/ranging.md).
- **Run the Windows preview** — [Launch instructions and supported input](docs/windows.md).
- **Change the design** — [Decision log](docs/decisions.md) and [component manuals and aircraft references](../../references/ghetto-gnc/README.md).

Next integration work is to characterize the Matek against a known pressure difference, bring up the GNSS receiver, and compare laser height with a measured reference while the pod and cabin IMU move together.
