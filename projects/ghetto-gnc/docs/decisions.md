# Decision log

Append an entry when a choice changes wiring, signal meaning or bench procedure. Record the reason and the check that would catch a regression.

| Decision | Reason | What to check |
| --- | --- | --- |
| Use the CrowPanel’s full UART port for the cabin BNO085 and I²C for pressure and light. | Full UART carries orientation, field and motion reports on the panel’s available connector. The BMP580 and VEML7700 can share one QT chain. | Check the selector and IMU mode pins against the cabin diagram. Verify motion and field updates under Sensors. |
| Solder breakout headers and check continuity end to end with power disconnected. | Loose IMU headers caused intermittent power. A damaged breadboard contact opened SCL while both hub and pressure LEDs stayed green. | Probe ESP32 D21 to breakout SDA and D22 to SCL. Check the actual sensor responds on the bus. |
| Give the pod its own ESP32 and power, with direct Wi-Fi to the cabin. | A power bank can run the pod while the cabin stays on USB. Independent clocks make measurement timing part of the data contract. | Power-cycle the paired pod. Check that the cabin reconnects and reports advancing shot sequences. |
| Keep beam range, vertical AGL and barometric altitude separate. | They measure different quantities. Correcting an old range with a new attitude creates apparent height changes. | Compare raw metres in Sensors with timed, corrected feet on the main display. Remove the target and check the AGL flag while pressure continues. |
| Use USB-fed VIN for the present laser bench harness. | The tested pod ranged from USB and a power bank. A handheld voltage reading does not characterize transient margin. | Recheck the rail during startup and with the complete sensor load before sizing pod power. |
