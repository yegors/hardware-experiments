# Pod telemetry and laser height

## From beam to display

1. The pod runs the LR1200E2 in continuous mode. Each complete range reply gets its own sequence and pod UART timestamp. Pressure updates and repeat Wi-Fi packets cannot turn a cached shot into a new measurement.
2. The panel estimates the difference between board clocks using short Wi-Fi round trips. It estimates acquisition time by subtracting half the shorter of the measured single-shot turnaround and observed reply period from the UART timestamp. If the startup probe times out, it uses half the period. The laser supplies no optical timestamp.
3. The cabin interpolates between calibrated IMU attitudes bracketing the estimated shot time. For a fixed belly mount pointing down at wings level, vertical feet equal `range_m × cos(bank) × cos(pitch) / 0.3048`. Over sloping ground this gives the vertical separation to the surface the beam struck.
4. The main display filters height and height rate using the actual sample interval and a 0.32 s time constant. A return more than 8 ft below the prediction appears immediately in amber. A second closer return establishes the new height. If the next shot returns to the previous track, the isolated low reading drops out. **Sensors → Pod sensors → Range** always reports unfiltered beam distance in metres.

| Main AGL | Meaning |
| --- | --- |
| `21 ft` | Filtered vertical height from fresh laser and attitude data. |
| `300* ft` | Geometric correction exceeded 50 ft on this shot, measured before filtering and rounding. |
| **TILT LIM** | Combined beam tilt reached 45° from vertical. Bank and pitch can reach the limit together even when each is below 45°. |
| **INOP** | No usable range, synchronized timing or attitude. An explicit no-return clears the number immediately at usable tilt. Silence expires a shot after 2.5 measured intervals plus 100 ms, bounded to 350–1,250 ms. Reacquisition starts with a fresh measurement. |

## Diagnose the link

The pod hosts a single-client Wi-Fi access point on channel 6. The cabin saves its selected hardware address. UDP replies echo the request challenge and include per-sensor validity flags. Timed protocol v3 also carries pod boot identity, shot sequence and clock samples. Older protocol versions can supply basic data. Time-aligned panel AGL requires v3. A general feed can expire after 3.5 s even while Wi-Fi is associated. Laser freshness uses its shorter independent timer. Pairing uses a shared bench credential. [Wire format](../firmware/libraries/GncPod/src/GncPod.h)

In **Pod sensors**, **No return** means the laser replied but did not acquire a target. For silence or an invalid frame, inspect UART bytes, supply, enable and crossed TX/RX. The optional angle result and power-on self-test show what the pod actually observed. The same page shows BMP585 raw registers and pressure, and Matek status/counts when attached. On cabin USB, send `g` to compare raw metres, filtered feet, sequence, sample age, observed period, timing probe and network round trip. Send `p` for pairing and feed status.

For a geometry check, fix the IMU and pod together over a measured flat surface. Tilting only the cabin IMU while the laser points at a stationary wall intentionally changes the computed height. The hallway test verified transport and display. Absolute accuracy over terrain and timing under aircraft motion remain open.
