# Ghetto GNC

Ghetto GNC is an experimental flight display for bench testing. An ESP32 and BNO085 provide live attitude and heading to the Windows panel. The DA40 NG preview simulates airspeed, pressure altitude, laser height and GPS while those sensors are being integrated. The original AGL bench sketch projects a simulated range onto the vertical axis.

## Bench hardware

Use one ELEGOO ESP-WROOM-32 development board and an Adafruit BNO085 breakout. Wire them with USB disconnected. On the breakout, pulling `P0` high at power-up selects UART-RVC, and the pad marked `SDA` becomes the serial output. Leave `P1` and `SCL` disconnected. [Adafruit UART-RVC guide](https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085/uart-rvc-for-arduino)

| BNO085 | ELEGOO ESP32 |
| --- | --- |
| `VIN` | `3V3` |
| `GND` | `GND` |
| `P0` | `3V3` |
| `SDA` | `GPIO25` |

## Compile, flash, and read serial output

For compass readings use the separate **BNO085_Compass** sketch and the [SPI breadboard diagram](BNO085-SPI-breadboard.png). With USB unplugged, keep VIN, P0 and P1 at 3.3 V, ground common, and connect SCL→D14, SDA→D25, DI→D13, CS→D27, INT→D26 and RST→D33. Leave BT and 3Vo open. The existing RVC sketch remains available for the original wiring. For the commands below substitute `firmware/BNO085_Compass` and a separate build folder such as `.build/compass` when building or uploading the SPI version. [Adafruit breakout pinout and mode table](https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085/pinouts)

SPI reports calibrated field X/Y/Z in sensor axes (µT), six-axis orientation, and the magnetically referenced nine-axis Rotation Vector. Set Level and Front once for the SPI mount. The ribbon starts on the first usable orientation report and updates its reference automatically as compass quality improves. The relative yaw zero remains independent of magnetic north. SPI and RVC mount settings are saved separately. GPS track and waypoint bearings use degrees true. A comparison against magnetic heading requires local magnetic variation. [BNO08x reference frames and calibration](https://docs.sparkfun.com/SparkFun_VR_IMU_Breakout_BNO086_QWIIC/assets/component_documentation/BNO080_085-Datasheet_v1.16.pdf)

Run these PowerShell commands from the repository root. They use the Arduino CLI on PATH or the executable bundled with the per-user Arduino IDE installation on this PC. The project-local cache is ignored by Git. The ESP32 board package and its tools require several gigabytes of disk space.

```powershell
$ErrorActionPreference = 'Stop'
Set-Location projects/ghetto-gnc
$cli = (Get-Command arduino-cli -CommandType Application -ErrorAction SilentlyContinue).Source
if (!$cli) {
    $cli = Join-Path $env:USERPROFILE 'AppData/Local/Programs/Arduino IDE/resources/app/lib/backend/resources/arduino-cli.exe'
}
$cache = Join-Path (Get-Location) '.arduino-cli'
$env:ARDUINO_DIRECTORIES_DATA = Join-Path $cache 'data'
$env:ARDUINO_DIRECTORIES_DOWNLOADS = Join-Path $cache 'downloads'
$env:ARDUINO_DIRECTORIES_USER = Join-Path $cache 'user'
$env:ARDUINO_BUILD_CACHE_PATH = Join-Path $cache 'build-cache'
$sketch = 'firmware/BNO085_Bench'
$build = '.build/BNO085_Bench'
& $cli compile --profile elegoo-esp32 --build-path $build $sketch
if ($LASTEXITCODE -ne 0) { throw 'Arduino compile failed.' }
```

The first build downloads the versions in [`sketch.yaml`](firmware/BNO085_Bench/sketch.yaml). The compile step runs without a connected board. In other shells, use `arduino-cli` directly with the same flags.

When the bench board is connected, identify its port and substitute it for `COMx`. If several ports appear, compare the list before and after connecting the board. Run the upload after a successful compile.

```powershell
& $cli board list
$port = 'COMx'
& $cli upload --profile elegoo-esp32 --port $port --build-path $build $sketch
if ($LASTEXITCODE -ne 0) { throw 'Arduino upload failed.' }
& $cli monitor --port $port --config baudrate=115200
```

## Ghetto GNC on Windows

Close the Arduino Serial Monitor to release the USB port. Double-click [Attitude.cmd](visualizer/Attitude.cmd), or run this from the repository root in PowerShell. The launcher uses the Windows desktop .NET Framework and the existing bench sketch.

```powershell
.\projects\ghetto-gnc\visualizer\Attitude.cmd
```

The default is `COM6` at 115200 baud. If Windows assigns a different port, append it to the command, for example `Attitude.cmd COM7`. The indicator retries a busy or disconnected port automatically. Closing its window releases the port for Arduino.

1. On the stationary bench, hold the assembly in its intended level mounting attitude and point it in the desired reference direction. Open the upper-right settings cog and choose **Set level** to zero roll, pitch and relative yaw. With acceleration telemetry present, this also records the normal axis from the direction of the resting accelerometer vector.
2. With the assembly level, choose **Set forward direction** from the settings cog. Choose one of its four edges as the nose. Lift that edge at least **15°**, keeping its two corners at the same height. When the prompt changes, lower the edge back to the starting position. Ghetto GNC assigns that edge to positive pitch and zeros relative yaw. Choose **Cancel front calibration** in settings or press **Esc** to abandon the gesture and keep the previous mapping.

### SPI compass and motion checks

Open **Settings → Compass & IMU** or press **Ctrl+M**. This view shows magnetic field strength and the X/Y/Z components in µT alongside calibration quality. Hold the board on several faces, rest it on the bench, then turn it about each axis as the dialog directs. Work away from speakers and the monitor. The firmware requests magnetic field at 50 Hz. **Save to sensor** becomes available when both magnetic field and absolute orientation report at least 2/3 quality. The dialog waits for the BNO085 flash acknowledgement. Leave it open through a USB power cycle to see when quality recovers in a new sensor session. **Level** and **Front** remain separate mount settings. [CEVA calibration procedure](https://cdn.sparkfun.com/assets/8/8/9/3/4/BNO08X-Sesnor-Calibration-Procedure.pdf)

The horizon and relative yaw use the six-axis Game Rotation Vector. The heading ribbon identifies its active reference at the number:

| Ribbon | Reference |
| --- | --- |
| Amber **+15° REL** | Live turn from the session or level zero. Signed tick labels follow the selected nose. |
| Amber **357° MAG EST** | Fresh magnetic estimate. Accuracy is low or the magnetic solution is still being confirmed. |
| White **359°M** | Both field and magnetic orientation report medium or high accuracy. The current SPI stream must sustain this for 0.8 s. |
| Amber **007° GYRO 1s** | Live inertial yaw carries the last qualified magnetic reference forward. The age counts from that magnetic observation. After 10 s the ribbon selects a fresh estimate or relative yaw. |

A lost orientation feed blanks the ribbon. Reconnecting, leveling, changing the front edge, or restarting the IMU clears the in-memory reference. The IMU can retain its calibration through **Save to sensor**. The display acquires the current direction afresh on startup. On the bench, compare the tilt difference shown in setup as you move the assembly. Both orientation solutions share inertial sensors and can be affected by sustained acceleration.

The live ground lattice provides a rotational reference. Turn the level board clockwise and a grid crossing ahead moves left under the fixed aircraft symbol. In air-data simulation the lattice also translates with the simulated GPS position and scales with simulated height above a flat plane.

After alignment, tilt the stationary board right-wing-down. The ball should move right and settle. Then keep the board level and turn the nose clockwise as seen from above. The turn cue should move right. Its marker and numeric rate use the trailing one-second time-weighted mean of gyro-derived turn rate. The marker leaves zero at 0.25°/s and returns below 0.15°/s in either direction. The digits settle to tenths and refresh at most every 0.2 s during a sustained turn. The two outer ticks mark ±3°/s. A stale gyro blanks the indication and low gyro quality colors it amber. Setup also shows body roll rate, gravity and gravity-compensated linear acceleration in sensor axes. **Record sensor CSV** captures timestamped samples while setup is open.

The ESP32 sends 25 frames/s at 115200 baud. Each `I2` frame contains the ESP32 transmit-start time in microseconds followed by seven groups in order: game quaternion, magnetic quaternion, magnetic field, specific force, gyro, linear acceleration and gravity. Groups contain receipt age in microseconds, SH-2 quality and XYZ or quaternion XYZW. An empty group means missing or stale. The final group carries session and optional air/GPS fields. The Windows display continues to read the earlier UART and SPI text formats.

For future range input, attach `laser_us`, `laser_ft`, and a measured unit beam direction `beam_x/y/z` to that final group. Use the same ESP32 monotonic clock for both sources, with the beam in untrimmed forward/right/down sensor coordinates (+X/−Y/−Z of the breakout). The display interpolates between bracketing attitude samples in the same session and projects the slant range onto vertical. It suppresses unbracketed, stale and upward-looking results. The current SPI driver timestamps reports on ESP32 receipt. Hardware range latency, beam alignment and accuracy still need measurement with the pod. This bench projection assumes locally level ground.
3. Raise the nose and check that the horizon moves down. Lower the right side and check that the horizon banks left. The amber wings stay fixed. Long pitch marks are 10° apart and short marks are 5°.

Level trim, front edge and the measured normal axis are saved per COM port in `%LOCALAPPDATA%\Ghetto AHRS`. Use the same port for the same physical mount. Right-click **Clear both references** to clear the saved alignment. An interrupted gesture leaves the previous front edge intact. After reconnecting with a saved mount, the first fresh report establishes a new relative yaw zero. UART-RVC yaw has a startup-relative origin. [BNO08x datasheet, UART-RVC protocol](https://www.ceva-ip.com/wp-content/uploads/BNO080_085-Datasheet.pdf)

The window opens at 800 × 480. Use **Ctrl+1** for 480 × 320 and **Ctrl+2** for 800 × 480. The measured G readout uses the dot product of the three accelerometer components with the saved normal axis, divided by 9.80665. Before Level establishes that axis it is labeled **Sensor Z**. A stationary board in the saved level pose should read about +1 g. A pod measures specific force at its mounting point, including vibration and rotational effects. These sampled readings cannot establish aircraft structural peak loads. [Adafruit acceleration units](https://adafruit.github.io/Adafruit_BNO08x_RVC/html/struct_b_n_o08x_r_v_c_data.html)

### DA40 NG bench cues

The footer shows one value each for roll, pitch, relative yaw and signed G. A speed-adaptive low-pass filter smooths small fluctuations and responds faster during larger movements. Roll and yaw take the short path across ±180°. A small hysteresis on the displayed tenth steadies the last digit. The filters reset after recalibration or signal loss and use sensor timestamps when available. This smoothing applies only to the numeric footer. [One Euro filter](https://gery.casiez.net/publications/CHI2012-casiez.pdf)

Active conditions appear centered beneath the aircraft symbol. Red filled annunciations appear above amber outlined cautions. A curved arrow on the bank scale shows the shorter rotation toward wings level. It disappears near inversion or vertical pitch, where the direction can switch abruptly. During a pitch excursion, paired chevrons rotate with the attitude ladder and point toward the horizon. These are geometric references. Airspeed and terrain clearance also matter when selecting a recovery. The bench display uses its own thresholds and instantaneous measurements. [Garmin DA40/40F horizon cue illustration, p. 2-31](https://static.garmin.com/pumac/G1000%3ADiamondPhase6_PilotsGuide.pdf) · [FAA visual alerting conventions](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_25.1322-1.pdf)

Complete Level and Front to enable attitude cues. Amber labels identify bank beyond 45°, pitch above +25°, and pitch below −10°. These are generic upset-training reference angles. Intent, airspeed, configuration and flight path matter. Red **BANK LIMIT** identifies bank beyond the DA40 NG normal-category 60° limit. Hysteresis prevents flicker around a threshold. The BNO085's attitude under sustained aircraft acceleration has not been validated. Use the installed instruments and the aircraft-specific approved AFM in flight. [FAA upset training reference](https://www.faa.gov/sites/faa.gov/files/Airplane%20Upset%20Recovery%20Training%20Aid%2C%20Rev.2.pdf) · [Diamond DA40 NG AFM, Doc. 6.01.15-E Rev. 4, §§2.2 and 2.9](https://device.report/m/f374f4495a59a48f5227210f78a755a16d820a4072e4b1679791d61ea28be72a)

With fresh indicated airspeed, the bench display marks the caution range above 130 KIAS and the red line at 172 KIAS. The AFM also gives flap limits of 98 KIAS landing and 110 KIAS takeoff. Operating maneuvering speed is 101 KIAS through 1080 kg, 108 KIAS through 1180 kg, and 113 KIAS above that. Flap and mass inputs are unavailable. Stall speed varies with configuration and bank. A downward laser sees a patch of ground beneath the pod and cannot establish obstacle clearance along the future flight path. The reactive bench callouts below use measured clearance and closure. Forward terrain prediction would also require terrain and obstacle data. [Diamond AFM §§2.2, 2.3 and 5.3.5](https://device.report/m/f374f4495a59a48f5227210f78a755a16d820a4072e4b1679791d61ea28be72a)

### Sensor tiles and serial input

The compact footer groups the motion readouts beside GPS. A valid GPS fix shows coordinates, groundspeed in knots and true ground track when speed reaches 5 kt. The left tape shows IAS in knots. The right tape shows pressure altitude as **ALT / FT STD**, or **ALT / FT MSL** for older senders supplying corrected MSL altitude. Each scale scrolls past a fixed reading window with higher values above. The heading ribbon overlays the horizon. Laser AGL appears below the altitude tape.

An unavailable tape collapses to a flag at its reading position. A muted **× INOP** marks an absent feed or unconfigured module. A red **× INOP** marks stale, invalid, disconnected or failed data. **NO FIX**, **NO RETURN**, **SET QNH** and **ALIGN** identify acquisition or setup conditions. A fresh valid value restores its scale automatically, including a measured zero.

Choose **Settings → Aircraft profile → DA40 NG**, then **Simulate air data & GPS**. The preview starts in level trim at **100 KIAS**, **3,450 ft pressure altitude** and **650 ft AGL**. **Restart at 5,000 ft AGL** provides room for a stall, recovery or dive. Both starts use still air and level terrain at 2,800 ft. Ground contact ends the run. The GPS and ground grid share horizontal velocity and the GPS reports true groundspeed. At startup an available magnetic heading sets the synthetic map orientation assuming zero variation. Otherwise relative yaw zero points toward simulated north.

The preview assumes flaps up, 1,200 kg and a 13.244 m² wing. At that mass the AFM power-off, forward-CG, wings-level clean stall reference is 64 KIAS / 61 KCAS. The model uses that reference for peak lift, approximates position error near stall, and converts between airspeed and true speed using standard-atmosphere density. The board controls body attitude. Lift, drag, bank, gravity and fixed trim power determine the velocity vector and flight path. The assumed stall angle, post-stall lift curve, drag polar and warning margins are engineering approximations. Short zoom climbs can exceed the sustained climb rate while speed decays. Holding excessive angle of attack eventually reduces lift and produces a sink. The preview does not model free pitch break, spin or structural damage. [Diamond AFM, §§1.5, 2.2–2.3 and 5.3.5](https://pdf-data.s3.us-east-2.amazonaws.com/poh/DA40_Pilot_Operation_Handbook_POH.pdf)

The amber **SIM AIR / GPS** indicator in the upper left identifies the preview. Warning banners use the same wording in preview and live modes. The IMU, real attitude cues and Direct-To retain their real inputs. With USB disconnected the preview shows a level attitude input and the live attitude indication remains **INOP**. Simulation starts off at launch.

All callouts are visual only. Approaching-stall and stall callouts use modeled angle of attack in simulation. IAS above 130 KIAS triggers **CAUTION SPEED**. At 172 KIAS the banner changes to **VNE**. The same profile limits apply to live IAS.

| Ground-proximity indication | Bench logic |
| --- | --- |
| Descending heights | 500, 200, 100, 50, 40, 30, 20 and 10 ft AGL, once per descending crossing. Climbing above a margin re-arms each height. |
| SINK RATE | At or below 1,000 ft AGL with fresh barometric descent of at least 1,200 ft/min. |
| TERRAIN | At or below 1,000 ft AGL, closing at least 800 ft/min, with at most 14 seconds of clearance at the current closure rate. |
| PULL UP | Same height and closure gates, with at most 6 seconds of clearance. |

The proximity monitor uses fresh vertical AGL and the reported closure rate, or estimates closure from successive readings. Loss of valid AGL clears the indications. Return thresholds and a short confirmation interval reduce chatter. A warning takes priority over routine height callouts. These prototype thresholds apply to the bench simulation and live sensor display. They have not been flight-validated and do not implement certified GPWS/TAWS envelopes, landing-phase logic, or forward-looking obstacle detection.

### Direct-to waypoint

Tap the **D→** Direct-To key beside the GPS readout, or press **Ctrl+D**. Enter latitude and longitude in signed decimal degrees using the keypad or keyboard. South and west are negative. **Next** switches coordinate fields, **±** changes the sign, and **Activate direct to** selects the destination. **Cancel** keeps the previous selection. **End route** disengages guidance. The destination lasts for this session and can be entered while disconnected.

Selecting a destination opens the FD status above the GPS readout. It shows great-circle distance in nautical miles and bearing in degrees true. With a fresh fix, usable true track and groundspeed of at least 5 kt, the magenta vertical bar on the horizon indicates lateral ground-track correction toward the waypoint. Bar right means the desired track is to the right. It centers when track matches bearing and reaches full deflection at 26° of track error. This bench director provides no pitch or bank-angle command. **WAIT GPS** and **WAIT TRACK** identify missing inputs. **SUSP** suppresses the bar during incomplete alignment, calibration, or active attitude/airspeed alerts. Coming within 0.1 NM marks the route **ARRIVED** and ends steering until the user activates a destination again.

Future receiver firmware should append these fields to each tab-separated attitude frame. Feed motion and position from the same valid GNSS solution. Repeat its actual age on subsequent IMU frames. A GPS solution expires at 2 seconds including its age at transmission. Loss of the enclosing attitude stream also clears the displayed GPS data. Current bench firmware omits the GPS fields, so the display shows **GPS × INOP**.

| Field | Meaning |
| --- | --- |
| `gps_state` | `ok`, `off`, `missing`, `no_fix`, `stale`, or `fault` |
| `gps_lat`, `gps_lon`, `gps_age_ms` | Required for a valid fix. Signed decimal degrees and nonnegative age in milliseconds |
| `gps_gs_kt`, `gps_trk_deg` | Optional speed over ground in knots and course over ground in degrees true. Omit unavailable values |
| `gps_sensor` | Optional receiver name, e.g. `GEPRC M10 Nano` or `NEO-F10N` |

### Air-data telemetry

The planned sources are the BMP585 for barometric altitude, ERDI LR1200E2 for laser AGL and a differential-pressure sensor for IAS. The current sketch reports the drivers as unconfigured. The display identifies each measurement by function. When adding drivers, append tab-separated fields to each attitude line. Each frame is a snapshot. Omit unavailable values and use the age of the last actual sensor measurement even when repeating a reading.

| Quantity | Required for a live reading | Source responsibility |
| --- | --- | --- |
| Pressure altitude | `pa_ft`, `pa_state:ok`, `pa_age_ms` | Standard pressure reference (1013.25 hPa). Send corrected MSL separately. |
| MSL | `msl_ft`, `msl_state:ok`, `msl_age_ms` | Valid static pressure and current altimeter setting. Use `no_qnh` until available. |
| AGL | `agl_ft`, `agl_state:ok`, `agl_age_ms` | Valid return, suitable geometry and mount correction. Use `no_return` for a lost target. The simulated bench distance is ignored. |
| IAS | `ias_kt`, `ias_state:ok`, `ias_age_ms` | Indicated airspeed from a characterized pitot-static source. |
| Acceleration | `ax_ms2`, `ay_ms2`, `az_ms2`, `acc_age_ms` | Three BNO085 specific-force components from one report, in m/s². |

Air-data states also include `off`, `missing`, `fault` and `stale`. The optional fields `pa_sensor`, `msl_sensor`, `agl_sensor` and `ias_sensor` identify the actual source. A driver with a valid filtered trend can send `pa_vs_fpm` or `msl_vs_fpm` (positive climb for the corresponding source) or `agl_closure_fpm` (positive for decreasing measured ground clearance). Send a trend only if it is valid for the same sample and age. Each trend appears on its own tile. Air-data values expire after 750 ms including source age. Acceleration expires after 500 ms. Loss of the USB stream clears the measurements and cues.

## Bench checks

| Action | Expected serial output |
| --- | --- |
| Lay the IMU flat | `sim_vertical_m` near 10.00 m |
| Tilt it 30° on one axis | `sim_vertical_m` near 8.66 m |
| Rotate it in the horizontal plane | Yaw changes while `sim_vertical_m` stays near 10.00 m |
| Boot without IMU data or interrupt the UART stream | `IMU unavailable`. After the last valid frame, allow 500 ms plus one reporting interval. |

The sketch implements `range × cos(roll) × cos(pitch)` for a beam aligned with the body down axis. On level terrain this geometry gives the vertical separation. Over uneven terrain it gives the vertical component of the distance to the point struck by the beam. Bench checks exercise the calculation and data freshness. Attitude accuracy in sustained turns is a separate validation item.

## Integration notes

- Bring up the ERDI rangefinder on the bench after confirming the exact connector pinout and UART signal levels. Capture raw range frames and verify how the module reports invalid returns.
- The earlier discussion identified the 3.5-inch DIS05035H and 5-inch ESP32-P4 DHE04005D as the ordered display targets. Confirm the board revisions and run each vendor display example before adding sensors. Select the display firmware toolchain at that point.
- Track laser range and barometric altitude as separate readings. The ordered barometer is the Bosch BMP585.
- Log timestamped range, attitude, and validity before adding a live readout. Measure the assembled load at actual display brightness before sizing a battery. Record enclosure and harness dimensions after the hardware is available.

See the [Ghetto GNC reference index](../../references/ghetto-gnc/README.md) for source manuals and board examples.
