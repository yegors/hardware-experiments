# Build and check the bench

## Choose the target

| Device | Sketch | Arduino CLI profile | USB port on this bench |
| --- | --- | --- | --- |
| Cabin, 5-inch ESP32-P4 | [CrowPanel5](../firmware/CrowPanel5/sketch.yaml) | `crowpanel5` | COM8, panel connector UART0 |
| Wireless pod, ELEGOO ESP32 | [SensorPod](../firmware/SensorPod/sketch.yaml) | `pod` | COM6, ESP32 USB |

Run the following PowerShell from the repository root. Each sketch profile pins its dependencies and the board core. The project-local Arduino cache and build outputs are ignored by Git.

~~~powershell
Set-Location projects/ghetto-gnc
$cli = (Get-Command arduino-cli -ErrorAction SilentlyContinue).Source
if (!$cli) {
    $cli = Join-Path $env:LOCALAPPDATA 'Programs/Arduino IDE/resources/app/lib/backend/resources/arduino-cli.exe'
}
$cache = Join-Path (Get-Location) '.arduino-cli'
$env:ARDUINO_DIRECTORIES_DATA = Join-Path $cache 'data'
$env:ARDUINO_DIRECTORIES_DOWNLOADS = Join-Path $cache 'downloads'
$env:ARDUINO_DIRECTORIES_USER = Join-Path $cache 'user'
$env:ARDUINO_BUILD_CACHE_PATH = Join-Path $cache 'build-cache'
& $cli board list
~~~

Identify the two ports by connecting one board at a time if necessary. Close the IDE Serial Monitor and any process holding the selected port. Substitute your actual ports below. Omit `--upload --port COMx` for a compile-only check.

~~~powershell
& $cli compile --profile pod --build-path .build/SensorPod --upload --port COM6 firmware/SensorPod
if ($LASTEXITCODE) { throw 'Pod build or upload failed' }
& $cli compile --profile crowpanel5 --build-path .build/CrowPanel5 --upload --port COM8 firmware/CrowPanel5
if ($LASTEXITCODE) { throw 'Panel build or upload failed' }
~~~

## First live check

1. In **Settings → Alignment**, set the cabin’s level and nose references. At rest, verify roll and pitch near zero, **TOTAL G** near 1 g and a turn rate near zero.
2. Pair the powered pod in **Settings → Sensor pod**. In **Sensors → Air & light**, verify the cabin BMP580 and light readings. In **Sensors → Pod sensors**, verify BMP585 pressure and temperature.
3. Aim the pod squarely at a solid target at a measured distance of at least 6 m. Check raw metres in Sensors. With the cabin reference level, main AGL in feet should be approximately metres × 3.28. Remove the target to check loss of return. [AGL behavior](ranging.md)
4. Power-cycle only the pod. Verify that the panel flags missing pod data, retains cabin attitude and pressure, and reconnects to the saved pod.

## USB diagnostics

Both USB ports use 115200 baud. On the panel, `p` prints pod status, `g` prints the AGL timing and range comparison, and `i` scans cabin I²C. The status line reports live sensors or simulator state every three seconds. Use `?` for a 200 × 120 RGB565 thumbnail or `!` for an 800 × 480 framebuffer (little-endian count/color pairs, runs ending at row boundaries).

On the pod, `i` scans I²C on D21/D22. A BMP585 should respond at 0x46 or 0x47. The passive QT hub has no address. To log 60 CSV rows of raw range and pod pressure from the project directory, run the recorder.

~~~powershell
.\firmware\SensorPod\Record-Pod.ps1 -Port COM6 -Samples 60 -OutputPath .build/pod-check.csv
~~~

Choose a new filename for each recording. Rows are pod loop snapshots and can repeat a laser shot. Use the panel’s `g` sequence for per-shot timing.

For a board-free regression check, run these commands from the project directory in a **Visual Studio Developer Command Prompt**. The executable exits successfully when the instrument assertions pass.

~~~bat
if not exist .build mkdir .build
cl /nologo /std:c++17 /EHsc /Fo.build\InstrumentChecks.obj /Fe.build\InstrumentChecks.exe tests\crowpanel5\InstrumentChecks.cpp
if not errorlevel 1 .build\InstrumentChecks.exe
~~~
