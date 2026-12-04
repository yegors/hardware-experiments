# Windows visualizer

Use the desktop display to preview the DA40 NG instruments at 800 × 480 or 480 × 320, test waypoint guidance, or exercise a separate USB IMU bench. The CrowPanel and sensor pod run their own firmware and communicate directly over Wi-Fi.

Launch the visualizer from the repository root in Windows PowerShell.

~~~powershell
.\projects\ghetto-gnc\visualizer\Attitude.cmd
~~~

The launcher uses Windows desktop .NET Framework. For live input, close Serial Monitor and pass the port of an ESP32 running the [BNO085 compass sketch](../firmware/BNO085_Compass/BNO085_Compass.ino), for example `Attitude.cmd COM7`. The default is COM6. On the two-board flight-display bench COM6 belongs to the sensor pod and emits a different CSV format. For desktop-only simulation, select **Simulate air data & GPS** in Settings.

| Task | Control |
| --- | --- |
| Preview either display size | **Ctrl+1** for 480 × 320, **Ctrl+2** for 800 × 480 |
| Set a USB IMU mount | Set level, then lift the selected forward edge at least 15° and lower it. References persist per port and IMU mode. |
| Inspect motion and compass | **Ctrl+M** opens field readings, quality and CSV logging. The SPI feed includes rotation, magnetic field, specific force, gyro, linear acceleration and gravity. |
| Try lateral guidance | **Ctrl+D** opens Direct-To. Enter signed decimal latitude and longitude. A valid fix and true track at 5 kt or more enable the lateral cue. |
| Exercise air-data alerts | Start the DA40 NG preview at 650 ft AGL or restart at 5,000 ft for room to stall or dive. Speed and terrain callouts are visual. |

For the standalone compass bench, follow the [SPI wiring diagram](wiring/BNO085-SPI-breadboard.png) and the [build environment setup](bring-up.md). Compile `firmware/BNO085_Compass` with profile `elegoo-esp32` and its own build folder. Flash it to the separate IMU bench board. The desktop decoder and regression cases live in [Attitude.cs](../visualizer/Attitude.cs) and [visualizer/tests](../visualizer/tests/).
