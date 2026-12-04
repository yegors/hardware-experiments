# Operating the 5-inch panel

The panel starts in cabin sensor mode. Tap the gear in the upper-right corner for settings.

| To | On the panel |
| --- | --- |
| Connect a pod | Power the pod, open **Sensor pod**, match its address suffix and tap **Pair pod**. A saved pod reconnects automatically. **Forget pod → Confirm forget** clears the selection even when the pod is offline. |
| Set level and front | In **Alignment**, hold the IMU in its intended level pose and tap **Set wings level**. Tap **Identify nose**, lift the forward edge at least 15°, then lower it to level. The panel saves the mount and zeros relative yaw. |
| Check the compass | **Sensors → Compass** shows the north pointer and field and rotation quality. Save calibration when both quality readings reach 2/3. An **F** pointer identifies local field direction when a north reference is unavailable. |
| Set indicated altitude | Tap the barometric setting above the altitude tape. Adjust by 0.01 or 0.10 inHg and tap **Set**. **STD 29.92** selects standard pressure. The setting starts at 29.92 inHg on boot. |
| Inspect or log a sensor | **Sensors** groups motion, air and light, compass and pod measurements. **USB CSV** streams cabin vectors, pressure and light. **Equipment** lists functions, installation and feed status. |
| Try simulated flight | In **Simulator**, select the simulator and enable simulated air data and GPS. Drag the horizon for pitch or bank, release to hold, or tap the aircraft to level. Restart at 650 or 5,000 ft AGL. **D >** beside GPS opens the waypoint keypad for bearing and distance. Choose **Cabin sensors** to resume live display. |

## Read the live instruments

- **Heading** uses **M** for a qualified magnetic solution, **EST** for a provisional magnetic estimate and **REL** for yaw from the current reference. Leveling defines relative zero. Magnetic north and GNSS true ground track have separate meanings.
- **TURN** shows the last second of gyro-derived heading rate. The outer ticks mark ±3°/s. **TOTAL G** is the magnitude of three-axis specific force and reads about 1 g at rest in any orientation.
- **Altitude** uses the cabin BMP580 and selected pressure setting. **V/S** fits a slope to recent pressure altitude and displays ft/min in 50 ft/min increments. **AGL** below it comes from the laser. The pod BMP585 has its own diagnostics.
- **Alerts** for bank and pitch use live attitude. The CrowPanel’s stall, speed, sink-rate, terrain and descending-height callouts currently use simulated air data. A working live AGL number alone does not enable live terrain warnings. [Panel alert implementation](../firmware/CrowPanel5/PanelAlerts.h)
