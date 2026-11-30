# Ghetto GNC references

## DA40 NG air data

Diamond quotes a maximum cruise of 154 KTAS at 16,000 ft and maximum continuous power. The AFM instrument markings and limitations use indicated airspeed. For this bench profile the relevant upper reference is 172 KIAS. Confirm the installed aircraft's AFM, supplements and applicable revisions before using any aircraft-specific figures operationally. [Diamond specifications](https://www.diamondaircraft.com/en/private-owners/aircraft/da40/tech-specs/) · [Diamond AFM 6.01.15-E, Rev. 4](https://device.report/m/f374f4495a59a48f5227210f78a755a16d820a4072e4b1679791d61ea28be72a)

A GPS-independent bench design uses a separate pitot-static probe and a two-port differential-pressure sensor. The high port sees total pressure and the low port sees static pressure. The BMP585 can measure absolute static pressure for barometric altitude once the local altimeter setting is known. An independent probe must sample representative air. Propeller slipstream, pod surface pressure, yaw, blockage, water and icing can all distort the indication. [FAA flight instruments, chapter 8](https://www.faa.gov/sites/faa.gov/files/regulations_policies/handbooks_manuals/aviation/phak/10_phak_ch8.pdf) · [Bosch BMP585](https://www.bosch-sensortec.com/en/products/environmental-sensors/pressure-sensors/bmp585)

For range sizing, the low-speed approximation `q = 0.5 × 1.225 × V²` with standard sea-level density and V in m/s gives about 0.58 kPa at 60 kt and 4.80 kPa at 172 kt. These estimates precede compressibility and installation corrections. TE's 3.3 V I²C MS4525DO part **4525DO-DS3AI001DP** offers a 1 psi differential range (about 6.9 kPa). A ±1.5 kPa SDP33 would reach full scale near 96 kt. Compare the proposed sensor to a calibrated differential-pressure reference across the range and verify zero, leaks and fault reporting before treating the number as airspeed. [TE pressure sensor](https://www.te.com/en/product-4525DO-DS3AI001DP.html) · [Sensirion SDP33 range](https://sensirion.com/products/catalog/SDP33)

An external laser or pressure pod changes the installation on a type-certificated aircraft. For a Canadian-registered DA40 NG, involve the owner's AME and an appropriately authorized design organization before attaching hardware, altering the skin, or connecting anything to the certified pitot-static system. Their review should cover structure, retention, airflow interference and the applicable approval path. [Transport Canada external-load guidance](https://tc.canada.ca/en/aviation/reference-centre/advisory-circulars/advisory-circular-ac-no-500-004)

## Hardware manuals

| Hardware | Source |
| --- | --- |
| ERDI LR1200E2 rangefinder | [Model page and current downloads](https://erdicn.com/products/lr1200e2-laser-distance-sensor-with-2-10hz-adaptive-frequency), [LR1200E2 user manual v1.2](https://erdicn.com/documents/products/lr1200e2-laser-distance-sensor-with-2-10hz-adaptive-frequency/20260906/LR1200E2_User_Manual_EN.pdf) |
| ELEGOO bench controller module | [Espressif ESP32-WROOM-32 datasheet](https://documentation.espressif.com/esp32-wroom-32_datasheet_en.html), [Arduino-ESP32 installation and board package](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html) |
| Adafruit BNO085 | [UART-RVC wiring and examples](https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085/uart-rvc-for-arduino), [Arduino library source](https://github.com/adafruit/Adafruit_BNO08x_RVC) |
| Elecrow 3.5-inch CrowPanel DIS05035H | [Board pinout and examples](https://www.elecrow.com/wiki/esp32-display-352727-intelligent-touch-screen-wi-fi26ble-320480-hmi-display.html) |
| Elecrow 5-inch ESP32-P4 CrowPanel DHE04005D | [Model and pinout](https://www.elecrow.com/wiki/CrowPanel_Advanced_5inch_ESP32-P4_HMI_AI_Display_800x480_IPS_Touch_Screen_with_WiFi_6.html), [Vendor source and examples](https://github.com/Elecrow-RD/-CrowPanel-Advanced-5inch-ESP32-P4-HMI-AI-Display-800x480-IPS-Touch-Screen) |
| BMP580, BMP581, and BMP585 | [Adafruit breakout wiring and BMP5xx library guide](https://learn.adafruit.com/adafruit-bmp580-bmp581-and-bmp585-temperature-and-pressure-sensor/overview) |
| BMP390 | [Adafruit breakout wiring and BMP3XX library guide](https://learn.adafruit.com/adafruit-bmp388-bmp390-bmp3xx/overview) |
| Other breakout boards discussed | [INA260 power monitor](https://www.adafruit.com/product/4226), [VEML7700 light sensor](https://www.adafruit.com/product/4162), [SHT41 temperature and humidity sensor](https://www.adafruit.com/product/5776), [ADS1115 ADC](https://www.adafruit.com/product/1085) |
