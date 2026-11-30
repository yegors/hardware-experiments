#include <Arduino.h>
#include <Adafruit_BNO08x_RVC.h>
#include <math.h>

constexpr int kImuRxPin = 25;
constexpr unsigned long kBaud = 115200;
constexpr unsigned long kReportIntervalMs = 100;
constexpr unsigned long kImuTimeoutMs = 500;
constexpr float kSimulatedRangeM = 10.0f;

HardwareSerial imuSerial(1);
Adafruit_BNO08x_RVC imu;
BNO08x_RVC_Data attitude{};
unsigned long lastFrameMs = 0;
unsigned long lastReportMs = 0;
bool haveAttitude = false;

void setup() {
  Serial.begin(kBaud);
  imuSerial.begin(kBaud, SERIAL_8N1, kImuRxPin, -1);
  imu.begin(&imuSerial);
  Serial.println("BNO085 UART-RVC bench mode. Laser range is simulated.");
}

void loop() {
  const unsigned long now = millis();
  if (imu.read(&attitude)) {
    lastFrameMs = now;
    haveAttitude = true;
  }

  if (now - lastReportMs < kReportIntervalMs) {
    return;
  }
  lastReportMs = now;

  if (!haveAttitude || now - lastFrameMs >= kImuTimeoutMs) {
    haveAttitude = false;
    Serial.println("IMU unavailable");
    return;
  }

  const float verticalM = kSimulatedRangeM *
                          cosf(attitude.roll * DEG_TO_RAD) *
                          cosf(attitude.pitch * DEG_TO_RAD);
  Serial.printf("roll_deg:%.2f\tpitch_deg:%.2f\tyaw_deg:%.2f\tsim_vertical_m:%.2f"
                "\tax_ms2:%.3f\tay_ms2:%.3f\taz_ms2:%.3f\tacc_age_ms:%lu"
                "\tmsl_state:off\tagl_state:off\tias_state:off\n",
                attitude.roll, attitude.pitch, attitude.yaw, verticalM,
                attitude.x_accel, attitude.y_accel, attitude.z_accel, now - lastFrameMs);
}
