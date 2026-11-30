#include <Arduino.h>
#include <Adafruit_BNO08x.h>
#include <SPI.h>
#include <esp_timer.h>

constexpr int kCs = 27, kInt = 26, kReset = 33;
constexpr int64_t kFreshUs = 200000;
Adafruit_BNO08x imu(kReset);

struct Report {
  int64_t at;
  uint8_t quality;
  float x, y, z, w;
};
Report game, magneticPose, field, acceleration, gyro, linear, gravity;
int64_t lastOutput;
uint32_t session;
char command[32];
size_t commandLength;
bool discardCommand;

void receiveReport(void *, sh2_SensorEvent_t *packet) {
  sh2_SensorValue_t e;
  if (sh2_decodeSensorEvent(&e, packet) != SH2_OK) return;
  const int64_t at = esp_timer_get_time();
  const uint8_t quality = e.status & 3;
  // Capture every report in a batched packet. The SPI HAL in 1.2.7 does
  // not populate its interrupt timestamp, so use ESP32 receipt time.
  switch (e.sensorId) {
    case SH2_GAME_ROTATION_VECTOR: {
      auto q = e.un.gameRotationVector;
      game = {at, quality, q.i, q.j, q.k, q.real}; break;
    }
    case SH2_ROTATION_VECTOR: {
      auto q = e.un.rotationVector;
      magneticPose = {at, quality, q.i, q.j, q.k, q.real}; break;
    }
    case SH2_MAGNETIC_FIELD_CALIBRATED: {
      auto v = e.un.magneticField;
      field = {at, quality, v.x, v.y, v.z}; break;
    }
    case SH2_ACCELEROMETER:
    case SH2_LINEAR_ACCELERATION:
    case SH2_GRAVITY: {
      Report &out = e.sensorId == SH2_ACCELEROMETER ? acceleration :
                    e.sensorId == SH2_GRAVITY ? gravity : linear;
      auto v = e.sensorId == SH2_ACCELEROMETER ? e.un.accelerometer :
               e.sensorId == SH2_GRAVITY ? e.un.gravity : e.un.linearAcceleration;
      out = {at, quality, v.x, v.y, v.z}; break;
    }
    case SH2_GYROSCOPE_CALIBRATED: {
      auto v = e.un.gyroscope;
      gyro = {at, quality, v.x, v.y, v.z}; break;
    }
    default: break;
  }
}

void enableReports() {
  session = esp_random();
  game = magneticPose = field = acceleration = gyro = linear = gravity = {};
  commandLength = 0;
  discardCommand = false;
  Serial.println("BNO085 SPI compass mode.");
  sh2_setSensorCallback(receiveReport, nullptr);
  while (!(imu.enableReport(SH2_GAME_ROTATION_VECTOR, 20000) &&
           imu.enableReport(SH2_ROTATION_VECTOR, 20000) &&
           imu.enableReport(SH2_MAGNETIC_FIELD_CALIBRATED, 20000) &&
           imu.enableReport(SH2_ACCELEROMETER, 20000) &&
           imu.enableReport(SH2_GYROSCOPE_CALIBRATED, 20000) &&
           imu.enableReport(SH2_LINEAR_ACCELERATION, 40000) &&
           imu.enableReport(SH2_GRAVITY, 40000) &&
           sh2_setCalConfig(SH2_CAL_ACCEL | SH2_CAL_MAG) == SH2_OK)) {
    Serial.println("IMU unavailable");
    delay(500);
  }
}

void setup() {
  Serial.begin(115200);
  SPI.begin(14, 25, 13, kCs);
  while (!imu.begin_SPI(kCs, kInt, &SPI)) {
    Serial.println("IMU unavailable");
    delay(1000);
  }
  enableReports();
}

bool fresh(const Report &v, int64_t now) {
  return v.at > 0 && now - v.at < kFreshUs;
}

void handleCommand() {
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (commandLength < sizeof(command) - 1) command[commandLength++] = c;
      else discardCommand = true;
      continue;
    }
    command[commandLength] = 0;
    if (!discardCommand && !strncmp(command, "SAVE ", 5) && commandLength == 13 &&
        strspn(command + 5, "0123456789abcdef") == 8) {
      const int64_t now = esp_timer_get_time();
      const bool ready = fresh(magneticPose, now) && fresh(field, now) &&
                         field.quality >= 2 && magneticPose.quality >= 2;
      const char *result = "WAIT";
      if (ready) result = sh2_saveDcdNow() == SH2_OK ? "OK" : "ERROR";
      Serial.printf("DCD %s %s\n", command + 5, result);
    }
    commandLength = 0;
    discardCommand = false;
  }
}

void writeReport(const Report &v, int64_t now, bool quaternion) {
  Serial.print('|');
  if (!fresh(v, now)) return;
  Serial.printf("%lld,%u,", now - v.at, v.quality);
  if (quaternion) Serial.printf("%.5f,%.5f,%.5f,%.5f", v.x, v.y, v.z, v.w);
  else Serial.printf("%.4f,%.4f,%.4f", v.x, v.y, v.z);
}

void loop() {
  if (imu.wasReset()) enableReports();
  if (digitalRead(kInt) == LOW) sh2_service();
  handleCommand();
  const int64_t now = esp_timer_get_time();
  if (now - lastOutput < 40000) return;
  lastOutput = now;
  if (!fresh(game, now)) {
    Serial.println("IMU unavailable");
    return;
  }
  Serial.printf("I2|%lld", now);
  writeReport(game, now, true);
  writeReport(magneticPose, now, true);
  writeReport(field, now, false);
  writeReport(acceleration, now, false);
  writeReport(gyro, now, false);
  writeReport(linear, now, false);
  writeReport(gravity, now, false);
  Serial.printf("|session:%08lx\tmsl_state:off\tagl_state:off\tias_state:off\n", (unsigned long)session);
}
