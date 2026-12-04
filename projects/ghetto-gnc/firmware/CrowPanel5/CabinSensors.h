#pragma once
#include <Arduino.h>
#include "Mount.h"

struct CabinImu {
  float bank=0, pitch=0, yaw=0, magnetic=0, totalG=0, turnRate=0;
  uint32_t poseAt=0, magAt=0, accelAt=0, turnAt=0;
  uint8_t magQuality=0;
  bool magHorizontal=false;
  Rotation rawPose;
  float accel[3]{}, gyro[3]{}, field[3]{};
  uint32_t gyroAt=0,fieldAt=0;
  uint8_t fieldQuality=0;
  float linear[3]{},gravity[3]{};
  uint32_t linearAt=0,gravityAt=0;
  int8_t compassSave=0;
};
void requestCompassSave();
void applyCabinMount(const Mount& mount);
struct CabinPressure {
  float hPa=0, altitudeFt=0, temperatureC=0;
  uint32_t at=0;
};
inline bool freshSample(uint32_t at,uint32_t maxAge) {
  return at && millis()-at < maxAge;
}
void beginCabinSensors();
CabinImu readCabinImu();
double cabinDownAt(uint32_t at);
CabinPressure pollCabinPressure();
struct CabinLight {
  uint16_t counts=0;
  uint32_t at=0;
};
CabinLight pollCabinLight();
