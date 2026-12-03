#pragma once
#include <Arduino.h>

struct CabinImu {
  float bank=0, pitch=0, yaw=0, magnetic=0, totalG=0, turnRate=0;
  uint32_t poseAt=0, magAt=0, accelAt=0, turnAt=0;
  uint8_t magQuality=0;
};
struct CabinPressure {
  float hPa=0, altitudeFt=0;
  uint32_t at=0;
};
inline bool freshSample(uint32_t at,uint32_t maxAge) {
  return at && millis()-at < maxAge;
}
void beginCabinSensors();
CabinImu readCabinImu();
CabinPressure pollCabinPressure();
struct CabinLight {
  uint16_t counts=0;
  uint32_t at=0;
};
CabinLight pollCabinLight();
