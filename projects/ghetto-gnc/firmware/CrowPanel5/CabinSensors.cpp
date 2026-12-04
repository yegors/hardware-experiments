#include "CabinSensors.h"
#include "LaserAgl.h"
#include <Adafruit_BMP5xx.h>
#include <Adafruit_BNO08x.h>
#include <Wire.h>

namespace {
CabinImu imu;
PoseHistory poses;
portMUX_TYPE imuLock=portMUX_INITIALIZER_UNLOCKED;
bool resetSeen, yawZeroSet;
float yawZero;
Rotation mounting;
bool mountChanged;
bool saveRequested;
uint8_t packet[SH2_HAL_MAX_TRANSFER_IN+1];
unsigned used;
bool inside, escaped;

// Average over the last second of gyro samples; do not bridge a sensor outage.
struct TurnSample { uint32_t at; float rate; };
TurnSample turnWindow[32];
unsigned turnCount, nextTurn;
float noseHorizontalSq, upY, upZ;

void updateTurn(float bodyY,float bodyZ,uint32_t now) {
  if (!freshSample(imu.poseAt,200) || noseHorizontalSq<.03f ||
      !isfinite(bodyY) || !isfinite(bodyZ)) {
    turnCount=0;
    portENTER_CRITICAL(&imuLock); imu.turnAt=0; portEXIT_CRITICAL(&imuLock);
    return;
  }
  // Bearing increases clockwise. Rotation about the nose itself cannot turn the nose.
  const float rate=-(bodyY*upY+bodyZ*upZ)*RAD_TO_DEG/noseHorizontalSq;
  if (turnCount && now-turnWindow[(nextTurn+31)%32].at>=200) turnCount=0;
  turnWindow[nextTurn]={now,rate};
  nextTurn=(nextTurn+1)%32;
  if(turnCount<32) turnCount++;
  float area=0;
  uint32_t duration=0;
  for(unsigned back=1;back<turnCount && duration<1000;back++){
    TurnSample newest=turnWindow[(nextTurn+32-back)%32];
    TurnSample older=turnWindow[(nextTurn+31-back)%32];
    uint32_t dt=newest.at-older.at;
    if(!dt) continue;
    uint32_t span=std::min(dt,1000u-duration);
    float edge=newest.rate+(older.rate-newest.rate)*span/dt;
    area+=(newest.rate+edge)*.5f*span;
    duration+=span;
  }
  if(!duration) return;
  float mean=area/duration;
  portENTER_CRITICAL(&imuLock);
  imu.turnRate=fabsf(mean)<(imu.turnRate==0?.25f:.15f)?0:mean;
  imu.turnAt=now;
  portEXIT_CRITICAL(&imuLock);
}

// Full SHTP UART. Keep partial frames between polls and discard oversize or malformed input.
int readPacket(sh2_Hal_t*,uint8_t* out,unsigned capacity,uint32_t* timestamp) {
  while (Serial1.available()) {
    uint8_t c=Serial1.read();
    if(c==0x7e) {
      unsigned n=used;
      bool valid=inside && !escaped && n>=5 && packet[0]==1 && n-1<=capacity &&
                 ((packet[1]|(packet[2]<<8))&0x7fff)==n-1;
      inside=true; escaped=false; used=0;
      if(valid){ memcpy(out,packet+1,n-1); *timestamp=micros(); return n-1; }
    } else if(inside) {
      if(!escaped && c==0x7d){escaped=true;continue;}
      if(escaped)c^=0x20;
      escaped=false;
      if(used<sizeof(packet))packet[used++]=c;
      else inside=false;
    }
  }
  return 0;
}
void byteOut(uint8_t c){Serial1.write(c); delayMicroseconds(200);}
int writePacket(sh2_Hal_t*,uint8_t* data,unsigned len){
  byteOut(0x7e); byteOut(1);
  for(unsigned i=0;i<len;i++){
    uint8_t c=data[i];
    if(c==0x7e||c==0x7d){byteOut(0x7d);c^=0x20;}
    byteOut(c);
  }
  byteOut(0x7e);return len;
}
int openPort(sh2_Hal_t* hal){
  inside=escaped=false; used=0;
  uint8_t reset[]={5,0,1,0,1};
  writePacket(hal,reset,sizeof(reset)); return 0;
}
void closePort(sh2_Hal_t*){}
uint32_t timeUs(sh2_Hal_t*){return micros();}
sh2_Hal_t transport={openPort,closePort,readPacket,writePacket,timeUs};

void resetEvent(void*,sh2_AsyncEvent_t* e){
  if(e->eventId!=SH2_RESET)return;
  resetSeen=true; yawZeroSet=false; turnCount=0;
  portENTER_CRITICAL(&imuLock); imu=CabinImu{}; poses.clear(); portEXIT_CRITICAL(&imuLock);
}
void onSample(void*,sh2_SensorEvent_t* event){
  sh2_SensorValue_t v;
  if(sh2_decodeSensorEvent(&v,event)!=SH2_OK)return;
  const uint32_t now=millis();
  if(v.sensorId==SH2_ACCELEROMETER){
    const auto& a=v.un.accelerometer;
    float g=sqrtf(a.x*a.x+a.y*a.y+a.z*a.z)/9.80665f;
    if(!isfinite(g))return;
    portENTER_CRITICAL(&imuLock);
    imu.accel[0]=a.x; imu.accel[1]=a.y; imu.accel[2]=a.z;
    uint32_t dt=now-imu.accelAt;
    imu.totalG=imu.accelAt && dt<300 ? imu.totalG+(g-imu.totalG)*dt/(70.f+dt) : g;
    imu.accelAt=now;
    portEXIT_CRITICAL(&imuLock);
    return;
  }
  if(v.sensorId==SH2_MAGNETIC_FIELD_CALIBRATED){
    auto f=v.un.magneticField;
    portENTER_CRITICAL(&imuLock);
    imu.field[0]=f.x;imu.field[1]=f.y;imu.field[2]=f.z;
    imu.fieldAt=now;imu.fieldQuality=v.status&3;
    portEXIT_CRITICAL(&imuLock);
    return;
  }
  if(v.sensorId==SH2_LINEAR_ACCELERATION || v.sensorId==SH2_GRAVITY){
    bool gravity=v.sensorId==SH2_GRAVITY;
    portENTER_CRITICAL(&imuLock);
    float* out=gravity?imu.gravity:imu.linear;
    if(gravity){auto a=v.un.gravity;out[0]=a.x;out[1]=a.y;out[2]=a.z;imu.gravityAt=now;}
    else{auto a=v.un.linearAcceleration;out[0]=a.x;out[1]=a.y;out[2]=a.z;imu.linearAt=now;}
    portEXIT_CRITICAL(&imuLock);return;
  }
  portENTER_CRITICAL(&imuLock);
  Rotation mount=mounting;
  if(mountChanged){
    mountChanged=false;yawZeroSet=false;turnCount=0;
    imu.poseAt=imu.magAt=imu.turnAt=0;
  }
  portEXIT_CRITICAL(&imuLock);
  if(v.sensorId==SH2_GYROSCOPE_CALIBRATED){
    auto g=v.un.gyroscope;
    portENTER_CRITICAL(&imuLock);
    imu.gyro[0]=g.x;imu.gyro[1]=g.y;imu.gyro[2]=g.z;imu.gyroAt=now;
    portEXIT_CRITICAL(&imuLock);
    Rotation body=mount.inverse()*Rotation{g.x,g.y,g.z,0}*mount;
    updateTurn(body.y,body.z,now);
    return;
  }
  bool mag=v.sensorId==SH2_ROTATION_VECTOR;
  if(!mag && v.sensorId!=SH2_GAME_ROTATION_VECTOR)return;
  float x,y,z,w;
  if(mag){auto q=v.un.rotationVector;x=q.i;y=q.j;z=q.k;w=q.real;}
  else {auto q=v.un.gameRotationVector;x=q.i;y=q.j;z=q.k;w=q.real;}
  float norm=x*x+y*y+z*z+w*w;
  if(!(norm>.9f && norm<1.1f))return;
  float scale=1/sqrtf(norm);
  Rotation raw{x*scale,y*scale,z*scale,w*scale};
  Rotation aircraft=raw*mount;
  x=aircraft.x;y=aircraft.y;z=aircraft.z;w=aircraft.w;
  float k=2.f;
  // SH-2 world is east/north/up. Mount sensor +X forward, +Y left and +Z up.
  Rotation nose=aircraft.nose();
  float east=nose.x, north=nose.y, up=nose.z;
  float bearing=fmodf(atan2f(east,north)*RAD_TO_DEG+360,360);
  if(mag){
    portENTER_CRITICAL(&imuLock);imu.magnetic=bearing;imu.magAt=now;
    imu.magQuality=v.status&3;imu.magHorizontal=hypotf(east,north)>.17f;portEXIT_CRITICAL(&imuLock);
  } else {
    noseHorizontalSq=east*east+north*north;
    upY=k*(y*z+w*x);
    upZ=1-k*(x*x+y*y);
    if(!yawZeroSet){yawZero=bearing;yawZeroSet=true;}
    float bank=atan2f(k*(y*z+w*x),1-k*(x*x+y*y))*RAD_TO_DEG;
    float pitch=atan2f(up,hypotf(east,north))*RAD_TO_DEG;
    float yaw=remainderf(bearing-yawZero,360);
    portENTER_CRITICAL(&imuLock);imu.bank=bank;imu.pitch=pitch;imu.yaw=yaw;
    imu.rawPose=raw;imu.poseAt=now;
    if(!mountChanged)poses.add(now,aircraft);
    portEXIT_CRITICAL(&imuLock);
  }
}
void imuTask(void*){
  Serial1.setRxBufferSize(4096);
  Serial1.begin(3000000,SERIAL_8N1,48,47);
  for(;;){
    resetSeen=false;
    if(sh2_open(&transport,resetEvent,nullptr)==SH2_OK){
      sh2_setSensorCallback(onSample,nullptr);
      uint32_t started=millis();
      do{
        sh2_service();
        if(resetSeen){
          resetSeen=false;
          sh2_SensorConfig_t cfg={};cfg.reportInterval_us=40000;
          for(auto id:{SH2_GAME_ROTATION_VECTOR,SH2_ROTATION_VECTOR,SH2_ACCELEROMETER,SH2_GYROSCOPE_CALIBRATED,SH2_MAGNETIC_FIELD_CALIBRATED})
            sh2_setSensorConfig(id,&cfg);
          cfg.reportInterval_us=100000;
          for(auto id:{SH2_LINEAR_ACCELERATION,SH2_GRAVITY})sh2_setSensorConfig(id,&cfg);
          sh2_setCalConfig(SH2_CAL_ACCEL | SH2_CAL_MAG);
        }
        portENTER_CRITICAL(&imuLock);
        bool save=saveRequested;saveRequested=false;
        portEXIT_CRITICAL(&imuLock);
        if(save){
          CabinImu sample=readCabinImu();
          bool ready=freshSample(sample.magAt,500) && freshSample(sample.fieldAt,500) &&
                     sample.magQuality>=2 && sample.fieldQuality>=2;
          int result=ready && sh2_saveDcdNow()==SH2_OK ? 2 : -1;
          portENTER_CRITICAL(&imuLock);imu.compassSave=result;portEXIT_CRITICAL(&imuLock);
        }
        vTaskDelay(1);
      }while(millis()-started<2500 || freshSample(readCabinImu().poseAt,2000));
      sh2_close();
    }
    delay(1500);
  }
}
}
void beginCabinSensors(){xTaskCreate(imuTask,"BNO085",6144,nullptr,1,nullptr);}
void requestCompassSave(){
  portENTER_CRITICAL(&imuLock);imu.compassSave=1;saveRequested=true;portEXIT_CRITICAL(&imuLock);
}
void applyCabinMount(const Mount& mount){
  Rotation correction=mount.correction();
  portENTER_CRITICAL(&imuLock);mounting=correction;mountChanged=true;poses.clear();imu.poseAt=0;portEXIT_CRITICAL(&imuLock);
}
double cabinDownAt(uint32_t at){
  portENTER_CRITICAL(&imuLock);double down=poses.downAt(at);portEXIT_CRITICAL(&imuLock);return down;
}
CabinImu readCabinImu(){
  portENTER_CRITICAL(&imuLock);CabinImu result=imu;portEXIT_CRITICAL(&imuLock);return result;
}
namespace {
bool readBmp(uint8_t address, uint8_t reg, uint8_t* bytes, uint8_t length) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) || Wire.requestFrom(address, length) != length) return false;
  return Wire.readBytes(bytes, length) == length;
}
bool writeBmp(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}
// Keep deep standby disabled so the bus can start a fresh forced conversion.
constexpr uint8_t bmpStandby = BMP5_DEEP_DISABLE_MSK | (BMP5_ODR_10_HZ << BMP5_ODR_POS);
uint8_t startBarometer() {
  for (uint8_t addr : {0x47,0x46}) {
    uint8_t id, status;
    if (!readBmp(addr,BMP5_REG_CHIP_ID,&id,1) || id != BMP580_CHIP_ID) continue;
    if (!writeBmp(addr,BMP5_REG_ODR_CONFIG,bmpStandby)) continue;
    delayMicroseconds(BMP5_DELAY_US_STANDBY);
    // NVM-ready describes access to the NVM, not pressure data readiness.
    if (!readBmp(addr,BMP5_REG_STATUS,&status,1) || (status & BMP5_INT_NVM_ERR)) continue;
    uint8_t osr = BMP5_PRESS_EN_MSK | (BMP5_OVERSAMPLING_16X << BMP5_PRESS_OS_POS) | BMP5_OVERSAMPLING_2X;
    if (writeBmp(addr,BMP5_REG_OSR_CONFIG,osr)) return addr;
  }
  return 0;
}
}
CabinPressure pollCabinPressure() {
  static CabinPressure pressure;
  static uint8_t addr;
  static uint32_t lastPoll;
  static bool converting;
  uint32_t now = millis();
  if (now-lastPoll < (addr ? 100u : 2000u)) return pressure;
  lastPoll = now;
  if (!addr) addr = startBarometer();
  if (!addr) return pressure;
  if (converting) {
    uint8_t mode, data[6];
    // Forced mode returns to standby after exactly one completed conversion.
    if (readBmp(addr,BMP5_REG_ODR_CONFIG,&mode,1) && mode == bmpStandby &&
        readBmp(addr,BMP5_REG_TEMP_DATA_XLSB,data,sizeof(data))) {
      uint32_t raw = data[3] | (uint32_t(data[4]) << 8) | (uint32_t(data[5]) << 16);
      float hPa = raw / 6400.0f; // Unsigned 24-bit result, 64 counts/Pa.
      if (hPa >= 300 && hPa <= 1250) {
        pressure.hPa = hPa;
        int32_t temp=data[0] | (data[1]<<8) | (data[2]<<16);
        pressure.temperatureC=(temp-(temp&0x800000 ? 0x1000000:0))/65536.f;
        pressure.altitudeFt = 145442.2f*(1-powf(hPa/1013.25f,.190263f));
        pressure.at = now;
      } else addr = 0;
    } else addr = 0;
  }
  converting = addr && writeBmp(addr,BMP5_REG_ODR_CONFIG,bmpStandby | BMP5_POWERMODE_FORCED);
  if (!converting) {
    addr = 0;
    pressure.at = 0;
  }
  return pressure;
}

CabinLight pollCabinLight() {
  constexpr uint8_t address = 0x10;
  static CabinLight light;
  static uint32_t lastPoll;
  static bool configured;
  const uint32_t now = millis();
  if (now - lastPoll < (configured ? 250u : 2000u)) return light;
  lastPoll = now;
  Wire.beginTransmission(address);
  if (!configured) {
    // ALS_CONF = 0: power on, gain x1, 100 ms integration, interrupts disabled.
    Wire.write(0x00); Wire.write(0x00); Wire.write(0x00);
    configured = Wire.endTransmission() == 0;
    return light;
  }
  Wire.write(0x04); // ALS_DATA, least significant byte first.
  if (Wire.endTransmission(false) || Wire.requestFrom(address, (uint8_t)2) != 2) {
    configured = false;
    light.at = 0;
    return light;
  }
  uint8_t low = Wire.read();
  light.counts = low | (Wire.read() << 8);
  light.at = now;
  return light;
}
