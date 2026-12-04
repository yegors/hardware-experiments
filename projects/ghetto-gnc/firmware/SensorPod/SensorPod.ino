#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_mac.h>
#include <esp_random.h>
#include <Wire.h>
#include <bmp5_defs.h>
#include <driver/gpio.h>
#include <GncPod.h>

GncPod::Frame latest{};
GncPod::Diagnostics latestDiagnostics{};
portMUX_TYPE frameLock = portMUX_INITIALIZER_UNLOCKED;
GncPod::LaserTiming timing{};

void servePod(void*) {
  WiFi.mode(WIFI_AP);
  uint8_t address[6];
  while(esp_read_mac(address,ESP_MAC_WIFI_SOFTAP)!=ESP_OK)delay(500);
  char name[24];
  snprintf(name,sizeof(name),"%s%02X%02X%02X",GncPod::prefix,address[3],address[4],address[5]);
  while (!WiFi.softAP(name,GncPod::networkKey,GncPod::channel,false,1)) delay(1000);
  WiFiUDP udp;
  while (!udp.begin(GncPod::port)) delay(500);
  Serial.printf("# WiFi pod %s\n",name);
  for (;;) {
    int size=udp.parsePacket();
    if(size) {
      GncPod::TimedReply packet{};
      auto& reply=packet.data;
      uint32_t rxMs=millis();
      int n=udp.read(reinterpret_cast<uint8_t*>(&reply.request),sizeof(reply.request));
      bool detailed=reply.request.magic==GncPod::diagnosticMagic;
      bool timed=reply.request.magic==GncPod::timedMagic;
      if(size==sizeof(reply.request) && n==size && (timed || detailed || reply.request.magic==GncPod::requestMagic)){
        portENTER_CRITICAL(&frameLock);
        reply.frame=latest;
        reply.diag=latestDiagnostics;
        packet.time=timing;
        portEXIT_CRITICAL(&frameLock);
        if(udp.beginPacket(udp.remoteIP(),udp.remotePort())){
          packet.time.podRxMs=rxMs;
          packet.time.podTxMs=millis();
          if(packet.time.podTxMs-packet.time.uartMs>GncPod::rangeLifetime(packet.time.periodMs)){
            reply.frame.sensors &= ~GncPod::Range;
            reply.frame.rangeDm=0;
            if(reply.diag.laser!=GncPod::InvalidFrame){
              reply.diag.laser=GncPod::Silent;
              reply.diag.laserCount=0;
            }
          }
          if(reply.frame.version)reply.frame.version=timed?3:detailed?2:1;
          udp.write(reinterpret_cast<uint8_t*>(&packet),timed?sizeof(packet):detailed?sizeof(reply):GncPod::legacySize);
          udp.endPacket();
        }
      }
      udp.clear();
    }
    delay(10);
  }
}

constexpr int laserRx = 16, laserTx = 17;
constexpr uint8_t shot[] = {0x55, 0xaa, 0x88, 0xff, 0xff, 0xff, 0xff, 0x84};
constexpr uint8_t standby = BMP5_DEEP_DISABLE_MSK | (BMP5_ODR_10_HZ << BMP5_ODR_POS);
uint8_t bmpAddress;
constexpr int bmpSda = 21, bmpScl = 22;

bool readReg(uint8_t addr, uint8_t reg, uint8_t* out, uint8_t count) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) || Wire.requestFrom(addr, count) != count) return false;
  return Wire.readBytes(out, count) == count;
}

bool writeReg(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

void inspectPressureBus() {
  Serial.printf("# I2C idle D21=%d D22=%d\n", gpio_get_level(GPIO_NUM_21), gpio_get_level(GPIO_NUM_22));
  unsigned responders = 0;
  for (uint8_t addr = 8; addr < 120; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0) continue;
    responders++;
    Serial.printf("# I2C ACK 0x%02x\n", addr);
    if (addr != 0x46 && addr != 0x47) continue;
    for (uint8_t reg : {0x01, 0x28, 0x36, 0x37}) {
      uint8_t value;
      if (readReg(addr, reg, &value, 1)) Serial.printf("# reg %02x=%02x\n", reg, value);
    }
  }
  Serial.printf("# I2C responders=%u\n", responders);
  if (responders) return;
  // Check for crossed data/clock jumpers, then restore the normal pin assignment.
  Wire.end();
  if (Wire.begin(bmpScl, bmpSda, 100000)) {
    for (uint8_t addr : {0x47, 0x46}) {
      uint8_t id;
      if (readReg(addr, BMP5_REG_CHIP_ID, &id, 1)) Serial.printf("# reversed 0x%02x ID=%02x\n", addr, id);
    }
    Wire.end();
  }
  Wire.begin(bmpSda, bmpScl, 100000);
  Serial.println("# I2C normal pins restored");
}

uint8_t findBarometer() {
  for (uint8_t addr : {0x47, 0x46}) {
    uint8_t id;
    if (!readReg(addr, BMP5_REG_CHIP_ID, &id, 1) || id != BMP585_CHIP_ID) continue;
    if (!writeReg(addr, BMP5_REG_ODR_CONFIG, standby)) continue;
    delayMicroseconds(BMP5_DELAY_US_STANDBY);
    if (writeReg(addr, BMP5_REG_OSR_CONFIG, BMP5_PRESS_EN_MSK | (BMP5_OVERSAMPLING_16X << BMP5_PRESS_OS_POS) | BMP5_OVERSAMPLING_2X)) return addr;
  }
  return 0;
}

bool samplePressure(float& pressure, float& temperature, GncPod::Diagnostics& diag) {
  if (!bmpAddress) bmpAddress = findBarometer();
  if (!bmpAddress || !writeReg(bmpAddress, BMP5_REG_ODR_CONFIG, standby | BMP5_POWERMODE_FORCED)) return false;
  delay(65);  // Allow the forced conversion to finish before reading the coherent six-byte snapshot.
  uint8_t mode;
  auto& data=diag.bmpBytes;
  if (!readReg(bmpAddress, BMP5_REG_ODR_CONFIG, &mode, 1) || mode != standby ||
      !readReg(bmpAddress, BMP5_REG_TEMP_DATA_XLSB, data, sizeof(data))) return false;
  diag.bmpAddress=bmpAddress;
  int32_t rawT = data[0] | (data[1] << 8) | (data[2] << 16);
  temperature = (rawT - ((rawT & 0x800000) ? 0x1000000 : 0)) / 65536.f;
  pressure = (data[3] | (data[4] << 8) | (data[5] << 16)) / 6400.f;
  return pressure >= 300 && pressure <= 1250;
}

// Keep the UART parser running across polls so an unsolicited startup frame can
// be captured even before the first range request or between two measurements.
uint8_t laserWindow[8], laserUsed;
uint8_t bootSeen,bootStatus,bootError;
GncPod::AngleResult angleState=GncPod::NotQueried;
uint8_t angleStatus,angleHigh,angleLow;
uint32_t angleAt;

bool consumeLaser(uint8_t byte) {
  if(laserUsed==8){memmove(laserWindow,laserWindow+1,7);laserUsed=7;}
  laserWindow[laserUsed++]=byte;
  if(laserUsed!=8 || laserWindow[0]!=0x55 || laserWindow[1]!=0xaa)return false;
  uint8_t sum=0;
  for(int i=0;i<7;i++)sum+=laserWindow[i];
  if(sum!=laserWindow[7])return false;
  if(laserWindow[2]==0x80 && laserWindow[4]==0 && laserWindow[5]==0){
    bootSeen=1;bootStatus=laserWindow[3];bootError=laserWindow[6];
    angleState=GncPod::NotQueried;
  }
  laserUsed=0;
  return true;
}

// Preserve up to eight actual received bytes even if a reply is truncated or corrupt.
bool queryLaser(const uint8_t* command,uint16_t timeout,uint8_t* result,uint8_t& count){
  while(Serial2.available())consumeLaser(Serial2.read());
  count=0;
  Serial2.write(command,8);
  uint32_t start=millis();
  while(millis()-start<timeout){
    if(!Serial2.available()){delay(1);continue;}
    uint8_t byte=Serial2.read();
    if(count==8){memmove(result,result+1,7);count=7;}
    result[count++]=byte;
    if(consumeLaser(byte)){
      if(laserWindow[2]==command[2] && laserWindow[4]==0xff){
        memcpy(result,laserWindow,8); count=8;return true;
      }
      // A valid frame addressed to a different command is not a corrupt reply.
      count=0;
    }
  }
  return false;
}

void streamLaser(void*) {
  constexpr uint8_t stop[]={0x55,0xaa,0x8e,0xff,0xff,0xff,0xff,0x8a};
  constexpr uint8_t continuous[]={0x55,0xaa,0x89,0xff,0xff,0xff,0xff,0x85};
  constexpr uint8_t angle[]={0x55,0xaa,0x8a,0xff,0xff,0xff,0xff,0x86};
  for(;;){
    uint8_t bytes[8]{},count;
    queryLaser(stop,250,bytes,count);
    uint32_t start=millis();
    bool probe=queryLaser(shot,1000,bytes,count);
    uint16_t latency=probe?uint16_t(millis()-start):0;
    Serial.printf("# laser probe_ms=%u status=%d\n",latency,probe?int(bytes[3]):-1);
    bool gotAngle=queryLaser(angle,250,bytes,count);
    angleState=!gotAngle?GncPod::NoAngleReply:bytes[3]==1?GncPod::AngleValid:GncPod::AngleFailed;
    angleStatus=bytes[3];angleHigh=bytes[5];angleLow=bytes[6];
    angleAt=millis();
    Serial2.write(continuous,sizeof(continuous));
    uint32_t last=millis();
    bool first=true;
    unsigned period=500;
    uint8_t lastBytes[8]{},used=0;
    while(millis()-last<1700){
      if(angleState==GncPod::AngleValid && millis()-angleAt>=4000){
        Serial2.write(angle,sizeof(angle));angleAt=millis();angleState=GncPod::NoAngleReply;
      }
      if(!Serial2.available()){delay(1);continue;}
      uint8_t byte=Serial2.read();
      if(used==8){memmove(lastBytes,lastBytes+1,7);used=7;}
      lastBytes[used++]=byte;
      if(!consumeLaser(byte))continue;
      uint8_t cmd=laserWindow[2];
      if(cmd==0x8a && laserWindow[4]==0xff){
        angleStatus=laserWindow[3];angleHigh=laserWindow[5];angleLow=laserWindow[6];
        angleState=angleStatus==1?GncPod::AngleValid:GncPod::AngleFailed;
      }
      if(cmd!=0x89 || laserWindow[4]!=0xff){used=0;continue;}
      uint32_t rx=millis();
      if(!first)period=(3*period+min(uint32_t(1000),rx-last)+2)/4;
      last=rx;first=false;used=0;
      uint16_t dm=(laserWindow[5]<<8)|laserWindow[6];
      bool ok=laserWindow[3]==1 && dm!=0 && dm!=0xffff;
      portENTER_CRITICAL(&frameLock);
      latestDiagnostics.laser=ok?GncPod::Measured:GncPod::NoReturn;
      latestDiagnostics.laserCount=8;
      memcpy(latestDiagnostics.laserBytes,laserWindow,8);
      latestDiagnostics.bootSeen=bootSeen;latestDiagnostics.bootStatus=bootStatus;
      latestDiagnostics.bootError=bootError;latestDiagnostics.angleState=angleState;
      latestDiagnostics.angleStatus=angleStatus;latestDiagnostics.angleHigh=angleHigh;
      latestDiagnostics.angleLow=angleLow;
      latest.rangeDm=ok?dm:0;
      latest.sensors=(latest.sensors & ~GncPod::Range) | (ok?GncPod::Range:0);
      latest.sampledMs=rx;++latest.sequence;
      ++timing.sequence;timing.uartMs=rx;timing.periodMs=period;timing.probeMs=latency;
      portEXIT_CRITICAL(&frameLock);
    }
    portENTER_CRITICAL(&frameLock);
    latest.sensors &= ~GncPod::Range;latest.rangeDm=0;++latest.sequence;
    latestDiagnostics.laser=used?GncPod::InvalidFrame:GncPod::Silent;
    latestDiagnostics.laserCount=used;memcpy(latestDiagnostics.laserBytes,lastBytes,used);
    portEXIT_CRITICAL(&frameLock);
  }
}

void samplePitot(GncPod::Diagnostics& diag) {
  constexpr uint8_t address=0x28;
  Wire.beginTransmission(address);
  if(Wire.endTransmission()!=0)return;
  Wire.requestFrom(address,uint8_t(sizeof(diag.airBytes)));
  while(Wire.available() && diag.airCount<sizeof(diag.airBytes))
    diag.airBytes[diag.airCount++]=Wire.read();
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, laserRx, laserTx);
  Wire.begin(bmpSda, bmpScl, 100000);
  delay(300);
  timing.boot=esp_random();latest.version=3;
  xTaskCreate(streamLaser,"laser_rx",4096,nullptr,2,nullptr);
  xTaskCreate(servePod,"pod_server",6144,nullptr,1,nullptr);
  Serial.println("cycle_ms,laser_status,slant_range_m,bmp_status,pressure_hpa,temp_c");
}

void loop() {
  while (Serial.available()) {
    if (Serial.read() == 'i') inspectPressureBus();
  }
  uint32_t start = millis();
  float pressure = NAN, temperature = NAN, metres = NAN;
  GncPod::Diagnostics diag{};
  bool bmpOk = samplePressure(pressure, temperature,diag);
  if (!bmpOk) bmpAddress = 0;
  samplePitot(diag);
  bmpOk=bmpOk && isfinite(temperature) && temperature>=-40 && temperature<=85;
  portENTER_CRITICAL(&frameLock);
  latest.sensors=(latest.sensors & ~GncPod::Pressure) | (bmpOk?GncPod::Pressure:0);
  latest.pressurePa=bmpOk?lroundf(pressure*100):0;
  latest.temperatureCentiC=bmpOk?lroundf(temperature*100):0;
  latestDiagnostics.bmpAddress=diag.bmpAddress;
  memcpy(latestDiagnostics.bmpBytes,diag.bmpBytes,6);
  latestDiagnostics.airCount=diag.airCount;memcpy(latestDiagnostics.airBytes,diag.airBytes,4);
  latest.sampledMs=millis();++latest.sequence;
  auto result=latestDiagnostics.laser;
  uint16_t range=latest.rangeDm;
  if(result!=GncPod::InvalidFrame && millis()-timing.uartMs>GncPod::rangeLifetime(timing.periodMs))result=GncPod::Silent;
  portEXIT_CRITICAL(&frameLock);
  const char* labels[]={"timeout","ok","no_return","bad_frame"};
  Serial.printf("%lu,%s,",(unsigned long)start,labels[result]);
  if(result==GncPod::Measured)Serial.print(range*.1f,1);
  if(bmpOk)Serial.printf(",ok,%.2f,%.2f\n",pressure,temperature);
  else Serial.println(",missing_or_invalid,,");
  delay(180);
}
