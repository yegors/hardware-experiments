#include "PodRadio.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include <esp_random.h>

namespace {
PodStatus state{};
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Preferences pairing;
bool storage;
uint32_t generation;

bool current(uint32_t revision) {
  portENTER_CRITICAL(&lock);
  bool same = generation == revision;
  portEXIT_CRITICAL(&lock);
  return same;
}

String podName(const char* id) {
  String suffix=String(id).substring(9);
  suffix.replace(":","");
  suffix.toUpperCase();
  return String(GncPod::prefix)+suffix;
}

void discover(uint32_t revision) {
  int total=WiFi.scanNetworks(false,false,false,220,GncPod::channel);
  NearbyPod found[3]{};
  unsigned count=0;
  for(int i=0;i<total && count<3;i++){
    String id=WiFi.BSSIDstr(i);
    if(WiFi.SSID(i)!=podName(id.c_str()))continue;
    strlcpy(found[count].id,id.c_str(),sizeof(found[count].id));
    found[count++].rssi=WiFi.RSSI(i);
  }
  WiFi.scanDelete();
  portENTER_CRITICAL(&lock);
  if(generation==revision){
    state.count=count;
    memcpy(state.nearby,found,sizeof(found));
  }
  portEXIT_CRITICAL(&lock);
}

void stream(const char* id,uint32_t revision) {
  uint8_t mac[6];
  if(sscanf(id,"%hhx:%hhx:%hhx:%hhx:%hhx:%hhx",mac,mac+1,mac+2,mac+3,mac+4,mac+5)!=6)return;
  String ssid=podName(id);
  WiFi.begin(ssid.c_str(),GncPod::networkKey,GncPod::channel,mac);
  uint32_t started=millis();
  while(current(revision) && WiFi.status()!=WL_CONNECTED && millis()-started<4000)delay(50);
  WiFiUDP udp;
  IPAddress gateway=WiFi.gatewayIP();
  bool associated=WiFi.status()==WL_CONNECTED && WiFi.BSSIDstr().equalsIgnoreCase(id);
  bool listening=associated && udp.begin(GncPod::port);
  bool baseline=false;
  int protocol=0;
  uint32_t boot=0;
  GncPod::PodClock clock;
  uint32_t requests=0;
  uint16_t previous=0;
  uint32_t lastProgress=millis();
  while(listening && current(revision) && WiFi.status()==WL_CONNECTED && millis()-lastProgress<5000){
    // Prefer the diagnostic protocol. Legacy pods answer the fallback request.
    int version=protocol?protocol:3-int(requests%3);
    if(protocol && protocol<3 && requests%32==0)version=3;
    ++requests;
    GncPod::Request request{version==3?GncPod::timedMagic:version==2?GncPod::diagnosticMagic:GncPod::requestMagic,esp_random()};
    uint32_t sent=millis();
    if(udp.beginPacket(gateway,GncPod::port)){
      udp.write(reinterpret_cast<const uint8_t*>(&request),sizeof(request));
      udp.endPacket();
    }
    do{
      int size=udp.parsePacket();
      if(size){
        GncPod::TimedReply packet{};
        auto& reply=packet.data;
        bool fromPod=udp.remoteIP()==gateway && udp.remotePort()==GncPod::port;
        int n=udp.read(reinterpret_cast<uint8_t*>(&packet),sizeof(packet));
        udp.clear();
        if(!fromPod || size!=int(version==3?sizeof(packet):version==2?sizeof(reply):GncPod::legacySize) || n!=size || reply.request.magic!=request.magic ||
           reply.request.challenge!=request.challenge) continue;
        auto& frame=reply.frame;
        bool valid=GncPod::valid(frame) && frame.version==version &&
          reply.diag.laserCount<=8 && reply.diag.airCount<=4 && reply.diag.laser<=GncPod::InvalidFrame &&
          reply.diag.angleState<=GncPod::AngleValid;
        uint32_t received=millis();
        bool newSession=valid && (protocol!=version || (version==3 && boot!=packet.time.boot));
        if(newSession){clock={};baseline=false;boot=packet.time.boot;}
        if(valid){protocol=version;if(version==3)clock.observe(sent,received,packet.time);}
        // Prove the remote sampler is advancing before displaying its cached value.
        bool advanced=valid && baseline && int16_t(frame.sequence-previous)>0;
        portENTER_CRITICAL(&lock);
        if(generation==revision){
          state.connected=true;
          if(newSession){++state.session;state.receivedAt=0;}
          state.incompatible=frame.version && !valid;
          if(!valid)state.receivedAt=0;
          if(advanced){
            state.frame=frame;
            state.diag=reply.diag;
            if(newSession || !state.synchronized || state.timing.boot!=packet.time.boot ||
               state.timing.sequence!=packet.time.sequence)
              state.shotAt=clock.shotTime(packet.time);
            state.timing=packet.time;
            state.synchronized=clock.synced && received-clock.updated<10000;
            state.rttMs=clock.bestRtt;
            state.pitotSeen|=reply.diag.airCount==4;
            state.receivedAt=lastProgress=received;
            ++state.samples;
          }
        }
        portEXIT_CRITICAL(&lock);
        if(valid && (!baseline || advanced)){baseline=true;previous=frame.sequence;}
        break;
      }
      delay(10);
    }while(current(revision) && millis()-sent<240);
    delay(protocol==3?20:100);
  }
  udp.stop();
  WiFi.disconnect(false,false,250);
  portENTER_CRITICAL(&lock);
  state.connected=false;
  state.receivedAt=0;
  portEXIT_CRITICAL(&lock);
}

void run(void*) {
  WiFi.setPins(53,54,52,51,50,49,20);
  WiFi.persistent(false);
  while(!WiFi.mode(WIFI_STA))delay(1000);
  WiFi.setAutoReconnect(false);
  portENTER_CRITICAL(&lock);
  state.ready=true;
  portEXIT_CRITICAL(&lock);
  for(;;){
    char selected[18];
    portENTER_CRITICAL(&lock);
    uint32_t revision=generation;
    memcpy(selected,state.paired,sizeof(selected));
    portEXIT_CRITICAL(&lock);
    if(*selected)stream(selected,revision);
    else discover(revision);
    delay(250);
  }
}
}

PodStatus readPodStatus() {
  portENTER_CRITICAL(&lock);
  PodStatus copy = state;
  portEXIT_CRITICAL(&lock);
  return copy;
}

bool selectPod(const char* id) {
  if (!storage) return false;
  if (*id ? !pairing.putString("peer",id) : pairing.isKey("peer") && !pairing.remove("peer")) return false;
  portENTER_CRITICAL(&lock);
  strlcpy(state.paired,id,sizeof(state.paired));
  ++generation;
  state.connected = state.incompatible = false;
  state.pitotSeen=false;
  state.receivedAt = state.count = state.samples = 0;
  portEXIT_CRITICAL(&lock);
  return true;
}

void beginPodRadio() {
  storage = pairing.begin("gnc-pod-link",false);
  if (storage) pairing.getString("peer",state.paired,sizeof(state.paired));
  xTaskCreate(run,"pod_radio",12288,nullptr,1,nullptr);
}
