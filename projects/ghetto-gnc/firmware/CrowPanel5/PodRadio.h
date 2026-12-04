#pragma once
#include <Arduino.h>
#include <GncPod.h>

struct NearbyPod { char id[18]; int rssi; };
struct PodStatus {
  char paired[18];
  NearbyPod nearby[3];
  unsigned count;
  bool ready, connected, incompatible;
  GncPod::Frame frame;
  GncPod::Diagnostics diag;
  GncPod::LaserTiming timing;
  bool synchronized;
  uint32_t shotAt, rttMs, session;
  bool pitotSeen;
  uint32_t receivedAt, samples;
  bool fresh() const { return connected && receivedAt && millis()-receivedAt < 3500; }
  bool rangeCurrent()const{
    if(frame.version<3)return fresh();
    return fresh() && timing.periodMs && uint64_t(timing.podTxMs-timing.uartMs)+(millis()-receivedAt)
      <=GncPod::rangeLifetime(timing.periodMs);
  }
  bool has(GncPod::Sensor sensor) const { return (sensor==GncPod::Range?rangeCurrent():fresh()) && (frame.sensors & sensor); }
};
void beginPodRadio();
PodStatus readPodStatus();
bool selectPod(const char* id);
