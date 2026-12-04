#pragma once
#include <stdint.h>

namespace GncPod {
constexpr char prefix[] = "GNC-Pod-";
constexpr uint8_t channel = 6;
constexpr uint16_t port = 42085;
// Shared bench network credential. Pairing pins the chosen AP's hardware address.
constexpr char networkKey[] = "GNC-Bench-Pod-v1";
struct Request { uint32_t magic, challenge; };
constexpr uint32_t requestMagic = 0x31434e47;
constexpr uint32_t diagnosticMagic = 0x32434e47;
constexpr uint32_t timedMagic = 0x33434e47;
enum Sensor : uint8_t { Pressure = 1, Range = 2, Airspeed = 4 };
// Both ESP32 targets are little-endian.
struct Frame {
  uint8_t version, sensors;
  uint16_t sequence;
  uint32_t sampledMs;
  uint32_t pressurePa;
  int16_t temperatureCentiC;
  uint16_t rangeDm, airspeedCentiKt;
  uint16_t reserved;
};
static_assert(sizeof(Frame) == 20, "Unexpected wire format");
enum LaserResult : uint8_t { Silent, Measured, NoReturn, InvalidFrame };
enum AngleResult : uint8_t { NotQueried, NoAngleReply, AngleFailed, AngleValid };
struct Diagnostics {
  LaserResult laser;
  uint8_t laserCount, laserBytes[8];
  uint8_t bmpAddress, airCount;
  uint8_t bmpBytes[6], airBytes[4];
  uint8_t bootSeen, bootStatus, bootError;
  AngleResult angleState;
  uint8_t angleStatus,angleHigh,angleLow;
};
struct Reply { Request request; Frame frame; Diagnostics diag; };
struct LaserTiming {
  uint32_t boot, sequence, uartMs, podRxMs, podTxMs;
  uint16_t periodMs, probeMs; // Single-shot request to complete UART reply, measured at startup.
};
struct TimedReply { Reply data; LaserTiming time; };
// Both clocks are monotonic modulo 2^32. Prefer the shortest recent round trip
// to limit queueing bias, excluding time spent servicing the request on the pod.
struct PodClock {
  uint32_t offset=0, updated=0, bestRtt=0;
  bool synced=false;
  void observe(uint32_t sent,uint32_t received,const LaserTiming& t){
    uint32_t elapsed=received-sent,service=t.podTxMs-t.podRxMs;
    if(service>elapsed || elapsed-service>150)return;
    uint32_t rtt=elapsed-service;
    if(!synced || rtt<=bestRtt || received-updated>=5000){
      bestRtt=rtt;updated=received;synced=true;
      offset=sent+rtt/2-t.podRxMs;
    }
  }
  uint32_t shotTime(const LaserTiming& t)const{
    // The UART frame carries no optical timestamp. Estimate the middle of the
    // acquisition interval, bounded by the observed single-shot response time.
    unsigned span=t.probeMs && t.probeMs<t.periodMs?t.probeMs:t.periodMs;
    return t.uartMs+offset-span/2;
  }
};
inline unsigned rangeLifetime(unsigned periodMs){
  unsigned ms=periodMs*5/2+100;
  return ms<350?350:ms>1250?1250:ms;
}
constexpr unsigned legacySize=sizeof(Request)+sizeof(Frame);
static_assert(legacySize==28 && sizeof(Reply)==60, "Unexpected reply size");
inline uint16_t pitotCounts(const Diagnostics& d) { return ((d.airBytes[0]&63)<<8)|d.airBytes[1]; }
inline uint16_t pitotTempCounts(const Diagnostics& d) { return (d.airBytes[2]<<3)|(d.airBytes[3]>>5); }
inline bool valid(const Frame& f) {
  return (f.version >= 1 && f.version <= 3) && !(f.sensors & ~7) && !f.reserved &&
    (!(f.sensors & Pressure) || (f.pressurePa >= 30000 && f.pressurePa <= 125000 &&
      f.temperatureCentiC >= -4000 && f.temperatureCentiC <= 8500));
}
}
