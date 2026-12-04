#pragma once
#include "Mount.h"
#include <stdint.h>

struct LaserHeight {
  double feet=NAN;
  bool marked=false;
  bool tiltLimited=false;
  bool closer=false;
};

// Belly-mounted beam along aircraft down. The vertical component gives height
// above the struck surface, assuming the terrain is locally level.
inline double laserDownFraction(double bankDeg,double pitchDeg){
  constexpr double radians=0.017453292519943295;
  return cos(bankDeg*radians)*cos(pitchDeg*radians);
}
inline bool laserTiltLimited(double down){
  return down<=0.7071067811865476; // cos(45 degrees off vertical), inclusive
}
inline LaserHeight projectLaserRange(double metres,double down){
  if(!isfinite(metres) || metres<0 || !isfinite(down))return {};
  if(laserTiltLimited(down))return {NAN,false,true};
  double rangeFt=metres/0.3048, heightFt=rangeFt*down;
  return {heightFt,rangeFt-heightFt>50.0,false};
}

// Least-squares slope of the recent pressure-altitude samples (feet/minute).
struct PressureTrend {
  struct Sample { uint32_t ms; float ft; };
  Sample samples[40]{};
  unsigned next=0,count=0;
  float fpm=NAN;
  void reset(){count=next=0;fpm=NAN;}
  void add(uint32_t ms,float ft){
    if(!isfinite(ft)){reset();return;}
    if(count){
      uint32_t gap=ms-samples[(next+39)%40].ms;
      if(!gap)return;
      if(gap>500)reset();
    }
    samples[next]={ms,ft};next=(next+1)%40;
    if(count<40)count++;
    float sx=0,sy=0,sxx=0,sxy=0;
    unsigned n=0;uint32_t span=0;
    for(unsigned i=0;i<count;i++){
      const Sample& s=samples[(next+39-i)%40];
      uint32_t age=ms-s.ms;
      if(age>3000)break;
      span=age;float x=-.001f*age,y=s.ft-ft;
      n++;sx+=x;sy+=y;sxx+=x*x;sxy+=x*y;
    }
    if(span>=1000)fpm=60*(n*sxy-sx*sy)/(n*sxx-sx*sx);
  }
};

inline float wrapBearing(float degrees){return fmodf(degrees+720,360);}
enum class NorthRef { Missing, Relative, Estimate, Magnetic };
struct HeadingSolution {
  float degrees=NAN, fieldDegrees=NAN;
  NorthRef source=NorthRef::Missing;
  bool disagreement=false;
  const char* label() const {
    switch(source){
      case NorthRef::Relative:return "REL";
      case NorthRef::Estimate:return "EST";
      case NorthRef::Magnetic:return "M";
      default:return "--";
    }
  }
};
inline HeadingSolution resolveHeading(float fused,int rotationQuality,float field,int fieldQuality,float relative){
  HeadingSolution h;
  h.fieldDegrees=field;
  // Reject a gross discrepancy with a medium/high-quality measured field.
  // This gate detects conflicting reports; it cannot establish compass accuracy.
  h.disagreement=isfinite(fused) && rotationQuality>=1 && isfinite(field) && fieldQuality>=2 &&
                 fabsf(remainderf(fused-field,360))>45;
  if(h.disagreement){
    if(isfinite(relative)){h.degrees=wrapBearing(relative);h.source=NorthRef::Relative;}
  }
  else if(isfinite(fused) && rotationQuality>=2){h.degrees=fused;h.source=NorthRef::Magnetic;}
  else if(isfinite(fused) && rotationQuality==1){h.degrees=fused;h.source=NorthRef::Estimate;}
  else if(isfinite(field) && fieldQuality>=1){h.degrees=field;h.source=NorthRef::Estimate;}
  else if(isfinite(relative)){h.degrees=wrapBearing(relative);h.source=NorthRef::Relative;}
  return h;
}
inline bool plausibleField(const float* b){
  float squared=b[0]*b[0]+b[1]*b[1]+b[2]*b[2];
  return squared>=15*15 && squared<=100*100;
}
// Both vectors are rotated into the *same* gravity-aligned game frame.
// Its arbitrary yaw cancels when subtracting the two horizontal bearings.
inline float fieldBearing(Rotation pose,Rotation mounting,const float* field){
  Rotation b=pose*Rotation{field[0],field[1],field[2],0}*pose.inverse();
  Rotation aircraft=pose*mounting;
  Rotation f=aircraft.nose();
  if(!(hypotf(b.x,b.y)>=5 && hypotf(f.x,f.y)>.17f))return NAN;
  return wrapBearing((atan2f(f.x,f.y)-atan2f(b.x,b.y))*57.2957795f);
}
