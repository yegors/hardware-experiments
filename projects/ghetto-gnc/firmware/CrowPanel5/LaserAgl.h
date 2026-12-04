#pragma once
#include <stdint.h>
#include "AirInstruments.h"

// Local IMU receipt times. Never interpolate across a sensor gap or a new mount.
class PoseHistory {
  struct Sample {uint32_t at; Rotation q;};
  Sample samples[64]{};
  unsigned next=0,count=0;
public:
  void clear(){count=0;}
  void add(uint32_t at,Rotation q){
    if(count){
      auto& last=samples[(next+63)%64];
      if(at==last.at){last.q=q;return;}
      if(at-last.at>160)clear();
    }
    samples[next]={at,q};
    next=(next+1)%64;
    if(count<64)++count;
  }
  double downAt(uint32_t at)const{
    for(unsigned i=0;i<count;++i){
      unsigned index=(next+63-i)%64;
      const auto& a=samples[index];
      int32_t age=int32_t(at-a.at);
      if(age<0)continue;
      Rotation q=a.q;
      if(age){
        if(i==0)return NAN;
        const auto& b=samples[(index+1)%64];
        double t=double(age)/(b.at-a.at);
        double sign=q.x*b.q.x+q.y*b.q.y+q.z*b.q.z+q.w*b.q.w<0?-1:1;
        q.x+=(sign*b.q.x-q.x)*t;
        q.y+=(sign*b.q.y-q.y)*t;
        q.z+=(sign*b.q.z-q.z)*t;
        q.w+=(sign*b.q.w-q.w)*t;
      }
      double horizontal=double(q.x)*q.x+double(q.y)*q.y;
      return 1-2*horizontal/(horizontal+double(q.z)*q.z+double(q.w)*q.w);
    }
    return NAN;
  }
};

class AglTracker {
  uint32_t session=0,sequence=0,lastAt=0;
  bool consumed=false;
  double height=NAN,rate=0,pending=NAN;
  LaserHeight display;
  void reset(){
    height=pending=NAN;rate=0;display={};
  }
public:
  LaserHeight update(uint32_t now,uint32_t link,uint32_t shot,uint32_t at,unsigned lifetime,
                     bool freshReply,bool measured,bool attitudeReady,double currentDown,
                     double shotDown,double metres){
    if(link!=session){reset();consumed=false;session=link;}
    bool tilted=attitudeReady && laserTiltLimited(currentDown);
    if(!freshReply || !attitudeReady || tilted || !measured || now-at>lifetime){
      reset();
      consumed=true;sequence=shot;
      display.tiltLimited=freshReply && attitudeReady && tilted;
      return display;
    }
    if(isfinite(height) && now-lastAt>lifetime)reset();
    if(consumed && sequence==shot)return display;
    // A UART reply can reach the panel just before the next IMU report.
    if(!isfinite(shotDown))return display;
    consumed=true;sequence=shot;
    auto projected=projectLaserRange(metres,shotDown);
    if(!isfinite(projected.feet)){reset();display=projected;return display;}
    double feet=projected.feet;
    uint32_t elapsed=at-lastAt;
    if(!isfinite(height) || elapsed==0 || elapsed>lifetime){
      height=feet;rate=0;pending=NAN;
    }else{
      double dt=elapsed*.001;
      double predicted=height+rate*dt;
      double residual=feet-predicted;
      if(residual < -8){
        // Show the first closer return immediately. Two successive closer
        // returns establish a new height, without carrying the old rate forward.
        if(!isfinite(pending)){
          pending=feet;display=projected;display.closer=true;return display;
        }
        height=feet;rate=0;
      }else{
        double pole=exp(-dt/.32);
        height=fmax(0,predicted+(1-pole*pole)*residual);
        rate+=(1-pole)*(1-pole)*residual/dt;
      }
      pending=NAN;
    }
    lastAt=at;
    display=projected;display.feet=height;
    return display;
  }
};
