#pragma once
#include <math.h>
#include <stdint.h>

struct PanelAlerts {
  bool bank=false, limit=false, high=false, low=false, fast=false, overspeed=false;
  enum Terrain { Clear, Sink, Closing, Pull };
  Terrain terrain=Clear,candidate=Clear;
  uint32_t candidateAt=0,heightAt=0;
  uint8_t armed=0;
  int heightCall=-1;
  float previousHeight=NAN;
  const char* primary=nullptr;
  bool warning=false;

  void update(float roll,float pitch,float ias,float height,float closureFpm,
              bool nearStall,bool stall,bool ground,uint32_t now) {
    bank=fabsf(roll)>(bank?42:45); limit=fabsf(roll)>(limit?58:60);
    high=pitch>(high?23:25); low=pitch<(low?-8:-10);
    fast=ias>(fast?128:130); overspeed=ias>=(overspeed?170:172);
    Terrain next=Clear;
    if(isfinite(height)){
      float seconds=closureFpm>0 ? 60*height/closureFpm : INFINITY;
      if(height<=1000 && closureFpm>=(terrain==Pull?650:800) && seconds<=(terrain==Pull?9:6))next=Pull;
      else if(height<=1000 && closureFpm>=(terrain==Closing?650:800) && seconds<=(terrain==Closing?18:14))next=Closing;
      else if(height<=(terrain==Sink?1100:1000) && closureFpm>=(terrain==Sink?1000:1200))next=Sink;
      constexpr int levels[]={500,200,100,50,40,30,20,10};
      for(unsigned i=0;i<8;i++){
        if(height>=levels[i]+fmaxf(5,levels[i]*.05f))armed|=1<<i;
        if((armed&(1<<i)) && previousHeight>levels[i] && height<=levels[i]){
          heightCall=levels[i];heightAt=now;armed&=~(1<<i);
        }
      }
    }else{armed=0;heightCall=-1;}
    previousHeight=height;
    if(now-heightAt>=2000)heightCall=-1;
    if(next!=candidate){candidate=next;candidateAt=now;}
    if(next==Clear || now-candidateAt>=250)terrain=next;
    primary=nullptr;warning=true;
    if(ground)primary="GROUND CONTACT";
    else if(stall)primary=(terrain==Pull || terrain==Closing)?"STALL / TERRAIN":"STALL";
    else if(terrain==Pull)primary="PULL UP";
    else if(overspeed)primary="VNE";
    else{
      warning=false;
      if(terrain==Closing)primary="TERRAIN";
      else if(terrain==Sink)primary="SINK RATE";
      else if(nearStall)primary="APPROACHING STALL";
      else if(fast)primary="CAUTION SPEED";
    }
  }
};
