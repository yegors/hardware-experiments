// Build with a C++17 compiler; no Arduino or attached panel required.
#include "../../firmware/CrowPanel5/PanelAlerts.h"
#include "../../firmware/CrowPanel5/Mount.h"
#include <cassert>
#include <cstring>

int main() {
  PanelAlerts cues;
  auto attitude=[&](float roll,float pitch){
    cues.update(roll,pitch,NAN,NAN,NAN,false,false,false,0);
  };
  attitude(61,-15);
  assert(cues.limit && cues.low && !cues.primary);
  attitude(59,26);
  assert(cues.limit && cues.high);
  attitude(43,0);
  assert(cues.bank && !cues.limit && !cues.high);
  attitude(NAN,NAN);
  assert(!cues.bank && !cues.high && !cues.low);

  cues.update(0,0,173,600,0,false,false,false,100);
  assert(!strcmp(cues.primary,"VNE") && cues.warning);
  cues.update(0,0,171,600,0,false,false,false,200);
  assert(cues.overspeed);
  cues.update(0,0,140,600,0,false,false,false,300);
  assert(!strcmp(cues.primary,"CAUTION SPEED") && !cues.warning);
  cues.update(0,0,65,600,0,true,false,false,400);
  assert(!strcmp(cues.primary,"APPROACHING STALL"));
  cues.update(0,0,55,55,1300,false,true,false,500);
  assert(!strcmp(cues.primary,"STALL"));
  cues.update(0,0,55,55,1300,false,true,false,800);
  assert(!strcmp(cues.primary,"STALL / TERRAIN") && cues.warning);
  cues.update(0,0,0,0,0,false,false,true,900);
  assert(!strcmp(cues.primary,"GROUND CONTACT"));
  cues.update(0,0,NAN,NAN,NAN,false,false,false,1000);
  assert(!cues.primary && cues.heightCall<0);

  Mount mount;
  Rotation pose=Rotation::aroundZ(.7f)*Rotation{.5f,0,0,.8660254f};
  mount.level(pose);
  Rotation corrected=pose*mount.correction();
  assert(mount.valid() && fabsf(corrected.x)<1e-5f && fabsf(corrected.y)<1e-5f);
  mount.edge=1;
  Rotation front=pose*mount.correction();
  assert(fabsf(2*atan2f(front.z,front.w)-(.7f+1.5707963f))<1e-5f);
}
