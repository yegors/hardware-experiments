// Build with a C++17 compiler; no Arduino or attached panel required.
#include "../../firmware/CrowPanel5/PanelAlerts.h"
#include "../../firmware/CrowPanel5/Mount.h"
#include "../../firmware/CrowPanel5/AirInstruments.h"
#include <cassert>
#include <cstring>

int main() {
  PressureTrend trend;
  uint32_t t=0xfffffc00u;
  for(int i=0;i<=40;i++,t+=110){
    trend.add(t,12000+i*1.1f);
    trend.add(t,12000+i*1.1f); // Repeated display frames and millis wrap.
  }
  assert(fabsf(trend.fpm-600)<1);
  t+=1500;
  trend.add(t,11800);assert(!isfinite(trend.fpm));
  for(int i=1;i<=35;i++)trend.add(t+i*100,11800-i*.5f);
  assert(fabsf(trend.fpm+300)<1);
  for(int i=36;i<=75;i++)trend.add(t+i*100,11782.5f);
  assert(fabsf(trend.fpm)<1);
  trend.reset();assert(!isfinite(trend.fpm));

  const float B[]={25,0,-40};
  Rotation identity;
  assert(fabsf(fieldBearing(identity,identity,B))<.01f);
  assert(fabsf(fieldBearing(identity,Rotation::aroundZ(-1.5707963f),B)-90)<.01f);
  Rotation tilt{.5f,0,0,.8660254f};
  Rotation tiltedField=tilt.inverse()*Rotation{25,0,-40,0}*tilt;
  float field[]={tiltedField.x,tiltedField.y,tiltedField.z};
  assert(fabsf(remainderf(fieldBearing(tilt,identity,field),360))<.01f);
  const float vertical[]={0,0,50};assert(!isfinite(fieldBearing(identity,identity,vertical)));
  const float disturbed[]={124.9f,-63.9f,24.8f};
  assert(!plausibleField(disturbed) && isfinite(fieldBearing(identity,identity,disturbed)));
  assert(plausibleField(B));
  assert(resolveHeading(9,2,10,1,12).source==NorthRef::Magnetic);
  assert(resolveHeading(9,1,10,0,12).source==NorthRef::Estimate);
  assert(resolveHeading(NAN,0,84,1,12).degrees==84);
  assert(resolveHeading(9,0,10,0,-2).degrees==358);
  assert(resolveHeading(NAN,0,NAN,0,NAN).source==NorthRef::Missing);
  auto mismatch=resolveHeading(265,1,40,2,-5);
  assert(mismatch.disagreement && mismatch.source==NorthRef::Relative && mismatch.degrees==355);
  assert(resolveHeading(265,3,40,3,NAN).source==NorthRef::Missing);
  assert(!resolveHeading(355,2,5,2,0).disagreement);
  // Identify each lifted edge starting from each previously saved front.
  // Physical fixture: +X east, +Y north, field points north and down.
  for(int oldEdge=0;oldEdge<4;oldEdge++)for(int edge=0;edge<4;edge++){
    Mount m;m.edge=oldEdge;
    Rotation edgeFrame=Rotation::aroundZ(edge*1.570796327f);
    Rotation lift=edgeFrame*Rotation{0,-sinf(.2f),0,cosf(.2f)}*edgeFrame.inverse();
    Rotation before=lift*m.correction();
    float forward=asinf(before.nose().z)*57.2957795f;
    float left=asinf(2*(before.y*before.z+before.w*before.x))*57.2957795f;
    int selected=Mount::liftedEdge(forward,left);
    assert(selected>=0);
    m.edge=(m.edge+selected)%4;
    assert(m.edge==edge);
    Rotation nose=(lift*m.correction()).nose();
    assert(fabsf(asinf(nose.z)-.4f)<.001f);
    float expected=90.f-edge*90.f;
    assert(fabsf(remainderf(atan2f(nose.x,nose.y)*57.2957795f-expected,360))<.01f);
    Rotation measured=lift.inverse()*Rotation{0,24,-42,0}*lift;
    float sample[]={measured.x,measured.y,measured.z};
    assert(fabsf(remainderf(fieldBearing(lift,m.correction(),sample)-expected,360))<.01f);
  }
  assert(Mount::liftedEdge(10,0)<0 && Mount::liftedEdge(17,16)<0);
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
