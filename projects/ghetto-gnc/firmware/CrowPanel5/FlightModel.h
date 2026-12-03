#pragma once
#include <math.h>

// Standalone DA40 NG bench model, following FlightPreview in visualizer/Attitude.cs.
struct FlightModel {
  static constexpr float rad = PI / 180, knot = 1852.f / 3600, foot = .3048f;
  static constexpr float trim = 100 * knot, area = 13.244f, mass = 1200, g = 9.80665f;
  float bank = 0, pitch = 0, heading = 0, east = 0, north = 0;
  float height, forward, vertical, peakLift, incidence, power;
  float ias = 100, load = 1, turn = 0;
  bool stalled = false, approaching = false, grounded = false;

  float density() const { return 1.225f * powf(fmaxf(.3f, 1-6.87535e-6f*(2800+height/foot)),4.2561f); }
  void reset(float feet) {
    height=feet*foot; forward=trim*sqrtf(1.225f/density()); vertical=0;
    float qs=.5f*1.225f*trim*trim*area, cl=mass*g/qs;
    peakLift=mass*g/(.5f*1.225f*sq(61*knot)*area);
    incidence=15*rad*cl/peakLift; power=qs*(.034f+.042f*cl*cl)*forward;
    bank=pitch=heading=east=north=turn=0; load=1; ias=100; grounded=stalled=approaching=false;
  }
  void step(float dt) {
    if (grounded) return;
    float gamma=atan2f(vertical,forward), speed=hypotf(forward,vertical);
    float alpha=remainderf(pitch*rad+incidence-gamma,2*PI), a=fabsf(alpha);
    approaching=a>=15*rad*(approaching?.74f:.82f);
    stalled=a>=15*rad*(stalled?.87f:1.f);
    float cl=constrain(alpha/(15*rad),-1.f,1.f)*peakLift;
    float sep=constrain((a-15*rad)/(14*rad),0.f,1.f); sep*=sep*(3-2*sep);
    cl+=sep*(sinf(2*alpha)-cl);
    float qs=.5f*density()*speed*speed*area/mass, lift=qs*cl;
    float drag=qs*(.034f+.042f*cl*cl+sep*(.30f+1.55f*sq(sinf(alpha))));
    float thrust=power/(mass*fmaxf(24,speed));
    forward+=(thrust*cosf(pitch*rad)-drag*cosf(gamma)-lift*cosf(bank*rad)*sinf(gamma))*dt;
    vertical+=(thrust*sinf(pitch*rad)-drag*sinf(gamma)+lift*cosf(bank*rad)*cosf(gamma)-g)*dt;
    height+=vertical*dt; load=lift/g;
    turn=lift*sinf(bank*rad)/fmaxf(10,forward)/rad;
    heading=fmodf(heading+turn*dt+360,360);
    east+=forward*sinf(heading*rad)*dt; north+=forward*cosf(heading*rad)*dt;
    if(height<=0) {height=forward=vertical=turn=load=0; grounded=true;}
    float cas=hypotf(forward,vertical)*sqrtf(density()/1.225f)/knot;
    ias=cas+3*fmaxf(0,fminf(cas/61,(100-cas)/39));
  }
};
