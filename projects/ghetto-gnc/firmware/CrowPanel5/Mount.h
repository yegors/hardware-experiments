#pragma once
#include <math.h>

// Sensor-to-world rotation and aircraft-to-sensor mounting rotations, scalar last.
struct Rotation {
  float x=0,y=0,z=0,w=1;
  Rotation inverse() const {return {-x,-y,-z,w};}
  Rotation operator*(const Rotation& b) const {
    return {w*b.x+x*b.w+y*b.z-z*b.y, w*b.y+y*b.w+z*b.x-x*b.z,
            w*b.z+z*b.w+x*b.y-y*b.x, w*b.w-x*b.x-y*b.y-z*b.z};
  }
  static Rotation aroundZ(float angle){return {0,0,sinf(angle/2),cosf(angle/2)};}
  // First column of the aircraft-to-world matrix: the calibrated nose.
  Rotation nose() const {return {1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y),0};}
};
struct Mount {
  Rotation trim;
  uint8_t edge=0, leveled=0, front=0;
  Rotation correction() const {return trim*Rotation::aroundZ(edge*1.570796327f);}
  static int liftedEdge(float forward,float left){
    bool lateral=fabsf(left)>fabsf(forward);
    float primary=lateral?left:forward,secondary=lateral?forward:left;
    if(fabsf(primary)<15 || fabsf(secondary)>fabsf(primary)*.55f)return -1;
    return (lateral?1:0)+(primary<0?2:0);
  }
  void level(Rotation q){
    float az=atan2f(2*(q.x*q.y+q.w*q.z),1-2*(q.y*q.y+q.z*q.z));
    trim=q.inverse()*Rotation::aroundZ(az);
    leveled=1;
  }
  bool valid() const {
    float n=trim.x*trim.x+trim.y*trim.y+trim.z*trim.z+trim.w*trim.w;
    return fabsf(n-1)<.005f && edge<4 && leveled<=1 && front<=1;
  }
};
