#pragma once
#include "Odometry.h"
namespace maze {
struct Drive { int8_t left=0,right=0; };
// Measured completion only. These classes do not read clocks to estimate angle.
class Motion {
 public:
  enum Kind { IDLE, TRANSLATE, ROTATE } kind=IDLE;
  bool done=false;
  void cancel() { kind=IDLE;done=false; }
  void move(float mm,const Pose& pose) { kind=TRANSLATE;done=false;startL=pose.left;startR=pose.right;target=mm; }
  void turn(float radians,const Pose& pose) { kind=ROTATE;done=false;target=pose.heading+radians;direction=radians>=0?1:-1; }
  Drive step(const Pose& pose,float distanceTolerance,float angleTolerance) {
    if(kind==IDLE) return {};
    if(kind==TRANSLATE) {
      float progress=((pose.left-startL)+(pose.right-startR))*0.5f;
      if((target>=0 && progress>=target-distanceTolerance)||(target<0 && progress<=target+distanceTolerance)) {
        kind=IDLE;done=true;return {};
      }
      int8_t d=target>=0?1:-1;return {d,d};
    }
    if(direction*(target-pose.heading)<=angleTolerance) { kind=IDLE;done=true;return {}; }
    return {(int8_t)-direction,(int8_t)direction};
  }
 private: float target=0,startL=0,startR=0;int direction=1;
};
// Detect commanded-but-stalled wheels separately, including during translation.
class ProgressGuard {
 public:
  void reset() {left=Wheel();right=Wheel();}
  bool check(const Pose& p,Drive actual,uint32_t now,uint32_t deadline) {
    left.update(p.left,actual.left,now);
    right.update(p.right,actual.right,now);
    return (!left.direction || left.quietMs(now)<deadline) &&
           (!right.direction || right.quietMs(now)<deadline);
  }
  uint32_t leftQuietMs(uint32_t now) const {return left.quietMs(now);}
  uint32_t rightQuietMs(uint32_t now) const {return right.quietMs(now);}
  bool leftMoved() const {return left.moved;}
  bool rightMoved() const {return right.moved;}
 private:
  struct Wheel {
    float position=0;
    uint32_t since=0;
    int direction=0;
    bool sampled=false,moved=false;
    void update(float current,int command,uint32_t now) {
      const bool tick=sampled && current!=position;
      if(command!=direction || !command)moved=false;
      if(command && tick)moved=true;
      if(!command || command!=direction || tick)since=now;
      position=current;direction=command;sampled=true;
    }
    uint32_t quietMs(uint32_t now) const {return direction?now-since:0;}
  } left,right;
};
}
