#pragma once
#include "WallNavigator.h"
#include "RadarSensor.h"

void radarPoint(uint16_t sweep,int degrees,int mm,int segment);
void radarComplete(const int16_t* ranges,int first,int last,int rank,int angle,int mm,int width,int turn,bool bench,int groups);

namespace arena {
class Search {
 public:
  enum State { IDLE, SCAN, TURN_INWARD, ALIGN, DRIVE, EDGE_BRAKE, EDGE_RETRACE } state=IDLE;
  const char* reason="OBJECT_IDLE";
  void stop(){state=IDLE;radarAim(0);}
  void begin(const wall::Input& i){
    lastSequence=0;startSweep(i);
  }
  static bool adjacent(int a,int b,int spacing){
    if(a<=0||b<=0)return false;
    const float near=fminf(a,b),jump=fabsf(float(a-b));
    return jump<=35+.06f*near && hypotf(jump,near*spacing*rad)<60+.16f*near;
  }


  wall::Speeds step(const wall::Config& c,const wall::Input& i,uint8_t tape,const SensorReading& r){
    if(state==IDLE)return {};
    if(tape && state!=EDGE_BRAKE && state!=EDGE_RETRACE && state!=TURN_INWARD){
      edgeDirection=(tape&4)?-1:1;state=EDGE_BRAKE;reason="OBJECT_EDGE_BRAKING";
      motionAt=i.now;radarAim(0);return {};
    }
    if(state==SCAN){sample(c,i,r);return {};}
    if(state==EDGE_BRAKE || state==EDGE_RETRACE){
      if(state==EDGE_BRAKE){
        if(i.now-motionAt<200)return {};
        motionAt=i.now;motionPose=i.pose;state=EDGE_RETRACE;reason="OBJECT_BACKING_OFF_TAPE";
      }
      const float backed=(motionPose.left-i.pose.left+motionPose.right-i.pose.right)*.5f;
      if((!tape && backed>=115) || backed>=180 || i.now-motionAt>=3500){
        turn(i,edgeDirection*150);return {};
      }
      return {-85,-85};
    }
    if(state==TURN_INWARD){
      const float error=maze::wrap(targetHeading-i.pose.heading);
      if(fabsf(error)<=6*rad || i.now-motionAt>=3500){
        if(tape){
          motionAt=i.now;motionPose=i.pose;state=EDGE_RETRACE;reason="OBJECT_BACKING_OFF_TAPE";
          return {-85,-85};
        }
        begin(i);return {};
      }else{
        const float speed=error>0?95.f:-95.f;
        return {-speed,speed};
      }
    }
    if(state==ALIGN){
      if(alignToObject){
        targetHeading=atan2f(targetY-i.pose.y,targetX-i.pose.x);
      }
      if(fabsf(maze::wrap(targetHeading-i.pose.heading))<=6*rad){
        state=DRIVE;reason="OBJECT_CHARGING";
      }
    }
    // A close obstruction gets a new travel heading within this same pass.
    // Only the tape recovery can start another sweep.
    if((state!=ALIGN || alignToObject) && r.status==RANGE_VALID && r.sequence!=lastSequence && i.now-r.sampledMs<350 &&
       r.cm>0 && r.cm<=12){
      lastSequence=r.sequence;
      targetHeading=i.pose.heading-45.f*rad;
      alignToObject=false;state=ALIGN;reason="OBJECT_CLEAR_OBSTRUCTION";
    }
    const float correction=wall::limit(maze::wrap(targetHeading-i.pose.heading)*130,-70,70);
    // Keep the outside wheel at the requested pace. Both wheels pull
    // forward, including when initially aimed well off the target bearing.
    return {140.f-fmaxf(0.f,correction),140.f+fminf(0.f,correction)};
  }
public:
  static constexpr float rad=maze::PI_F/180;
  static constexpr int spacing=3,count=2*RADAR_MAX_DEGREES/spacing+1;
  struct Candidate { int rank=0;float width=0,angle=0;int range=0,first=-1,last=-1,groups=0; };
private:
  int16_t mm[count]={};
  uint16_t sweep=0;
  uint32_t aimedAt=0,lastSequence=0,motionAt=0;
  int index=0,segment=0,edgeDirection=1;
  float targetHeading=0,targetX=0,targetY=0;
  bool alignToObject=false;
  maze::Pose motionPose;
  void startSweep(const wall::Input& i){
    ++sweep;index=segment=0;aimedAt=i.now;
    state=SCAN;reason="OBJECT_FRONT_SWEEP";radarAim(-RADAR_MAX_DEGREES);
  }
  void turn(const wall::Input& i,float degrees){
    targetHeading=i.pose.heading+degrees*rad;motionAt=i.now;state=TURN_INWARD;
    reason="OBJECT_TURN_FROM_TAPE";radarAim(0);
  }
  void sample(const wall::Config& c,const wall::Input& i,const SensorReading& r){
    const bool fresh=r.sequence && r.sequence!=lastSequence &&
      (int32_t)(r.sampledMs-aimedAt)>0 && i.now-r.sampledMs<350 && r.status!=RANGE_STALE;
    if(!fresh && i.now-aimedAt<950)return;
    if(fresh)lastSequence=r.sequence;
    const int range=fresh && r.status==RANGE_VALID && isfinite(r.cm) ?
      (int)lroundf(r.cm*10) : (fresh && r.status==RANGE_NO_RETURN?-1:-2);
    mm[index]=range;
    if(range>0 && (!index || !adjacent(mm[index-1],range,spacing)))++segment;
    const int angle=-RADAR_MAX_DEGREES+index*spacing;
    radarPoint(sweep,angle,range,range>0?segment:0);
    if(++index<count){aimedAt=i.now;radarAim(angle+spacing);return;}
    selectTarget(c,i);
  }
  // Positive range jumps and completed out-of-range echoes are evidence of
  // an object's edge. A missing/invalid pulse is only a gap in the data.
  static bool foregroundEdge(const int16_t* mm,int edge,int direction){
    for(int offset=1;offset<=3;++offset){
      const int j=edge+direction*offset;
      if(j<0 || j>=count)break;
      const int outside=mm[j];
      if(outside==-2)continue;
      return outside==-1 || outside-mm[edge]>=fmaxf(30,.05f*mm[edge]);
    }
    return false;
  }
  static bool foreground(const int16_t* mm,int first,int end){
    if(first==0 || end==count || end-first<3)return false;
    const int last=end-1;
    if((mm[first-1]>0 && mm[first-1]<mm[first]) ||
       (mm[end]>0 && mm[end]<mm[last]))return false;
    if(foregroundEdge(mm,first,-1) && foregroundEdge(mm,last,1))return true;
    // An isolated round face can have weak echoes beyond both shoulders.
    // Require a sustained nearer centre instead of treating dropout as width.
    if(end-first<7)return false;
    const int middle=(first+last)/2;
    const float centre=(mm[middle-1]+mm[middle]+mm[middle+1])/3.f;
    const float shoulder=fminf((mm[first]+mm[first+1])*.5f,(mm[last]+mm[last-1])*.5f);
    return shoulder-centre>=fmaxf(20,.035f*centre);
  }
public:
  static Candidate choose(const int16_t* mm){
    Candidate best;
    int groups=0;
    for(int n=0;n<count;){
      if(mm[n]<=0){++n;continue;}
      const int first=n++;
      while(n<count && adjacent(mm[n-1],mm[n],spacing))++n;
      const int middle=(first+n-1)/2;
      // Gate only the candidate's reported range. Farther echoes stay in
      // the sweep for surface grouping, foreground edges and the radar plot.
      constexpr int maxTargetMm = 1500;
      if(mm[middle]>maxTargetMm)continue;
      const float angle=(-RADAR_MAX_DEGREES+(first+n-1)*spacing*.5f)*rad;
      const float width=2*mm[middle]*sinf((n-first)*spacing*rad*.5f);
      const bool left=n==count,right=first==0;
      const bool clipped=n-first>=2 && left!=right &&
        foregroundEdge(mm,left?first:n-1,left?-1:1);
      // A completed foreground outranks a partial or ambiguous return.
      // Uniform background across the whole sweep supplies no object bearing.
      if(left && right)continue;
      const int rank=foreground(mm,first,n)?3:clipped?2:1;
      if(rank>=2)++groups;
      if(rank<best.rank || (rank==best.rank && width<=best.width))continue;
      best={rank,width,angle,mm[middle],first,n-1};
    }
    best.groups=groups;
    return best;
  }
private:
  void selectTarget(const wall::Config& c,const wall::Input& i){
    const Candidate best=choose(mm);
    const float turnAngle=best.rank?atan2f(best.range*sinf(best.angle),
                                          c.frontSensor+best.range*cosf(best.angle)):0.f;
    targetHeading=i.pose.heading+turnAngle;
    alignToObject=best.rank>0;
    if(alignToObject){
      targetX=i.pose.x+c.frontSensor*cosf(i.pose.heading)+best.range*cosf(i.pose.heading+best.angle);
      targetY=i.pose.y+c.frontSensor*sinf(i.pose.heading)+best.range*sinf(i.pose.heading+best.angle);
    }
    radarComplete(mm,best.first,best.last,best.rank,lroundf(best.angle/rad),best.range,
                  lroundf(best.width),lroundf(turnAngle/rad),false,best.groups);
    motionAt=i.now;radarAim(0);
    state=fabsf(maze::wrap(targetHeading-i.pose.heading))>6*rad?ALIGN:DRIVE;
    reason=state==ALIGN?"OBJECT_AIMING":best.rank?"OBJECT_CHARGING":"OBJECT_FORWARD_NO_BEARING";
  }
};
}
