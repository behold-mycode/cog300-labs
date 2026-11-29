#pragma once
#include "WallNavigator.h"
#include "RadarSensor.h"

void radarPoint(uint16_t sweep,int degrees,int mm,int segment);
void radarLock(int degrees,int mm,int width);

namespace arena {
class Search {
 public:
  enum State { IDLE, SCAN, TURN_INWARD, ALIGN, DRIVE, EDGE_BRAKE, EDGE_RETRACE, BOUNDARY_SCAN, NEAR_CHECK, FINISH_BACKUP, FINISH_SPIN, FINISH_HOLD } state=IDLE;
  const char* reason="OBJECT_IDLE";
  void stop(){state=IDLE;radarAim(0);}
  void begin(const wall::Input& i){
    best=Candidate();committed=false;sweeps=0;lastSequence=0;startSweep(i);
  }
  static bool adjacent(int a,int b,int spacing){
    if(a<=0||b<=0)return false;
    const float near=fminf(a,b),jump=fabsf(float(a-b));
    return jump<=35+.06f*near && hypotf(jump,near*spacing*rad)<60+.16f*near;
  }


  wall::Speeds step(const wall::Config& c,const wall::Input& i,uint8_t tape,const SensorReading& r){
    if(state==IDLE || state==BOUNDARY_SCAN)return {};
    // The wheels are stationary for a sweep. Check the boundary immediately
    // before the next motion, so an IR pulse cannot discard a partial scan.
    if(state==SCAN){sample(c,i,r);return {};}
    if(state==FINISH_BACKUP || state==FINISH_SPIN || state==FINISH_HOLD){
      if(tape){state=FINISH_HOLD;reason="OBJECT_FINISHED_AT_TAPE";}
      if(state==FINISH_HOLD)return {};
      if(state==FINISH_BACKUP){
        const float backed=((motionPose.left-i.pose.left)+(motionPose.right-i.pose.right))*.5f;
        if(backed>=80){state=FINISH_SPIN;reason="OBJECT_FINISH_SPIN";}
        else if(i.now-motionAt>=2500){state=FINISH_HOLD;reason="OBJECT_BACKUP_TIMEOUT";return {};}
        else return {-75,-75};
      }
      return {-75,75};
    }
    if(state==EDGE_BRAKE || state==EDGE_RETRACE){
      if(state==EDGE_BRAKE){
        if(i.now-motionAt<200)return {};
        motionAt=i.now;motionPose=i.pose;state=EDGE_RETRACE;reason="OBJECT_BACKING_OFF_TAPE";
      }
      const float backed=(motionPose.left-i.pose.left+motionPose.right-i.pose.right)*.5f;
      if((!tape && backed>=115) || backed>=180 || i.now-motionAt>=3500){
        turn(i,edgeDirection*150,true);return {};
      }
      return {-85,-85};
    }
    if(tape && !(state==TURN_INWARD && boundaryTurn)){
      edgeDirection=(tape&4)?-1:1;state=EDGE_BRAKE;reason="OBJECT_EDGE_BRAKING";
      motionAt=i.now;radarAim(0);return {};
    }
    if(state==TURN_INWARD || state==ALIGN){
      const float error=maze::wrap(targetHeading-i.pose.heading);
      if(fabsf(error)<=6*rad || i.now-motionAt>=3500){
        if(state==TURN_INWARD && boundaryTurn && tape){
          motionAt=i.now;motionPose=i.pose;state=EDGE_RETRACE;reason="OBJECT_BACKING_OFF_TAPE";
          return {-85,-85};
        }
        if(state==TURN_INWARD && boundaryTurn){state=BOUNDARY_SCAN;return {};}
        if(state==TURN_INWARD && !committed && sweeps<2){startSweep(i);return {};}
        if(state==TURN_INWARD || fabsf(error)>6*rad)targetHeading=i.pose.heading;
        state=DRIVE;reason="OBJECT_CHARGING";
      }else{
        const float speed=error>0?95.f:-95.f;
        return {-speed,speed};
      }
    }
    // The centred sonar can establish proximity, not physical contact.
    // Coast on the first close echo and confirm with a distinct forward ping.
    const bool fresh=r.status==RANGE_VALID && r.sequence && r.sequence!=lastSequence &&
                     i.now-r.sampledMs<350 && r.cm>0 && isfinite(r.cm);
    if(fresh){
      lastSequence=r.sequence;
      if(r.cm<=12){
        if(state==NEAR_CHECK && r.sampledMs-motionAt<350){
          state=FINISH_BACKUP;reason="OBJECT_FINISH_BACKUP";motionPose=i.pose;motionAt=i.now;
        }else{
          state=NEAR_CHECK;reason="OBJECT_CHECKING_PROXIMITY";motionAt=r.sampledMs;
        }
        return {};
      }
      if(state==NEAR_CHECK){state=DRIVE;reason="OBJECT_CHARGING";}
    }
    if(state==NEAR_CHECK)return {};
    const float correction=wall::limit(maze::wrap(targetHeading-i.pose.heading)*130,-70,70);
    return {140-correction,140+correction};
  }
private:
  static constexpr float rad=maze::PI_F/180;
  static constexpr int spacing=3,count=2*RADAR_MAX_DEGREES/spacing+1;
  struct Candidate { int rank=0;float width=0,x=0,y=0; } best;
  int16_t mm[count]={};
  uint16_t sweep=0;
  unsigned sweeps=0;
  bool committed=false,boundaryTurn=false;
  uint32_t aimedAt=0,lastSequence=0,motionAt=0;
  int index=0,segment=0,edgeDirection=1;
  float targetHeading=0;
  maze::Pose motionPose;
  void startSweep(const wall::Input& i){
    ++sweeps;++sweep;index=segment=0;aimedAt=i.now;
    state=SCAN;reason="OBJECT_FRONT_SWEEP";radarAim(-RADAR_MAX_DEGREES);
  }
  void turn(const wall::Input& i,float degrees,bool boundary){
    boundaryTurn=boundary;targetHeading=i.pose.heading+degrees*rad;motionAt=i.now;state=TURN_INWARD;
    reason=boundary?"OBJECT_TURN_FROM_TAPE":"OBJECT_TURN_TO_SCAN_EDGE";radarAim(0);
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
  bool foregroundEdge(int edge,int direction)const{
    for(int offset=1;offset<=3;++offset){
      const int j=edge+direction*offset;
      if(j<0 || j>=count)break;
      const int outside=mm[j];
      if(outside==-2)continue;
      return outside==-1 || outside-mm[edge]>=fmaxf(30,.05f*mm[edge]);
    }
    return false;
  }
  bool foreground(int first,int end)const{
    if(first==0 || end==count || end-first<3)return false;
    const int last=end-1;
    if((mm[first-1]>0 && mm[first-1]<mm[first]) ||
       (mm[end]>0 && mm[end]<mm[last]))return false;
    if(foregroundEdge(first,-1) && foregroundEdge(last,1))return true;
    // An isolated round face can have weak echoes beyond both shoulders.
    // Require a sustained nearer centre instead of treating dropout as width.
    if(end-first<7)return false;
    const int middle=(first+last)/2;
    const float centre=(mm[middle-1]+mm[middle]+mm[middle+1])/3.f;
    const float shoulder=fminf((mm[first]+mm[first+1])*.5f,(mm[last]+mm[last-1])*.5f);
    return shoulder-centre>=fmaxf(20,.035f*centre);
  }
  void selectTarget(const wall::Config& c,const wall::Input& i){
    float partialWidth=0;int partialSide=0;
    for(int n=0;n<count;){
      if(mm[n]<=0){++n;continue;}
      const int first=n++;
      while(n<count && adjacent(mm[n-1],mm[n],spacing))++n;
      const int middle=(first+n-1)/2;
      const float angle=(-RADAR_MAX_DEGREES+(first+n-1)*spacing*.5f)*rad;
      const float width=2*mm[middle]*sinf((n-first)*spacing*rad*.5f);
      const bool left=n==count,right=first==0;
      const bool clipped=n-first>=2 && left!=right &&
        foregroundEdge(left?first:n-1,left?-1:1);
      if(clipped && width>partialWidth){partialWidth=width;partialSide=left?1:-1;}
      // A completed foreground outranks a partial or ambiguous return.
      // Uniform background across the whole sweep supplies no object bearing.
      if(left && right)continue;
      const int rank=foreground(first,n)?3:clipped?2:1;
      if(rank<best.rank || (rank==best.rank && width<=best.width))continue;
      const float h=i.pose.heading;
      best={rank,width,i.pose.x+c.frontSensor*cosf(h)+mm[middle]*cosf(h+angle),
                       i.pose.y+c.frontSensor*sinf(h)+mm[middle]*sinf(h+angle)};
    }
    if(sweeps<2 && partialSide && best.rank<3){
      turn(i,partialSide*60,false);
      return;
    }
    targetHeading=i.pose.heading;
    if(best.rank){
      const float dx=best.x-i.pose.x,dy=best.y-i.pose.y;
      targetHeading=atan2f(dy,dx);
      const float h=i.pose.heading;
      const float x=dx*cosf(h)+dy*sinf(h)-c.frontSensor,y=-dx*sinf(h)+dy*cosf(h);
      radarLock(lroundf(atan2f(y,x)/rad),lroundf(hypotf(x,y)),lroundf(best.width));
    }
    committed=true;motionAt=i.now;radarAim(0);
    state=fabsf(maze::wrap(targetHeading-i.pose.heading))>6*rad?ALIGN:DRIVE;
    reason=state==ALIGN?"OBJECT_AIMING":best.rank?"OBJECT_CHARGING":"OBJECT_FORWARD_NO_BEARING";
  }
};
}
