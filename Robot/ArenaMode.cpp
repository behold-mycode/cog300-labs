#include "Robot.h"
#include "RadarSensor.h"
#include "ArenaSearch.h"

namespace {
arena::Search search;
wall::Config geometry;

void finish(const char* reason) {
  stopRobot();
  navigationState=reason;
}
}

static int benchAngle,benchSegment,benchPrevious,benchDirection;
constexpr int benchStep=3;
static uint16_t benchSweep;
static uint32_t benchAimAt,benchStarted,benchDuration;

struct RadarPlotPoint { int16_t angle,mm,segment; };
static RadarPlotPoint plotTail[8];
static unsigned plotCount=0,plotNext=0;
static uint16_t plotSweep=0,sourceSweep=0;
static uint32_t plotTime=0;
static int plotLock[3]={};
void radarWirelessStatus(char* out,size_t size){
  if(!size)return;
  size_t used=0;
  auto append=[&](const char* fmt,auto... args){
    if(used>=size)return;
    int n=snprintf(out+used,size-used,fmt,args...);
    if(n>=0)used+=(size_t)n;
  };
  append("\"radar\":{\"sweep\":%u,\"ms\":%lu,\"step\":%d,\"points\":[",(unsigned)plotSweep,(unsigned long)plotTime,mode==RADAR_SCAN?benchStep:0);
  for(unsigned i=0;i<plotCount;++i){
    const auto& p=plotTail[(plotNext+8-plotCount+i)%8];
    append("%s[%d,%d,%d]",i?",":"",p.angle,p.mm,p.segment);
  }
  append("%s","],\"lock\":[");
  if(plotLock[1]>0)append("%d,%d,%d",plotLock[0],plotLock[1],plotLock[2]);
  append("],\"sweepMs\":%lu}",(unsigned long)(mode==RADAR_SCAN?benchDuration:0));
}
void radarPoint(uint16_t sweep,int angle,int mm,int segment){
  if(!plotCount||sweep!=sourceSweep){plotCount=0;plotNext=0;plotLock[1]=0;sourceSweep=sweep;++plotSweep;}
  plotTail[plotNext]={(int16_t)angle,(int16_t)mm,(int16_t)segment};
  plotNext=(plotNext+1)%8;if(plotCount<8)++plotCount;
  plotTime=millis();
  if (!Serial) return;
  Serial.print(F("RADAR,"));Serial.print(plotSweep);Serial.print(',');Serial.print(angle);
  Serial.print(',');Serial.print(mm);Serial.print(',');Serial.println(segment);
}
void radarLock(int angle,int mm,int width){
  plotLock[0]=angle;plotLock[1]=mm;plotLock[2]=width;
  if (!Serial) return;
  Serial.print(F("LOCK,"));Serial.print(angle);Serial.print(',');Serial.print(mm);
  Serial.print(',');Serial.println(width);
}
bool radarStartBench(){
  stopRobot();
  radarEnable();
  if(!radarReady()){navigationState="OBJECT_SERVO_UNAVAILABLE";return false;}
  plotCount=0;
  mode=RADAR_SCAN;navigationState="RADAR_BENCH_SCAN";
  ++benchSweep;benchAngle=-RADAR_MAX_DEGREES;benchDirection=1;benchSegment=0;benchPrevious=-1;
  benchDuration=0;benchStarted=benchAimAt=millis();radarAim(benchAngle);return true;
}
void serviceBench(){
  const SensorReading r=radarReading();
  const bool fresh=(int32_t)(r.sampledMs-benchAimAt)>0 && r.sequence &&
    r.status!=RANGE_STALE;
  if(!fresh && millis()-benchAimAt<950)return;
  int mm=fresh && r.status==RANGE_VALID?(int)lroundf(r.cm*10):(fresh && r.status==RANGE_NO_RETURN?-1:-2);
  if(mm>0 && (benchPrevious<0 || !arena::Search::adjacent(benchPrevious,mm,benchStep)))++benchSegment;
  radarPoint(benchSweep,benchAngle,mm,mm>0?benchSegment:0);benchPrevious=mm;
  if(benchDirection*benchAngle==RADAR_MAX_DEGREES){
    benchDuration=millis()-benchStarted;benchStarted=millis();
    ++benchSweep;benchDirection=-benchDirection;benchSegment=0;benchPrevious=-1;
  }else benchAngle+=benchDirection*benchStep;
  benchAimAt=millis();radarAim(benchAngle);
}
bool startArenaSearch() {
  stopRobot();
  if (lineTapeLevel<0) {navigationState="OBJECT_IR_UNCALIBRATED";return false;}
  if (!odometry.configured || !odometry.sampled || !encodersEnabled()) {
    navigationState="OBJECT_ENCODERS_REQUIRED";return false;
  }
  radarEnable();
  if (!radarReady()) {navigationState="OBJECT_SERVO_UNAVAILABLE";return false;}
  geometry.frontSensor=hardware::CAR.frontSonar;
  geometry.halfWidth=hardware::CAR.halfWidth;
  plotCount=0;plotLock[1]=0;
  resetWallFeedback();
  mode=ARENA_SEARCH;
  search.begin(motionInput());
  navigationState=search.reason;
  return true;
}

void cancelArenaSearch() {search.stop();}

void serviceArenaSearch() {
  if (!encodersEnabled() || !odometry.configured || !odometry.sampled) {
    finish("OBJECT_ENCODERS_REQUIRED");return;
  }
  const auto speed=search.step(geometry,motionInput(),lineMask(),radarReading());
  if(search.state==arena::Search::IDLE){finish(search.reason);return;}
  navigationState=search.reason;
  driveArenaWheels(speed.left,speed.right);
}
