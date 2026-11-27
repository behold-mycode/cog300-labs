#include "Robot.h"
#include "RadarSensor.h"
#include "ArenaSearch.h"

namespace {
enum class ExitPhase { SEEK, STRIPE, CLEAR, SEARCH };
ExitPhase phase;
arena::Search search;
wall::Config geometry;
float originPath, heading, stripeStart, stripeEnd;
uint32_t startTime, irChangedAt;
bool rawTape, stableTape;
constexpr unsigned irDebounceMs=25;
constexpr float maxGapInStripeMm=25;
void finish(const char* reason) {
  stopRobot();
  navigationState=reason;
}
}

static int benchAngle,benchSegment,benchPrevious,benchDirection;
constexpr int benchStep=5;
static uint16_t benchSweep;
static uint32_t benchAimAt;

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
  append("%s","]}");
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
  if(!radarReady()){navigationState="EXIT_SERVO_UNAVAILABLE";return false;}
  plotCount=0;
  mode=RADAR_SCAN;navigationState="RADAR_BENCH_SCAN";
  ++benchSweep;benchAngle=-60;benchDirection=1;benchSegment=0;benchPrevious=-1;
  benchAimAt=millis();radarAim(benchAngle);return true;
}
void serviceBench(){
  const SensorReading r=radarReading();
  const bool fresh=(int32_t)(r.sampledMs-benchAimAt)>0 && r.sequence &&
    r.status!=RANGE_STALE;
  if(!fresh && millis()-benchAimAt<950)return;
  int mm=fresh && r.status==RANGE_VALID?(int)lroundf(r.cm*10):(fresh && r.status==RANGE_NO_RETURN?-1:-2);
  if(mm>0 && (benchPrevious<0 || !arena::Search::adjacent(benchPrevious,mm,benchStep)))++benchSegment;
  radarPoint(benchSweep,benchAngle,mm,mm>0?benchSegment:0);benchPrevious=mm;
  if(benchDirection*benchAngle==60){
    ++benchSweep;benchDirection=-benchDirection;benchSegment=0;benchPrevious=-1;
  }else benchAngle+=benchDirection*benchStep;
  benchAimAt=millis();radarAim(benchAngle);
}
bool startExitTest(unsigned clearanceMm) {
  stopRobot();
  if (lineTapeLevel<0 || lineMask()) {navigationState="EXIT_START_ON_BARE_FLOOR";return false;}
  if (!odometry.configured || !odometry.sampled || !encodersEnabled()) {
    navigationState="EXIT_ENCODERS_REQUIRED";return false;
  }
  radarAim(0);
  const auto &car=hardware::CAR;
  geometry=wallNavigator.config;
  if (!geometry.valid()) {
    // Use the installed chassis dimensions and low test speeds with the course PI controller.
    geometry.front=car.front;geometry.rear=car.rear;geometry.halfWidth=car.halfWidth;
    geometry.frontSensor=car.frontSonar;geometry.sideX=car.sideSonarX;geometry.sideY=car.sideSonarY;
    geometry.track=odometry.track;geometry.distanceTolerance=1.5f*fmaxf(odometry.leftScale,odometry.rightScale);
    geometry.angleTolerance=2*geometry.distanceTolerance/geometry.track;
    geometry.margin=30;geometry.reaction=.35f;geometry.deceleration=100;
    geometry.cruise=100;geometry.turnSpeed=60;geometry.matchRadius=40;
    geometry.corridorWidth=2*(geometry.halfWidth+geometry.margin)+20;
  }
  if (!geometry.valid()) {navigationState="EXIT_INVALID_GEOMETRY";return false;}
  plotCount=0;plotLock[1]=0;
  search.setEntryClearance(clearanceMm);
  resetWallFeedback();
  phase=ExitPhase::SEEK;originPath=odometry.pose.path;heading=odometry.pose.heading;
  rawTape=stableTape=false;
  irChangedAt=startTime=millis();mode=EXIT_TEST;navigationState="EXIT_SEEK_LINE";
  return true;
}

void cancelExitTest() {search.stop();}

void serviceExitTest() {
  if (!encodersEnabled() || !odometry.configured || !odometry.sampled) {
    finish("EXIT_ENCODERS_REQUIRED");return;
  }
  const wall::Input input=motionInput();
  const auto tape=lineMask();
  if (phase==ExitPhase::SEARCH) {
    const auto speed=search.step(geometry,input,tape,radarReading());
    if (search.state==arena::Search::DONE || search.state==arena::Search::FAULT) {
      finish(search.reason);return;
    }
    navigationState=search.reason;
    driveExitTestWheels(speed.left,speed.right);return;
  }
  if (input.now-startTime>20000 || input.pose.path-originPath>1200) {
    finish("EXIT_START_LINE_TIMEOUT");return;
  }
  if (maze::angleDistance(heading,input.pose.heading)>.3f) {finish("EXIT_ENTRY_DRIFT");return;}
  const float path=input.pose.path;
  if (rawTape!=(tape!=0)) {rawTape=tape!=0;irChangedAt=input.now;}
  if (input.now-irChangedAt>=irDebounceMs) stableTape=rawTape;
  if (phase==ExitPhase::SEEK && stableTape) {phase=ExitPhase::STRIPE;stripeStart=path;}
  if (phase==ExitPhase::STRIPE) {
    if (path-stripeStart>100) {finish("EXIT_STRIPE_TOO_LONG");return;}
    if (!stableTape) {phase=ExitPhase::CLEAR;stripeEnd=path;}
  } else if (phase==ExitPhase::CLEAR && stableTape) {
    if (path-stripeEnd>maxGapInStripeMm) {finish("EXIT_SECOND_STRIPE");return;}
    phase=ExitPhase::STRIPE;
  }
  if (phase==ExitPhase::CLEAR && !rawTape &&
      path-stripeEnd>=maxGapInStripeMm) {
    stopMotor();
    radarEnable();
    if (!radarReady()) {finish("EXIT_SERVO_UNAVAILABLE");return;}
    phase=ExitPhase::SEARCH;search.begin(input);navigationState=search.reason;return;
  }
  // The operator places the car in a clear entry lane. IR and encoders
  // locate the stripe even when no usable sonar echo arrives in that lane.
  const auto front=sensorReading(0);
  const float speed=65;
  const float v=fmaxf(speed,fmaxf(fabsf(input.leftSpeed),fabsf(input.rightSpeed)));
  if (front.status==RANGE_VALID && front.cm*10 <= geometry.margin+v*geometry.reaction+v*v/(2*geometry.deceleration)) {
    finish("EXIT_ENTRY_BLOCKED");return;
  }
  const float adjust=wall::limit(maze::wrap(heading-input.pose.heading)*geometry.track,-20,20);
  driveExitTestWheels(speed-adjust,speed+adjust);
  navigationState=phase==ExitPhase::SEEK?"EXIT_SEEK_LINE":phase==ExitPhase::STRIPE?"EXIT_CROSS_START_LINE":"EXIT_CLEAR_START_LINE";
}
