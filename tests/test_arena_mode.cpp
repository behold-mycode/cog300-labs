#define ROBOT_EIGHT_CELL_PROFILE 1
#define ARDUINO_UNOR4_WIFI
#include "firmware_fixture.h"
#include <string>

static bool send(const char* text,uint32_t token=0) {
  char line[64];strcpy(line,text);return processWirelessCommand(line,token);
}

// Synthetic settled observations. Exercise the deployed control and scanner
// state machines without invoking real motors.
static void advanceAt(float path,int mask,int rangeCm,unsigned elapsed=100) {
  nowMs+=elapsed;tape(mask^7);
  auto& pose=odometry.pose;
  if(motorLeft*motorRight<0)pose.heading+=motorRight>0?.05f:-.05f;
  pose.path=pose.x=path;
  pose.left=path-pose.heading*odometry.track*.5f;
  pose.right=path+pose.heading*odometry.track*.5f;
  acceptReading(0,rangeCm,rangeCm>0 ? rangeCm*58 : 0);
  serviceNavigation();serviceMotor();
}

// Ray from the mounted sonar to a flat target in world coordinates.
static float faceRange(float x,float halfWidth) {
  const float h=odometry.pose.heading;
  const float angle=h+radarBearing()*maze::PI_F/180;
  if(fabsf(cosf(angle))<.001f)return INFINITY;
  const float t=(x-hardware::CAR.frontSonar*cosf(h))/cosf(angle);
  const float y=hardware::CAR.frontSonar*sinf(h)+t*sinf(angle);
  return t>0 && fabsf(y)<=halfWidth?t:INFINITY;
}
static int scene(float frontGap,float frontHalfWidth,bool rear=false){
  float range=fminf(900,faceRange(hardware::CAR.frontSonar+frontGap,frontHalfWidth));
  if(rear)range=fminf(range,faceRange(-hardware::CAR.frontSonar-380,100));
  return int(lroundf(range/10));
}
static void startFinalApproach(uint32_t token,float path) {
  tape(7);assert(send("ARENA 30",token));
  for(int j=0;j<1400 && mode==ARENA_SEARCH && search.state!=arena::Search::TOUCH;++j) {
    if(j%5==0)assert(send("HEARTBEAT",token));
    advanceAt(path,0,scene(180,65));
  }
  assert(search.state==arena::Search::TOUCH);
}

int main() {
  setup();serviceOdometry();tape(7);
  assert(send("CLAIM"));auto token=wirelessControlToken();
  assert(!send("ARENA 30",token+1));
  assert(!send("EXITTEST 25",token));
  assert(send("ARENA 30",token)); // Already inside: first action is the stationary scan.
  assert(mode==ARENA_SEARCH && search.state==arena::Search::SCAN && radarBearing()==-60);
  assert(!motorDemandActive());
  // First complete all six views. A wider object starts behind the chassis.
  int surveyMask=0;
  for(int j=0;j<1500 && mode==ARENA_SEARCH && !plotLock[1];++j){
    if(j%5==0)assert(send("HEARTBEAT",token));
    if(!strncmp(navigationState,"OBJECT_SURVEY_",14) && navigationState[14]>='1' && navigationState[14]<='6')
      surveyMask|=1<<(navigationState[14]-'1');
    advanceAt(0,0,scene(320,50,true));
  }
  assert(surveyMask==63 && plotLock[1] && cosf(odometry.pose.heading)<-.95f);
  assert(send("ARENA 30",token));
  float traveled=0;
  for(int j=0;j<1500 && mode==ARENA_SEARCH;++j) {
    if(j%5==0) assert(send("HEARTBEAT",token));
    int cm=scene(320-traveled,75);
    if(traveled>=305)cm=-1;
    if (motorLeft>0 && motorRight>0)
      traveled+=4;
    advanceAt(traveled,0,cm);
  }
  char radarJson[420];radarWirelessStatus(radarJson,sizeof(radarJson));
  assert(strstr(radarJson,"\"points\":[["));
  assert(mode==MANUAL && !strcmp(navigationState,"OBJECT_TOUCH_ATTEMPTED"));
  assert(!motorDemandActive());
  assert(traveled>=320 && traveled<=335);
  // A rigid object prevents the final encoder overrun. Simulate contact
  // followed by no usable sonar echo in the sensor's minimum range.
  startFinalApproach(token,traveled);
  float intoTarget=0;
  for(int j=0;j<150 && mode==ARENA_SEARCH;++j) {
    if(j%5==0)assert(send("HEARTBEAT",token));
    if(motorLeft>0 && motorRight>0)intoTarget=fminf(180,intoTarget+4);
    const int range=intoTarget>160?-1:int(lroundf((180-intoTarget)/10));
    advanceAt(traveled+intoTarget,0,range);
  }
  assert(intoTarget==180 && !motorDemandActive());
  assert(!strcmp(navigationState,"OBJECT_TOUCH_ATTEMPTED"));

  startFinalApproach(token,traveled+intoTarget);
  for(int j=0;j<15 && mode==ARENA_SEARCH;++j) {
    if(j%5==0)assert(send("HEARTBEAT",token));
    advanceAt(traveled+intoTarget,0,5); // Something moved in front of the target.
  }
  assert(!motorDemandActive() && !strcmp(navigationState,"OBJECT_TOUCH_RANGE_CHANGED"));
  startFinalApproach(token,traveled+intoTarget);
  for(int j=0;j<8 && !motorDemandActive();++j)advanceAt(traveled+intoTarget,0,18);
  assert(motorDemandActive());
  advanceAt(traveled+intoTarget,2,18);
  assert(search.state==arena::Search::EDGE_BRAKE && !motorDemandActive());
  traveled+=intoTarget;
  // A tape reading cannot prevent the initial stationary sweep. Holding a
  // perimeter reading must prevent the first wheel command.
  tape(0);assert(send("ARENA 30",token));
  assert(search.state==arena::Search::SCAN && radarBearing()==-60);
  for(int j=0;j<300 && mode==ARENA_SEARCH;++j) {
    if(j%5==0) assert(send("HEARTBEAT",token));
    advanceAt(traveled,7,abs(radarBearing())<=15?32:90);
    assert(!motorDemandActive());
  }
  assert(mode==MANUAL && !strcmp(navigationState,"OBJECT_START_ON_BOUNDARY"));
  assert(send("ARENA 30",token));
  for(int j=0;j<1400 && mode==ARENA_SEARCH;++j) {
    if(j%5==0) assert(send("HEARTBEAT",token));
    advanceAt(traveled,0,-1);
    assert(!(motorLeft>0 && motorRight>0));
  }
  assert(mode==MANUAL && !strcmp(navigationState,"OBJECT_NO_VALID_SONAR"));
  assert(send("ARENA 30",token));
  for(int j=0;j<180 && !motorDemandActive();++j){
    if(j%5==0)assert(send("HEARTBEAT",token));
    advanceAt(traveled,0,90);
  }
  assert(!strcmp(navigationState,"OBJECT_SURVEY_TURN"));
  assert(motorLeft==-245 && motorRight==245);
  // Establish the applied PWM interval, then move only the left encoder.
  nowMs+=20;serviceNavigation();serviceMotor();
  odometry.pose.left-=odometry.leftScale;
  nowMs+=20;serviceNavigation();serviceMotor();
  assert(abs(motorLeft)<245 && motorRight>=245);
  int peak=0;
  for(int j=0;j<90 && mode==ARENA_SEARCH;++j){
    if(j%10==0)assert(send("HEARTBEAT",token));
    nowMs+=20;acceptReading(0,90,90*58);
    serviceNavigation();serviceMotor(); // Both encoders stay still under commanded pivot power.
    if(abs(motorLeft)>peak)peak=abs(motorLeft);
  }
  assert(peak==255 && mode==MANUAL && !motorDemandActive());
  assert(strstr(navigationState,"OBJECT_SURVEY_TURN_STALL_RIGHT_PWM_")==navigationState);
  assert(send("RADAR SCAN",token));
  for(int j=0;j<12;++j) {
    if(j%4==0) assert(send("HEARTBEAT",token));
    advanceAt(1062,0,30,200);assert(mode==RADAR_SCAN && !motorDemandActive());
  }
  assert(plotCount>0 && radarBearing()>-60);
  nowMs+=1600;serviceControlTimeout();
  assert(mode==MANUAL && !motorDemandActive());
}
