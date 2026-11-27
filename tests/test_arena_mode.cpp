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
  odometry.pose.path=odometry.pose.x=odometry.pose.left=odometry.pose.right=path;
  acceptReading(0,rangeCm,rangeCm>0 ? rangeCm*58 : 0);
  serviceNavigation();serviceMotor();
}

// Confirm a centred 18 cm target while the chassis stays still.
static void startFinalApproach(uint32_t token,float path) {
  tape(7);assert(send("ARENA 30",token));
  for(int j=0;j<180 && search.state==arena::Search::SCAN;++j) {
    if(j%5==0)assert(send("HEARTBEAT",token));
    advanceAt(path,0,abs(radarBearing())<=20?18:90);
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
  // At 32 cm, the centred target spans a wider physical contour than
  // the narrower distractor at 26 cm. The background is a continuous wall.
  float traveled=0;
  for(int j=0;j<500 && mode==ARENA_SEARCH;++j) {
    if(j%5==0) assert(send("HEARTBEAT",token));
    int angle=radarBearing();
    int cm=fabsf(tanf(angle*maze::PI_F/180)*(320-traveled))<=87 ? int(lroundf(32-traveled/10)) : (angle>=40 && angle<=50) ? 26 : 90;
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
  assert(send("ARENA 0",token));
  for(int j=0;j<150 && mode==ARENA_SEARCH;++j) {
    if(j%5==0) assert(send("HEARTBEAT",token));
    advanceAt(traveled,0,-1);
    assert(!motorDemandActive());
  }
  assert(mode==MANUAL && !strcmp(navigationState,"OBJECT_NO_VALID_SONAR"));
  assert(send("RADAR SCAN",token));
  for(int j=0;j<12;++j) {
    if(j%4==0) assert(send("HEARTBEAT",token));
    advanceAt(1062,0,30,200);assert(mode==RADAR_SCAN && !motorDemandActive());
  }
  assert(plotCount>0 && radarBearing()>-60);
  nowMs+=1600;serviceControlTimeout();
  assert(mode==MANUAL && !motorDemandActive());
}
