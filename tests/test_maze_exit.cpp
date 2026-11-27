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

int main() {
  setup();serviceOdometry();tape(7);
  assert(send("CLAIM"));auto token=wirelessControlToken();
  assert(!send("EXITTEST 30",token+1));
  tape(5);assert(!send("EXITTEST 30",token));
  assert(mode==MANUAL && !motorDemandActive());
  tape(7);assert(send("EXITTEST 30",token));
  advanceAt(0,0,-1,500);assert(mode==EXIT_TEST && phase==ExitPhase::SEEK);
  assert(motorDemandActive());
  for (int j=0;j<5;++j) {
    assert(send("HEARTBEAT",token));
    advanceAt(5*(j+1),0,-1,500);
    assert(mode==EXIT_TEST && motorDemandActive());
  }
  advanceAt(26,4,-1,5);advanceAt(26,0,-1,5);
  assert(phase==ExitPhase::SEEK); // An isolated IR flicker is not a stripe.
  advanceAt(30,2,-1);advanceAt(32,2,-1,30);assert(phase==ExitPhase::STRIPE);
  advanceAt(35,0,-1);advanceAt(38,0,-1,30); // A short gap across one uneven stripe.
  advanceAt(40,1,-1);advanceAt(42,1,-1,30);
  assert(mode==EXIT_TEST && phase==ExitPhase::STRIPE);
  advanceAt(55,0,-1);advanceAt(57,0,-1,30);assert(phase==ExitPhase::CLEAR);
  advanceAt(80,0,-1);assert(phase==ExitPhase::CLEAR);
  advanceAt(83,0,-1);assert(phase==ExitPhase::SEARCH && !motorDemandActive());
  // At 32 cm, the centred target spans a wider physical contour than
  // the narrower distractor at 26 cm. The background is a continuous wall.
  float traveled=0;
  for(int j=0;j<500 && mode==EXIT_TEST;++j) {
    if(j%5==0) assert(send("HEARTBEAT",token));
    int angle=radarBearing();
    int cm=fabsf(tanf(angle*maze::PI_F/180)*(320-traveled))<=87 ? int(lroundf(32-traveled/10)) : (angle>=40 && angle<=50) ? 26 : 90;
    if (search.state==arena::Search::DRIVE && motorLeft>0 && motorRight>0)
      traveled+=4;
    advanceAt(83+traveled,0,cm);
  }
  char radarJson[420];radarWirelessStatus(radarJson,sizeof(radarJson));
  assert(strstr(radarJson,"\"points\":[["));
  assert(mode==MANUAL && !strcmp(navigationState,"OBJECT_REACHED"));
  assert(!motorDemandActive());
  assert(traveled>=100 && traveled<=125);
  assert(send("EXITTEST 30",token));advanceAt(410,0,3,500);
  assert(mode==MANUAL && !strcmp(navigationState,"EXIT_ENTRY_BLOCKED"));
  assert(send("EXITTEST 0",token));
  advanceAt(580,0,-1,500);advanceAt(600,2,-1);advanceAt(602,2,-1,30);advanceAt(625,0,-1);advanceAt(627,0,-1,30);
  advanceAt(995,0,-1);assert(phase==ExitPhase::SEARCH);
  for(int j=0;j<150 && mode==EXIT_TEST;++j) {
    if(j%5==0) assert(send("HEARTBEAT",token));
    advanceAt(995,0,-1);
    assert(!motorDemandActive());
  }
  assert(mode==MANUAL && !strcmp(navigationState,"OBJECT_NO_VALID_SONAR"));
  assert(send("EXITTEST 0",token));
  advanceAt(1000,2,-1);advanceAt(1002,2,-1,30);
  advanceAt(1015,0,-1);advanceAt(1017,0,-1,30);
  advanceAt(1060,4,-1);advanceAt(1062,4,-1,30);
  assert(mode==MANUAL && !strcmp(navigationState,"EXIT_SECOND_STRIPE"));
  tape(7);assert(send("EXITTEST 0",token));
  assert(send("RADAR SCAN",token));
  for(int j=0;j<12;++j) {
    if(j%4==0) assert(send("HEARTBEAT",token));
    advanceAt(1062,0,30,200);assert(mode==RADAR_SCAN && !motorDemandActive());
  }
  assert(plotCount>0 && radarBearing()>-60);
  nowMs+=1600;serviceControlTimeout();
  assert(mode==MANUAL && !motorDemandActive());
}
