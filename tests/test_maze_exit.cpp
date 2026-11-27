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
  acceptReading(0,rangeCm,rangeCm*58);
  serviceNavigation();serviceMotor();
}

int main() {
  setup();serviceOdometry();tape(7);
  assert(send("CLAIM"));auto token=wirelessControlToken();
  assert(!send("EXITTEST 30",token+1));
  tape(5);assert(!send("EXITTEST 30",token));
  assert(mode==MANUAL && !motorDemandActive());
  tape(7);assert(send("EXITTEST 30",token));
  advanceAt(0,0,60,500);assert(mode==EXIT_TEST && phase==ExitPhase::SEEK);
  advanceAt(30,2,60);assert(phase==ExitPhase::STRIPE);
  advanceAt(55,0,60);assert(phase==ExitPhase::CLEAR);
  advanceAt(410,0,60);assert(phase==ExitPhase::SEARCH && !motorDemandActive());
  // At 32 cm, the centred target spans a wider physical contour than
  // the narrower distractor at 26 cm. The background is a continuous wall.
  float traveled=0;
  for(int j=0;j<500 && mode==EXIT_TEST;++j) {
    if(j%5==0) assert(send("HEARTBEAT",token));
    int angle=radarBearing();
    int cm=fabsf(tanf(angle*maze::PI_F/180)*(320-traveled))<=87 ? int(lroundf(32-traveled/10)) : (angle>=40 && angle<=50) ? 26 : 90;
    if (search.state==arena::Search::DRIVE && motorLeft>0 && motorRight>0)
      traveled+=4;
    advanceAt(410+traveled,0,cm);
  }
  assert(mode==MANUAL && !strcmp(navigationState,"OBJECT_REACHED"));
  assert(!motorDemandActive());
  assert(traveled>=100 && traveled<=125);
  assert(send("EXITTEST 30",token));advanceAt(410,0,3,500);
  assert(mode==MANUAL && !strcmp(navigationState,"EXIT_ENTRY_BLOCKED"));
  assert(send("EXITTEST 0",token));
  nowMs+=1600;serviceControlTimeout();
  assert(mode==MANUAL && !motorDemandActive());
}
