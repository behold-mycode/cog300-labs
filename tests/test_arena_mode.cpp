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
    if (search.state==arena::Search::DRIVE && motorLeft>0 && motorRight>0)
      traveled+=4;
    advanceAt(traveled,0,cm);
  }
  char radarJson[420];radarWirelessStatus(radarJson,sizeof(radarJson));
  assert(strstr(radarJson,"\"points\":[["));
  assert(mode==MANUAL && !strcmp(navigationState,"OBJECT_REACHED"));
  assert(!motorDemandActive());
  assert(traveled>=100 && traveled<=125);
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
