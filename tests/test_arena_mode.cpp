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
int main() {
  setup();serviceOdometry();tape(7);
  assert(send("CLAIM"));auto token=wirelessControlToken();
  assert(!send("ARENA 30",token+1));
  assert(!send("EXITTEST 25",token));
  assert(send("ARENA 30",token)); // Already inside: first action is the stationary scan.
  assert(mode==ARENA_SEARCH && search.state==arena::Search::SCAN && radarBearing()==-90);
  assert(!motorDemandActive());
  // A visible target gets the first approach even with a wider target behind.
  bool sawRight=false,sawLeft=false;
  for(int j=0;j<180 && !motorDemandActive();++j){
    if(j%5==0)assert(send("HEARTBEAT",token));
    sawRight|=radarBearing()==-90;sawLeft|=radarBearing()==90;
    advanceAt(0,0,scene(320,180,true));
  }
  assert(sawRight && sawLeft && plotLock[1] && motorLeft>0 && motorRight>0);
  assert(odometry.pose.heading==0);
  // A round building at (0, 450 mm) with 150 mm radius. Ray/circle
  // intersections are nearer at the middle than at the two shoulders.
  assert(send("ARENA",token));
  int leftShoulder=0,centreReturn=0,rightShoulder=0;
  for(int j=0;j<180 && !motorDemandActive();++j){
    if(j%5==0)assert(send("HEARTBEAT",token));
    const int angle=radarBearing();
    const float a=angle*maze::PI_F/180,side=450*sinf(a);
    const float range=fabsf(side)<150?450*cosf(a)-sqrtf(150*150-side*side):900;
    advanceAt(0,0,lroundf(range/10));
    if(plotCount){
      const auto p=plotTail[(plotNext+7)%8];
      if(p.angle==-15)leftShoulder=p.mm;
      if(p.angle==0)centreReturn=p.mm;
      if(p.angle==15)rightShoulder=p.mm;
    }
  }
  assert(centreReturn==300 && leftShoulder>centreReturn && rightShoulder==leftShoulder);
  assert(mode==ARENA_SEARCH && motorLeft>0 && motorRight>0);
  // A long run of distant echoes on the left ends in missing returns.
  // A similar interior patch can also be bounded by sensor dropouts.
  // Neither should outrank the narrower foreground building on the right.
  for(bool clipped : {false,true}){
    assert(send("ARENA",token));
    for(int j=0;j<400 && !plotLock[1];++j){
      if(j%5==0)assert(send("HEARTBEAT",token));
      const int a=radarBearing();
      int cm=-1;
      if(a>=32 && (clipped || a<=78))cm=92;
      if(a>=-34 && a<=-14)cm=34;
      if(a>=-40 && a<=-8 && cm<0)cm=120;
      advanceAt(0,0,cm);
    }
    assert(plotLock[1]==340 && plotLock[0]==-24);
  }
  // Weak or missing returns outside the round face are common at its sides.
  assert(send("ARENA",token));
  for(int j=0;j<400 && !plotLock[1];++j){
    if(j%5==0)assert(send("HEARTBEAT",token));
    const float angle=radarBearing()*maze::PI_F/180,offset=450*sinf(angle);
    const int cm=fabsf(offset)<150?
      lroundf((450*cosf(angle)-sqrtf(150*150-offset*offset))/10):-1;
    advanceAt(0,0,cm);
  }
  assert(plotLock[1]==300 && plotLock[0]==0);
  // A uniform or failed second sweep must commit, even if a wheel stalls
  // or the forward echo disappears. Include 2 seconds with frozen encoders.
  for(int cm : {90,-1}){
    assert(send("ARENA",token));
    for(int j=0;j<200 && search.state==arena::Search::SCAN;++j){
      if(j%5==0)assert(send("HEARTBEAT",token));
      advanceAt(0,0,cm);
    }
    assert(search.state==arena::Search::EXPLORE);
    for(int path=5;path<=250;path+=5)advanceAt(path,0,cm,20);
    assert(search.state==arena::Search::SCAN);
    for(int j=0;j<200 && search.state==arena::Search::SCAN;++j){
      if(j%5==0)assert(send("HEARTBEAT",token));
      advanceAt(250,0,cm);
    }
    assert(search.state==arena::Search::DRIVE);
    auto finalSweep=plotSweep;
    for(int j=0;j<70;++j){
      if(j%5==0)assert(send("HEARTBEAT",token));
      advanceAt(j<20?250:250+5*(j-20),0,j%2?-1:4);
      assert(search.state==arena::Search::DRIVE && plotSweep==finalSweep);
    }
    assert(wantedLeft>0 && wantedRight>0);
  }
  assert(send("RADAR SCAN",token));
  assert(radarBearing()==-90);
  for(int j=0;j<12;++j) {
    if(j%4==0) assert(send("HEARTBEAT",token));
    advanceAt(1062,0,30,200);assert(mode==RADAR_SCAN && !motorDemandActive());
  }
  assert(plotCount>0 && radarBearing()>-90 && (radarBearing()+90)%3==0);
  nowMs+=10001;serviceControlTimeout();
  assert(mode==RADAR_SCAN && !motorDemandActive());
}
