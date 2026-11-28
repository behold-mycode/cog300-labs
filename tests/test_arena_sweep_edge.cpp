#include "firmware_fixture.h"
#include <cassert>

static void sweep(int side,bool clipped,int widthDegrees,bool alternative=false){
  for(int j=0;j<160 && search.state==arena::Search::SCAN;++j){
    nowMs+=180;
    const int angle=radarBearing()*side;
    int cm=180;
    if(clipped ? angle>=84 : abs(angle-30)<=widthDegrees)cm=70;
    if(alternative && abs(angle+40)<=15)cm=75;
    acceptReading(0,cm,cm*58);serviceNavigation();serviceMotor();
  }
}
static void edgeCase(int side,int halfAngle,bool alternative){
  odometry.pose.heading=0;assert(startArenaSearch());
  sweep(side,true,0,alternative);
  if(alternative){assert(plotLock[2]>=300 && plotLock[0]*side<0);return;}
  assert(search.state==arena::Search::TURN_INWARD && !plotLock[1]);
  nowMs+=100;serviceNavigation();
  assert(wantedLeft*side<0 && wantedRight*side>0);
  odometry.pose.heading=side*maze::PI_F/3;nowMs+=100;serviceNavigation();
  assert(search.state==arena::Search::SCAN);
  sweep(side,false,halfAngle);
  if(halfAngle>=15){assert(plotLock[2]>=300 && plotLock[0]*side==30);}
  else assert(plotLock[1]>0 && (search.state==arena::Search::ALIGN || search.state==arena::Search::DRIVE));
}
int main(){
  setup();serviceOdometry();tape(7);
  for(int side:{-1,1}){
    edgeCase(side,15,false);edgeCase(side,3,false);edgeCase(side,3,true);
  }
  assert(startArenaSearch());sweep(1,true,0);
  odometry.pose.heading+=maze::PI_F/3;nowMs+=150;serviceNavigation();
  sweep(1,true,0);
  assert(plotLock[1]>0 && search.state==arena::Search::ALIGN);
  // Uniform wall fills the entire sweep and has no inner foreground boundary.
  assert(startArenaSearch());
  for(int j=0;j<160 && search.state==arena::Search::SCAN;++j){
    nowMs+=180;acceptReading(0,80,80*58);serviceNavigation();
  }
  assert(!plotLock[1] && search.state==arena::Search::EXPLORE);
}
