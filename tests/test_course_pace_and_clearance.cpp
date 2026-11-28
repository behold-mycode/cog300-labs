#define ROBOT_EIGHT_CELL_PROFILE 1
#include "firmware_fixture.h"

static void wallFrame(int path,int left,int front){
  nowMs+=150;
  odometry.pose.path=path;
  acceptReading(1,left,left*58);
  acceptReading(0,front,front*58);
  serviceNavigation();serviceMotor();
}
static int straightPower(int pace,bool arena){
  stopRobot();configureCoursePace(pace,false);lineWheels.reset();
  if(arena){assert(startArenaSearch());driveArenaWheels(140,140);}
  else{
    assert(startTournament(true));
    wallFrame(0,14,80);
  }
  return wantedRight;
}
int main(){
  setup();serviceOdometry();tape(7);
  for(bool arena:{false,true}){
    const int low=straightPower(142,arena);
    const int high=straightPower(400,arena);
    assert(low>0 && high>low);
    configureFullLinePower(true);
    driveArenaWheels(45,145);
    assert(wantedRight==255 && wantedLeft>70 && wantedLeft<85);
  }
  for(int sideCm:{6,14}){
    stopRobot();odometry.pose.path=0;assert(startTournament(true));
    wallFrame(0,sideCm,80);wallFrame(10,60,80);
    wallFrame(10+45,60,80);
    assert(!strcmp(navigationState,"TOURNAMENT_PASS_WALL_TIP"));
    // Front and back corner radii about the axle at the start of the wrap.
    const auto& car=hardware::CAR;
    int path=55;
    while(path<300 && !strcmp(navigationState,"TOURNAMENT_PASS_WALL_TIP"))
      wallFrame(++path,60,80);
    assert(!strcmp(navigationState,"TOURNAMENT_REACQUIRE_LEFT"));
    const float ahead=path-10-car.sideSonarX;
    assert(ahead>=car.rear+24);
    assert(hypotf(ahead,sideCm*10+car.sideSonarY)>hypotf(car.front,car.halfWidth));
  }
}
