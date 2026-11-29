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
  stopRobot();(arena?arenaSpeed:wallSpeed)=pace;lineWheels.reset();
  if(arena){assert(startArenaSearch());driveArenaWheels(140,140);}
  else{
    assert(startTournament(TournamentStart::WallTest));
    nowMs+=500; // Let the newly centered front sonar settle.
    wallFrame(0,10,80);
  }
  return wantedRight;
}
// Feed unequal wheel travel through the real MAX control paths.
static void checkMaxStraightBalance(bool wall, bool fasterLeft){
  stopRobot();nowMs+=SETTLE_MS;tape(5);
  if(wall){wallSpeed=601;assert(startTournament(TournamentStart::WallTest));}
  else{configureFullLinePower(false);startNavigation(LINE);assert(mode==LINE);}
  const float startLeft=odometry.pose.left,startRight=odometry.pose.right;
  for(int i=0;i<200;++i){
    nowMs+=10;
    if(wall){acceptReading(1,10,580);acceptReading(0,80,4640);}
    serviceNavigation();serviceMotor();
    odometry.pose.left+=motorLeft*(fasterLeft?.020f:.016f);
    odometry.pose.right+=motorRight*(fasterLeft?.016f:.020f);
  }
  const float left=odometry.pose.left-startLeft,right=odometry.pose.right-startRight;
  assert(fabsf(left-right)<15 && fminf(left,right)>790);
  assert((fasterLeft?motorRight:motorLeft)==settings.power);
  assert((fasterLeft?motorLeft:motorRight)<settings.power-35);
}
int main(){
  setup();serviceOdometry();tape(7);
  for(bool arena:{false,true}){
    const int low=straightPower(142,arena);
    const int high=straightPower(400,arena);
    assert(low>0 && high>low);
    (arena?arenaSpeed:wallSpeed)=601;
    driveArenaWheels(45,145);
    if(arena)assert(wantedRight==255 && wantedLeft>70 && wantedLeft<85);
    else assert(wantedRight>wantedLeft && wantedLeft>0);
  }
  const int cruisePwm=straightPower(351,false);
  stopRobot();assert(startTournament(TournamentStart::WallTest));nowMs+=500;
  wallFrame(0,12,80);
  assert(wantedRight==cruisePwm && wantedLeft<wantedRight);
  char claim[]="CLAIM",wall[]="WALLSPEED 480",arena[]="ARENASPEED MAX",line[]="LINESPEED 200";
  stopRobot();assert(processWirelessCommand(claim,0));
  auto token=wirelessControlToken();
  for(char* cmd:{wall,arena,line})assert(processWirelessCommand(cmd,token));
  assert(savedLinePace()==200 && savedLinePace(1)==480 && savedLinePace(2)==601);
  assert(savedWallDistanceCm()==10);
  assert(startTournament(TournamentStart::WallTest));
  char distance[]="WALLDIST 15";
  assert(processWirelessCommand(distance,token));
  assert(mode==TOURNAMENT && wallDistanceCm==15 && savedWallDistanceCm()==15);
  nowMs+=500;
  wallFrame(0,15,80);
  assert(!strcmp(navigationState,"TOURNAMENT_LEFT_WALL"));
  char status[512];lineWirelessStatus(status,sizeof(status));
  assert(strstr(status,"\"wallDistanceCm\":15"));
  char resetDistance[]="WALLDIST 10";
  assert(processWirelessCommand(resetDistance,token));
  wallFrame(0,15,80);
  assert(!strcmp(navigationState,"TOURNAMENT_STEER_LEFT"));
  assert(savedWallDistanceCm()==10);
  stopRobot();
  assert(startTournament(TournamentStart::WallTest));
  nowMs+=1000; // Allow the front sonar to settle after the earlier arena setup.
  for(int n=0;n<10;++n){odometry.pose.left+=8;odometry.pose.right+=4;wallFrame(0,7,14);}
  assert(!strcmp(navigationState,"TOURNAMENT_FRONT_TURN_RIGHT"));
  assert(motorLeft>motorRight && motorRight>0);
  wallFrame(0,10,70);wallFrame(0,10,70);
  assert(!strcmp(navigationState,"TOURNAMENT_LEFT_WALL"));
  for(int cm:{5,10,15,20}){
    stopRobot();assert(startTournament(TournamentStart::WallTest));
    for(int j=0;j<20;++j){odometry.pose.left+=5;odometry.pose.right+=5;wallFrame(0,cm,80);}
    assert(mode==TOURNAMENT && wantedRight>0 && wantedLeft>0);
    if(cm<10)assert(wantedLeft>wantedRight);
    if(cm==10)assert(wantedLeft==wantedRight);
    if(cm>10)assert(wantedLeft<wantedRight);
  }
  wallFrame(0,60,25);
  assert(!strcmp(navigationState,"TOURNAMENT_WAIT_CLEARANCE"));
  for(int i=0;i<8;++i)serviceNavigation(); // Same side sample cannot confirm an opening.
  assert(wantedLeft==0 && wantedRight==0);
  wallFrame(0,60,25);
  assert(!strcmp(navigationState,"TOURNAMENT_FRONT_TURN_RIGHT") && wantedLeft>wantedRight);
  wallFrame(0,60,80);wallFrame(0,60,80); // Opening confirmed before front closes.
  wallFrame(0,60,25);
  assert(!strcmp(navigationState,"TOURNAMENT_FRONT_TURN_LEFT"));
  for(int i=0;i<5;++i){
    odometry.pose.right+=8;
    wallFrame(0,60,25);
  }
  assert(!strcmp(navigationState,"WALL_RECOVERY_REVERSE"));
  stopRobot();assert(startTournament(TournamentStart::WallTest));nowMs+=600;
  wallFrame(0,7,8);
  assert(!strcmp(navigationState,"TOURNAMENT_FRONT_TURN_RIGHT") && wantedRight==0);
  for(int i=0;i<8;++i){
    nowMs+=140;
    acceptReading(0,-1,0);serviceNavigation();serviceMotor();
    assert(!strcmp(navigationState,"TOURNAMENT_WAIT_CLEARANCE") && !motorDemandActive());
  }
  wallFrame(0,10,70);
  assert(!strcmp(navigationState,"TOURNAMENT_LEFT_WALL"));
  nowMs+=STALE_MS;serviceNavigation();serviceMotor();
  assert(!motorDemandActive());
  stopRobot();
  serviceControlTimeout();
  if(!wirelessControlToken())assert(processWirelessCommand(claim,0));
  token=wirelessControlToken();
  char slow[]="WALLSPEED 30";
  assert(processWirelessCommand(slow,token) && wallSpeed==WALL_MIN_PACE);
  assert(startTournament(TournamentStart::WallTest));
  for(int i=0;i<12;++i){
    odometry.pose.left+=60;odometry.pose.right+=55;
    wallFrame(0,7,14);
    assert(wantedLeft>=wallRollingPwm && wantedRight>=wallRollingPwm);
  }
  wallFrame(0,7,6);
  assert(wantedLeft>=wallRollingPwm && wantedRight==0);
  stopRobot();assert(mode==MANUAL && !motorDemandActive());
  // Near the left wall with clear space ahead and a mechanically stuck
  // outside wheel. Exercise the same navigation and motor cadence as the car.
  wallSpeed=142;
  assert(startTournament(TournamentStart::WallTest));nowMs+=600;
  for(int n=0;n<50;++n){
    nowMs+=10;
    if(n%14==0){acceptReading(0,80,4640);acceptReading(1,3,174);}
    serviceNavigation();serviceMotor();
    assert(motorRight==0);
    if(n==10)assert(motorLeft>0 && motorLeft<settings.power);
    if(n>=40)assert(motorLeft==settings.power);
  }
  odometry.pose.left+=hardware::CAR.leftMmPerEdge;
  nowMs+=10;serviceNavigation();serviceMotor();
  assert(motorLeft>0 && motorLeft<settings.power && motorRight==0);
  int spins=0, backups=0;
  bool spinning=false, reversing=false;
  for(int n=0;n<480;++n){
    nowMs+=10;
    if(n%14==0){acceptReading(0,80,4640);acceptReading(1,3,174);}
    serviceNavigation();serviceMotor();
    assert(mode==TOURNAMENT && motorDemandActive());
    const bool spin=motorLeft==settings.power && motorRight==-settings.power;
    const bool reverse=motorLeft==-settings.power && motorRight==-settings.power;
    if(spin && !spinning)++spins;
    if(reverse && !reversing){assert(spins>backups);++backups;}
    spinning=spin;reversing=reverse;
  }
  assert(spins>=2 && backups>=2);
  // Release the simulated wedge. If backing, finish the distance first.
  for(int n=0;n<110;++n){
    nowMs+=10;acceptReading(0,80,4640);acceptReading(1,10,580);
    if(motorLeft<0 && motorRight<0){odometry.pose.left-=5;odometry.pose.right-=5;}
    serviceNavigation();serviceMotor();
  }
  assert(!strcmp(navigationState,"TOURNAMENT_LEFT_WALL") && motorLeft>0 && motorRight>0);
  stopRobot();
  assert(startTournament(TournamentStart::WallTest));nowMs+=600;
  for(int n=0;n<60;++n){
    nowMs+=10;
    if(n%14==0){acceptReading(0,80,4640);acceptReading(1,60,3480);}
    serviceNavigation();serviceMotor();
  }
  assert(!strcmp(navigationState,"WALL_RECOVERY_REVERSE"));
  stopRobot();
  assert(startTournament(TournamentStart::WallTest));nowMs+=600;
  for(int n=0;n<66;++n){
    nowMs+=10;
    if(n%14==0){acceptReading(0,80,4640);acceptReading(1,3,174);}
    serviceNavigation();serviceMotor();
  }
  assert(!strcmp(navigationState,"WALL_RECOVERY_SPIN_RIGHT"));
  odometry.pose.left+=hardware::CAR.leftMmPerEdge;
  nowMs+=10;serviceNavigation();serviceMotor();
  assert(wantedLeft==120 && wantedRight==-settings.power);
  odometry.pose.right-=hardware::CAR.rightMmPerEdge;
  nowMs+=10;serviceNavigation();serviceMotor();
  assert(wantedLeft==120 && wantedRight==-120);
  stopRobot();
  for(bool wall:{false,true})for(bool fasterLeft:{false,true})checkMaxStraightBalance(wall,fasterLeft);
  // For a straight-to-right pivot, only the reversing bridge waits.
  stopRobot();assert(startTournament(TournamentStart::WallTest));nowMs+=SETTLE_MS;
  requestMotor(150,150);serviceMotor();
  requestMotor(150,-150);serviceMotor();assert(motorLeft==150 && motorRight==0);
  nowMs+=SETTLE_MS;serviceMotor();assert(motorLeft==150 && motorRight==-150);
}
