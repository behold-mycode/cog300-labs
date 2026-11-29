#define ROBOT_EIGHT_CELL_PROFILE 1
#include "firmware_fixture.h"
#include <cstring>
#include "../Robot/WirelessHttp.h"

static bool postDriveButton(const char* text){
  wireless::Request request;
  char packet[200],cmd[96];
  snprintf(packet,sizeof(packet),"POST /command HTTP/1.1\r\nX-Robot-Control: 1\r\nX-Robot-Token: %lu\r\nContent-Length: %zu\r\n\r\n%s",
           (unsigned long)wirelessControlToken(),strlen(text),text);
  for(const char* p=packet;*p;++p)request.feed(*p);
  return request.command(cmd) && processWirelessCommand(cmd,request.token());
}

static bool backing=false;
static void serviceAt(float path,int tapeMask,int headCm,int sideCm){
  nowMs+=160;char heartbeat[]="HEARTBEAT";assert(processWirelessCommand(heartbeat,wirelessControlToken()));
  if(!backing){
    odometry.pose.left=path-odometry.pose.heading*65;
    odometry.pose.right=path+odometry.pose.heading*65;
  }
  odometry.pose.path=odometry.pose.x=path;tape(tapeMask^7);
  acceptReading(0,headCm,headCm*58);acceptReading(1,sideCm,sideCm*58);
  serviceNavigation();serviceMotor();
}
static void checkWall(bool left,bool fromWall=false){
  stopRobot();applyCourseProfile(left);tape(5);
  char start[32];strcpy(start,fromWall?"TOURNAMENT WALL":left?"TOURNAMENT LEFT":"TOURNAMENT");
  assert(postDriveButton(start));
  assert(mode==TOURNAMENT && lineFollower.config.cruiseSpeed==(left?170:142) &&
         lineFollower.config.correctionSpeed==(left?114:95) &&
         lineFollower.config.captureSpeed==(left?95:79));
  if(fromWall){
    assert(!tournament.isWallTest() && !strcmp(runName(),"TOURNAMENT_WALL"));
  }else{
    serviceAt(0,2,80,20);
    for(int n=0;n<12;++n)serviceNavigation();
    assert(tournament.stage==Tournament::LINE_STAGE);
    if(left){
      serviceAt(10,2,80,-1);
      nowMs+=200; // Let the forward head finish centering after the arena run.
      serviceAt(20,2,22,20);
    }else serviceAt(20,2,80,20);
  }
  assert(tournament.stage==Tournament::WALL_STAGE);
  float path=20;
  for(int n=0;n<10;++n)serviceAt(path+=4,2,radarBearing()==90?19:60,12);
  assert(tournament.stage==Tournament::WALL_STAGE);
  serviceAt(path+=75,0,60,12);serviceAt(path+=4,7,60,12);
  assert(tournament.stage==Tournament::WALL_STAGE && radarBearing()==0);
  bool arc=false;
  for(int n=0;n<280 && odometry.pose.heading<5.6f;++n){
    serviceAt(path+=5,0,80,65);
    if(!strcmp(navigationState,"TOURNAMENT_STEER_LEFT")){
      arc=true;odometry.pose.heading+=.11f;
    }
  }
  assert(arc && odometry.pose.heading>5.24f);
  for(int n=0;n<12;++n)serviceAt(path+=4,0,radarBearing()==90?19:60,12);
  if(left){
    serviceAt(path+=2,0,13,12);
    assert(!strcmp(navigationState,"TOURNAMENT_FRONT_TURN_RIGHT"));
    serviceAt(path+=2,0,17,12);
    assert(!strcmp(navigationState,"TOURNAMENT_FRONT_TURN_RIGHT"));
    serviceAt(path+=2,0,60,12);
    serviceAt(path+=2,0,13,12);
    assert(!strcmp(navigationState,"TOURNAMENT_FRONT_TURN_RIGHT"));
  }
  serviceAt(path+=3,1,70,12);
  assert(tournament.stage==Tournament::WALL_STAGE && radarBearing()==0);
  nowMs+=300;
  const int front=left?-1:70;
  const int side=fromWall?3:12;
  if(fromWall){
    for(int j=0;j<12 && strcmp(navigationState,"WALL_RECOVERY_REVERSE");++j)
      serviceAt(path,0,front,side);
    assert(!strcmp(navigationState,"WALL_RECOVERY_REVERSE"));
  }else if(left){
    serviceAt(path,0,front,side);
    assert(!strcmp(navigationState,"TOURNAMENT_WAIT_CLEARANCE"));
  }
  serviceAt(path+=4,1,front,side);
  assert(tournament.stage==Tournament::WALL_STAGE);
  const float firstContact=path;
  serviceAt(path+=4,4,front,side);
  assert(tournament.stage==Tournament::ENTRY);
  assert(wantedLeft==settings.power && wantedRight==settings.power);
  serviceAt(path+=14,7,70,12);serviceAt(path+=10,0,70,12);
  assert(tournament.stage==Tournament::ENTRY_TURN && wantedLeft>0 && wantedRight>0);
  if(!fromWall)assert(wantedRight>wantedLeft);
  odometry.pose.heading+=maze::PI_F/9;
  serviceAt(path,0,70,12);
  assert(tournament.stage==Tournament::INSIDE);
  serviceAt(path+=5,1,15,12);
  assert(mode==TOURNAMENT && wantedLeft>0 && wantedRight>0);
  serviceAt(firstContact+150,0,15,12);
  assert(motorLeft==settings.power && motorRight==settings.power);
  serviceAt(firstContact+199,0,15,12);assert(mode==TOURNAMENT);
  serviceAt(firstContact+200,0,40,12);
  assert(mode==ARENA_SEARCH && search.state==arena::Search::SCAN);
}
static void scanScene(float path,bool wide){
  for(int j=0;j<240 && search.state==arena::Search::SCAN;++j){
    int a=radarBearing();
    // Distractors flank the centre. The central face is approximately
    // 350 mm across when wide, 125 mm otherwise.
    int range=abs(a)<=(wide?12:4)?80:abs(abs(a)-38)<=5?65:180;
    serviceAt(path,0,range,90);
  }
}
static void checkTargetRange(){
  int16_t mm[arena::Search::count];
  for(auto& r:mm)r=4000;
  for(int i=8;i<=18;++i)mm[i]=3400;
  assert(arena::Search::choose(mm).rank==0);
  for(int range:{800,1499,1500,1501,2600,3000}){
    for(int i=35;i<=39;++i)mm[i]=range;
    const auto candidate=arena::Search::choose(mm);
    if(range>1500)assert(candidate.rank==0);
    else {
      assert(candidate.rank==3 && candidate.range==range);
      assert(candidate.first==35 && candidate.last==39);
    }
  }
}
int main(){
  checkTargetRange();
  setup();serviceOdometry();
  assert(rightPulse==900 && centrePulse==1500 && leftPulse==2000);
  char claim[]="CLAIM";
  assert(processWirelessCommand(claim,0));
  assert(postDriveButton("STRAIGHTTEST"));
  serviceMotor();assert(motorLeft==settings.power && motorRight==settings.power);
  nowMs+=1001;serviceMotor();assert(!motorDemandActive());
  for(bool left:{false,true}){
    char wallOnly[16];strcpy(wallOnly,left?"WALLTEST LEFT":"WALLTEST");
    assert(processWirelessCommand(wallOnly,wirelessControlToken()));
    assert(tournament.stage==Tournament::WALL_STAGE);
    serviceAt(100,0,70,12);serviceAt(200,0,70,12);serviceAt(210,1,70,12);
    assert(mode==TOURNAMENT && tournament.stage==Tournament::WALL_STAGE);
    stopRobot();
    odometry.pose.path=0;
  }
  assert(startTournament(TournamentStart::WallTest));
  auto sideEcho=[](int cm,unsigned width){
    nowMs+=160;
    char heartbeat[]="HEARTBEAT";
    assert(processWirelessCommand(heartbeat,wirelessControlToken()));
    odometry.pose.left+=5;odometry.pose.right+=5;
    acceptReading(0,70,4060);
    acceptReading(1,cm,width);
    serviceNavigation();serviceMotor();
  };
  sideEcho(3,174);
  assert(motorLeft>0 && motorRight==0);
  for(int i=0;i<5;++i){
    sideEcho(-1,0);
    if(i<4)assert(motorLeft==0 && motorRight==0);
    else assert(!strcmp(navigationState,"WALL_RECOVERY_SPIN_RIGHT"));
  }
  sideEcho(45,2610);
  sideEcho(45,2610);
  sideEcho(45,2610); // Allow the reversing right bridge to resume forward drive.
  assert(motorRight>motorLeft);
  sideEcho(-1,0);
  assert(!strcmp(navigationState,"TOURNAMENT_LEFT_WALL"));
  sideEcho(-1,80); // Completed echo below the measurable range.
  assert(!strcmp(navigationState,"TOURNAMENT_STEER_RIGHT"));
  stopRobot();
  checkWall(false);odometry.pose.heading=0;checkWall(true);odometry.pose.heading=0;checkWall(false,true);
  char arenaOnly[]="TOURNAMENT ARENA";
  assert(processWirelessCommand(arenaOnly,wirelessControlToken()));
  const float start=(odometry.pose.left+odometry.pose.right)*.5f;
  assert(radarBearing()==-90);
  serviceAt(start,0,17,90);assert(mode==TOURNAMENT && wantedLeft>0 && wantedRight>wantedLeft);
  odometry.pose.heading+=maze::PI_F/9;
  for(int j=1;j<=10;++j)serviceAt(start+j*10,0,70,90);
  assert(radarBearing()==-90 && wantedLeft>0 && wantedRight>0);
  serviceAt(start+110,0,17,90);assert(wantedLeft>0 && wantedRight>0);
  serviceAt(start+199,1,17,90);assert(mode==TOURNAMENT);
  serviceAt(start+200,0,100,90);assert(mode==ARENA_SEARCH);
  // An edge interrupts even the first sweep and starts boundary recovery.
  serviceAt(1300,4,60,90);assert(search.state==arena::Search::EDGE_BRAKE);
  serviceAt(1300,4,60,90);serviceAt(1300,4,60,90);
  backing=true;odometry.pose.left-=120;odometry.pose.right-=120;
  serviceAt(1420,0,60,90);assert(search.state==arena::Search::TURN_INWARD);
  odometry.pose.heading-=2.7f;serviceAt(1420,0,60,90);
  assert(mode==ARENA_SEARCH && search.state==arena::Search::SCAN && !motorDemandActive());
  // One sweep with an 80 cm foreground object must commit immediately.
  backing=false;odometry.pose.heading=0;serviceAt(0,0,80,90);
  scanScene(0,true);
  assert(search.state==arena::Search::DRIVE && plotLock[1]>0 && plotLock[1]<1000);
  assert(selectedRank==3 && completedRanges[selectedFirst]==800 && completedRanges[selectedLast]==800);
  const unsigned selectedSweep=completedSweep;
  for(int path=5;path<=800;path+=5){
    serviceAt(path,0,path==700?10:50,90);
    assert(search.state==arena::Search::DRIVE && wantedLeft>0 && wantedRight>0);
  }
  char radar[1024];radarWirelessStatus(radar,sizeof(radar));
  assert(completedSweep==selectedSweep && strstr(radar,"\"last\":{") && strstr(radar,"\"bench\":false,\"rank\":3"));
  serviceAt(805,0,10,90);assert(search.state==arena::Search::ALIGN);
  odometry.pose.heading-=maze::PI_F/4;
  serviceAt(805,0,70,90);assert(search.state==arena::Search::DRIVE);
  serviceAt(810,4,20,90);assert(search.state==arena::Search::EDGE_BRAKE);
  assert(startArenaSearch());
  for(int n=0;n<240 && search.state==arena::Search::SCAN;++n)serviceAt(0,0,150,90);
  assert(search.state==arena::Search::DRIVE && !plotLock[1]);
  serviceAt(5,0,150,90);assert(wantedLeft>0 && wantedRight>0);
  assert(completedSweep && selectedRank==0);
  for(int side:{-1,1}){
    assert(startArenaSearch());
    bool sawFarLeft=false;
    for(int j=0;j<240 && search.state==arena::Search::SCAN;++j){
      const int a=radarBearing();
      sawFarLeft|=a==90;
      serviceAt(5,0,abs(a-side*48)<=15?85:abs(a+side*50)<=6?70:abs(a)<=6?65:230,90);
    }
    assert(sawFarLeft && selectedGroups==3 && search.state==arena::Search::ALIGN && plotLock[0]==side*48);
    serviceAt(5,0,70,90);
    assert(wantedLeft>0 && wantedRight>0 && side*(wantedRight-wantedLeft)>0);
  }
  // Force a clipped near face on each servo limit, then expose it from
  // a second heading. The other face is fully measured on the first sweep.
  for(int side:{-1,1}){
    odometry.pose.heading=0;
    assert(startArenaSearch());
    for(int n=0;n<240 && search.state==arena::Search::SCAN;++n){
      const int a=radarBearing()*side;
      serviceAt(5,0,a>=78?80:abs(a)<=6?65:abs(a+45)<=6?70:220,90);
    }
    assert(search.state==arena::Search::EXTEND_VIEW);
    serviceAt(5,0,220,90);
    assert(side*(wantedRight-wantedLeft)>0);
    odometry.pose.heading=side*30*arena::Search::rad;
    serviceAt(5,0,220,90);
    assert(search.state==arena::Search::SCAN && abs(radarBearing())<75);
    for(int n=0;n<100 && search.state==arena::Search::SCAN;++n){
      const int a=radarBearing()*side;
      serviceAt(5,0,a>=45 && a<=75?80:220,90);
    }
    assert(selectedGroups==3 && selectedRank==3 && plotLock[0]==side*60);
    assert(search.state==arena::Search::ALIGN);
  }
  // End the entry at 200 mm even if wheel slip prevents reaching 20 degrees.
  assert(startTournament(TournamentStart::Arena));
  const float entryStart=(odometry.pose.left+odometry.pose.right)*.5f;
  serviceAt(entryStart+199,0,70,90);assert(tournament.stage==Tournament::ENTRY_TURN);
  serviceAt(entryStart+200,0,70,90);assert(mode==ARENA_SEARCH && search.state==arena::Search::SCAN);
  assert(radarStartBench());
  for(int j=0;j<250 && !completedSweep;++j){
    const int cm=abs(radarBearing())<=12?80:220;
    serviceAt(5,0,cm,90);
  }
  assert(completedBench && selectedRank==3 && plotLock[1]==800 && !motorDemandActive());
  stopRobot();assert(mode==MANUAL && !motorDemandActive());
}
