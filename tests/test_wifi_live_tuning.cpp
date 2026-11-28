#define ARDUINO_UNOR4_WIFI
#include "firmware_fixture.h"
static bool wifi(const char*s,uint32_t token=0){char b[96];strcpy(b,s);return processWirelessCommand(b,token);}
int main(){
 setup();lineTapeLevel=0;tick(10);tape(5);
 assert(wifi("CLAIM"));auto token=wirelessControlToken();
 assert(wifi("MODE LINE",token));serviceNavigation();serviceMotor();
 assert(mode==LINE&&motorDemandActive());
 assert(wifi("LINESPEED 300 250 250 125",token));
 assert(mode==LINE&&motorDemandActive()&&wirelessControlToken()==token);
 assert(lineFollower.config.cruiseSpeed==300);
 assert(!wifi("LINESPEED 400 250 250 125",token+1));
 assert(lineFollower.config.cruiseSpeed==300&&mode==LINE);
 assert(wifi("LINESPEED 300 250 450 0",token));
 assert(mode==LINE && lineFollower.config.captureSpeed==0);
 // Status exposes the estimated pose while moving, without resetting motion.
 odometry.pose.x=123.5f;odometry.pose.y=-45.5f;odometry.pose.heading=.5f;
 status(true,token);
 assert(std::string(statusBody).find("\"pose\":[123.5,-45.5,0.5000]")!=std::string::npos);
 assert(std::string(statusBody).find("\"poseReady\":true")!=std::string::npos);
 // Motor calibration still stops; a speed change while stopped never starts.
 assert(wifi("LINECFG 240 0",token));assert(mode==MANUAL&&!motorDemandActive());
 assert(wifi("LINESPEED 250 250 250 125",token));assert(mode==MANUAL);
 assert(wifi("MODE LINE",token));nowMs+=10001;serviceControlTimeout();
 assert(mode==LINE && !wirelessControlToken());
 assert(!wifi("LINESPEED 300 250 250 125",token));
 // Both presets restore the course calibration, including after custom tuning.
 assert(wifi("CLAIM"));token=wirelessControlToken();
 assert(wifi("LINECFG 220 40",token));
 assert(wifi("LINEMOTOR 350 150 2 3 99",token));
 assert(!wifi("PROFILE FASTER",token+1));
 assert(wifi("MODE LINE",token));
 assert(wifi("STOP"));assert(wifi("CLAIM"));token=wirelessControlToken();
 assert(wifi("PROFILE FASTER",token));
 assert(mode==MANUAL && !motorDemandActive() && wirelessControlToken()==token);
 assert(lineFollower.config.cruiseSpeed==170 && lineFollower.config.turnSpeed==158);
 assert(lineFollower.config.correctionSpeed==114 && lineFollower.config.captureSpeed==95);
 assert(lineWheels.cruise==98 && lineWheels.minimum==0 && lineWheels.startPower==61);
 assert(lineWheels.referenceSpeed==200 && lineWheels.feedForwardOffset==18.82f);
 assert(lineWheels.kp==.2353f && lineWheels.ki==.5647f);
 assert(wifi("PROFILE COURSE",token) && lineFollower.config.cruiseSpeed==142);
 assert(wifi("MODE LINE",token));
 assert(wifi("LINESPEED 200",token) && mode==LINE);
 assert(lineFollower.config.cruiseSpeed==200 && lineFollower.config.turnSpeed==186);
 assert(lineFollower.config.correctionSpeed==134 && lineFollower.config.captureSpeed==111);
 line::Input input{};
 input.tape=6;
 auto bend=lineFollower.step(input);
 assert(bend.left==111 && bend.right==134);
 input.tape=4;
 auto corner=lineFollower.step(input);
 assert(corner.left==0 && corner.right==134);
 input.tape=0;
 auto recovery=lineFollower.step(input);
 assert(recovery.left==0 && recovery.right==186);
 tape(7); // All three floor sensors currently see bare floor.
 assert(wifi("TOURNAMENT LEFT",token) && mode==TOURNAMENT);
 assert(wifi("LINESPEED MAX",token));
 tape(5);serviceNavigation();assert(wantedLeft==255 && wantedRight==255);
 tape(1);serviceNavigation();assert(wantedLeft>0 && wantedLeft<255 && wantedRight==255);
 tape(3);serviceNavigation();assert(wantedLeft==0 && wantedRight==255);
 assert(wifi("LINESPEED 142",token) && mode==TOURNAMENT && !fullLinePower);
 tape(5);serviceNavigation();serviceMotor();
 nowMs+=10;serviceNavigation();serviceMotor();
 nowMs+=260;serviceNavigation();serviceMotor();
 assert(motorLeft==settings.power && motorRight==settings.power);
 odometry.pose.left+=10;odometry.pose.right+=10;nowMs+=20;serviceNavigation();serviceMotor();
 assert(motorLeft<settings.power && motorRight<settings.power);
 for(int n=0;n<20 && mode==TOURNAMENT;++n){
   nowMs+=100;odometry.pose.right+=5;
   assert(wifi("HEARTBEAT",token));serviceNavigation();serviceMotor();
 }
 assert(mode==TOURNAMENT && stalledWheels==1 && motorDemandActive());
 assert(savedLinePace()==142);
 assert(wifi("RELEASE",token));
 // Changing odometry scale resets its coordinate origin, so a viewer must
 // receive a new epoch rather than draw a line back to zero.
 command("HELLO");auto epoch=odometryEpoch;
 command("ODOM 5 5 130");assert(lastCommandOk);
 assert(odometryEpoch!=epoch);serviceOdometry();
 assert(odometry.pose.x==0&&odometry.pose.y==0);
 epoch=odometryEpoch;resetOdometry();assert(odometryEpoch!=epoch);
}
