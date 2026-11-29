#include "Robot.h"
#include <math.h>
#include "LineWheelControl.h"
#include "Tournament.h"
static Tournament tournament;
bool scanningArenaEntry(){
  return mode==TOURNAMENT && (tournament.stage==Tournament::ENTRY_TURN || tournament.stage==Tournament::INSIDE);
}
static bool batteryLinePending=false;
static uint32_t batteryLineArmedAt=0;
static line::Follower lineFollower;
static line::WheelControl lineWheels;
static line::Input lineInput(){
  line::Input i{millis(),odometry.pose,lineMask()};
  i.appliedLeft=motorLeft;i.appliedRight=motorRight;lineWheels.observe(i);return i;
}

// At the power ceiling the slower wheel has no upward PWM headroom.
static bool balancingStraight=false;
static float straightStartDifference=0, straightTrim=0;
static uint32_t balanceAt=0;
static void balanceStraightPower(wall::Powers &pwm, const line::Input &input, bool straight){
  if(!straight || !encodersEnabled() || !odometry.configured || !odometry.sampled){
    balancingStraight=false;
    return;
  }
  const float difference=input.pose.left-input.pose.right;
  if(!balancingStraight){
    straightStartDifference=difference;
    straightTrim=0;
    balanceAt=input.now;
  }
  balancingStraight=true;
  const float lead=difference-straightStartDifference;
  // Wheel travel corrects accumulated drift. Speed difference damps overshoot.
  const float limit=settings.power*.5f;
  const float dt=fminf((uint32_t)(input.now-balanceAt)*.001f,.05f);
  balanceAt=input.now;
  straightTrim=wall::limit(straightTrim+2.f*lead*dt,-limit,limit);
  const float trim=wall::limit(straightTrim+2.f*lead+.20f*(input.leftSpeed-input.rightSpeed),-limit,limit);
  if(trim>0)pwm.left=int(fmaxf(0,pwm.left-lroundf(trim)));
  else pwm.right=int(fmaxf(0,pwm.right+lroundf(trim)));
}

static bool fullLinePower=false;
static unsigned stalledWheels=0;
Mode mode=MANUAL;
NavigationConfig navigationConfig;
maze::Explorer explorer;
static object::Search objectSearch;
const char* navigationState="STOPPED";
static maze::ProgressGuard progress;
static bool wallTurning=false;
static maze::Motion wallMotion;
static void drive(maze::Drive d) { requestMotor(d.left*settings.power,d.right*settings.power); }
static void hold(const char* reason) { stopMotor();navigationState=reason; }
static bool feedbackReady() { return encodersEnabled()&&odometry.configured&&odometry.sampled; }
const char* modeName() {
  switch(mode) {
    case TOURNAMENT:return "TOURNAMENT";case RADAR_SCAN:return "RADAR_SCAN";
    case ARENA_SEARCH:return "ARENA_SEARCH";case CALIBRATE:return "CALIBRATE";case OBJECT:return "OBJECT";case RACE:return "RACE";case WALL_MAZE:return "WALL_MAZE";case FOLLOW:return "FOLLOW";case WALL:return "WALL";case LINE:return "LINE";
    case MAZE:return "MAZE";case STOP_ON_TAPE:return "STOP_ON_TAPE";case STOP_AT_END:return "STOP_AT_END";
    default:return "MANUAL";
  }
}
void cancelNavigation() {
  balancingStraight=false;
  if(mode==TOURNAMENT)radarAim(0);
  if(mode==ARENA_SEARCH||mode==RADAR_SCAN)cancelArenaSearch();
  batteryLinePending=false;lineFollower.stop();lineWheels.reset();cancelAutomaticSetup();raceNavigator.stop();objectSearch.stop();standaloneActive=false;explorer.pause();pauseWall();mode=MANUAL;progress.reset();wallMotion.cancel();wallTurning=false;
  navigationState="STOPPED";
}
const char* runName(){
  if(mode==TOURNAMENT){
    if(tournament.isWallTest())return "WALL_TEST";
    if(tournament.stage==Tournament::LINE_STAGE)return "TOURNAMENT_LINE";
    if(tournament.stage==Tournament::WALL_STAGE)return "TOURNAMENT_WALL";
    return "TOURNAMENT_ARENA_ENTRY";
  }
  return modeName();
}
char lastRunExit[140]="Board startup";
void stopRobot(const char* cause) {
  if(mode!=MANUAL){
    snprintf(lastRunExit,sizeof(lastRunExit),"%s from %s / %s at %lus",
             cause,runName(),navigationState,(unsigned long)(millis()/1000));
  }
  cancelNavigation();stopMotor();
}
bool wallFollowingActive(){return mode==TOURNAMENT && tournament.stage==Tournament::WALL_STAGE;}
bool startTournament(TournamentStart start) {
  if(lineTapeLevel<0)lineTapeLevel=0; // Installed IR modules read LOW on tape.
  stalledWheels=0;
  const bool previous=lineFollower.config.allowOffTapeStart;
  lineFollower.config.allowOffTapeStart=true;
  stopRobot();
  wallNavigator.invalidate();
  if(start==TournamentStart::Line)lineFollower.begin(lineInput());
  lineFollower.config.allowOffTapeStart=previous;
  radarEnable();
  if(!radarReady()){stopRobot();navigationState="TOURNAMENT_SERVO_REQUIRED";return false;}
  tournament.begin(start);mode=TOURNAMENT;
  switch(start){
    case TournamentStart::Line: navigationState="TOURNAMENT_LINE";break;
    case TournamentStart::Wall: navigationState="TOURNAMENT_WALL_ENTRY";break;
    case TournamentStart::WallTest: navigationState="WALL_TEST_STARTED";break;
    case TournamentStart::Arena: navigationState="TOURNAMENT_ARENA_ENTRY_LEFT";break;
  }
  return true;
}
void startNavigation(Mode selected) {
  stopRobot();
  if(selected!=WALL_MAZE&&selected!=RACE&&selected!=MANUAL)wallNavigator.invalidate();
  if(selected==CALIBRATE){
    if(beginAutomaticSetup(CALIBRATE))mode=CALIBRATE;
    return;
  }
  if(selected==OBJECT){
    if(lineTapeLevel<0||!prepareWallCalibration(false)){
      navigationState="CALIBRATE_WHEELS_FIRST";
      return;
    }
    resetWallFeedback();objectSearch.begin(motionInput());
  }
  if(selected==LINE||selected==STOP_AT_END||selected==STOP_ON_TAPE){
    if(lineTapeLevel<0){navigationState="LINE_NOT_CALIBRATED";return;}
    if(!feedbackReady()){navigationState="ENCODERS_REQUIRED";return;}
    if(selected!=STOP_ON_TAPE&&!lineFollower.begin(lineInput())){
      navigationState=lineFollower.reason;return;
    }
  }
  if(selected==RACE){if(!startRace())return;}
  else if(selected==WALL_MAZE){if(!startWall())return;}
  else if(selected==MAZE) {
    if(wallNavigator.ownsGraph){navigationState="RESET_WALL_MAP_FIRST";return;}
    if(!feedbackReady()) { navigationState="ENCODERS_REQUIRED";return; }
    if(lineTapeLevel<0) { navigationState="LINE_NOT_CALIBRATED";return; }
    if(!explorer.geometry.valid()) { navigationState="GEOMETRY_REQUIRED";return; }
    if(!explorer.graph.nodeCount && lineMask()!=2) { navigationState="START_ON_CENTRE_TAPE";return; }
    if(!explorer.begin(odometry.pose)) { navigationState=explorer.reason;return; }
  } else if(selected!=MANUAL) explorer.invalidate();
  mode=selected;navigationState="WAITING_FOR_SENSOR";
  if(ROBOT_LINE_ONLY&&selected==LINE){
    standaloneActive=true;controlSession=false;controlExpired=false;
    lineFollower.config.allowOffTapeStart=true;
  }
}
// Obstacle observation constrains all autonomous commands. No competing controller
// can subtract this stop. A hold does not mark a graph edge explored or a goal found.
static bool frontClear(bool turning) {
  SensorReading front=sensorReading(0);
  if(turning && explorer.geometry.valid()) {
    SensorReading right=sensorReading(1);
    if(right.status!=RANGE_VALID && right.status!=RANGE_NO_RETURN) { hold("RIGHT_INVALID");return false; }
    if(right.status==RANGE_VALID && right.cm<=explorer.geometry.turnClearance/10.0f) { hold("RIGHT_BLOCKED");return false; }
  }
  if(front.status==RANGE_NO_RETURN) return true;
  if(front.status!=RANGE_VALID||front.cm<0) { hold("FRONT_INVALID");return false; }
  float required=navigationConfig.frontStopCm;
  if(turning && explorer.geometry.valid()) required=explorer.geometry.turnClearance/10.0f;
  if(front.cm<=required) { hold("FRONT_BLOCKED");return false; }
  return true;
}
static void followWall() {
  SensorReading right=sensorReading(1),front=sensorReading(0);
  if(!wallTurning && front.status==RANGE_VALID && front.cm<=navigationConfig.frontStopCm) {
    if(!feedbackReady()||!explorer.geometry.valid()) { hold("ENCODERS_REQUIRED_FOR_TURN");return; }
    // Rotate only until the front clears. A measured half-turn is a failure
    // bound, not an assumed corner angle or a successful movement target.
    wallMotion.turn(maze::PI_F,odometry.pose);wallTurning=true;
  }
  if(wallTurning) {
    if(!frontClear(true)) return;
    if(front.status==RANGE_VALID && front.cm>navigationConfig.frontStopCm+navigationConfig.wallBandCm) {
      wallMotion.cancel();wallTurning=false;hold("WALL_FRONT_CLEARED");return;
    }
    maze::Drive d=wallMotion.step(odometry.pose,explorer.geometry.distanceTolerance,explorer.geometry.angleTolerance);
    if(wallMotion.done) { stopRobot();navigationState="WALL_TURN_UNRESOLVED";return; }
    drive(d);navigationState="WALL_MEASURED_LEFT";return;
  }
  // Losing the side wall is not evidence that it is safe to turn right.
  if(right.status!=RANGE_VALID||right.cm<0) { hold("WALL_LOST");return; }
  if(!frontClear(false)) return;
  float error=right.cm-settings.wallCm;
  if(error>navigationConfig.wallBandCm) { drive({1,0});navigationState="WALL_RIGHT"; }
  else if(error<-navigationConfig.wallBandCm) { drive({0,1});navigationState="WALL_LEFT"; }
  else { drive({1,1});navigationState="WALL_TRACKING"; }
}
void serviceNavigation() {
  if(mode==MANUAL) return;
  if(automaticSetupActive()){serviceAutomaticSetup();return;}
  if((mode==MAZE||mode==WALL_MAZE||mode==RACE||mode==LINE||mode==OBJECT||mode==STOP_AT_END||mode==STOP_ON_TAPE) && !feedbackReady()) { hold("ENCODERS_REQUIRED");return; }
  if(feedbackReady() && !progress.check(odometry.pose,
      {(int8_t)(motorLeft>0?1:motorLeft<0?-1:0),(int8_t)(motorRight>0?1:motorRight<0?-1:0)},
      millis(),navigationConfig.stallMs)) {
    stalledWheels=(progress.leftQuietMs(millis())>=navigationConfig.stallMs?1:0) |
                  (progress.rightQuietMs(millis())>=navigationConfig.stallMs?2:0);

    if(mode!=TOURNAMENT && mode!=LINE && mode!=ARENA_SEARCH){
      if(mode==WALL_MAZE)wallNavigator.fail("ENCODER_STALL");else explorer.fail("ENCODER_STALL");
      stopRobot();navigationState="ENCODER_STALL";return;
    }
  }
  else stalledWheels=0;
  if(mode==RADAR_SCAN){serviceBench();return;}
  if(mode==ARENA_SEARCH){serviceArenaSearch();return;}
  if(mode==OBJECT){
    driveVelocity(objectSearch.step(wallNavigator.config,motionInput(),lineMask()));navigationState=objectSearch.reason;
    if(objectSearch.state==object::Search::FAULT||objectSearch.state==object::Search::DONE||objectSearch.state==object::Search::BOUNDARY){
      const char*why=objectSearch.reason;stopRobot();navigationState=why;
    }
    return;
  }
  if(mode==STOP_ON_TAPE){
    if(lineMask()){stopRobot();navigationState="TAPE_REACHED";}
    else {requestMotor(settings.power,settings.power);navigationState="SEEKING_TAPE";}
    return;
  }
  if(mode==TOURNAMENT){
    if(tournament.stage!=Tournament::LINE_STAGE){
      if(tournament.wallStep(progress.leftQuietMs(millis()), progress.rightQuietMs(millis())))startArenaSearch();
      return;
    }
    if(tournament.atWall()){balancingStraight=false;navigationState="TOURNAMENT_WALL_ENTRY";return;}
  }
  if(mode==LINE||mode==TOURNAMENT||mode==STOP_AT_END){
    if(mode==STOP_AT_END&&!lineMask()){stopRobot();navigationState="TAPE_ENDED";return;}
    auto input=lineInput();
    const auto targets=lineFollower.step(input);
    auto power=lineWheels.step(targets,input,settings.power);
    if(fullLinePower){
      const float fastest=fmaxf(fabsf(targets.left),fabsf(targets.right));
      if(fastest>0){
        power.left=lroundf(settings.power*targets.left/fastest);
        power.right=lroundf(settings.power*targets.right/fastest);
      }
    }
    if(mode==TOURNAMENT){
      // Break static friction on a commanded wheel. Its next encoder edge
      // immediately returns that wheel to its selected line profile.
      if(power.left>0 && progress.leftQuietMs(millis())>=250)power.left=settings.power;
      if(power.right>0 && progress.rightQuietMs(millis())>=250)power.right=settings.power;
    }
    balanceStraightPower(power,input,targets.left>0 && targets.left==targets.right &&
                         (fullLinePower || (power.left==settings.power && power.right==settings.power)));
    navigationState=lineFollower.reason;requestMotor(power.left,power.right);
    if(lineFollower.state==line::Follower::STOPPED){const char*why=lineFollower.reason;stopRobot();navigationState=why;}
    return;
  }
  if(mode==RACE){serviceRace();return;}
  if(mode==WALL_MAZE){serviceWall();return;}
  if(mode==WALL) { followWall();return; }
  if(mode==FOLLOW) {
    float front=sensorDistanceCm(0);
    if(front<0) { hold("FRONT_INVALID");return; }
    if(front>FOLLOW_MAX_CM) { hold("TARGET_LOST");return; }
    float error=front-settings.followCm;
    if(fabsf(error)<=DEADBAND_CM) { hold("AT_DISTANCE");return; }
    int power=constrain((int)(fabsf(error)*FOLLOW_KP),settings.minimum,settings.power);
    if(error<0) power=-power;
    requestMotor(power,power);navigationState=error>0?"APPROACHING":"BACKING_AWAY";return;
  }
  if(mode==MAZE) {
    uint32_t now=millis();
    maze::Drive requested=explorer.step(now);
    maze::GuardResult guard=maze::guardMotion(requested,explorer.world,explorer.dynamics,now,
      navigationConfig.frontStopCm*10,explorer.geometry.turnClearance);
    navigationState=explorer.reason;
    if(guard.allowed) drive(requested);
    else { hold(guard.reason);explorer.interruptObservation(); }
    if(explorer.state==maze::Explorer::FAULT||explorer.state==maze::Explorer::COMPLETE||
       explorer.state==maze::Explorer::NEED_CONFIRM) {
      const char* reason=explorer.reason;stopRobot();navigationState=reason;
    }
  }
}

static bool observationTrace=false;
void setObservationTrace(bool enabled) { observationTrace=enabled; }
void serviceObservation() {
  static uint32_t last=0,sequence=0;
  uint32_t now=millis();if(sequence&&(uint32_t)(now-last)<20) return;last=now;
  SensorReading f=sensorReading(0),r=sensorReading(1);
  maze::Observation o;o.sequence=++sequence;o.stamp=now;o.pose=odometry.pose;o.tape=lineMask();
  o.front={f.cm*10,f.sampledMs,f.status==RANGE_VALID};o.right={r.cm*10,r.sampledMs,r.status==RANGE_VALID};
  if(odometry.configured&&lineTapeLevel>=0) explorer.observe(o);
  if(!observationTrace) return;
  Serial.print(F("OBS,"));Serial.print(now);Serial.print(',');Serial.print(sequence);Serial.print(',');Serial.print((int)o.tape);
  Serial.print(',');Serial.print(o.pose.x);Serial.print(',');Serial.print(o.pose.y);Serial.print(',');Serial.print(o.pose.heading);
  Serial.print(',');Serial.print(o.pose.left);Serial.print(',');Serial.print(o.pose.right);
  Serial.print(',');Serial.print(o.front.valid?o.front.mm:-1);Serial.print(',');Serial.print(o.right.valid?o.right.mm:-1);
  Serial.print(',');Serial.print((uint32_t)(now-f.sampledMs));Serial.print(',');Serial.print((uint32_t)(now-r.sampledMs));
  Serial.print(',');Serial.print(motorLeft);Serial.print(',');Serial.print(motorRight);Serial.print(',');Serial.print(odometry.configured?1:0);reportWallTrace();
}

void configureFullLinePower(bool keepRunning){
  if(!keepRunning)stopRobot();
  fullLinePower=true;
}
void configureCoursePace(float pace, bool keepRunning) {
  const float scale = pace / 142.f;
  const float recovery = fminf(400.f, fmaxf(30.f, roundf(132.f * scale)));
  const float outside = fmaxf(30.f, roundf(95.f * scale));
  configureLineSpeeds(pace, recovery, outside, roundf(79.f * scale), keepRunning);
}

void applyCourseProfile(bool faster) {
  // Restore the complete profile even if custom sliders have changed the
  // reference PWM or offset to values incompatible with the saved pair.
  configureCoursePace(faster ? 170 : 142, false);
  lineWheels.cruise = 98;
  lineWheels.minimum = 0;
  configureLineMotor(200, 18.82f, .2353f, .5647f, 61);
}

bool configureLineDrive(int cruise,int minimum){
  if(cruise<=lineWheels.feedForwardOffset)return false;
  stopRobot();lineWheels.cruise=cruise;lineWheels.minimum=minimum;return true;
}
void reportLineControl(){
  auto i=lineInput();
  Serial.print(F("LINECTRL,"));Serial.print((int)lineFollower.state);
  Serial.print(',');Serial.print(lineWheels.cruise);Serial.print(',');Serial.print(lineWheels.minimum);
  Serial.print(',');Serial.print(lineWheels.saturated?1:0);
  Serial.print(F(",0,0")); // Reserved legacy heading/remaining fields; no geometric planner.
  Serial.print(',');Serial.print(i.leftSpeed);Serial.print(',');Serial.println(i.rightSpeed);
}

void armBatteryLine(){batteryLinePending=true;batteryLineArmedAt=millis();}
void serviceBatteryLine(){
  if(!batteryLinePending||(uint32_t)(millis()-batteryLineArmedAt)<1500)return;
  batteryLinePending=false;
  lineFollower.config.allowOffTapeStart=true;
  startNavigation(LINE);
  standaloneActive=mode==LINE;
}

void configureLineSpeeds(float cruise,float turn,float correction,float capture,bool keepRunning){
  if(!keepRunning)stopRobot();
  fullLinePower=false;
  auto& c=lineFollower.config;
  c.cruiseSpeed=cruise;c.turnSpeed=turn;c.correctionSpeed=correction;c.captureSpeed=capture;
}
bool configureLineMotor(float reference,float offset,float kp,float ki,int start){
  if(offset>=lineWheels.cruise)return false;
  stopRobot();lineWheels.referenceSpeed=reference;lineWheels.feedForwardOffset=offset;
  lineWheels.kp=kp;lineWheels.ki=ki;lineWheels.startPower=start;return true;
}
void reportStageSpeeds(){
 Serial.print(F("PACES,"));Serial.print(fullLinePower?601:int(lroundf(lineFollower.config.cruiseSpeed)));
 Serial.print(',');Serial.print(wallSpeed);Serial.print(',');Serial.println(arenaSpeed);
}
void reportLineTuning(){
 reportStageSpeeds();
  auto& c=lineFollower.config;
  Serial.print(F("LINETUNE,"));Serial.print(c.cruiseSpeed);Serial.print(',');Serial.print(c.turnSpeed);
  Serial.print(',');Serial.print(c.correctionSpeed);Serial.print(',');Serial.print(c.captureSpeed);
  Serial.print(',');Serial.print(lineWheels.referenceSpeed);Serial.print(',');Serial.print(lineWheels.feedForwardOffset);
  Serial.print(',');Serial.print(lineWheels.kp);Serial.print(',');Serial.print(lineWheels.ki);
  Serial.print(',');Serial.println(lineWheels.startPower);
}

void lineWirelessStatus(char* out,size_t size){
 const auto& c=lineFollower.config;auto i=lineInput();
 snprintf(out,size,"\"wallDistanceCm\":%d,\"wallSpeed\":%d,\"arenaSpeed\":%d,\"stallWheels\":%u,\"fullLinePower\":%d,\"phase\":%d,\"speed\":[%.1f,%.1f],\"tune\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.3f,%.3f,%d,%d,%d]",
  wallDistanceCm,wallSpeed,arenaSpeed,stalledWheels,fullLinePower?1:0,(int)lineFollower.state,i.leftSpeed,i.rightSpeed,c.cruiseSpeed,c.turnSpeed,c.correctionSpeed,c.captureSpeed,
  lineWheels.referenceSpeed,lineWheels.feedForwardOffset,lineWheels.kp,lineWheels.ki,lineWheels.startPower,lineWheels.cruise,lineWheels.minimum);
}

// Course manoeuvres specify wheel ratios against a 140 mm/s reference.
// Preserve the inside/outside ratio even at MAX and during breakaway.
int wallSpeed=142,arenaSpeed=142;
static constexpr float wallRollingSpeed = 79.f; // Course-proven inside-wheel target, mm/s.
static constexpr int wallRollingPwm = 61; // Initial floor from the course launch PWM.
float coursePace(){
  if(mode==ARENA_SEARCH)return fminf(600,arenaSpeed);
  if(mode==TOURNAMENT && tournament.stage!=Tournament::LINE_STAGE)return wall::limit(wallSpeed,WALL_MIN_PACE,600);
  return fullLinePower?600.f:lineFollower.config.cruiseSpeed;
}
static int wallBreakawayPwm(int pwm, uint32_t quietMs) {
  // At the 79 mm/s rolling floor, one encoder edge takes about 65 ms.
  // Give normal PI two edge intervals, then ramp to the power ceiling.
  const float boost = wall::limit((float(quietMs) - 150.f) / 200.f, 0.f, 1.f);
  return pwm + lroundf((settings.power - pwm) * boost);
}
void driveArenaWheels(float left,float right,bool speedLimited){
  const auto input=lineInput();
  const float peak=fmaxf(fabsf(left),fabsf(right));
  if(!peak){lineWheels.step({},input,settings.power);requestMotor(0,0);return;}
  const float denominator=fmaxf(140.f,peak);
  const float scale=coursePace()/denominator;
  const bool tracking = wallFollowingActive();
  float leftTarget = left * scale, rightTarget = right * scale;
  if (tracking) {
    if (leftTarget > 0) leftTarget = fmaxf(leftTarget, wallRollingSpeed);
    if (rightTarget > 0) rightTarget = fmaxf(rightTarget, wallRollingSpeed);
  }
  auto pwm=lineWheels.step({leftTarget,rightTarget},input,settings.power, tracking ? wallRollingPwm : 0);
  const auto now=millis();
  const bool full=mode==ARENA_SEARCH?arenaSpeed==601:wallSpeed==601;
  const bool feedbackTurn=wallFollowingActive() && left!=right;
  const bool stalled=!tracking && ((left && progress.leftQuietMs(now)>=200) || (right && progress.rightQuietMs(now)>=200));
  if(stalled && left*right<=0){
    // Static friction on an in-place pivot needs torque independent of the yaw cap.
    pwm.left=((left>0)-(left<0))*settings.power;
    pwm.right=((right>0)-(right<0))*settings.power;
  }else if((full && !speedLimited && !feedbackTurn) || stalled){
    pwm.left=lroundf(settings.power*left/denominator);
    pwm.right=lroundf(settings.power*right/denominator);
  }
  if(wallFollowingActive())
    balanceStraightPower(pwm,input,left>0 && left==right &&
                         ((full && !speedLimited) || (pwm.left==settings.power && pwm.right==settings.power)));
  if (tracking) {
    const int floor = settings.power < wallRollingPwm ? settings.power : wallRollingPwm;
    // At the power ceiling, retain the requested turn even if both wheel
    // speed loops ask for full duty.
    if (leftTarget > rightTarget && pwm.left == settings.power)
      pwm.right = fminf(pwm.right, lroundf(pwm.left * rightTarget / leftTarget));
    if (rightTarget > leftTarget && pwm.right == settings.power)
      pwm.left = fminf(pwm.left, lroundf(pwm.right * leftTarget / rightTarget));
    if (leftTarget > 0 && pwm.left < floor) pwm.left = floor;
    if (rightTarget > 0 && pwm.right < floor) pwm.right = floor;
    if (feedbackReady()) {
      // On a bend only the outside wheel gets extra breakaway torque.
      // A new encoder edge clears its quiet timer in serviceNavigation.
      if (leftTarget > 0 && leftTarget >= rightTarget)
        pwm.left = wallBreakawayPwm(pwm.left, progress.leftQuietMs(now));
      if (rightTarget > 0 && rightTarget >= leftTarget)
        pwm.right = wallBreakawayPwm(pwm.right, progress.rightQuietMs(now));
    }
  }
  requestMotor(pwm.left,pwm.right);
}
