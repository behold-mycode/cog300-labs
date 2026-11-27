#include "Robot.h"
#include "RadarSensor.h"
#include "ArenaSearch.h"

namespace {
enum class ExitPhase { SEEK, STRIPE, CLEAR, SEARCH };
ExitPhase phase;
arena::Search search;
wall::Config geometry;
float originPath, heading, stripePath;
uint32_t startTime, lastRangeTime;
void finish(const char* reason) {
  stopRobot();
  navigationState=reason;
}
}

void radarPoint(uint16_t sweep,int angle,int mm,int segment) {
  if (!Serial) return;
  Serial.print(F("RADAR,"));Serial.print(sweep);Serial.print(',');Serial.print(angle);
  Serial.print(',');Serial.print(mm);Serial.print(',');Serial.println(segment);
}
void radarLock(int angle,int mm,int width) {
  if (!Serial) return;
  Serial.print(F("LOCK,"));Serial.print(angle);Serial.print(',');Serial.print(mm);
  Serial.print(',');Serial.println(width);
}

bool startExitTest(unsigned clearanceMm) {
  stopRobot();
  if (lineTapeLevel<0 || lineMask()) {navigationState="EXIT_START_ON_BARE_FLOOR";return false;}
  if (!odometry.configured || !odometry.sampled || !encodersEnabled()) {
    navigationState="EXIT_ENCODERS_REQUIRED";return false;
  }
  radarEnable();
  if (!radarReady()) {navigationState="EXIT_SERVO_UNAVAILABLE";return false;}
  radarAim(0);
  const auto &car=hardware::CAR;
  geometry=wallNavigator.config;
  if (!geometry.valid()) {
    // Use the installed chassis dimensions and low test speeds with the course PI controller.
    geometry.front=car.front;geometry.rear=car.rear;geometry.halfWidth=car.halfWidth;
    geometry.frontSensor=car.frontSonar;geometry.sideX=car.sideSonarX;geometry.sideY=car.sideSonarY;
    geometry.track=odometry.track;geometry.distanceTolerance=1.5f*fmaxf(odometry.leftScale,odometry.rightScale);
    geometry.angleTolerance=2*geometry.distanceTolerance/geometry.track;
    geometry.margin=30;geometry.reaction=.35f;geometry.deceleration=100;
    geometry.cruise=100;geometry.turnSpeed=60;geometry.matchRadius=40;
    geometry.corridorWidth=2*(geometry.halfWidth+geometry.margin)+20;
  }
  if (!geometry.valid()) {navigationState="EXIT_INVALID_GEOMETRY";return false;}
  search.setEntryClearance(clearanceMm);
  resetWallFeedback();
  phase=ExitPhase::SEEK;originPath=odometry.pose.path;heading=odometry.pose.heading;
  startTime=lastRangeTime=millis();mode=EXIT_TEST;navigationState="EXIT_SEEK_LINE";
  return true;
}

void cancelExitTest() {search.stop();}

void serviceExitTest() {
  if (!encodersEnabled() || !odometry.configured || !odometry.sampled) {
    finish("EXIT_ENCODERS_REQUIRED");return;
  }
  const wall::Input input=motionInput();
  const auto tape=lineMask();
  if (phase==ExitPhase::SEARCH) {
    const auto speed=search.step(geometry,input,tape,radarReading());
    if (search.state==arena::Search::DONE || search.state==arena::Search::FAULT) {
      finish(search.reason);return;
    }
    navigationState=search.reason;
    driveExitTestWheels(speed.left,speed.right);return;
  }
  if (input.now-startTime>20000 || input.pose.path-originPath>1200) {
    finish("EXIT_START_LINE_TIMEOUT");return;
  }
  if (maze::angleDistance(heading,input.pose.heading)>.3f) {finish("EXIT_ENTRY_DRIFT");return;}
  if (phase==ExitPhase::SEEK && tape) {phase=ExitPhase::STRIPE;stripePath=input.pose.path;}
  if (phase==ExitPhase::STRIPE) {
    if (input.pose.path-stripePath>100) {finish("EXIT_STRIPE_TOO_LONG");return;}
    if (!tape) {phase=ExitPhase::CLEAR;stripePath=input.pose.path;}
  } else if (phase==ExitPhase::CLEAR && tape) {finish("EXIT_SECOND_STRIPE");return;}
  if (phase==ExitPhase::CLEAR &&
      input.pose.path-stripePath>=lineSensorOffset()+geometry.radius()+geometry.margin) {
    stopMotor();phase=ExitPhase::SEARCH;search.begin(input);navigationState=search.reason;return;
  }
  auto front=radarReading();
  if (front.status!=RANGE_VALID && front.status!=RANGE_NO_RETURN) {
    driveExitTestWheels(0,0);navigationState="EXIT_WAIT_FRONT_SONAR";
    if(input.now-lastRangeTime>2000)finish("EXIT_FRONT_SONAR_UNAVAILABLE");
    return;
  }
  lastRangeTime=input.now;
  const float speed=65;
  const float v=fmaxf(speed,fmaxf(fabsf(input.leftSpeed),fabsf(input.rightSpeed)));
  if (front.status==RANGE_VALID && front.cm*10 <= geometry.margin+v*geometry.reaction+v*v/(2*geometry.deceleration)) {
    finish("EXIT_ENTRY_BLOCKED");return;
  }
  const float adjust=wall::limit(maze::wrap(heading-input.pose.heading)*geometry.track,-20,20);
  driveExitTestWheels(speed-adjust,speed+adjust);
  navigationState=phase==ExitPhase::SEEK?"EXIT_SEEK_LINE":phase==ExitPhase::STRIPE?"EXIT_CROSS_START_LINE":"EXIT_CLEAR_START_LINE";
}
