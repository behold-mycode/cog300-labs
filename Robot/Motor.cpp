#include "Robot.h"

Settings settings;
int motorLeft = 0, motorRight = 0;
static int wantedLeft = 0, wantedRight = 0;
static int lastLeftSign = 0, lastRightSign = 0;
static uint32_t leftOffAt = 0, rightOffAt = 0;
static bool settling = false, wallBraking=false;
static uint32_t brakeStarted=0;
static uint32_t settleStarted = 0;
static bool testPending = false, testRunning = false;
static bool straightTest=false;
static float straightLeftStart=0,straightRightStart=0;
static uint32_t testStarted = 0, testDuration = 0;

static int sign(int value) { return (value > 0) - (value < 0); }
static int clampPower(int value) {
  if (value > settings.power) return settings.power;
  if (value < -settings.power) return -settings.power;
  return value;
}
static void writeMotor(uint8_t enable, uint8_t a, uint8_t b, int value, bool invert) {
  analogWrite(enable, 0); // Disable bridge before changing direction pins.
  if (invert) value = -value;
  digitalWrite(a, value < 0 ? HIGH : LOW);
  digitalWrite(b, value > 0 ? HIGH : LOW);
  analogWrite(enable, abs(value));
}
static void output(int left, int right) {
  uint32_t now = millis();
  if (motorLeft && !left) leftOffAt = now;
  if (motorRight && !right) rightOffAt = now;
  if (left) lastLeftSign = sign(left);
  if (right) lastRightSign = sign(right);
  updateEncoderDirections(left,right);
  motorLeft = left; motorRight = right;
  // On this car A drives the physical right wheel, B drives the left.
  // Keep logical wheel commands independent of channel polarity calibration.
  writeMotor(ENA, IN1, IN2, right, settings.invertA);
  writeMotor(ENB, IN3, IN4, left, settings.invertB);
}
void setupMotor() {
  const uint8_t pins[] = {ENA, IN1, IN2, IN3, IN4, ENB};
  for (uint8_t pin : pins) { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); }
  stopMotor();
}
void stopMotor() {
  straightTest=false;
  wallBraking=false;
  wantedLeft = wantedRight = 0;
  testPending = testRunning = false;
  output(0, 0);
}
void brakeWallMotors(){
  stopMotor(); // Both direction inputs are now LOW on each bridge.
  analogWrite(ENA,settings.power);analogWrite(ENB,settings.power);
  wallBraking=true;brakeStarted=millis();
}
void settleMotor() { stopMotor(); settling = true; settleStarted = millis(); }
void requestMotor(int left, int right) {
  testPending = testRunning = false;
  wantedLeft = clampPower(left); wantedRight = clampPower(right);
}
void startTest(int left, int right, uint32_t duration) {
  stopRobot(); requestMotor(left, right);
  testDuration = duration; testPending = left || right;
}
void startStraightTest(){
  startTest(settings.power,settings.power,1000);
  straightTest=true;lastRunExit[0]=0;
  navigationState="STRAIGHT_TEST";
}
void serviceMotor() {
  uint32_t now = millis();
  if(wallBraking){
    if(now-brakeStarted<40)return;
    output(0,0);wallBraking=false;
    leftOffAt=rightOffAt=now;
  }
  if (testRunning && (uint32_t)(now - testStarted) >= testDuration) {
    if(straightTest){
      navigationState="STRAIGHT_TEST_DONE";
      if(encodersEnabled() && odometry.configured && odometry.sampled)
        snprintf(lastRunExit,sizeof(lastRunExit),"Straight test at PWM %d/%d. Encoder travel L %.0f mm, R %.0f mm.",
                 motorLeft,motorRight,odometry.pose.left-straightLeftStart,odometry.pose.right-straightRightStart);
      else snprintf(lastRunExit,sizeof(lastRunExit),"Straight test at PWM %d/%d. Encoders unavailable.",motorLeft,motorRight);
      Serial.println(lastRunExit);
      // At full duty the enable pins should read high continuously.
      if(motorLeft==255 && motorRight==255){
        Serial.print(F("BRIDGE_PINS,L_EN_IN3_IN4,"));
        Serial.print((int)digitalRead(ENB));Serial.print((int)digitalRead(IN3));Serial.print((int)digitalRead(IN4));
        Serial.print(F(",R_EN_IN1_IN2,"));
        Serial.print((int)digitalRead(ENA));Serial.print((int)digitalRead(IN1));Serial.println((int)digitalRead(IN2));
      }
    }
    stopMotor(); Serial.println(F("TEST_DONE")); return;
  }
  if (settling) {
    if ((uint32_t)(now - settleStarted) < SETTLE_MS) return;
    settling = false;
  }
  // Preserve reversal history across STOP and configuration changes. Repeated
  // drive frames update the target without resetting the unpowered interval.
  bool leftReverses = wantedLeft && lastLeftSign && sign(wantedLeft) != lastLeftSign;
  bool rightReverses = wantedRight && lastRightSign && sign(wantedRight) != lastRightSign;
  if(wallFollowingActive()){
    // Each L298N bridge keeps its own reversal dead time. The wheel on the
    // outside of a turn can keep pulling while the inside wheel reverses.
    const int left=leftReverses && (motorLeft || now-leftOffAt<SETTLE_MS)?0:wantedLeft;
    const int right=rightReverses && (motorRight || now-rightOffAt<SETTLE_MS)?0:wantedRight;
    if(left!=motorLeft || right!=motorRight)output(left,right);
    return;
  }
  if ((leftReverses && motorLeft) || (rightReverses && motorRight)) output(0, 0);
  if ((leftReverses && (uint32_t)(now - leftOffAt) < SETTLE_MS) ||
      (rightReverses && (uint32_t)(now - rightOffAt) < SETTLE_MS)) return;
  if (motorLeft != wantedLeft || motorRight != wantedRight) output(wantedLeft, wantedRight);
  if (testPending) {
    testPending = false; testRunning = true; testStarted = now;
    if(straightTest){straightLeftStart=odometry.pose.left;straightRightStart=odometry.pose.right;}
    Serial.println(F("TEST_START"));
  }
}

bool motorDemandActive(){return wantedLeft||wantedRight||testPending||testRunning;}
