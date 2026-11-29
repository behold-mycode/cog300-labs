// UNO R4 WiFi / L298N. Serial Monitor: 115200 baud, Newline.
#include "Robot.h"

void setup() {
  setupMotor();
  setupSensor();
  setupLine();
  Serial.begin(115200);
  lineTapeLevel=0; // Installed sensors read LOW over tape. Saved calibration may override this.
  configureHardware(hardware::CAR);loadCalibration();setupStandalone();setupWireless();
  // Eight-cell PI calibration in actual PWM units; full 0..255 output available.
  #if ROBOT_EIGHT_CELL_PROFILE
  applyCourseProfile(false);
  #endif
  int pace=savedLinePace();
  if(pace==601)configureFullLinePower(false);else if(pace)configureCoursePace(pace,false);
  wallDistanceCm=savedWallDistanceCm();
  wallSpeed=savedLinePace(1);
  arenaSpeed=savedLinePace(2);
  if(!wallSpeed)wallSpeed=pace?pace:coursePace();
  if(wallSpeed<WALL_MIN_PACE)wallSpeed=WALL_MIN_PACE;
  if(!arenaSpeed)arenaSpeed=pace?pace:coursePace();
  // Migrate the old shared setting once, before a later line-only edit.
  saveModePace(1,wallSpeed);saveModePace(2,arenaSpeed);
  if(ROBOT_LINE_ONLY){
    lineTapeLevel=0; // Installed sensors: LOW tape, HIGH floor.
    armBatteryLine();
    Serial.println(F("ROBOT_BOOT 7 LINE_ONLY automatic start in 1500ms"));
  }else Serial.println(F("ROBOT_BOOT 7 stopped; HELP for commands"));
}

void loop() {
  serviceButton();
  serviceSensor();
  serviceOdometry();serviceObservation();
  serviceControlTimeout();
  readCommands();
  serviceBatteryLine();serviceNavigation();
  serviceMotor();
  serviceTelemetry();
  serviceMapExport();
  serviceWireless();
  serviceSerialOutput();
}
