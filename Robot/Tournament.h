#pragma once
#include "RadarSensor.h"

class Tournament {
public:
  enum Stage { LINE_STAGE, WALL_STAGE, ENTRY, INSIDE } stage=LINE_STAGE;
  void begin(bool wallOnly){
    *this=Tournament();
    testOnly=wallOnly;
    if(testOnly)stage=WALL_STAGE;
    floorPath=odometry.pose.path;curveUntil=floorPath+bodyLength();
    radarAim(0);
    sideSequence=sensorReading(1).sequence;
  }
  bool atWall(){
    const auto side=sensorReading(1),front=radarReading();
    if(side.status!=RANGE_VALID || side.cm>30){sideCount=0;return false;}
    if(side.sequence!=sideSequence){sideSequence=side.sequence;++sideCount;}
    if(!sideCount)return false;
    if(sideCount<2 && !(front.status==RANGE_VALID && front.cm<=30))return false;
    stage=WALL_STAGE;floorPath=odometry.pose.path;curveUntil=floorPath+bodyLength();return true;
  }
  bool wallStep() {
    const float path=odometry.pose.path;
    const uint8_t tape=lineMask();
    if(stage==WALL_STAGE && !testOnly){
      if(tape)floorPath=path;
      else if(path-floorPath>=60)exitArmed=true;
      if(exitArmed && tape){
        stage=ENTRY;entryPath=path;entryHeading=odometry.pose.heading;
        radarAim(0);stopMotor();
      }
    }
    if(stage==ENTRY){
      if(!tape && path-entryPath>=10){stage=INSIDE;entryPath=path;}
    }
    if(stage==ENTRY || stage==INSIDE){
      auto front=radarReading();
      // The front IR array clears first. Move a chassis length in so the
      // doorway is behind the scanner, unless an object is already close.
      if(stage==INSIDE && (path-entryPath>=230 || tape ||
          (front.status==RANGE_VALID && front.cm<=18))){stopMotor();return true;}
      float correction=wall::limit((entryHeading-odometry.pose.heading)*80,-30,30);
      driveWall(120-correction,120+correction);
      navigationState=stage==INSIDE?"TOURNAMENT_ENTERING_ARENA":"TOURNAMENT_CROSSING_STRIPE";return false;
    }
    // A missed echo is common at an opening. Keep driving while the next
    // reading arrives; a positive close front echo takes priority.
    auto left=sensorReading(1),front=radarReading();
    if(left.status==RANGE_VALID && left.sequence!=lastSideSequence){
      const float travel=path-lastSidePath;
      if(left.cm<=trackingRangeCm && leftCm<=trackingRangeCm && lastSideSequence && millis()-leftAt<350){
        // Project the range trend from the middle sensor towards the nose.
        const float dt=(left.sampledMs-leftAt)*.001f;
        const float baseline=travel>=8?travel:fmaxf(8,wallPace()*dt);
        const float slope=wall::limit((left.cm-leftCm)*10/baseline,-.8f,.8f);
        sideSlope=.5f*(sideSlope+slope);
        const float yaw=maze::wrap(odometry.pose.heading-lastSideHeading);
        if(fabsf(sideSlope)>.12f || fabsf(left.cm-targetRangeCm())>3 || fabsf(yaw)>.001f*travel)
          curveUntil=path+bodyLength();
      }else sideSlope=0;
      leftCm=left.cm;leftAt=left.sampledMs;lastSidePath=path;lastSideHeading=odometry.pose.heading;lastSideSequence=left.sequence;
    }else if(millis()-leftAt>=350)leftCm=400;
    const auto& body=hardware::CAR;
    const float sweptRadius=hypotf(fmaxf(body.front,body.rear),body.halfWidth);
    if(front.status==RANGE_VALID){frontCm=front.cm;frontAt=front.sampledMs;}
    else if(front.status==RANGE_NO_RETURN || millis()-frontAt>4*sonarInterval())frontCm=400;
    const float lookAhead=17.f+.001f*coursePace()*sonarInterval()*2/10;
    if(leftCm<=trackingRangeCm){
      sawLeftWall=true;opening=false;lastWallOffset=body.sideSonarY+10*leftCm;
    }else if(!opening){
      opening=true;openingPath=path;
      // A side reading disappears when the sensor passes the tip. Carry the
      // tail clear and leave space for the front corner's swept circle.
      const float turnSpace=sqrtf(fmaxf(0,sweptRadius*sweptRadius-lastWallOffset*lastWallOffset));
      tipTravel=body.sideSonarX+fmaxf(body.rear,turnSpace)+25;
    }
    if(!blocked && frontCm<lookAhead){
      const float beyondTip=fmaxf(0,path-openingPath-body.sideSonarX);
      const bool pivotClear=!sawLeftWall || hypotf(lastWallOffset,beyondTip)>=sweptRadius+15;
      turnLeft=opening && pivotClear;
    }
    blocked=frontCm<(blocked?lookAhead+7:lookAhead);
    if(blocked){
      // At a T with an open left branch, take it even if the nose
      // has reached the far wall. Latch direction through the pivot.
      const float speed=turnLeft?95.f:-95.f;
      driveWall(-speed,speed);
      navigationState=turnLeft?"TOURNAMENT_FRONT_TURN_LEFT":"TOURNAMENT_FRONT_TURN_RIGHT";
    }else if(opening && sawLeftWall &&
        path-openingPath<tipTravel){
      // The sonar passes the tip before the axle. Carry the axle alongside
      // the tip before wrapping the chassis around it.
      driveWall(140,140);navigationState="TOURNAMENT_PASS_WALL_TIP";
    }else if(leftCm>trackingRangeCm){
      // Keep curving until the left face is visible again, including hairpins.
      driveWall(45,145);navigationState="TOURNAMENT_REACQUIRE_LEFT";
    }else{
      float noseRange=leftCm+sideSlope*(body.front-body.sideSonarX+wallPace()*sonarInterval()*.002f)/10;
      float steer=wall::limit((noseRange-targetRangeCm())*4,-95,95);
      driveWall(140-steer,140+steer);navigationState="TOURNAMENT_LEFT_WALL";
    }
    return false;
  }
private:
  uint32_t sideSequence=0,leftAt=0,frontAt=0;
  unsigned sideCount=0;
  float frontCm=400,leftCm=400,floorPath=0,entryPath=0,entryHeading=0;
  // Limit yaw per side-sonar update; scale both wheels together so the
  // clearance arc keeps its radius. Straight corridors retain full pace.
  // A visible wall can be recovered beyond the 30 cm entrance threshold.
  static constexpr float trackingRangeCm=40;
  static float targetRangeCm(){
    return 15.f+(hardware::CAR.halfWidth-hardware::CAR.sideSonarY)/10.f;
  }
  static float bodyLength(){return hardware::CAR.front+hardware::CAR.rear;}
  float wallPace()const{
    return odometry.pose.path<curveUntil || opening || blocked?fminf(230,coursePace()):coursePace();
  }
  void driveWall(float left,float right){
    const float yaw=fabsf(right-left)*coursePace()/(140.f*hardware::CAR.track);
    float scale=yaw>1.45f?1.45f/yaw:1.f;
    scale=fminf(scale,wallPace()/coursePace());
    driveArenaWheels(left*scale,right*scale,scale<1);
  }
  bool testOnly=false;
  bool exitArmed=false,blocked=false,turnLeft=false,sawLeftWall=false,opening=false;
  float curveUntil=0,openingPath=0,tipTravel=0,lastWallOffset=0,sideSlope=0,lastSidePath=0,lastSideHeading=0;
  uint32_t lastSideSequence=0;
};
