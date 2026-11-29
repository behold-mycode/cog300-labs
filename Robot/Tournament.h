#pragma once
#include "RadarSensor.h"

class Tournament {
public:
  enum Stage { LINE_STAGE, WALL_STAGE, ENTRY, ENTRY_TURN, INSIDE } stage=LINE_STAGE;
  void begin(TournamentStart start){
    *this=Tournament();
    testOnly=start==TournamentStart::WallTest;
    if(testOnly || start==TournamentStart::Wall)stage=WALL_STAGE;

    floorAt=millis();floorPath=odometry.pose.path;
    if(start==TournamentStart::Arena){
      entryTravel=(odometry.pose.left+odometry.pose.right)*.5f;
      stage=ENTRY;
      if(!lineMask())beginArenaEntry();
    }
    else radarAim(0);
    sideSequence=sensorReading(1).sequence;
  }
  void beginArenaEntry() {
    testOnly = false;
    stage = ENTRY_TURN;
    entryHeading = odometry.pose.heading + maze::PI_F / 9.f;
    startEntrySweep();
  }
  bool isWallTest() const{return testOnly;}
  bool atWall(){
    const auto side=leftWallReading(),front=radarReading();
    if(side.status!=RANGE_VALID || side.cm>30){sideCount=0;return false;}
    if(side.sequence!=sideSequence){sideSequence=side.sequence;++sideCount;}
    if(!sideCount)return false;
    if(sideCount<2 && !(front.status==RANGE_VALID && front.cm<=30))return false;
    stage=WALL_STAGE;floorAt=millis();floorPath=odometry.pose.path;return true;
  }
  bool wallStep(uint32_t leftQuietMs, uint32_t rightQuietMs) {
    const float travel=(odometry.pose.left+odometry.pose.right)*.5f;
    const float path=odometry.pose.path;
    const uint8_t tape=lineMask();
    if(stage==WALL_STAGE && !testOnly && !exitArmed && recovery==TRACK && !frontBlocked){
      if(tape){floorPath=path;floorAt=millis();}
      else{
        if(motorLeft<=0 || motorRight<=0)floorAt=millis();
        const float clearDistance=hardware::CAR.front+hardware::CAR.rear;
        const float clearTime=1000.f*clearDistance/coursePace()+1000;
        if(path-floorPath>=clearDistance || millis()-floorAt>=clearTime)exitArmed=true;
      }
    }
    if(stage==WALL_STAGE && exitArmed && tape){
      // A longitudinal line may hit one IR sensor repeatedly. A cross-stripe
      // reaches both outside sensors, possibly a little apart on a diagonal.
      if(!stripeMask || millis()-stripeAt>250){
        stripeMask=0;stripeAt=millis();entryTravel=travel;
      }
      stripeMask|=tape;
      if((stripeMask&5)==5){
        stage=ENTRY;
      }
    }
    const float entered=travel-entryTravel;
    if((stage==ENTRY || stage==ENTRY_TURN || stage==INSIDE) && entered>=200.f){
      stopMotor();return true;
    }
    if(stage==ENTRY){
      if(tape){
        requestMotor(settings.power,settings.power);
        navigationState="TOURNAMENT_CROSSING_STRIPE";return false;
      }
      stripeClearedAt=entered;
      beginArenaEntry();
    }
    // The IR sensors clear the stripe about 150 mm before the drive axle.
    // Keep both bridges at the configured ceiling as the tyres cross it.
    if((stage==ENTRY_TURN || stage==INSIDE) &&
       entered>=hardware::CAR.floorSensorOffset-15.f &&
       entered<=hardware::CAR.floorSensorOffset+stripeClearedAt+15.f){
      requestMotor(settings.power,settings.power);
      navigationState="TOURNAMENT_CROSSING_STRIPE";return false;
    }
    if(stage==ENTRY_TURN){
      const float error=maze::wrap(entryHeading-odometry.pose.heading);
      if(error > 3.f*maze::PI_F/180.f){
        const float inside=140.f-wall::limit(error*160.f,20.f,80.f);
        driveArenaWheels(inside,140.f);
        navigationState="TOURNAMENT_ARENA_ENTRY_LEFT";return false;
      }
      stage=INSIDE;
    }
    if(stage==INSIDE){
      float correction=wall::limit(maze::wrap(entryHeading-odometry.pose.heading)*80,-30,30);
      driveArenaWheels(120-correction,120+correction);
      navigationState="TOURNAMENT_ENTERING_ARENA";return false;
    }
    const auto front = frontWallReading();
    const auto left = leftWallReading();
    const float targetCm = wallDistanceCm;
    constexpr float openingCm = 24.f;
    if (left.status != RANGE_VALID) {
      openingSamples = 0;
      sideRate = 0;
      leftAt = 0;
    } else if (left.sequence != lastSideSequence) {
      const uint32_t dt = left.sampledMs-leftAt;
      sideRate = leftAt && dt && dt < STALE_MS ?
          wall::limit(1000.f*(left.cm-lastLeft)/dt, -30.f, 30.f) : 0.f;
      if (dt >= STALE_MS) openingSamples = 0;
      if (left.cm < openingCm) openingSamples = 0;
      else if (openingSamples < 2) ++openingSamples;
      lastSideSequence = left.sequence;
      leftAt = left.sampledMs;
      lastLeft = left.cm;
    }
    // A long side echo first seen while facing an obstruction may be
    // looking past a corner. A left opening needs evidence on the approach.
    if (front.status == RANGE_VALID && front.cm >= 28.f)
      approachOpening = openingSamples == 2;
    if (!openingSamples) approachOpening = false;
    const bool openLeft = approachOpening && openingSamples == 2;
    frontBlocked = front.status != RANGE_VALID || front.cm < 28.f;
    const bool uncertainSide = left.status != RANGE_VALID ||
                               (left.cm >= openingCm && openingSamples < 2);
    const bool lostCloseWall = left.status != RANGE_VALID && lastSideSequence && lastLeft <= 5.f;
    const bool closeRightTurn = (left.status == RANGE_VALID && left.cm < 8.f) ||
        (front.status == RANGE_VALID && front.cm < 28.f && !uncertainSide && !openLeft);
    if (recovery == TRACK) {
      // A stalled wheel can also spin or slip and keep reporting edges.
      // A persistent near-contact echo supplies independent evidence.
      const bool nearContact = (left.status == RANGE_VALID && left.cm <= 3.f) ||
                               (closeRightTurn && front.status == RANGE_VALID && front.cm <= 8.f);
      if (!contactPending) contactAt = millis();
      contactPending = nearContact || (contactPending && lostCloseWall);
      const bool cornerLeft = openLeft && front.status == RANGE_VALID && frontBlocked;
      if (!tryingLeft || (cornerLeft && front.cm >= cornerFrontCm + 3.f)) {
        cornerAt = millis();
        cornerFrontCm = front.cm;
      }
      tryingLeft = cornerLeft;
      // Wheel ticks can continue while the tyres slip against the wall.
      // Give a left turn time to open up the measured clearance ahead.
      if ((openLeft && motorRight > 0 && rightQuietMs >= 350) ||
          (cornerLeft && millis() - cornerAt >= 600)) {
        beginRecovery(BACK_OUT);
        escapeLeftOpening = true;
      } else if ((closeRightTurn && motorLeft > 0 && leftQuietMs >= 500) ||
          (contactPending && millis() - contactAt >= 800)) {
        beginRecovery(SPIN);
      }
    }
    if (recovery != TRACK) {
      const bool clear = front.status == RANGE_VALID && front.cm >= 28.f &&
                         left.status == RANGE_VALID && left.cm >= 8.f;
      if (serviceRecovery(clear)) return false;
    }
    if (front.status != RANGE_VALID || lostCloseWall || (frontBlocked && uncertainSide)) {
      driveArenaWheels(0, 0);
      navigationState = "TOURNAMENT_WAIT_CLEARANCE";
      return false;
    }

    float outer = coursePace();
    float steer = 0; // Signed fraction to subtract from the inside wheel. Positive turns left.
    if (frontBlocked) {
      outer = fminf(outer, 170.f);
      const float direction = openLeft ? 1.f : -1.f;
      steer = direction * wall::limit((32.f - front.cm) / 24.f, .25f, 1.f);
      navigationState = direction > 0 ? "TOURNAMENT_FRONT_TURN_LEFT" : "TOURNAMENT_FRONT_TURN_RIGHT";
    } else if (openingSamples == 2) {
      outer = fminf(outer, 142.f);
      // Corner steering is referenced to the opening threshold.
      steer = wall::limit(.448f + (left.cm - openingCm) * .032f, .35f, 1.f);
      navigationState = "TOURNAMENT_STEER_LEFT";
    } else {
      if (left.status == RANGE_VALID) {
        steer = wall::limit(.021f * (fminf(left.cm, openingCm) - targetCm) + .014f * sideRate, -.48f, .30f);
      }
      if (uncertainSide) outer = fminf(outer, 220.f);
      navigationState = steer > 0 ? "TOURNAMENT_STEER_LEFT" :
                        steer < 0 ? "TOURNAMENT_STEER_RIGHT" : "TOURNAMENT_LEFT_WALL";
    }
    // The transducer sits 15 mm inside the chassis. Tighten the turn
    // as body clearance shrinks, even when the front sonar sees past the wall.
    if (left.status == RANGE_VALID && left.cm < 8.f) {
      steer = fminf(steer, -wall::limit((8.f - left.cm) / 5.f, 0.f, 1.f));
      if (!frontBlocked) navigationState = "TOURNAMENT_STEER_RIGHT";
      outer = fminf(outer, 220.f);
    }
    // A confirmed tight corner can pivot on a stopped wheel. Ordinary
    // corrections always keep both wheels in the rolling range.
    const bool pivot = fabsf(steer) >= .99f || (openingSamples == 2 && steer >= .6f);
    const float inside = pivot ? 0.f : outer * (1.f - fabsf(steer));
    const float units = 140.f / coursePace();
    driveArenaWheels((steer > 0 ? inside : outer) * units,
                     (steer > 0 ? outer : inside) * units, outer < coursePace());
    return false;
  }
private:
  enum Recovery { TRACK, SPIN, BACK_OUT } recovery = TRACK;
  bool contactPending = false, approachOpening = false, escapeLeftOpening = false;
  bool tryingLeft = false;
  uint32_t cornerAt = 0;
  float cornerFrontCm = 0;
  uint32_t contactAt = 0, recoveryAt = 0;
  float reverseLeft = 0, reverseRight = 0;

  void beginRecovery(Recovery next) {
    recovery = next;
    tryingLeft = false;
    recoveryAt = millis();
    reverseLeft = odometry.pose.left;
    reverseRight = odometry.pose.right;
    contactPending = false;
  }

  bool serviceRecovery(bool clear) {
    const uint32_t elapsed = millis() - recoveryAt;
    const float leftForward = odometry.pose.left - reverseLeft;
    const float rightBackward = reverseRight - odometry.pose.right;
    const float spinTravel = fminf(leftForward, rightBackward);
    if (recovery == SPIN) {
      if (clear && (!escapeLeftOpening || spinTravel >= 15.f)) {
        escapeLeftOpening = false;
        openingSamples = 0;
        approachOpening = false;
        recovery = TRACK;
        return false;
      }
      // Allow for the bridge reversal interval before judging the spin.
      if ((elapsed >= SETTLE_MS + 200 && spinTravel < 5.f) ||
          elapsed >= SETTLE_MS + 500) beginRecovery(BACK_OUT);
    } else {
      const float retreat = fmaxf(reverseLeft - odometry.pose.left,
                                  reverseRight - odometry.pose.right);
      if (retreat >= 65.f || elapsed >= SETTLE_MS + 650) beginRecovery(SPIN);
    }
    // Reduce torque on each released wheel independently, including when
    // its partner is still wedged. Keep both at breakaway torque for backup.
    const int rolling = settings.power < 120 ? settings.power : 120;
    if (recovery == SPIN)
      requestMotor(leftForward >= 5.f ? rolling : settings.power,
                   rightBackward >= 5.f ? -rolling : -settings.power);
    else
      requestMotor(-settings.power, -settings.power);
    navigationState = recovery == SPIN ? "WALL_RECOVERY_SPIN_RIGHT" : "WALL_RECOVERY_REVERSE";
    return true;
  }
  int openingSamples = 0;
  float lastLeft = 10, sideRate = 0;
  bool testOnly=false,exitArmed=false,frontBlocked=false;
  uint32_t floorAt=0,sideSequence=0,leftAt=0,lastSideSequence=0;
  unsigned sideCount=0;
  uint8_t stripeMask=0;
  uint32_t stripeAt=0;
  float floorPath=0,entryTravel=0,entryHeading=0,stripeClearedAt=0;
};
