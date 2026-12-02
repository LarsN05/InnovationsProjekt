#include "movement-functions.h"
#include "shared-globals.h"
#include "qtr-sensor-util.h"
#include "onboard-led.h"
#include "config.h"
#include "src/motorshield/motorshield.h"
#include "analysis-log.h"

extern Motorshield shield;

constexpr uint32_t minTurnTimeMs = 400; //should ensure a minimal turn of atleast 120°
constexpr uint32_t turnTimeOutMs = 5000; //constant for the maximum time a turn should be attempted for
constexpr uint32_t allignementMs = 500; //constant for the allignement reversal time
constexpr uint16_t reversalSpeed = 600; //speed for reversal
constexpr uint32_t allignementTimeOutMs = 3000; // timout for reversal in allignOnCheckpoint
constexpr float rpmAccuracy = 4; // allowed deviation from the target rpm
constexpr uint32_t spinUpTimeOutMs = 10000; // maximum time for the motor to reach the target rpm
constexpr uint32_t rpmStableMs = 300; // the rpm has to stay within rpmAccuracy for this long

bool missionAborted(){
  return !robotMotionEnabled && !testShotActive; // a web test shot runs while the robot stands still
}

void abortMission(){
  shield.motor(driveMotorLeft).brake();
  shield.motor(driveMotorRight).brake();
  shield.motor(revolverMotorNumber).brake();
  adjustSpeed(0);                              // updateEncodedMotor() brakes the shooter on its next call
  shield.motor(encodedMotorNumber).brake();
}

bool missionWait(uint32_t ms){
  const uint32_t startMs = millis();
  while(true){
    if(missionAborted()){
      abortMission();
      return false;
    }
    const uint32_t elapsedMs = millis() - startMs;
    if(elapsedMs >= ms){
      return true;
    }
    const uint32_t remainingMs = ms - elapsedMs;
    encodedMotorDelay(remainingMs < 5 ? remainingMs : 5); // keeps the shooter speed regulated while waiting
  }
}

static float batteryCompensationFactor = 1.0f;

void updateBatteryCompensation(){
  // While monitoring is enabled the web task owns the ADC, so use its cached value instead of reading again.
  const float batteryV = enableSupplyAndM1M2CurrentMonitoring ? batteryVoltageV : shield.batteryVoltage();
  if(!isfinite(batteryV) || batteryV < minValidBatteryVoltageV){
    batteryCompensationFactor = 1.0f;
  }
  else{
    batteryCompensationFactor = constrain(nominalBatteryVoltageV / batteryV, 0.8f, 1.3f);
  }
}

int compensateForBattery(int speed){
  return constrain((int)lroundf(speed * batteryCompensationFactor), -PWM_MAX_VALUE, PWM_MAX_VALUE);
}

bool perform180Turn(QTRSensors &qtr, Motor &motorL, Motor &motorR){
    turnLeft(motorL, motorR);


    uint32_t startOfTurn = millis(); //variable for detecting if the turn failed (took too long)
    uint16_t sensorValues[QTR_SENSOR_COUNT];
    qtr.readLineBlack(sensorValues);

    //first turn until the sensor is not on the line anymore
    while((sensorValues[2] > BLACKLINE_THRESHOLD) && millis() - startOfTurn < turnTimeOutMs){
      if(!missionWait(10)) return false;
      qtr.readLineBlack(sensorValues);
    }

    //turn until the it detects the line again with minturntime to make sure it doesn't stop at a perpendicular line
    while(((sensorValues[2] < BLACKLINE_THRESHOLD) || (millis() - startOfTurn < minTurnTimeMs)) && millis() - startOfTurn < turnTimeOutMs){
      if(!missionWait(10)) return false;
      qtr.readLineBlack(sensorValues);
    }

    //ensure that the sensor is centered on the line
    /*while((sensorValues[3] > BLACKLINE_THRESHOLD || sensorValues[1] > BLACKLINE_THRESHOLD) && millis() - startOfTurn < turnTimeOutMs){
      if(sensorValues[1] > BLACKLINE_THRESHOLD){
        motorL.brake();
        motorR.brake();
        turnRight(motorL, motorR);
        while(sensorValues[1] > BLACKLINE_THRESHOLD){
          delay(10);
          qtr.readLineBlack(sensorValues);
        }
      }
      if(sensorValues[3] > BLACKLINE_THRESHOLD){
        motorL.brake();
        motorR.brake();
        turnLeft(motorL, motorR);
        while(sensorValues[3] > BLACKLINE_THRESHOLD){
          delay(10);
          qtr.readLineBlack(sensorValues);
        }
      }
      delay(10);
      qtr.readLineBlack(sensorValues);
    }*/

    motorL.brake();
    motorR.brake();

    bool turnSuccess = millis() - startOfTurn < turnTimeOutMs;

    if(!turnSuccess){
      Serial.println("180-turn error");
      return false;
    }

    //the fast turn overshoots: center the line under the middle sensor
    if(!missionWait(100)) return false;
    centerOnLine(qtr, motorL, motorR);
    if(missionAborted()) return false; // a centering timeout alone does not stop the run

    return true;
}

bool centerOnLine(QTRSensors &qtr, Motor &motorL, Motor &motorR){
  uint16_t sensorValues[QTR_SENSOR_COUNT];
  const int center = (QTR_SENSOR_COUNT - 1) * 500; // 2000 with 5 sensors
  const uint32_t startMs = millis();
  uint8_t centeredReads = 0;
  updateBatteryCompensation();
  const int speed = compensateForBattery(centerTurnSpeed);

  while(millis() - startMs < centerTimeOutMs){
    const int position = qtr.readLineBlack(sensorValues);
    const int error = position - center; // > 0: line is on the left side (sensor 4)
    if(abs(error) <= centerTolerance){
      if(++centeredReads >= 3){
        Serial.printf("centerOnLine: centered (position %d) after %lu ms\n", position, millis() - startMs);
        return true;
      }
      if(!missionWait(20)) return false;
      continue;
    }
    centeredReads = 0;
    //short pulse towards the line, then brake and let the robot settle before the next reading
    if(error > 0){
      motorL.setSpeed(-speed);
      motorR.setSpeed(speed);
    }
    else{
      motorL.setSpeed(speed);
      motorR.setSpeed(-speed);
    }
    if(!missionWait(centerPulseMs)) return false;
    motorL.brake();
    motorR.brake();
    if(!missionWait(40)) return false;
  }
  motorL.brake();
  motorR.brake();
  Serial.println("centerOnLine: timeout, not centered");
  return false;
}

bool turnToLineOffset(QTRSensors &qtr, Motor &motorL, Motor &motorR, int targetOffset, uint32_t timeoutMs){
  uint16_t sensorValues[QTR_SENSOR_COUNT];
  const int center = (QTR_SENSOR_COUNT - 1) * 500; // 2000 with 5 sensors
  const bool turnRight = targetOffset > 0;         // turning right moves the line to the left side (larger position)
  updateBatteryCompensation();
  const int speed = compensateForBattery(centerTurnSpeed);
  const uint32_t startMs = millis();
  uint8_t reachedReads = 0;
  int offset = 0;

  while(millis() - startMs < timeoutMs){
    offset = qtr.readLineBlack(sensorValues) - center;
    const bool reached = turnRight ? offset >= targetOffset : offset <= targetOffset;
    if(reached){
      if(++reachedReads >= 2){
        motorL.brake();
        motorR.brake();
        Serial.printf("turnToLineOffset: reached offset %d (target %d) after %lu ms\n", offset, targetOffset, millis() - startMs);
        return true;
      }
      if(!missionWait(20)) return false;
      continue;
    }
    reachedReads = 0;
    //short pulse, then brake and let the robot settle before the next reading
    motorL.setSpeed(turnRight ? speed : -speed);
    motorR.setSpeed(turnRight ? -speed : speed);
    if(!missionWait(centerPulseMs)) return false;
    motorL.brake();
    motorR.brake();
    if(!missionWait(40)) return false;
  }
  motorL.brake();
  motorR.brake();
  Serial.printf("turnToLineOffset: timeout at offset %d (target %d)\n", offset, targetOffset);
  return false;
}

bool squareOnCrossLine(QTRSensors &qtr, Motor &motorL, Motor &motorR, int speed, uint32_t timeoutMs){
  uint16_t sensorValues[QTR_SENSOR_COUNT];
  updateBatteryCompensation();
  const int s = compensateForBattery(speed);
  const uint32_t startMs = millis();

  while(millis() - startMs < timeoutMs){
    qtr.readLineBlack(sensorValues);
    const bool leftOnLine = sensorValues[leftOuterSensor] > BLACKLINE_THRESHOLD;
    const bool rightOnLine = sensorValues[rightOuterSensor] > BLACKLINE_THRESHOLD;
    if(leftOnLine && rightOnLine){
      motorL.brake();
      motorR.brake();
      Serial.printf("squareOnCrossLine: square after %lu ms\n", millis() - startMs);
      return true;
    }
    //each wheel moves only while the outer sensor on its side is still off the cross line
    if(leftOnLine) motorL.brake(); else motorL.setSpeed(s);
    if(rightOnLine) motorR.brake(); else motorR.setSpeed(s);
    if(!missionWait(5)) return false;
  }
  motorL.brake();
  motorR.brake();
  Serial.println("squareOnCrossLine: timeout, not square");
  return false;
}

bool allignOnCheckpoint(PIDController &pid, QTRSensors &qtr, Motor &motorL, Motor &motorR){
  
  uint16_t sensorValues[QTR_SENSOR_COUNT];
  uint32_t startMs = millis();
  uint32_t periodMs = 1000/max(driveLoopHzTarget, 1);

  //follow the line for a short time to ensure proper allignement
  while(millis() - startMs < allignementMs){
    int position = qtr.readLineBlack(qtrSensorValues);
    float signal = calculatePIDstep(pid, position);
    setMotorSpeeds(signal, motorL, motorR);
    if(!missionWait(periodMs)) return false;
  }
  motorL.brake();
  motorR.brake();
  updateBatteryCompensation();
  motorL.setSpeed(compensateForBattery(-reversalSpeed));
  motorR.setSpeed(compensateForBattery(-reversalSpeed));
  qtr.readLineBlack(sensorValues);

  //reverse until line is detected again
  while(sensorValues[0] < BLACKLINE_THRESHOLD && millis() - startMs < allignementTimeOutMs){
      if(!missionWait(10)) return false;
      qtr.readLineBlack(sensorValues);
  }
  
  motorL.brake();
  motorR.brake();


  bool allignementSuccess = millis() - startMs < allignementTimeOutMs;
  
  if(!allignementSuccess){
    Serial.println("allignement error");
  }

  return allignementSuccess;
}

static volatile long encoderTicks = 0;
static bool encodedMotorRegulated = false; // true while adjustSpeed() controls the motor
static float encodedMotorTargetRpm = 0;
static float encodedMotorIntegral = 0;     // I part of the speed controller in duty
static float encodedMotorMeasuredRpm = 0;
static float encodedMotorOutput = 0;       // last duty sent to the motor, for debugging

static void IRAM_ATTR encoderIsr(){
  encoderTicks += digitalRead(ENCODER_B_PIN) ? 1 : -1; // channel B tells the direction on a rising edge of A
}

void initEncodedMotor(){
  pinMode(ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN), encoderIsr, RISING);
}

// speed: -100..100 (%), Vorzeichen = Richtung
void encodedMotorSetSpeed(int speed){
  speed = constrain(speed, -100, 100);
  encodedMotorRegulated = false;
  shield.motor(encodedMotorNumber).setSpeed(speed * encodedMotorMaxDuty / 100);
}

// rpm: Sollgeschwindigkeit an der Abtriebswelle, Vorzeichen = Richtung
void adjustSpeed(int rpm){
  rpm = constrain(rpm, -encodedMotorMaxRpm, encodedMotorMaxRpm);
  if(rpm != 0 && abs(rpm) < encodedMotorMinRpm){
    rpm = (rpm > 0) ? encodedMotorMinRpm : -encodedMotorMinRpm;
  }
  //restart the controller from zero when stopping or changing direction
  if(rpm == 0 || (rpm > 0) != (encodedMotorTargetRpm > 0)){
    encodedMotorIntegral = 0;
  }
  encodedMotorTargetRpm = rpm;
  encodedMotorRegulated = true; // updateEncodedMotor() brakes on rpm == 0, so this is safe to call from the web task
}

void updateEncodedMotor(){
  static uint32_t lastUpdateMs = 0;
  static long tickHistory[encoderRpmWindow] = {0};
  static uint32_t timeHistoryMs[encoderRpmWindow] = {0};
  static uint8_t historyIndex = 0;
  uint32_t nowMs = millis();
  if(nowMs - lastUpdateMs < encoderUpdatePeriodMs){
    return;
  }
  float dt = (nowMs - lastUpdateMs) / 1000.0f;
  lastUpdateMs = nowMs;

  //rpm over the last encoderRpmWindow updates: a single 20 ms window holds too few ticks at low rpm
  long ticks = encoderTicks; // 32 bit read is atomic on the ESP32
  float windowS = (nowMs - timeHistoryMs[historyIndex]) / 1000.0f;
  encodedMotorMeasuredRpm = encoderDirection * (ticks - tickHistory[historyIndex]) / encoderTicksPerRev / windowS * 60.0f;
  tickHistory[historyIndex] = ticks;
  timeHistoryMs[historyIndex] = nowMs;
  historyIndex = (historyIndex + 1) % encoderRpmWindow;

  if(!encodedMotorRegulated){
    return;
  }
  if(encodedMotorTargetRpm == 0){
    shield.motor(encodedMotorNumber).brake();
    encodedMotorRegulated = false;
    encodedMotorOutput = 0;
    return;
  }

  //feedforward: the duty the motor roughly needs for this rpm without load
  float direction = (encodedMotorTargetRpm > 0) ? 1.0f : -1.0f;
  float feedforward = direction * encoderStartDuty + encoderFeedforward * encodedMotorTargetRpm;

  //PI: too slow -> more power, too fast -> less power
  float error = encodedMotorTargetRpm - encodedMotorMeasuredRpm;
  float output = feedforward + encoderSpeedKp * error + encodedMotorIntegral;

  //never drive against the target direction: too fast -> less power down to 0, the motor slows down by itself
  float minOutput = (direction > 0) ? 0.0f : (float)-encodedMotorMaxDuty;
  float maxOutput = (direction > 0) ? (float)encodedMotorMaxDuty : 0.0f;

  //integral windup prevention: stop integrating while the output is clipped in the direction of the error
  bool clippedHigh = output >= maxOutput && error > 0;
  bool clippedLow = output <= minOutput && error < 0;
  if(!clippedHigh && !clippedLow){
    encodedMotorIntegral += encoderSpeedKi * error * dt;
  }

  //breakaway: a standing motor gets at least encoderBreakawayDuty, otherwise the I part needs seconds to overcome static friction
  bool stalled = fabs(encodedMotorMeasuredRpm) < 1.0f;
  if(stalled && direction * output < encoderBreakawayDuty){
    output = direction * encoderBreakawayDuty;
  }

  output = constrain(output, minOutput, maxOutput);
  encodedMotorOutput = output;
  shield.motor(encodedMotorNumber).setSpeed((int)output);
}

// wie delay(), aber der Encoder-Motor wird waehrenddessen weiter geregelt
void encodedMotorDelay(uint32_t ms){
  uint32_t startMs = millis();
  while(millis() - startMs < ms){
    updateEncodedMotor();
#if ENCODER_MOTOR_TEST_MODE
    printEncodedMotorDebug(); // controller state every 200 ms, also while setup() is running
#endif
    delay(1);
  }
}

void runEncodedMotor(int rpm, uint32_t durationMs){
  adjustSpeed(rpm);
  encodedMotorDelay(durationMs);
  adjustSpeed(0);
  shield.motor(encodedMotorNumber).brake();
}

float encodedMotorRpm(){
  return encodedMotorMeasuredRpm;
}

float encodedMotorTargetRpmValue(){
  return encodedMotorTargetRpm;
}

long encodedMotorTicks(){
  return encoderTicks;
}

float encodedMotorDutyValue(){
  return encodedMotorOutput;
}

float encodedMotorIntegralValue(){
  return encodedMotorIntegral;
}

static QTRSensors barrierSensor;
static const uint8_t barrierSensorPins[] = {BARRIER_SENSOR_PIN};

void initBarrierSensor(){
  barrierSensor.setTypeRC();
  barrierSensor.setSensorPins(barrierSensorPins, 1);
  barrierSensor.setTimeout(barrierTimeoutUs);
}

uint16_t readBarrierSensor(){
  uint16_t value = 0;
  barrierSensor.read(&value);
  barrierValueUs = value; // last reading, shown in the web interface telemetry
  return value;
}

bool barrierDetected(){
  return readBarrierSensor() < barrierThreshold;
}

void printEncodedMotorDebug(){
  static uint32_t lastPrintMs = 0;
  static uint32_t lastLoopCount = 0;
  static uint32_t loopCount = 0;
  ++loopCount;
  uint32_t nowMs = millis();
  if(nowMs - lastPrintMs < 200){
    return;
  }
  float loopHz = (loopCount - lastLoopCount) * 1000.0f / (nowMs - lastPrintMs);
  lastPrintMs = nowMs;
  lastLoopCount = loopCount;
  Serial.printf("t=%lu soll=%.0f ist=%.1f ticks=%ld duty=%.0f I=%.0f A=%d B=%d loopHz=%.0f\n",
                nowMs, encodedMotorTargetRpm, encodedMotorMeasuredRpm, (long)encoderTicks, encodedMotorOutput,
                encodedMotorIntegral, digitalRead(ENCODER_A_PIN), digitalRead(ENCODER_B_PIN), loopHz);
}

// Turns the revolver until the next cube reaches the barrier sensor. A cube counts only when the sensor goes
// from free to blocked, so a cube stuck at the sensor does not stop the revolver at once.
// Jam handling: no new cube within revolverJamMs -> brake, turn backwards briefly (frees a clamped cube),
// then forwards again. After revolverMaxUnjamTries the shot is skipped (returns false).
// Results of the last turnUntilPackage() for the analysis log
static uint32_t lastRevolverMs = 0;
static uint8_t lastUnjamTries = 0;
static bool lastBlockedAtStart = false;
static uint16_t lastBarrierAtStart = 0;
static float shotRpmMin = 0; // lowest rpm while the cube goes through (analysis log)

static void trackShotRpm(){
  const float rpm = encodedMotorRpm();
  if(rpm < shotRpmMin){
    shotRpmMin = rpm;
  }
}

bool turnUntilPackage(){
  static bool firstCubeDone = false; // the first cube after power-on needs longer: the revolver fills up first
  const uint32_t jamMs = firstCubeDone ? revolverJamMs : revolverFirstCubeJamMs;
  Motor &revolver = shield.motor(revolverMotorNumber);
  lastBarrierAtStart = readBarrierSensor();
  Serial.printf("turnUntilPackage: start, barrier sensor %u us (threshold %u)\n", lastBarrierAtStart, barrierThreshold);
  // A cube counts only when the sensor was clearly free before (above barrierFreeThreshold) and then reads
  // barrierConfirmReads times in a row below barrierThreshold, after at least revolverMinTurnMs of turning.
  // The gap between the two thresholds stops flickering readings near the threshold from stopping the revolver early.
  bool sensorWasFree = lastBarrierAtStart > barrierFreeThreshold;
  uint8_t blockedReads = 0;
  lastBlockedAtStart = lastBarrierAtStart < barrierThreshold;
  if(!sensorWasFree){
    Serial.println("turnUntilPackage: sensor blocked at the start (package stuck?), waiting until it clears");
  }
  revolver.setSpeed(revolverStartBoostSpeed); // short push, then revolverTurnSpeed (see config.h)
  const uint32_t startMs = millis();
  uint32_t segmentStartMs = startMs; // start of the current forward turn
  bool boosting = true;
  int turnSpeed = revolverTurnSpeed; // rises after every try without a cube
  uint8_t unjamTries = 0;
  bool pakageDetected = false;
  while(!pakageDetected){
    if(!missionWait(5)){ // Stop pressed: abortMission() already braked the revolver
      lastRevolverMs = millis() - startMs;
      lastUnjamTries = unjamTries;
      return false;
    }
    trackShotRpm();
    if(shootingTimeUp()){ // time limit: stop searching for a cube
      break;
    }
    if(boosting && millis() - segmentStartMs >= revolverStartBoostMs){
      revolver.setSpeed(turnSpeed);
      boosting = false;
    }
    const uint16_t barrierUs = readBarrierSensor();
    if(barrierUs > barrierFreeThreshold){
      sensorWasFree = true;
    }
    blockedReads = barrierUs < barrierThreshold ? min<uint8_t>(blockedReads + 1, 255) : 0;
    pakageDetected = sensorWasFree && blockedReads >= barrierConfirmReads && millis() - startMs >= revolverMinTurnMs;
    if(pakageDetected || millis() - segmentStartMs < jamMs){
      continue;
    }
    // no cube for revolverJamMs: jammed (or empty)
    if(unjamTries >= revolverMaxUnjamTries){
      break;
    }
    ++unjamTries;
    Serial.printf("turnUntilPackage: no cube for %lu ms, revolver jammed? turning back (try %u/%u)\n",
                  (unsigned long)jamMs, unjamTries, revolverMaxUnjamTries);
    revolver.brake();
    if(!missionWait(100)) return false;
    revolver.setSpeed(-revolverUnjamSpeed);
    if(!missionWait(revolverUnjamReverseMs)) return false;
    revolver.brake();
    if(!missionWait(150)) return false;
    sensorWasFree = readBarrierSensor() > barrierFreeThreshold; // a cube now in front only counts after the sensor was free once
    blockedReads = 0;
    // next forward try stronger: the revolver may be too weak / slow to reach the next cube at the normal speed
    turnSpeed = min(revolverTurnSpeed + unjamTries * revolverSpeedStepPerTry, revolverMaxTurnSpeed);
    Serial.printf("turnUntilPackage: forward again at %d\n", turnSpeed);
    revolver.setSpeed(max(revolverStartBoostSpeed, turnSpeed));
    boosting = true;
    segmentStartMs = millis();
  }
  revolver.brake();
  lastRevolverMs = millis() - startMs;
  lastUnjamTries = unjamTries;
  if(pakageDetected){
    firstCubeDone = true;
  }
  Serial.printf("turnUntilPackage: %s after %lu ms (%u unjam tries)\n",
                pakageDetected ? "package detected" : "no package, gave up (jammed or empty)",
                millis() - startMs, unjamTries);
  encodedMotorDelay(50); // the follow-through in shootSequence keeps the shooter running afterwards
  return pakageDetected;
}

bool lastShotNoCube = false;

bool shootingTimeUp(){
  static bool announced = false;
  if(shootingTimeLimitMs == 0 || testShotActive || millis() < shootingTimeLimitMs){
    return false;
  }
  if(!announced){
    announced = true;
    Serial.printf("Time limit %lu s reached: no more shooting, driving back to the distribution center\n",
                  (unsigned long)(shootingTimeLimitMs / 1000));
  }
  return true;
}

// Ends the analysis log entry of a shot (no effect while no analysis run is recording).
static void finishShotLog(ShotInfo &info){
  shotPhase = ShotPhaseNone;
  currentShotId = 0;
  endShotLog(info);
}

bool shootSequence(bool switchRight, int rpm, bool stopShooterAfter){
  // analysis log: what is known before the shot
  lastShotNoCube = false;
  ShotInfo info{};
  info.shotId = beginShotLog();
  info.testShot = testShotActive;
  info.house = shotContextHouse;
  info.row = shotContextRow;
  info.slot = shotContextSlot;
  info.right = switchRight;
  info.targetRpm = rpm;
  info.startMs = millis();
  if(info.shotId != 0){
    // the web task owns the ADC while monitoring is on; otherwise one quick reading here
    info.batteryV = enableSupplyAndM1M2CurrentMonitoring ? batteryVoltageV : shield.batteryVoltage();
  }
  shotPhase = ShotPhaseSpinUp;

  adjustSpeed(rpm);
  // center while the revolver brings the cube; the side is set switchSortDelayMs after the cube.
  // Approach via the right side (the center is only exact from there), the center follows during the spin-up
  if(enableSlideSwitch){
    setSwitchAngle(switchRightDeg);
  }
  bool switchCentered = !enableSlideSwitch;
  uint32_t startMs = millis();
  uint32_t stableSinceMs = startMs;      // since when the rpm is within rpmAccuracy of the target
  uint32_t aboveMinSinceMs = startMs;    // since when the rpm is above minShotRpm
  bool rpmReached = false;
  constexpr uint8_t rpmWindowSize = rpmStableMs / 10; // rpm of the last rpmStableMs, for the analysis log
  float rpmWindow[rpmWindowSize];
  uint8_t rpmWindowCount = 0;
  uint8_t rpmWindowNext = 0;
  //wait until the rpm stays close to the target for rpmStableMs
  while(!rpmReached && millis() - startMs < spinUpTimeOutMs){
    if(!missionWait(10)){ // Stop pressed: abortMission() already stopped the shooter
      info.aborted = true;
      info.spinUpMs = millis() - startMs;
      finishShotLog(info);
      return false;
    }
    if(shootingTimeUp()){ // time limit: cancel this shot before a cube comes
      info.aborted = true;
      info.spinUpMs = millis() - startMs;
      finishShotLog(info);
      return false;
    }
    if(!switchCentered && millis() - startMs >= switchCenterApproachMs){
      setSwitchCenter();
      switchCentered = true;
    }
    const float measured = encodedMotorRpm();
    rpmWindow[rpmWindowNext] = measured;
    rpmWindowNext = (rpmWindowNext + 1) % rpmWindowSize;
    if(rpmWindowCount < rpmWindowSize){
      ++rpmWindowCount;
    }
    if(fabs(encodedMotorTargetRpmValue() - measured) > rpmAccuracy){
      stableSinceMs = millis();
    }
    if(fabs(measured) < minShotRpm){
      aboveMinSinceMs = millis();
    }
    rpmReached = millis() - stableSinceMs >= rpmStableMs;
  }
  if(!switchCentered){
    setSwitchCenter();
  }
  //exact rpm not reached in time: still shoot if the shooter runs steadily above minShotRpm
  const bool aboveMinimum = millis() - aboveMinSinceMs >= rpmStableMs;
  const bool fire = rpmReached || aboveMinimum;
  Serial.printf("shootSequence: target %.0f rpm, measured %.1f rpm, %s\n",
                encodedMotorTargetRpmValue(), encodedMotorRpm(),
                rpmReached ? "rpm reached" : (aboveMinimum ? "rpm NOT reached, but above minimum -> shooting anyway"
                                                           : "rpm NOT reached and below minimum -> shot skipped"));

  // analysis log: shooter state at the moment the revolver starts
  info.spinUpMs = millis() - startMs;
  info.rpmReached = rpmReached;
  info.aboveMinimum = aboveMinimum;
  info.fired = fire;
  info.rpmAtFire = encodedMotorRpm();
  info.dutyAtFire = encodedMotorDutyValue();
  info.integralAtFire = encodedMotorIntegralValue();
  if(rpmWindowCount > 0){
    float sum = 0, sumSq = 0;
    info.rpmMin = rpmWindow[0];
    info.rpmMax = rpmWindow[0];
    for(uint8_t i = 0; i < rpmWindowCount; ++i){
      sum += rpmWindow[i];
      sumSq += rpmWindow[i] * rpmWindow[i];
      info.rpmMin = min(info.rpmMin, rpmWindow[i]);
      info.rpmMax = max(info.rpmMax, rpmWindow[i]);
    }
    info.rpmMean = sum / rpmWindowCount;
    info.rpmStd = sqrtf(max(0.0f, sumSq / rpmWindowCount - info.rpmMean * info.rpmMean));
  }
  shotRpmMin = info.rpmAtFire;

  bool success = false;
  if(fire){
    shotPhase = ShotPhaseRevolver;
    success = turnUntilPackage();
    lastShotNoCube = !success && !missionAborted(); // revolver turned (incl. unjam tries) but no cube reached the sensor
    info.revolverMs = lastRevolverMs;
    info.unjamTries = lastUnjamTries;
    info.blockedAtStart = lastBlockedAtStart;
    info.barrierAtStart = lastBarrierAtStart;
    info.packageDetected = success;
  }

  // cube came: switch stays in the center for switchSortDelayMs, then turns to the side of this shot
  shotPhase = ShotPhaseFollowThrough;
  if(success){
    const uint32_t sortStartMs = millis();
    while(millis() - sortStartMs < switchSortDelayMs){
      if(!missionWait(10)){
        info.aborted = true;
        break;
      }
      trackShotRpm();
    }
    if(!info.aborted){
      setSwitch(!switchRight); // only moves the servo if enableSlideSwitch
    }
  }

  // keep the shooter running while the package leaves
  const uint32_t followStartMs = millis();
  while(millis() - followStartMs < shotFollowThroughMs){
    if(!missionWait(10)){
      info.aborted = true;
      break;
    }
    trackShotRpm();
  }
  info.rpmDropMin = shotRpmMin;
  info.rpmAfter = encodedMotorRpm();
  if(stopShooterAfter){
    adjustSpeed(0);
  }
  if(missionAborted()){
    info.aborted = true;
  }
  finishShotLog(info);
  return success && !missionAborted();
}

// Moves the switch servo to an absolute angle. Works even while enableSlideSwitch is false
// (used by the web interface buttons to test the servo and find the right angles).
// minimum = 144, 140
// maximum = 175, 185
float setSwitchAngle(float deg){
  deg = constrain(deg, 0.0f, slideSwitchRangeDeg);
  ShieldServo &switchServo = shield.servo(slideSwitchServo);
  switchServo.setAngleRange(slideSwitchRangeDeg);
  switchServo.setAngle(deg);
  return deg;
}

// Moves the switch servo to the left or right slide. Does nothing while enableSlideSwitch is false (config.h).
void setSwitchCenter(){
  if(!enableSlideSwitch){
    return;
  }
  setSwitchAngle(switchCenterDeg);
}

void setSwitch(bool left){
  if(!enableSlideSwitch){
    return;
  }
  setSwitchAngle(left ? switchLeftDeg : switchRightDeg);
}
