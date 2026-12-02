#include "mission.h"

#include "config.h"
#include "movement-functions.h"
#include "shared-globals.h"
#include "src/motorshield/motorshield.h"
#include "qtr-sensor-util.h"
#include "onboard-led.h"
#include "buzzer.h"
#include "analysis-log.h"

#include <Arduino.h>

extern Motorshield shield;

namespace
{

// ---------------------------------------------------------------------------
// Drive helpers
// ---------------------------------------------------------------------------

void brakeDrive(MissionContext &ctx)
{
    ctx.motorL.brake();
    ctx.motorR.brake();
    leftMotorSpeed = 0;
    rightMotorSpeed = 0;
}

// One control step of a straight move: ramps the speed up, scales it for the battery voltage
// and, when steering, keeps the robot on the line with the PID (forward only, the sensor bar is at the front).
void driveStep(MissionContext &ctx, int speed, uint32_t moveStartMs, bool steer)
{
    constexpr float rampStartFraction = 0.7f; // start high enough to overcome static friction
    const uint32_t elapsedMs = millis() - moveStartMs;
    const float ramp = (elapsedMs >= moveRampMs)
                           ? 1.0f
                           : rampStartFraction + (1.0f - rampStartFraction) * (float)elapsedMs / (float)moveRampMs;
    const int base = compensateForBattery((int)(speed * ramp));

    const int position = ctx.qtr.readLineBlack(qtrSensorValues);
    updateLineStatus();

    int correction = 0;
    if (steer && speed > 0)
    {
        correction = (int)calculatePIDstep(ctx.pid, position);
    }

    leftMotorSpeed = constrain(base + correction, -PWM_MAX_VALUE, PWM_MAX_VALUE);
    rightMotorSpeed = constrain(base - correction, -PWM_MAX_VALUE, PWM_MAX_VALUE);
    ctx.motorL.setSpeed(leftMotorSpeed);
    ctx.motorR.setSpeed(rightMotorSpeed);
}

enum class CrossLine
{
    Reach, // drive until all sensors see black
    Leave  // drive until the sensors no longer all see black
};

// Drives straight (negative speed = backwards) until the checkpoint cross line is reached or left,
// then keeps going for extraMs and brakes. Returns false on Stop or if the cross line was not found in time.
bool driveFromCrossLine(MissionContext &ctx, int speed, CrossLine edge, uint32_t extraMs,
                        uint32_t timeoutMs = crossLineTimeoutMs, bool allowSteer = true)
{
    const bool steer = allowSteer && speed > 0; // false = drive straight (keeps a sideways offset from the line)
    ctx.pid.reset();
    const uint32_t startMs = millis();

    bool found = false;
    while (millis() - startMs < timeoutMs)
    {
        driveStep(ctx, speed, startMs, steer);
        const bool onCrossLine = (lineStatus == STOP);
        if (onCrossLine == (edge == CrossLine::Reach))
        {
            found = true;
            break;
        }
        if (!missionWait(5))
        {
            return false;
        }
    }
    if (!found)
    {
        brakeDrive(ctx);
        Serial.printf("Mission: cross line not %s within %lu ms\n",
                      edge == CrossLine::Reach ? "reached" : "left", (unsigned long)timeoutMs);
        return false;
    }

    const uint32_t extraStartMs = millis();
    while (millis() - extraStartMs < extraMs)
    {
        driveStep(ctx, speed, startMs, steer);
        if (!missionWait(5))
        {
            return false;
        }
    }
    brakeDrive(ctx);
    return true;
}

// Spins on the spot for durationMs (speed > 0 = turn right, < 0 = turn left), then brakes.
bool turnOnSpotFor(MissionContext &ctx, int speed, uint32_t durationMs)
{
    const int s = compensateForBattery(speed);
    ctx.motorL.setSpeed(s);
    ctx.motorR.setSpeed(-s);
    const bool ok = missionWait(durationMs);
    brakeDrive(ctx);
    return ok;
}

// Follows the line (PID steering) for durationMs, then brakes.
bool followLineFor(MissionContext &ctx, int speed, uint32_t durationMs)
{
    ctx.pid.reset();
    const uint32_t startMs = millis();
    while (millis() - startMs < durationMs)
    {
        driveStep(ctx, speed, startMs, true);
        if (!missionWait(5))
            return false;
    }
    brakeDrive(ctx);
    return true;
}

// Small turn for a row (RowMove::TurnRight), measured with the line sensors (see rowTurnLineOffset in config.h).
// rowTurnByLine remembers how the turn was made, so turnBackFromRow undoes it the same way.
bool rowTurnByLine = false;

bool turnForRow(MissionContext &ctx)
{
    // 1. Off the cross line backwards: on the cross line all sensors are black, the line position means nothing
    const bool offCrossLine = driveFromCrossLine(ctx, -turnAlignSpeed, CrossLine::Leave, rowTurnBackOffExtraMs);
    if (missionAborted())
        return false;
    rowTurnByLine = offCrossLine;
    if (!offCrossLine)
    {
        Serial.println("Row turn: could not leave the cross line, time based turn instead");
        return turnOnSpotFor(ctx, rowTurnSpeed, rowTurnMs) && missionWait(200);
    }
    if (!missionWait(150))
        return false;
    // 2. Turn right in pulses until the line is rowTurnLineOffset from the middle (a timeout keeps the angle reached)
    turnToLineOffset(ctx.qtr, ctx.motorL, ctx.motorR, rowTurnLineOffset, rowTurnTimeoutMs);
    if (missionAborted())
        return false;
    return missionWait(200);
}

bool turnBackFromRow(MissionContext &ctx)
{
    if (!rowTurnByLine)
        return turnOnSpotFor(ctx, -rowTurnSpeed, rowTurnMs) && missionWait(100);
    // turn back in pulses until the line is centered, then forward onto the cross line again
    centerOnLine(ctx.qtr, ctx.motorL, ctx.motorR); // a centering timeout does not stop the run
    if (missionAborted())
        return false;
    if (!missionWait(100))
        return false;
    if (!driveFromCrossLine(ctx, turnAlignSpeed, CrossLine::Reach, 0))
        return false;
    return missionWait(100);
}

// Fires every balcony row planned for this cross line (shotPlan in config.h), in order, and every shot
// of each row (shots in config.h). Before a row the robot moves as given by its RowMove.
// The shooter keeps spinning between the shots and rows of a house (also while driving to the next row).
// It only stops after the last row of a house, before the robot drives on to the next house.
// A missed shot does not stop the run.
// Revolver empty: emptyRevolverSkipAfterShots shots in a row without a cube -> no more shooting this run
uint8_t shotsWithoutCubeInRow = 0;
bool revolverEmpty = false;

bool shootPlannedShots(MissionContext &ctx, int checkpointNumber, bool afterTurn)
{
    if (revolverEmpty || shootingTimeUp())
        return true;
    constexpr size_t planLength = sizeof(shotPlan) / sizeof(shotPlan[0]);
    for (size_t p = 0; p < planLength; ++p)
    {
        if (revolverEmpty || shootingTimeUp())
            break; // revolver ran empty / time limit reached in an earlier row of this cross line
        const RowStop &stop = shotPlan[p];
        if (stop.checkpoint != checkpointNumber || stop.afterTurn != afterTurn)
            continue;
        if (stop.row < 0 || stop.row >= balconyRowCount)
        {
            Serial.printf("Shot plan: row %d does not exist, skipped\n", stop.row + 1);
            continue;
        }
        if (stop.move == RowMove::FollowLine)
        {
            updateBatteryCompensation();
            if (!followLineFor(ctx, shotDriveSpeed, thirdBalconyDriveMs))
                return false;
            if (!missionWait(200)) // let the robot settle before shooting
                return false;
        }
        else if (stop.move == RowMove::TurnRight)
        {
            if (!turnForRow(ctx))
                return false;
        }
        // Shooter stays on after this row if the next row belongs to the same house; off between houses
        const bool nextRowSameHouse = (p + 1 < planLength) && shotPlan[p + 1].house == stop.house;
        // Shot order alternates from row to row (snake): 1st row of the run bottom -> top, 2nd row top -> bottom,
        // 3rd row bottom -> top again, ... across all houses.
        const bool topDown = (p % 2) == 1;
        const int count = shotsPerRow[stop.row];
        for (int n = 0; n < count; ++n)
        {
            const int i = topDown ? count - 1 - n : n; // index in shots[] (0 = lowest balcony)
            const Shot &shot = shots[stop.house][stop.row][i];
            const bool stopShooterAfter = (n == count - 1) && !nextRowSameHouse; // off before the next house
            Serial.printf("Shot: Haus %d, row %d, shot %d: %d rpm, %s slide\n", stop.house + 1, stop.row + 1, i + 1,
                          shot.rpm, shot.switchRight ? "right" : "left");
            shotContextHouse = stop.house; // for the analysis log
            shotContextRow = stop.row;
            shotContextSlot = i;
            const bool cubeShot = shootSequence(shot.switchRight, shot.rpm, stopShooterAfter);
            if (missionAborted())
                return false;
            if (shootingTimeUp())
            {
                adjustSpeed(0); // time limit: shooter off, the rest of the row is skipped
                break;
            }
            if (lastShotNoCube)
                ++shotsWithoutCubeInRow;
            else if (cubeShot)
                shotsWithoutCubeInRow = 0; // a cube came: count again from zero
            if (emptyRevolverSkipAfterShots > 0 && shotsWithoutCubeInRow >= emptyRevolverSkipAfterShots)
            {
                revolverEmpty = true;
                adjustSpeed(0); // shooter off, it is not needed any more
                Serial.printf("Mission: %u shots in a row without a cube, revolver empty -> skipping all remaining shots, "
                              "driving to the finish\n", shotsWithoutCubeInRow);
                break;
            }
        }
        if (stop.move == RowMove::TurnRight)
        {
            // turn back to the line direction and onto the cross line
            if (!turnBackFromRow(ctx))
                return false;
        }
    }
    return true;
}

bool hasPlannedShots(int checkpointNumber, bool afterTurn = false)
{
    if (revolverEmpty || shootingTimeUp())
        return false; // nothing left to shoot: balcony stops are skipped, checkpoint 7 only turns
    for (const RowStop &stop : shotPlan)
    {
        if (stop.checkpoint == checkpointNumber && stop.afterTurn == afterTurn)
            return true;
    }
    return false;
}

// ---------------------------------------------------------------------------
// Checkpoint actions. Return false only when the robot should stop (or Stop was pressed).
// ---------------------------------------------------------------------------

// Reverses off the cross line and shifts sideways at the same time (the robot cannot drive sideways):
// turn the nose a little away from the target side, reverse until the cross line is left + distributionBackOffExtraMs,
// turn back parallel to the line. toLeft = true: ends ~shift to the left, false: to the right.
bool backOffWithShift(MissionContext &ctx, bool toLeft)
{
    const int turnSpeed = toLeft ? rowTurnSpeed : -rowTurnSpeed; // positive = turn right
    if (distributionShiftTurnMs > 0)
    {
        if (!turnOnSpotFor(ctx, turnSpeed, distributionShiftTurnMs))
            return false;
        if (!missionWait(100))
            return false;
    }
    if (!driveFromCrossLine(ctx, -missionDriveSpeed, CrossLine::Leave, distributionBackOffExtraMs))
        return false;
    if (distributionShiftTurnMs > 0)
    {
        if (!missionWait(100))
            return false;
        if (!turnOnSpotFor(ctx, -turnSpeed, distributionShiftTurnMs))
            return false;
    }
    return true;
}

bool distributionCenterAction(MissionContext &ctx)
{
    resetMissionShotState(); // the revolver gets new cubes here
    // 1. Stop on the cross line. Rule: stand still at the marker for at least 3 s before the flap is triggered.
    brakeDrive(ctx);
    if (!missionWait(distributionStandStillMs))
        return false;
    updateBatteryCompensation();

    // 2. Back off the cross line and shift ~2 cm to the left (towards the distribution center)
    if (!backOffWithShift(ctx, true))
        return false;

    // 3. Extend the arm
    ShieldServo &arm = shield.servo(distributionServo);
    arm.setAngleRange(distributionServoRangeDeg);
    arm.setAngle(distributionServoDownDeg);
    if (!missionWait(distributionServoSettleMs))
        return false;

    // 4. Drive forward over the cross line with the arm extended: this triggers the distribution center.
    //    Line following with an offset (line under the right sensor, distributionLineTarget): the robot arrives
    //    parallel to the line and always with the same sideways offset. On the cross line itself all sensors are
    //    black, so the extra distance after it is driven straight.
    {
        const float normalTarget = ctx.pid.target;
        ctx.pid.target = (float)distributionLineTarget;
        ctx.pid.reset();
        const uint32_t startMs = millis();
        bool reached = false;
        while (millis() - startMs < crossLineTimeoutMs)
        {
            driveStep(ctx, missionDriveSpeed, startMs, true);
            if (lineStatus == STOP)
            {
                reached = true;
                break;
            }
            if (!missionWait(5))
            {
                ctx.pid.target = normalTarget;
                return false;
            }
        }
        Serial.printf("Distribution: pickup pass %s, line error %d\n", reached ? "reached the cross line" : "cross line NOT found", pidError);
        ctx.pid.target = normalTarget;
        ctx.pid.reset();
        if (!reached)
        {
            brakeDrive(ctx);
            return false;
        }
        const uint32_t extraStartMs = millis();
        while (millis() - extraStartMs < distributionForwardExtraMs)
        {
            driveStep(ctx, missionDriveSpeed, startMs, false);
            if (!missionWait(5))
                return false;
        }
        brakeDrive(ctx);
    }
    if (!missionWait(distributionDropWaitMs))
        return false;

    // 5. Drive back (straight) until the sensors are on the cross line again
    if (!driveFromCrossLine(ctx, -missionDriveSpeed, CrossLine::Reach, 0))
        return false;

    // 6. Retract the arm
    arm.setAngle(distributionServoUpDeg);
    if (!missionWait(distributionServoSettleMs))
        return false;

    // 7. Back to the center line: the same move mirrored (reverse while shifting ~2 cm to the right),
    //    then turn in short pulses until the line is under the middle sensor again
    if (!backOffWithShift(ctx, false))
        return false;
    if (!missionWait(100))
        return false;
    centerOnLine(ctx.qtr, ctx.motorL, ctx.motorR); // a centering timeout does not stop the run
    if (missionAborted())
        return false;

    // 8. Drive forward over the cross line and off it, so the line following does not count it a second time.
    //    Then line following continues to the next checkpoint.
    if (!driveFromCrossLine(ctx, missionDriveSpeed, CrossLine::Reach, 0))
        return false;
    return driveFromCrossLine(ctx, missionDriveSpeed, CrossLine::Leave, 0);
}

// Balcony cross line: brake on the line and fire the planned shots, then continue.
bool balconyShootAction(MissionContext &ctx)
{
    brakeDrive(ctx);
    if (!missionWait(200))
        return false;

    // Slid past the cross line while braking (fast line following): back slowly onto it again.
    // A timeout only means the robot shoots from where it is.
    ctx.qtr.readLineBlack(qtrSensorValues);
    updateLineStatus();
    if (lineStatus != STOP)
    {
        const uint32_t startMs = millis();
        while (lineStatus != STOP && millis() - startMs < balconyBackOntoLineTimeoutMs)
        {
            driveStep(ctx, -turnAlignSpeed, startMs, false);
            if (!missionWait(5))
                return false;
        }
        brakeDrive(ctx);
        Serial.printf("Balcony: %s after %lu ms\n", lineStatus == STOP ? "back on the cross line" : "cross line not found again",
                      millis() - startMs);
        if (!missionWait(150))
            return false;
    }
    return shootPlannedShots(ctx, checkpointCounter, false);
}

// After the 180 turn: drive forward (with line steering) until the sensors see the cross line, then align:
// straight back off the cross line plus a run-up (turnAlignRunUpMs), then forward with PID line following
// until the cross line again. The forward run-up straightens the robot, so it stops parallel to the line.
// Returns false only on Stop; if a line is not found the robot brakes and the run continues.
// findOnly = true: only step 1 (drive forward until the sensors are on the cross line), no run-up.
bool alignOnCrossLineAfterTurn(MissionContext &ctx, bool findOnly = false)
{
    // 1. Find the cross line (does not move if the sensors are already on it)
    ctx.qtr.readLineBlack(qtrSensorValues);
    updateLineStatus();
    ctx.pid.reset();
    uint32_t startMs = millis();
    while (lineStatus != STOP)
    {
        if (millis() - startMs >= turnAlignSearchMs)
        {
            brakeDrive(ctx);
            Serial.println("Mission: no cross line found after the turn, shooting Haus 3 row 1 from here");
            return true;
        }
        driveStep(ctx, turnAlignSpeed, startMs, true);
        if (!missionWait(5))
            return false;
    }
    brakeDrive(ctx);
    if (findOnly)
        return true;
    if (!missionWait(150))
        return false;

    // 2. Straight back off the cross line and further for the run-up
    if (!driveFromCrossLine(ctx, -turnAlignSpeed, CrossLine::Leave, turnAlignRunUpMs))
    {
        if (missionAborted())
            return false;
        Serial.println("Mission: could not back off the cross line after the turn, shooting Haus 3 row 1 from here");
        return true;
    }
    if (!missionWait(150))
        return false;

    // 3. Forward with PID line following until the cross line: the robot arrives straight on the line
    if (!driveFromCrossLine(ctx, turnAlignSpeed, CrossLine::Reach, 0))
    {
        if (missionAborted())
            return false;
        Serial.println("Mission: cross line not found again after the run-up, shooting Haus 3 row 1 from here");
    }
    ctx.pid.reset();
    return true;
}

// Top cross line (7): Haus 2 row 2 on the line, ~10 degree turn, Haus 2 row 3, turn back,
// 180 degree turn, align on the middle cross line under the sensors, Haus 3 row 1, drive off that line
// (so it is not counted). Haus 3 rows 2 and 3 follow at the next cross line.
bool turnAndShootAction(MissionContext &ctx)
{
    brakeDrive(ctx);
    if (!missionWait(200))
        return false;

    // No shots at this cross line (Haus 2 and 3 skipped in shotPlan): just turn 180 degrees where the robot
    // stopped and continue line following. A cross line under the sensors after the turn is not counted,
    // because checkpointLockoutMs starts when this action ends.
    if (!hasPlannedShots(turnCheckpoint, false) && !hasPlannedShots(turnCheckpoint, true))
    {
        if (enableMissionSounds)
            playSound(Sound::Turn);
        if (!perform180Turn(ctx.qtr, ctx.motorL, ctx.motorR))
            return false; // turn timed out (or Stop): the robot stops
        brakeDrive(ctx);
        ctx.pid.reset();
        return true;
    }
    if (!shootPlannedShots(ctx, turnCheckpoint, false))
        return false;
    if (!missionWait(100))
        return false;

    // Make sure the sensors are on the top cross line before turning (does nothing if they already are)
    updateBatteryCompensation();
    if (!driveFromCrossLine(ctx, -missionDriveSpeed, CrossLine::Reach, 0, thirdBalconyDriveMs + 2000))
        return false;
    if (!missionWait(100))
        return false;

    if (enableMissionSounds)
        playSound(Sound::Turn);
    if (!perform180Turn(ctx.qtr, ctx.motorL, ctx.motorR))
        return false; // turn timed out (or Stop): the robot stops
    brakeDrive(ctx);
    ctx.pid.reset();
    if (!missionWait(100))
        return false;

    if (hasPlannedShots(turnCheckpoint, true))
    {
        // Haus 3 row 1 on the middle cross line
        if (!alignOnCrossLineAfterTurn(ctx))
            return false;
        if (!missionWait(200))
            return false;
        if (!shootPlannedShots(ctx, turnCheckpoint, true))
            return false;
    }
    else
    {
        // No shots after the turn (Haus 3 skipped): only make sure the sensors are on the middle cross line,
        // so driving off it below keeps it from being counted. Then straight back to the finish.
        if (!alignOnCrossLineAfterTurn(ctx, true))
            return false;
    }

    // Drive off the middle cross line so the line following does not count it
    return driveFromCrossLine(ctx, missionDriveSpeed, CrossLine::Leave, 0);
}

bool finishRunAction(MissionContext &ctx)
{
    brakeDrive(ctx); // stop right where the finish line was detected (no alignment)
    adjustSpeed(0);  // shooter off (it normally already stopped after the last shot)
    robotMotionEnabled = false; // run complete
    return true;
}

// ---------------------------------------------------------------------------
// The mission: which action runs at which checkpoint. Checkpoint numbers are in config.h.
// Every other cross line that appears in shotPlan (config.h) runs balconyShootAction.
// ---------------------------------------------------------------------------

struct CheckpointAction
{
    int checkpoint;
    bool (*run)(MissionContext &);
    const char *name;
    Sound sound; // played when the action starts (if enableMissionSounds)
};

const CheckpointAction mission[] = {
    {distributionCenter, distributionCenterAction, "distribution center", Sound::Distribution},
    {turnCheckpoint, turnAndShootAction, "shoot, 180 turn, shoot", Sound::Checkpoint},
    {finalCheckpoint, finishRunAction, "finish", Sound::Finish},
};

const CheckpointAction balconyAction = {0, balconyShootAction, "balcony shots", Sound::Checkpoint};

} // namespace

#if ALIGN_TEST_MODE
// Alignment test: run only allignOnCheckpoint() at every cross line, report, then stop.
static bool runAlignTest(int checkpointNumber, MissionContext &ctx)
{
    Serial.printf("Align test #%d: cross line detected, aligning...\n", checkpointNumber);
    const uint32_t startMs = millis();
    const bool aligned = allignOnCheckpoint(ctx.pid, ctx.qtr, ctx.motorL, ctx.motorR);
    const uint32_t durationMs = millis() - startMs;
    brakeDrive(ctx);

    if (!robotMotionEnabled)
    {
        Serial.println("Align test: aborted by Stop");
        return true;
    }

    Serial.printf("Align test #%d: %s after %lu ms. Sensor values at the end position:\n",
                  checkpointNumber, aligned ? "OK" : "FAILED (timeout)", (unsigned long)durationMs);
    printSensorValues(ctx.qtr);

    robotMotionEnabled = false; // stop and wait for Start in the web interface
    ctx.pid.reset();
    blinkWarningPattern(aligned ? 0 : 255, aligned ? 255 : 0, 0, 3); // green = OK, red = failed
    return true;
}
#endif

bool runCheckpointAction(int checkpointNumber, MissionContext &ctx)
{
#if ALIGN_TEST_MODE
    return runAlignTest(checkpointNumber, ctx);
#endif

    const CheckpointAction *action = nullptr;
    for (const CheckpointAction &entry : mission)
    {
        if (entry.checkpoint == checkpointNumber)
        {
            action = &entry;
            break;
        }
    }
    if (action == nullptr && hasPlannedShots(checkpointNumber))
    {
        action = &balconyAction;
    }

    Serial.printf("Checkpoint %d%s%s\n", checkpointNumber, action ? ": " : "", action ? action->name : "");
    if (enableMissionSounds)
    {
        playSound(action ? action->sound : Sound::Checkpoint);
    }

    if (stopAtCheckpoints)
    {
        brakeDrive(ctx);
        if (!missionWait(checkpointStopPauseMs))
            return false;
    }

    bool ok = true;
    if (action != nullptr)
    {
        ok = action->run(ctx);
    }

    if (action != nullptr || stopAtCheckpoints)
    {
        ctx.pid.reset(); // resume line following with a clean controller
    }
    return ok;
}

void resetMissionShotState()
{
    shotsWithoutCubeInRow = 0;
    revolverEmpty = false;
}
