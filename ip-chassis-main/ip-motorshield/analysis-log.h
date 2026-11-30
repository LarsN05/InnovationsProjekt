#pragma once
// Analysis run: records the robot's variables during the drive and one summary row per shot into the free
// flash partition ("spiffs", 1.5 MB). Afterwards each shot gets a label (hit / short / long / ...) in the web
// interface, and both tables can be downloaded as CSV for the analysis on the computer:
//   http://aleea.local/log/samples.csv   time series (20 Hz, 50 Hz during a shot), column shot_id links to the shots
//   http://aleea.local/log/shots.csv     one row per shot incl. the label
// The partition is erased when a new analysis run starts (while standing), so writing during the drive only
// programs flash pages (~1 ms) and does not disturb line following or the shooter controller.
#include <Arduino.h>
#include "line-follower.h"

class WebServer;

enum ShotPhase : uint8_t
{
    ShotPhaseNone = 0,
    ShotPhaseSpinUp = 1,
    ShotPhaseRevolver = 2,
    ShotPhaseFollowThrough = 3
};

// Labels set in the web interface (index = code stored on the robot)
enum ShotLabel : uint8_t
{
    LabelNone = 0,
    LabelHit = 1,
    LabelShort = 2,        // too short / too low
    LabelLong = 3,         // too far / too high
    LabelSide = 4,         // left or right of the balcony
    LabelWrongBalcony = 5, // landed on another balcony
    LabelNoShot = 6,       // nothing came out (jam, empty, not fired)
    LabelCount = 7
};

// Filled by shootSequence() on core 1, written to the log when the shot ends.
struct ShotInfo
{
    uint16_t shotId;
    bool testShot;
    int8_t house, row, slot; // mission position (0-based); -1 for test shots (slot = shot number in the series)
    bool right;
    int targetRpm;
    uint32_t startMs;
    uint32_t spinUpMs;
    float rpmAtFire, rpmMean, rpmMin, rpmMax, rpmStd; // stats over the last 300 ms before the revolver starts
    float dutyAtFire, integralAtFire;
    bool rpmReached, aboveMinimum, fired, packageDetected, blockedAtStart, aborted;
    uint8_t unjamTries;
    uint32_t revolverMs;
    uint16_t barrierAtStart;
    float rpmDropMin; // lowest rpm while the cube goes through (revolver + follow-through)
    float rpmAfter;   // rpm at the end of the follow-through
    float batteryV;
};

extern volatile uint8_t shotPhase;       // ShotPhase of the running shot
extern volatile uint16_t currentShotId;  // 0 = no shot running / not recording
extern volatile int8_t shotContextHouse; // set by the mission right before shootSequence (-1 = test shot)
extern volatile int8_t shotContextRow;
extern volatile int8_t shotContextSlot;

void initAnalysisLog(PIDController *pid); // setup(): finds the end of the existing log
void updateAnalysisLog();                 // web task: sampling, erasing and writing
uint16_t beginShotLog();                  // core 1: new shot id (0 if not recording)
void endShotLog(const ShotInfo &info);    // core 1: hands the shot summary to the web task

// Web commands (web task)
bool analysisStartNew();                       // erase the log and start recording; false while moving
void analysisSetArmed(bool armed);             // pause / continue recording without erasing
bool analysisSetLabel(uint16_t shotId, uint8_t label);
void analysisStatusText(char *buffer, size_t size);  // "analysis=<state>,<records>,<capacity>,<shots>"
void analysisSendShots(void (*send)(const char *)); // one "shot=..." message per logged shot
void analysisSetBroadcast(void (*send)(const char *)); // used for live "shot=" and "analysis=" messages
void registerAnalysisHttp(WebServer &server);
