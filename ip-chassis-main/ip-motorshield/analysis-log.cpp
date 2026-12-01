#include "analysis-log.h"

#include "config.h"
#include "shared-globals.h"
#include "movement-functions.h"

#include <WebServer.h>
#include <Preferences.h>
#include <esp_partition.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <math.h>

volatile uint8_t shotPhase = ShotPhaseNone;
volatile uint16_t currentShotId = 0;
volatile int8_t shotContextHouse = -1;
volatile int8_t shotContextRow = -1;
volatile int8_t shotContextSlot = -1;

namespace
{
// ---------- record layout in flash (64 bytes each, written one after the other) ----------
constexpr uint8_t RecSample = 0x51;
constexpr uint8_t RecShot = 0x52;
constexpr uint8_t RecHeader = 0x53; // start of a recorded segment (Start Moving / test shot series)
constexpr uint8_t RecEmpty = 0xFF;  // erased flash
constexpr size_t RecSize = 64;

struct __attribute__((packed)) SampleRec
{
    uint8_t type, phase, lineStatus, flags; // flags: bit0 moving, bit1 test shot running
    uint32_t tMs;
    uint16_t qtr[5];
    int16_t pidError, pidTarget, left, right, baseSpeed;
    int16_t encTarget, encRpm10, encDuty, encIntegral;
    int32_t encTicks;
    uint16_t barrier, batteryMv, servoMv;
    int16_t currentMa[2];
    uint16_t shotId, checkpoint, driveHz10;
    uint8_t pad[8];
};

struct __attribute__((packed)) ShotRec
{
    uint8_t type, flags, unjamTries, right; // flags: see ShotFlag*
    int8_t house, row, slot;
    uint8_t testShot;
    uint16_t shotId, checkpoint;
    uint32_t startMs;
    int16_t targetRpm, rpmAtFire10, rpmMean10, rpmMin10, rpmMax10, rpmStd100, rpmDropMin10, rpmAfter10, duty, integral;
    uint16_t spinUpMs, revolverMs, barrierAtStart, batteryMv;
    uint32_t msSincePrev;
    uint8_t pad[16];
};

struct __attribute__((packed)) HeaderRec
{
    uint8_t type, pad0[3];
    uint32_t tMs;
    float kp, ki, kd;
    int16_t baseSpeed, driveHz;
    uint16_t batteryMv;
    uint8_t pad[38];
};

static_assert(sizeof(SampleRec) == RecSize, "SampleRec must be 64 bytes");
static_assert(sizeof(ShotRec) == RecSize, "ShotRec must be 64 bytes");
static_assert(sizeof(HeaderRec) == RecSize, "HeaderRec must be 64 bytes");

union Rec
{
    uint8_t raw[RecSize];
    SampleRec sample;
    ShotRec shot;
    HeaderRec header;
};

constexpr uint8_t ShotFlagRpmReached = 1 << 0;
constexpr uint8_t ShotFlagAboveMinimum = 1 << 1;
constexpr uint8_t ShotFlagFired = 1 << 2;
constexpr uint8_t ShotFlagPackage = 1 << 3;
constexpr uint8_t ShotFlagBlockedAtStart = 1 << 4;
constexpr uint8_t ShotFlagAborted = 1 << 5;

constexpr uint32_t samplePeriodMs = 50;        // 20 Hz while driving
constexpr uint32_t shotSamplePeriodMs = 20;    // 50 Hz during a shot (= encoder update rate)
constexpr uint32_t eraseBlockSize = 0x10000;   // erased per web task pass while preparing
constexpr uint16_t maxLabeledShots = 1024;
constexpr size_t ringSize = 256;               // records waiting to be written (16 KB RAM)
constexpr uint8_t flushPerPass = 4;            // records written per web task pass (~1 ms flash time each)

const char *const labelNames[LabelCount] = {"", "hit", "miss"};

const esp_partition_t *logPartition = nullptr;
uint32_t capacityRecs = 0;
uint32_t writeIndex = 0; // next free record in flash
Rec ring[ringSize];
size_t ringHead = 0, ringCount = 0;
QueueHandle_t shotQueue = nullptr;

volatile bool armed = false;
volatile bool erasing = false;
uint32_t eraseOffset = 0;
bool wasRecording = false;
bool full = false;
uint32_t lastSampleMs = 0;
uint32_t lastStatusMs = 0;
volatile uint16_t nextShotId = 1;
uint16_t loggedShots = 0;

uint8_t labels[maxLabeledShots];
Preferences prefs;
PIDController *activePid = nullptr;
WebServer *server = nullptr;
void (*broadcast)(const char *) = nullptr;

inline int16_t clamp16(float v)
{
    if (!isfinite(v))
        return 0;
    return (int16_t)constrain(lroundf(v), -32768L, 32767L);
}

inline uint16_t toMv(float volts)
{
    if (!isfinite(volts) || volts <= 0.0f)
        return 0;
    return (uint16_t)constrain(lroundf(volts * 1000.0f), 0L, 65535L);
}

bool readRec(uint32_t index, Rec &rec)
{
    return esp_partition_read(logPartition, index * RecSize, rec.raw, RecSize) == ESP_OK;
}

void push(const Rec &rec)
{
    if (writeIndex + ringCount >= capacityRecs)
    {
        full = true;
        return;
    }
    if (ringCount >= ringSize)
        return; // flash cannot keep up (should not happen): drop the record
    ring[(ringHead + ringCount) % ringSize] = rec;
    ++ringCount;
}

void flush()
{
    for (uint8_t n = 0; n < flushPerPass && ringCount > 0; ++n)
    {
        if (esp_partition_write(logPartition, writeIndex * RecSize, ring[ringHead].raw, RecSize) != ESP_OK)
        {
            Serial.println("Analysis log: flash write failed, recording stopped");
            armed = false;
            ringCount = 0;
            return;
        }
        ++writeIndex;
        ringHead = (ringHead + 1) % ringSize;
        --ringCount;
    }
}

void sendStatus()
{
    if (broadcast == nullptr)
        return;
    char text[96];
    analysisStatusText(text, sizeof(text));
    broadcast(text);
}

void formatShotMessage(const ShotRec &s, char *text, size_t size)
{
    const uint8_t label = s.shotId < maxLabeledShots ? labels[s.shotId] : 0;
    snprintf(text, size, "shot=%u,%u,%d,%d,%d,%d,%u,%.1f,%u,%u", s.shotId, s.testShot, s.house, s.row, s.slot,
             s.targetRpm, s.right, s.rpmAtFire10 / 10.0f, (s.flags & ShotFlagPackage) ? 1 : 0, label);
}

Rec makeSample()
{
    Rec rec;
    memset(rec.raw, 0, RecSize);
    SampleRec &s = rec.sample;
    s.type = RecSample;
    s.phase = shotPhase;
    s.lineStatus = (uint8_t)lineStatus;
    s.flags = (robotMotionEnabled ? 1 : 0) | (testShotActive ? 2 : 0);
    s.tMs = millis();
    for (uint8_t i = 0; i < 5; ++i)
        s.qtr[i] = qtrSensorValues[i];
    s.pidError = clamp16(pidError);
    s.pidTarget = activePid ? clamp16(activePid->target) : 0;
    s.left = clamp16(leftMotorSpeed);
    s.right = clamp16(rightMotorSpeed);
    s.baseSpeed = clamp16(defaultMotorSpeed);
    s.encTarget = clamp16(encodedMotorTargetRpmValue());
    s.encRpm10 = clamp16(encodedMotorRpm() * 10.0f);
    s.encDuty = clamp16(encodedMotorDutyValue());
    s.encIntegral = clamp16(encodedMotorIntegralValue());
    s.encTicks = encodedMotorTicks();
    s.barrier = barrierValueUs;
    s.batteryMv = toMv(batteryVoltageV);
    s.servoMv = toMv(servoRailVoltageV);
    for (uint8_t m = 0; m < 2; ++m)
        s.currentMa[m] = isfinite(motorCurrentsA[m]) ? clamp16(motorCurrentsA[m] * 1000.0f) : INT16_MIN;
    s.shotId = currentShotId;
    s.checkpoint = (uint16_t)constrain(checkpointCounter, 0, 65535);
    s.driveHz10 = (uint16_t)constrain(lroundf(driveLoopHzMeasured * 10.0f), 0L, 65535L);
    return rec;
}

Rec makeHeader()
{
    Rec rec;
    memset(rec.raw, 0, RecSize);
    HeaderRec &h = rec.header;
    h.type = RecHeader;
    h.tMs = millis();
    h.kp = pidControlKp;
    h.ki = pidControlKi;
    h.kd = pidControlKd;
    h.baseSpeed = clamp16(defaultMotorSpeed);
    h.driveHz = clamp16(driveLoopHzTarget);
    h.batteryMv = toMv(batteryVoltageV);
    return rec;
}

// ---------- CSV download ----------
class CsvStream
{
public:
    explicit CsvStream(WebServer &srv) : srv(srv) { buf.reserve(2200); }
    void add(const char *text)
    {
        buf += text;
        if (buf.length() > 1800)
            flushOut();
    }
    void finish()
    {
        flushOut();
        srv.sendContent("");
    }

private:
    void flushOut()
    {
        if (buf.length() == 0)
            return;
        srv.sendContent(buf);
        buf = "";
    }
    WebServer &srv;
    String buf;
};

void startCsv(const char *fileName)
{
    char disposition[64];
    snprintf(disposition, sizeof(disposition), "attachment; filename=\"%s\"", fileName);
    server->sendHeader("Content-Disposition", disposition);
    server->setContentLength(CONTENT_LENGTH_UNKNOWN);
    server->send(200, "text/csv", "");
}

void fmtVolts(char *out, size_t size, uint16_t mv)
{
    if (mv == 0)
        out[0] = '\0';
    else
        snprintf(out, size, "%.3f", mv / 1000.0f);
}

void handleSamplesCsv()
{
    if (logPartition == nullptr)
    {
        server->send(404, "text/plain", "no log partition");
        return;
    }
    startCsv("samples.csv");
    CsvStream out(*server);
    out.add("segment,t_ms,shot_id,shot_phase,moving,test_shot,checkpoint,line_status,qtr0,qtr1,qtr2,qtr3,qtr4,"
            "pid_error,pid_target,left_speed,right_speed,base_speed,enc_target_rpm,enc_rpm,enc_duty,enc_integral,"
            "enc_ticks,barrier_us,battery_v,servo_v,m1_current_a,m2_current_a,drive_loop_hz\n");
    int segment = 0;
    const uint32_t end = writeIndex;
    char line[320], bat[12], servo[12], c1[12], c2[12];
    Rec rec;
    for (uint32_t i = 0; i < end; ++i)
    {
        if (!readRec(i, rec))
            break;
        if (rec.raw[0] == RecHeader)
        {
            ++segment;
            continue;
        }
        if (rec.raw[0] != RecSample)
            continue;
        const SampleRec &s = rec.sample;
        fmtVolts(bat, sizeof(bat), s.batteryMv);
        fmtVolts(servo, sizeof(servo), s.servoMv);
        if (s.currentMa[0] == INT16_MIN)
            c1[0] = '\0';
        else
            snprintf(c1, sizeof(c1), "%.3f", s.currentMa[0] / 1000.0f);
        if (s.currentMa[1] == INT16_MIN)
            c2[0] = '\0';
        else
            snprintf(c2, sizeof(c2), "%.3f", s.currentMa[1] / 1000.0f);
        snprintf(line, sizeof(line),
                 "%d,%lu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,%.1f,%d,%d,%ld,%u,%s,%s,%s,%s,%.1f\n",
                 segment, (unsigned long)s.tMs, s.shotId, s.phase, s.flags & 1, (s.flags >> 1) & 1, s.checkpoint,
                 s.lineStatus, s.qtr[0], s.qtr[1], s.qtr[2], s.qtr[3], s.qtr[4], s.pidError, s.pidTarget, s.left,
                 s.right, s.baseSpeed, s.encTarget, s.encRpm10 / 10.0f, s.encDuty, s.encIntegral, (long)s.encTicks,
                 s.barrier, bat, servo, c1, c2, s.driveHz10 / 10.0f);
        out.add(line);
        if ((i & 63) == 0)
            delay(0);
    }
    out.finish();
}

void handleShotsCsv()
{
    if (logPartition == nullptr)
    {
        server->send(404, "text/plain", "no log partition");
        return;
    }
    startCsv("shots.csv");
    CsvStream out(*server);
    out.add("shot_id,label,segment,t_ms,source,house,row,balcony,slide,target_rpm,spin_up_ms,rpm_at_fire,rpm_mean,"
            "rpm_min,rpm_max,rpm_std,duty_at_fire,integral_at_fire,rpm_reached,above_minimum,fired,package_detected,"
            "blocked_at_start,aborted,unjam_tries,revolver_ms,barrier_at_start_us,rpm_drop_min,rpm_drop,rpm_after,"
            "battery_v,checkpoint,ms_since_prev_shot,kp,ki,kd,base_speed\n");
    int segment = 0;
    HeaderRec header{};
    const uint32_t end = writeIndex;
    char line[420], bat[12], house[6], row[6];
    Rec rec;
    for (uint32_t i = 0; i < end; ++i)
    {
        if (!readRec(i, rec))
            break;
        if (rec.raw[0] == RecHeader)
        {
            ++segment;
            header = rec.header;
            continue;
        }
        if (rec.raw[0] != RecShot)
            continue;
        const ShotRec &s = rec.shot;
        const uint8_t label = s.shotId < maxLabeledShots ? labels[s.shotId] : 0;
        fmtVolts(bat, sizeof(bat), s.batteryMv);
        if (s.testShot)
        {
            house[0] = '\0';
            row[0] = '\0';
        }
        else
        {
            snprintf(house, sizeof(house), "%d", s.house + 1);
            snprintf(row, sizeof(row), "%d", s.row + 1);
        }
        snprintf(line, sizeof(line),
                 "%u,%s,%d,%lu,%s,%s,%s,%d,%s,%d,%u,%.1f,%.1f,%.1f,%.1f,%.2f,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.1f,%.1f,"
                 "%.1f,%s,%u,%lu,%.4f,%.4f,%.4f,%d\n",
                 s.shotId, labelNames[label < LabelCount ? label : 0], segment, (unsigned long)s.startMs,
                 s.testShot ? "test" : "mission", house, row, s.slot + 1, s.right ? "right" : "left", s.targetRpm,
                 s.spinUpMs, s.rpmAtFire10 / 10.0f, s.rpmMean10 / 10.0f, s.rpmMin10 / 10.0f, s.rpmMax10 / 10.0f,
                 s.rpmStd100 / 100.0f, s.duty, s.integral, (s.flags & ShotFlagRpmReached) ? 1 : 0,
                 (s.flags & ShotFlagAboveMinimum) ? 1 : 0, (s.flags & ShotFlagFired) ? 1 : 0,
                 (s.flags & ShotFlagPackage) ? 1 : 0, (s.flags & ShotFlagBlockedAtStart) ? 1 : 0,
                 (s.flags & ShotFlagAborted) ? 1 : 0, s.unjamTries, s.revolverMs, s.barrierAtStart,
                 s.rpmDropMin10 / 10.0f, (s.rpmAtFire10 - s.rpmDropMin10) / 10.0f, s.rpmAfter10 / 10.0f, bat,
                 s.checkpoint, (unsigned long)s.msSincePrev, header.kp, header.ki, header.kd, header.baseSpeed);
        out.add(line);
        if ((i & 63) == 0)
            delay(0);
    }
    out.finish();
}
} // namespace

void initAnalysisLog(PIDController *pid)
{
    activePid = pid;
    shotQueue = xQueueCreate(4, sizeof(Rec));
    prefs.begin("alog", false);
    memset(labels, 0, sizeof(labels));
    prefs.getBytes("labels", labels, sizeof(labels));

    logPartition = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, nullptr);
    if (logPartition == nullptr)
    {
        Serial.println("Analysis log: no spiffs partition, logging disabled");
        return;
    }
    capacityRecs = logPartition->size / RecSize;

    // Find the end of the existing log (records are written without gaps, erased flash reads 0xFF)
    uint32_t lo = 0, hi = capacityRecs;
    Rec rec;
    while (lo < hi)
    {
        const uint32_t mid = (lo + hi) / 2;
        if (readRec(mid, rec) && rec.raw[0] != RecEmpty)
            lo = mid + 1;
        else
            hi = mid;
    }
    writeIndex = lo;
    full = writeIndex >= capacityRecs;

    // Continue the shot numbering of the existing log
    for (uint32_t i = 0; i < writeIndex; ++i)
    {
        if (readRec(i, rec) && rec.raw[0] == RecShot)
        {
            ++loggedShots;
            if (rec.shot.shotId >= nextShotId)
                nextShotId = rec.shot.shotId + 1;
        }
    }
    Serial.printf("Analysis log: %lu of %lu records used, %u shots\n", (unsigned long)writeIndex,
                  (unsigned long)capacityRecs, loggedShots);
}

void updateAnalysisLog()
{
    if (logPartition == nullptr)
        return;

    if (erasing)
    {
        // one 64 KB block per pass, so the web interface keeps answering
        esp_partition_erase_range(logPartition, eraseOffset, eraseBlockSize);
        eraseOffset += eraseBlockSize;
        if (eraseOffset >= logPartition->size)
        {
            erasing = false;
            armed = true;
            Serial.println("Analysis log: erased, recording armed");
        }
        sendStatus();
        return;
    }

    Rec rec;
    while (xQueueReceive(shotQueue, &rec, 0) == pdTRUE)
    {
        push(rec);
        ++loggedShots;
        if (broadcast != nullptr)
        {
            char text[96];
            formatShotMessage(rec.shot, text, sizeof(text));
            broadcast(text);
        }
    }

    const bool recording = armed && !full && (robotMotionEnabled || testShotActive || shotPhase != ShotPhaseNone);
    const uint32_t nowMs = millis();
    if (recording != wasRecording)
    {
        if (recording)
            push(makeHeader());
        wasRecording = recording;
        sendStatus();
    }
    if (recording && nowMs - lastSampleMs >= (shotPhase != ShotPhaseNone ? shotSamplePeriodMs : samplePeriodMs))
    {
        lastSampleMs = nowMs;
        push(makeSample());
    }
    flush();

    if (recording && nowMs - lastStatusMs >= 1000)
    {
        lastStatusMs = nowMs;
        sendStatus();
    }
}

uint16_t beginShotLog()
{
    if (logPartition == nullptr || !armed || erasing || full)
    {
        currentShotId = 0;
        return 0;
    }
    const uint16_t id = nextShotId; // only core 1 counts up (one shot at a time)
    nextShotId = id + 1;
    currentShotId = id;
    return id;
}

void endShotLog(const ShotInfo &info)
{
    static uint32_t prevShotStartMs = 0;
    if (info.shotId == 0 || shotQueue == nullptr)
        return;
    Rec rec;
    memset(rec.raw, 0, RecSize);
    ShotRec &s = rec.shot;
    s.type = RecShot;
    s.flags = (info.rpmReached ? ShotFlagRpmReached : 0) | (info.aboveMinimum ? ShotFlagAboveMinimum : 0) |
              (info.fired ? ShotFlagFired : 0) | (info.packageDetected ? ShotFlagPackage : 0) |
              (info.blockedAtStart ? ShotFlagBlockedAtStart : 0) | (info.aborted ? ShotFlagAborted : 0);
    s.unjamTries = info.unjamTries;
    s.right = info.right ? 1 : 0;
    s.house = info.house;
    s.row = info.row;
    s.slot = info.slot;
    s.testShot = info.testShot ? 1 : 0;
    s.shotId = info.shotId;
    s.checkpoint = (uint16_t)constrain(checkpointCounter, 0, 65535);
    s.startMs = info.startMs;
    s.targetRpm = clamp16(info.targetRpm);
    s.rpmAtFire10 = clamp16(info.rpmAtFire * 10.0f);
    s.rpmMean10 = clamp16(info.rpmMean * 10.0f);
    s.rpmMin10 = clamp16(info.rpmMin * 10.0f);
    s.rpmMax10 = clamp16(info.rpmMax * 10.0f);
    s.rpmStd100 = clamp16(info.rpmStd * 100.0f);
    s.rpmDropMin10 = clamp16(info.rpmDropMin * 10.0f);
    s.rpmAfter10 = clamp16(info.rpmAfter * 10.0f);
    s.duty = clamp16(info.dutyAtFire);
    s.integral = clamp16(info.integralAtFire);
    s.spinUpMs = (uint16_t)min<uint32_t>(info.spinUpMs, 65535);
    s.revolverMs = (uint16_t)min<uint32_t>(info.revolverMs, 65535);
    s.barrierAtStart = info.barrierAtStart;
    s.batteryMv = toMv(info.batteryV);
    s.msSincePrev = prevShotStartMs == 0 ? 0 : info.startMs - prevShotStartMs;
    prevShotStartMs = info.startMs;
    xQueueSend(shotQueue, &rec, pdMS_TO_TICKS(20));
}

bool analysisStartNew()
{
    if (logPartition == nullptr || robotMotionEnabled || testShotActive || testShotRequested)
        return false;
    armed = false;
    ringCount = 0;
    xQueueReset(shotQueue);
    writeIndex = 0;
    full = false;
    wasRecording = false;
    loggedShots = 0;
    nextShotId = 1;
    memset(labels, 0, sizeof(labels));
    prefs.putBytes("labels", labels, sizeof(labels));
    eraseOffset = 0;
    erasing = true; // updateAnalysisLog() erases block by block, then arms the recording
    Serial.println("Analysis log: erasing for a new run");
    return true;
}

void analysisSetArmed(bool on)
{
    if (logPartition == nullptr || erasing)
        return;
    armed = on;
    sendStatus();
}

bool analysisSetLabel(uint16_t shotId, uint8_t label)
{
    if (shotId == 0 || shotId >= maxLabeledShots || label >= LabelCount)
        return false;
    labels[shotId] = label;
    prefs.putBytes("labels", labels, sizeof(labels));
    return true;
}

void analysisStatusText(char *buffer, size_t size)
{
    const char *state = "off";
    if (logPartition != nullptr)
    {
        if (erasing)
            state = "preparing";
        else if (full)
            state = "full";
        else if (wasRecording)
            state = "recording";
        else if (armed)
            state = "armed";
        else
            state = "paused";
    }
    const uint32_t progress = erasing && logPartition ? (100UL * eraseOffset / logPartition->size) : 0;
    snprintf(buffer, size, "analysis=%s,%lu,%lu,%u,%lu", state, (unsigned long)(writeIndex + ringCount),
             (unsigned long)capacityRecs, loggedShots, (unsigned long)progress);
}

void analysisSendShots(void (*send)(const char *))
{
    if (logPartition == nullptr || erasing)
        return;
    Rec rec;
    char text[96];
    for (uint32_t i = 0; i < writeIndex; ++i)
    {
        if (readRec(i, rec) && rec.raw[0] == RecShot)
        {
            formatShotMessage(rec.shot, text, sizeof(text));
            send(text);
        }
    }
    // shots still waiting in the RAM buffer
    for (size_t n = 0; n < ringCount; ++n)
    {
        const Rec &r = ring[(ringHead + n) % ringSize];
        if (r.raw[0] == RecShot)
        {
            formatShotMessage(r.shot, text, sizeof(text));
            send(text);
        }
    }
}

void analysisSetBroadcast(void (*send)(const char *))
{
    broadcast = send;
}

void registerAnalysisHttp(WebServer &srv)
{
    server = &srv;
    srv.on("/log/samples.csv", HTTP_GET, handleSamplesCsv);
    srv.on("/log/shots.csv", HTTP_GET, handleShotsCsv);
}
