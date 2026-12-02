/**
 * @file ObjectDetect.ino
 * @brief Sweep the front ultrasonic sensor (mounted on a servo), pick the best object, turn to it and drive up to it.
 *
 * Sequence (all non-blocking, call objectDetect() every pass of loop()):
 *
 *   0. ADVANCE   (if OD_ADVANCE_FIRST) Drive OD_ADVANCE_MM (20 cm) straight ahead before the first sweep.
 *   1. SWEEP     Robot stands still. The servo steps across +/- OD_SWEEP_HALF_DEG in OD_STEP_DEG steps; at every step
 *                the sensor takes 3 pings and keeps the median. Result: one distance per bearing.
 *   2. CHOOSE    Neighbouring readings at similar distances are grouped into one object. Each object gets a bearing,
 *                a distance and an estimated WIDTH (from the angle it covers and how far away it is).
 *                Objects that are too narrow (noise) or too wide (a wall) are ignored. The rest are scored:
 *
 *                    score = widthMm - OD_DIST_WEIGHT * distanceMm
 *
 *                so the WIDEST object wins (OD_DIST_WEIGHT = 0). A weight above 0 would favour closer objects.
 *   3. TURN      Servo goes back to centre, the robot spins in place (encoder-measured) to face the object.
 *   4. APPROACH  Drive straight (encoder-balanced) and slow down near the object; stop OD_STOP_CM away.
 *                If the object isn't where the sweep said it was, the robot stops and sweeps again.
 *                If any of the three IR (line) sensors sees the white arena-boundary tape while driving, the robot has
 *                reached the edge of the arena: it spins OD_BOUNDARY_TURN_DEG (180) to face back into the arena and
 *                sweeps again (up to OD_MAX_BOUNDARY_HITS times).
 *                Close to the object (OD_STOP_CM) it creeps in at the slowest speed and stops just touching it.
 *
 * If a sweep finds nothing, the robot drives OD_ADVANCE_MM (20 cm) straight ahead and sweeps again, up to
 * OD_MAX_ADVANCES times, then gives up (OD_FAILED). With OD_MAX_RESCANS > 0 it would instead turn
 * OD_RESCAN_TURN_DEG and sweep again, up to that many times.
 *
 * Bearings: 0 = straight ahead, + = LEFT, - = RIGHT (degrees).
 *
 * File order matters: Arduino joins tabs alphabetically and a global must be declared before it is used, so this tab
 * (which needs Motor.ino's globals) sorts AFTER Motor.ino, and RunMaze.ino (which needs this tab) sorts after this one.
 */

#include <Servo.h>

Servo scanServo;

// ---------------------------------------------------------------------
// Tuning (all starting guesses: TUNE on the real robot)
// ---------------------------------------------------------------------
// --- Servo ---
const int OD_SERVO_CENTER   = 90;     // servo angle that points the sensor straight ahead
const int OD_ANGLE_SIGN     = +1;     // +1: servo angles ABOVE centre look LEFT. Set to -1 if the sweep appears mirrored.
const int OD_SWEEP_HALF_DEG = 60;     // sweep from -60 to +60 degrees (servo limits are 0..180)
const int OD_STEP_DEG       = 2;      // degrees between readings (smaller = better size estimate, slower sweep)
const int OD_N              = (2 * OD_SWEEP_HALF_DEG) / OD_STEP_DEG + 1;   // number of readings per sweep (61)
const unsigned long OD_FIRST_SETTLE_MS = 450;   // wait for the servo to swing from centre to the first angle
const unsigned long OD_SETTLE_MS       = 70;    // wait after each step before pinging
const unsigned long OD_PING_GAP_MS     = 30;    // gap between the 3 pings at one angle (lets echoes die out)

// --- Which readings count as an object ---
const float OD_MIN_RANGE_CM     = 4.0;    // closer than this = ignore (sensor blind zone)
const float OD_MAX_RANGE_CM     = 200.0;  // farther than this = not an object (2 m; empty space)
const float OD_CLUSTER_JUMP_CM  = 8.0;    // neighbouring readings further apart than this are different objects
const int   OD_MIN_SAMPLES      = 4;      // an object must show up in at least this many neighbouring readings (4 x 2 deg = 8 deg)
const float OD_MIN_WIDTH_MM     = 100.0;   // narrower than this = noise
const float OD_MAX_WIDTH_MM     = 700.0;  // wider than this = a wall, not an object                                    TUNE

// --- Merging pieces of one object (flat faces only echo when seen head-on, so one object often shows up as pieces) ---
const float OD_MERGE_GAP_MM  = 350.0;   // pieces separated by a dead gap narrower than this (mm, at that distance) are ONE object.
                                        // ~ one face width of the hexagon (25-29 cm) plus margin.                       TUNE
const float OD_MERGE_DIST_CM = 20.0;    // ... but only if their distances differ by less than this
const float OD_BEAM_DEG      = 8.0;     // the sonar cone makes every object look this many degrees wider. Subtracted before
                                        // computing width, so near and far objects compare fairly. 0 = off.               TUNE

// --- Choosing between objects ---
const float OD_DIST_WEIGHT = 0.0;         // mm of "width" an object loses per mm of distance. 0 = pick purely by (estimated) width.
                                          // (0.25 used to favour closer objects: an object 40 mm wider beat one 160 mm closer.)   TUNE

// --- Turning / approaching ---
const float OD_MIN_TURN_DEG     = 3.0;    // already facing it closely enough: don't turn
const float OD_TURN_COAST_DEG   = 3.0;    // stop spinning this many degrees early (the robot coasts a little)
const unsigned long OD_TURN_TIMEOUT_MS = 3500;
const float OD_STOP_CM          = 8.0;    // front reading at which the final gentle creep to the object begins          TUNE
const float OD_SLOW_CM          = 25.0;   // start slowing down this far from the object (V_MIN_MMS at OD_STOP_CM)
const float OD_LOST_MARGIN_CM   = 25.0;   // front reading this much farther than expected = the object isn't ahead
const int   OD_LOST_COUNT       = 3;      // ... this many readings in a row = give up this approach and sweep again
const float OD_OVERSHOOT_CM     = 20.0;   // drove this much farther than the object was seen = it isn't there
const int   OD_MAX_RETRIES      = 2;      // re-sweeps after a failed approach
const float OD_RESCAN_TURN_DEG  = 90.0;   // nothing found: turn this much (left) and sweep again
const int   OD_MAX_RESCANS      = 0;      // 0 = never turn away to look elsewhere: if the sweep finds nothing, give up (OD_FAILED).
                                          // (3 = turn 90 deg left up to 3 times; 3 x 90 deg + the +/-60 deg sweep covers the full circle)
const unsigned long OD_APPROACH_INTERVAL_MS = 60;

// --- Final touch: creep in at the slowest speed until the robot's nose just touches the object ---
// The ultrasonic sensor is blind inside ~4 cm, so the last bit is driven by the wheel encoders, not the sensor: from the
// reading at OD_STOP_CM, travel (reading - OD_TOUCH_READING_CM). It also stops if the wheels stall (= it has met the object).
const float OD_TOUCH_READING_CM = 1.0;    // what the front sensor would read with the robot's nose touching the object
                                          // (= distance from the sensor face back to the front of the robot).
                                          // TUNE: stops short of the object -> lower it; pushes into it -> raise it.
const unsigned long OD_TOUCH_TIMEOUT_MS = 3000;   // safety: never creep longer than this
const unsigned long OD_TOUCH_GRACE_MS   = 300;    // ignore the stall check for this long after the creep starts
const unsigned long OD_STALL_MS         = 250;    // stall check window
const float OD_STALL_MM         = 3.0;    // moved less than this in OD_STALL_MS = stalled against the object -> stop

// --- Nothing found: creep forward and sweep again ---
const float OD_ADVANCE_MM       = 300.0;  // drive this far straight ahead when a sweep finds nothing (and before the first sweep, see below)
const bool  OD_ADVANCE_FIRST    = true;   // true = drive OD_ADVANCE_MM forward BEFORE the first sweep when object detection starts
const int   OD_MAX_ADVANCES     = 5;      // ... at most this many times in a row (5 x 20 cm = 1 m), then give up   TUNE
const float OD_ADVANCE_MIN_FRONT_CM = 30.0;   // stop the advance early if something is closer than this straight ahead
const unsigned long OD_ADVANCE_TIMEOUT_MS = 5000;

// --- Arena boundary (white tape seen by the IR line sensors while approaching) ---
const int   OD_BOUNDARY_MIN_SENSORS = 1;      // this many of the 3 IR sensors on tape = at the boundary (1 = any, 3 = all)   TUNE
const float OD_BOUNDARY_TURN_DEG    = 180.0;  // turn this much (left) to face back into the arena before sweeping again
const unsigned long OD_BOUNDARY_TURN_TIMEOUT_MS = 5000;   // 180 deg takes about 2 s at CORNER_SPIN_MMS
const int   OD_MAX_BOUNDARY_HITS    = 5;      // give up after this many boundary turn-arounds

// ---------------------------------------------------------------------
// Public results of objectDetect()
// ---------------------------------------------------------------------
const int OD_RUNNING = 0, OD_REACHED = 1, OD_FAILED = -1;

// ---------------------------------------------------------------------
// State (plain ints, not an enum: see note in Motor.ino)
// ---------------------------------------------------------------------
const int OD_SWEEP = 0, OD_TURN = 1, OD_APPROACH = 2, OD_RESCAN_TURN = 3, OD_DONE = 4, OD_FAIL = 5, OD_BOUNDARY_TURN = 6, OD_ADVANCE = 7, OD_TOUCH = 8;
int   odState        = OD_DONE;
float odScan[OD_N];                 // distance (cm) at each bearing; 999 = no echo
int   odIdx          = 0;           // which bearing is being measured
int   odPings        = 0;           // pings taken at this bearing
float odPingBuf[3];
unsigned long odWaitUntil = 0;
unsigned long odStateStart = 0;
unsigned long odLastRun   = 0;
float odTargetBearing = 0;          // deg, + = left
float odTargetCm      = 0;          // distance measured during the sweep
float odFront         = -1;
int   odLost          = 0;
int   odRescans       = 0;
int   odRetries       = 0;
float odTouchMm       = 0;          // distance still to creep at the end
float odStallMark     = 0;          // travelledMm() at the last stall check
unsigned long odStallTime = 0;
int   odAdvances       = 0;          // advance-and-resweep steps used so far
int   odBoundaryHits  = 0;          // times the robot has hit the arena boundary and turned back
bool  odBoundaryArmed = false;      // boundary check is active (only after the sensors have been off the tape once this approach)

// ---------------------------------------------------------------------
// Servo helpers
// ---------------------------------------------------------------------
/** Call once from setup(). */
void setupScanServo() {
    scanServo.attach(servoPin);
    scanServoTo(0);
}

/** Point the sensor at a bearing in degrees (0 = ahead, + = left). */
void scanServoTo(int bearingDeg) {
    scanServo.write(constrain(OD_SERVO_CENTER + OD_ANGLE_SIGN * bearingDeg, 0, 180));
}

/** Point the sensor straight ahead (wall following and follow-me expect this). */
void scanServoCenter() {
    scanServoTo(0);
}

// ---------------------------------------------------------------------
// Sweep analysis
// ---------------------------------------------------------------------
float median3(float a, float b, float c) {
    if (a > b) { float t = a; a = b; b = t; }     // now a <= b
    if (b > c) b = fmaxf(a, c);                   // c is smaller than b: median is the larger of a and c
    return b;
}

/** How many of the 3 IR line sensors currently see white tape. */
int odTapeSensors() {
    return (lineSensorOnTape(in5) ? 1 : 0) + (lineSensorOnTape(in6) ? 1 : 0) + (lineSensorOnTape(in7) ? 1 : 0);
}

/** True when the IR sensors see the arena boundary tape. Only active once they have been off the tape since the
 *  current drive began (so tape we are still sitting on, e.g. after a turn-back, is ignored until we have left it). */
bool odBoundarySeen() {
    int tape = odTapeSensors();
    if (!odBoundaryArmed) {
        if (tape == 0) odBoundaryArmed = true;
        return false;
    }
    return tape >= OD_BOUNDARY_MIN_SENSORS;
}

bool odValid(float d) {
    return d >= OD_MIN_RANGE_CM && d <= OD_MAX_RANGE_CM;
}

bool  odFound     = false;     // set by odConsider()
float odBestScore = -1e9f;

/** Rate one finished object (readings start..end of the sweep) and remember it if it is the best so far. */
void odConsider(int start, int end, float sumCm, int nValid) {
    float distCm  = sumCm / nValid;                                           // mean distance of the readings that DID echo
    float spanDeg = (end - start + 1) * OD_STEP_DEG - OD_BEAM_DEG;            // whole angle it covers, dead gaps included
    float widthMm = (spanDeg > 0.0f) ? 2.0f * distCm * 10.0f * tanf(0.5f * spanDeg * DEG_TO_RAD) : 0.0f;
    float bearing = -OD_SWEEP_HALF_DEG + 0.5f * (start + end) * OD_STEP_DEG;  // centre of the whole span
    bool  clipped = (start == 0 || end == OD_N - 1);                          // touches the sweep edge: real width is larger

    bool  ok    = (nValid >= OD_MIN_SAMPLES) && widthMm >= OD_MIN_WIDTH_MM && widthMm <= OD_MAX_WIDTH_MM;
    float score = widthMm - OD_DIST_WEIGHT * distCm * 10.0f;

    Serial.print("object bearing="); Serial.print(bearing);
    Serial.print(" dist=");          Serial.print(distCm);
    Serial.print(" width=");         Serial.print(widthMm);
    Serial.print(" n=");             Serial.print(nValid);
    Serial.print(" span=");          Serial.print(start); Serial.print('-'); Serial.print(end);
    if (clipped) Serial.print(" CLIPPED");
    Serial.print(ok ? " score=" : " (ignored) score=");
    Serial.println(score);

    if (ok && score > odBestScore) {
        odBestScore     = score;
        odTargetBearing = bearing;
        odTargetCm      = distCm;
        odFound         = true;
    }
}

/**
 * Group the sweep into objects and choose the best one.
 * Runs of readings at similar distances form a piece. Two pieces separated only by a short dead gap (no echo, e.g. a flat
 * face turned away from the sensor) at a similar distance are merged into ONE object.
 * @return true if a target was chosen (odTargetBearing / odTargetCm are set)
 */
bool odChooseTarget() {
    odFound     = false;
    odBestScore = -1e9f;

    Serial.print("scan(cm)=");
    for (int k = 0; k < OD_N; k++) { Serial.print((int)odScan[k]); Serial.print(k < OD_N - 1 ? ',' : '\n'); }

    bool  have = false;                 // an object is being built
    int   cs = 0, ce = 0, cn = 0;       // its first reading, last reading, number of valid readings
    float csum = 0;                     // sum of its valid distances
    int   i = 0;

    while (i < OD_N) {
        if (!odValid(odScan[i])) { i++; continue; }

        // One piece: consecutive valid readings at about the same distance
        int   start = i, j = i;
        float sum = odScan[i];
        while (j + 1 < OD_N && odValid(odScan[j + 1]) && fabsf(odScan[j + 1] - odScan[j]) <= OD_CLUSTER_JUMP_CM) {
            j++;
            sum += odScan[j];
        }
        int count = j - start + 1;

        if (have) {
            int   gapSamples = start - ce - 1;                                  // readings with no echo between the two pieces
            float gapDeg     = gapSamples * OD_STEP_DEG;
            float prevCm     = csum / cn;
            float gapMm      = 2.0f * prevCm * 10.0f * tanf(0.5f * gapDeg * DEG_TO_RAD);
            float distDiff   = fabsf(prevCm - sum / count);
            // gapSamples > 0: a real dropout, not a depth step (an object in front of a wall must stay separate)
            if (gapSamples > 0 && gapMm <= OD_MERGE_GAP_MM && distDiff <= OD_MERGE_DIST_CM) {
                ce = j;  csum += sum;  cn += count;                             // same object: extend it
                i = j + 1;
                continue;
            }
            odConsider(cs, ce, csum, cn);                                       // different object: finish the previous one
        }
        cs = start;  ce = j;  csum = sum;  cn = count;  have = true;
        i = j + 1;
    }
    if (have) odConsider(cs, ce, csum, cn);

    if (odFound) {
        Serial.print("target bearing="); Serial.print(odTargetBearing);
        Serial.print(" dist=");          Serial.println(odTargetCm);
    } else {
        Serial.println("no object found");
    }
    return odFound;
}

// ---------------------------------------------------------------------
// State changes
// ---------------------------------------------------------------------
void odStartSweep() {
    stopRobot();
    odIdx = 0;
    odPings = 0;
    scanServoTo(-OD_SWEEP_HALF_DEG);
    odWaitUntil = millis() + OD_FIRST_SETTLE_MS;
    odState = OD_SWEEP;
    odStateStart = millis();
    Serial.println("object detect: sweeping");
}

void odBeginApproach() {
    stopRobot();
    markMotion();
    resetStraight();
    odLost = 0;
    odFront = -1;
    odLastRun = 0;
    odBoundaryArmed = false;   // if we start on the tape (e.g. just turned back from it), ignore it until we have left it
    odState = OD_APPROACH;
    odStateStart = millis();
    Serial.println("object detect: approaching");
}

void odBeginTurn() {
    scanServoCenter();
    markMotion();
    odState = OD_TURN;
    odStateStart = millis();
    if (fabsf(odTargetBearing) < OD_MIN_TURN_DEG) odBeginApproach();
}

/** Call when starting object detection (command change). */
void resetObjectDetect() {
    odRescans = 0;
    odRetries = 0;
    odBoundaryHits = 0;
    odAdvances = 0;
    if (OD_ADVANCE_FIRST) odBeginAdvance(true);   // drive forward first; the sweep starts when that is done
    else                  odStartSweep();
}

/** Close enough: creep the last bit (frontCm is the last good sensor reading). */
void odBeginTouch(float frontCm) {
    markMotion();
    resetStraight();
    odTouchMm = fmaxf(0.0f, (frontCm - OD_TOUCH_READING_CM) * 10.0f);
    odStallMark = 0;
    odStallTime = millis();
    odState = OD_TOUCH;
    odStateStart = millis();
    Serial.print("object detect: final creep, mm="); Serial.println(odTouchMm);
}

/** Nothing found: drive straight ahead OD_ADVANCE_MM, then sweep again. */
void odBeginAdvance(bool beforeFirstSweep) {
    stopRobot();
    scanServoCenter();
    markMotion();
    resetStraight();
    odBoundaryArmed = false;
    odLastRun = 0;
    odState = OD_ADVANCE;
    odStateStart = millis();
    Serial.println(beforeFirstSweep ? "object detect: driving forward before the first sweep"
                                    : "object detect: nothing in range, driving forward to look again");
}

/** The approach failed or nothing was found: sweep again (or give up). */
void odAfterMiss(bool nothingFound) {
    if (nothingFound) {
        if (odAdvances < OD_MAX_ADVANCES) { odAdvances++; odBeginAdvance(false); return; }
        if (odRescans >= OD_MAX_RESCANS) { odState = OD_FAIL; stopRobot(); Serial.println("object detect: FAILED, nothing found"); return; }
        odRescans++;
        scanServoCenter();
        markMotion();
        odState = OD_RESCAN_TURN;
        odStateStart = millis();
        Serial.println("object detect: nothing here, turning to look elsewhere");
    } else {
        if (odRetries >= OD_MAX_RETRIES) { odState = OD_FAIL; stopRobot(); Serial.println("object detect: FAILED, lost the object"); return; }
        odRetries++;
        odStartSweep();
    }
}

/** The IR sensors found the arena boundary tape: turn around, then sweep again (or give up). */
void odAfterBoundary() {
    stopRobot();
    if (odBoundaryHits >= OD_MAX_BOUNDARY_HITS) {
        odState = OD_FAIL;
        Serial.println("object detect: FAILED, kept reaching the arena boundary");
        return;
    }
    odBoundaryHits++;
    scanServoCenter();
    markMotion();
    odState = OD_BOUNDARY_TURN;
    odStateStart = millis();
    Serial.println("object detect: arena boundary (white line) reached, turning back");
}

// ---------------------------------------------------------------------
// Main entry point
// ---------------------------------------------------------------------
/**
 * @brief Run object detection. Call every pass of loop() while in this mode.
 * @param speed approach speed, mm/s (the robot slows down near the object)
 * @return OD_RUNNING, OD_REACHED (stopped next to the object) or OD_FAILED
 */
int objectDetect(float speed) {
    unsigned long now = millis();

    if (odState == OD_SWEEP) {
        if (now < odWaitUntil) return OD_RUNNING;

        float d = readDistanceCm(trigF, echoF);
        odPingBuf[odPings++] = (d < 0) ? 999.0f : d;          // no echo = far away
        if (odPings < 3) {
            odWaitUntil = now + OD_PING_GAP_MS;
            return OD_RUNNING;
        }

        odScan[odIdx] = median3(odPingBuf[0], odPingBuf[1], odPingBuf[2]);
        odPings = 0;
        odIdx++;
        if (odIdx < OD_N) {
            scanServoTo(-OD_SWEEP_HALF_DEG + odIdx * OD_STEP_DEG);
            odWaitUntil = now + OD_SETTLE_MS;
            return OD_RUNNING;
        }

        // Sweep finished
        scanServoCenter();
        if (odChooseTarget()) odBeginTurn();
        else                  odAfterMiss(true);
    }

    else if (odState == OD_TURN || odState == OD_RESCAN_TURN || odState == OD_BOUNDARY_TURN) {
        // Spin in place by the wanted angle (measured by the encoders), then approach / sweep again
        bool  boundary = (odState == OD_BOUNDARY_TURN);
        bool  rescan   = (odState == OD_RESCAN_TURN) || boundary;     // both end in a fresh sweep
        float wanted   = boundary ? OD_BOUNDARY_TURN_DEG : rescan ? OD_RESCAN_TURN_DEG : fabsf(odTargetBearing);
        bool  left     = rescan ? true : (odTargetBearing > 0);
        unsigned long timeout = boundary ? OD_BOUNDARY_TURN_TIMEOUT_MS : OD_TURN_TIMEOUT_MS;
        if (turnedDeg() >= wanted - OD_TURN_COAST_DEG || now - odStateStart > timeout) {
            stopRobot();
            if (rescan) odStartSweep();
            else        odBeginApproach();
        } else if (left) {
            spinLeft(CORNER_SPIN_MMS);
        } else {
            spinRight(CORNER_SPIN_MMS);
        }
    }

    else if (odState == OD_ADVANCE) {
        if (odBoundarySeen()) {                                // reached the edge of the arena: turn back instead
            odAfterBoundary();
            return (odState == OD_FAIL) ? OD_FAILED : OD_RUNNING;
        }
        bool done = travelledMm() >= OD_ADVANCE_MM || now - odStateStart > OD_ADVANCE_TIMEOUT_MS;
        // Front check (not during the first moment: the servo is still swinging back to centre)
        if (!done && now - odStateStart > OD_FIRST_SETTLE_MS && now - odLastRun >= OD_APPROACH_INTERVAL_MS) {
            odLastRun = now;
            float front = readDistanceCm(trigF, echoF);
            if (front > 0 && front < OD_ADVANCE_MIN_FRONT_CM) done = true;     // something close ahead: stop and sweep
        }
        if (done) {
            stopRobot();
            odStartSweep();
        } else {
            driveStraight(fmaxf(speed, V_MIN_MMS), +1);
        }
    }

    else if (odState == OD_TOUCH) {
        float moved = travelledMm();
        bool touching = false;
        if (now - odStateStart <= OD_TOUCH_GRACE_MS) {
            odStallMark = moved;
            odStallTime = now;
        } else if (now - odStallTime >= OD_STALL_MS) {
            if (moved - odStallMark < OD_STALL_MM) touching = true;      // wheels barely turning: we're against it
            odStallMark = moved;
            odStallTime = now;
        }
        if (touching || moved >= odTouchMm || now - odStateStart > OD_TOUCH_TIMEOUT_MS) {
            stopRobot();
            odState = OD_DONE;
            Serial.print("object detect: reached, touching. crept mm="); Serial.println(moved);
        } else {
            driveStraight(V_MIN_MMS, +1);                              // slowest speed the robot can hold = gentle contact
        }
    }

    else if (odState == OD_APPROACH) {
        // Arena boundary: checked on every pass (digital reads are cheap) so thin tape isn't driven over between 60 ms checks
        if (odBoundarySeen()) {
            odAfterBoundary();
            return (odState == OD_FAIL) ? OD_FAILED : OD_RUNNING;
        }

        if (now - odLastRun < OD_APPROACH_INTERVAL_MS) return OD_RUNNING;
        odLastRun = now;

        float front    = readDistanceCm(trigF, echoF);
        float travelCm = travelledMm() / 10.0f;
        float remainCm = odTargetCm - travelCm;               // where the sweep says the object still is

        // Arrived (the sensor sees it close)
        if (front > 0 && front <= OD_STOP_CM) {
            odBeginTouch(front);
            return OD_RUNNING;
        }

        // No echo (a face turned away from the sensor) but dead reckoning says we are there: do the final creep anyway.
        // The stall check in OD_TOUCH stops the robot when it meets the object.
        if (front < 0 && remainCm <= OD_STOP_CM) {
            odBeginTouch(fmaxf(remainCm, OD_TOUCH_READING_CM + 2.0f));
            return OD_RUNNING;
        }

        // Is the object still ahead of us? Only a real echo much farther than expected counts as "not here".
        // No echo says nothing (it is normal for faceted objects); the overshoot check below covers a truly missing object.
        if (front > 0) {
            if (front > remainCm + OD_LOST_MARGIN_CM) odLost++; else odLost = 0;
        }
        if (odLost >= OD_LOST_COUNT || travelCm > odTargetCm + OD_OVERSHOOT_CM) {
            stopRobot();
            Serial.println("object detect: object not where expected");
            odAfterMiss(false);
            return (odState == OD_FAIL) ? OD_FAILED : OD_RUNNING;
        }

        // Slow down smoothly: full speed at OD_SLOW_CM, V_MIN_MMS at OD_STOP_CM.
        // Without an echo, use the dead-reckoned distance so the robot still slows down.
        float top = fmaxf(speed, V_MIN_MMS);
        float ref = (front > 0) ? front : remainCm;
        float s = top;
        if (ref < OD_SLOW_CM) {
            float frac = constrain((ref - OD_STOP_CM) / (OD_SLOW_CM - OD_STOP_CM), 0.0f, 1.0f);
            s = V_MIN_MMS + (top - V_MIN_MMS) * frac;
        }
        driveStraight(s, +1);

        Serial.print("approach front="); Serial.print(front);
        Serial.print(" expected=");      Serial.println(remainCm);
    }

    if (odState == OD_DONE) return OD_REACHED;
    if (odState == OD_FAIL) return OD_FAILED;
    return OD_RUNNING;
}
