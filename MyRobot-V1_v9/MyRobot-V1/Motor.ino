/**
 * @file Motor.ino
 * @brief Simple H-bridge motor control helpers + autonomous modes.
 *
 * Provides a minimal interface for driving DC motors using an L298N
 * (Arduino-style platforms).
 *
 * Direction is controlled via two input pins, and speed is controlled
 * by PWM on the enable pin (analogWrite, 0-255).
 *
 * Low-level functions take pins as parameters (one motor at a time).
 * High-level functions (driveForward, turnLeft, ...) use the global pin
 * variables defined in MyRobot-V1.ino and control both motors together.
 *
 * Motor A = RIGHT wheel, Motor B = LEFT wheel.
 *
 * ALL speeds in this file are in mm/s (signed, + = forward). They are TARGETS for the closed-loop wheel speed
 * controller in SpeedControl.ino, which uses the encoders to find the PWM. PWM only appears in the low-level
 * drive()/reverse()/stop()/driveSigned() helpers below, which that controller calls.
 *
 * MIN_PWM (MyRobot-V1.ino) is the lowest PWM that actually moves the robot; weaker only makes the motors hum.
 *
 * Wall-follow mode handles right-wall corners and the known maze cross-section (from the "robot with wall-following" version).
 * Line-follow mode is the working v7 line follower (bottom of this file).
 * Corner / wall logic uses the wheel encoders (see Encoder.ino) for distance and angle
 * instead of timers: travelledMm(), turnedDeg(), markMotion(). Timeouts are kept only as
 * a safety net in case an encoder stops working.
 *
 * @author Paul Bucci
 * @date 2026
 */


// ---------------------------------------------------------------------
// Low-level: one motor at a time
// ---------------------------------------------------------------------

/**
 * @brief Drives a DC motor in the "forward" direction at a given speed.
 *
 * @param in1   GPIO pin connected to motor driver input 1 (direction control)
 * @param in2   GPIO pin connected to motor driver input 2 (direction control)
 * @param enA   PWM-capable pin connected to motor driver enable pin
 * @param speed Speed from 0 (off) to 255 (full)
 */
void drive(int in1, int in2, int enA, int speed) {
    digitalWrite(in1, LOW);                      // Direction control: IN1
    digitalWrite(in2, HIGH);                     // Direction control: IN2
    analogWrite(enA, constrain(speed, 0, 255));  // Speed via PWM
}

/**
 * @brief Drives a DC motor in the "backward" direction at a given speed.
 *        (Same as drive(), but with the direction pins flipped.)
 */
void reverse(int in1, int in2, int enA, int speed) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(enA, constrain(speed, 0, 255));
}

/**
 * @brief Stops a DC motor.
 */
void stop(int in1, int in2, int enA) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(enA, 0);                         // Disable motor driver
}

/**
 * @brief Drives a motor with a signed speed.
 *        Positive = forward, negative = backward.
 *        |speed| below MIN_PWM can't move the robot (the motor only hums), so it stops instead.
 *
 * @param speed Signed speed from -255 to 255
 */
void driveSigned(int in1, int in2, int enA, int speed) {
    if (speed >= MIN_PWM) {
        drive(in1, in2, enA, speed);
    } else if (speed <= -MIN_PWM) {
        reverse(in1, in2, enA, -speed);
    } else {
        stop(in1, in2, enA);
    }
}


// ---------------------------------------------------------------------
// High-level: both wheels. Speeds are mm/s TARGETS for the closed-loop speed
// controller (SpeedControl.ino), not PWM. A wheel asked for less than V_MIN_MMS
// (but not 0) is stopped, because the robot can't hold a speed that low.
// ---------------------------------------------------------------------

/** @brief Stop both motors and switch the speed controller off. */
void stopRobot() {
    stopWheelControl();
    stop(in1, in2, enA);
    stop(in3, in4, enB);
}

/** @brief Drive both wheels forward at `speed` mm/s. */
void driveForward(float speed) {
    setWheelSpeeds(speed, speed);
}

/** @brief Drive both wheels backward at `speed` mm/s. */
void driveBackward(float speed) {
    setWheelSpeeds(-speed, -speed);
}

/**
 * @brief Turn right while driving forward: right wheel slower than left.
 * @param speed Speed of the outside (left) wheel, mm/s
 * @param turn  How much to slow the inside (right) wheel, mm/s. Bigger = sharper.
 *              If speed - turn is below V_MIN_MMS the inside wheel stops (robot pivots on it).
 */
void turnRight(float speed, float turn) {
    setWheelSpeeds(speed, speed - turn);     // (left, right)
}

/** @brief Turn left while driving forward: left wheel slower than right. */
void turnLeft(float speed, float turn) {
    setWheelSpeeds(speed - turn, speed);
}

/** @brief Turn right while backing up. */
void turnRightBackward(float speed, float turn) {
    setWheelSpeeds(-speed, -(speed - turn));
}

/** @brief Turn left while backing up. */
void turnLeftBackward(float speed, float turn) {
    setWheelSpeeds(-(speed - turn), -speed);
}

/** @brief Spin in place to the right: right wheel back, left wheel forward, each at `speed` mm/s. */
void spinRight(float speed) {
    setWheelSpeeds(speed, -speed);
}

/** @brief Spin in place to the left: right wheel forward, left wheel back, each at `speed` mm/s. */
void spinLeft(float speed) {
    setWheelSpeeds(-speed, speed);
}

// ---------------------------------------------------------------------
// Sensing + autonomous modes
// ---------------------------------------------------------------------
unsigned long FOLLOW_INTERVAL_MS = 60;

// Follow-me
float FOLLOW_DIST_CM  = 15.0;
float DEADBAND_CM     = 3.0;
float MAX_RANGE_CM    = 100.0;
float FOLLOW_KP       = 3.0;    // extra mm/s per cm of error BEYOND the deadband, added on top of V_MIN_MMS
                                // (speed runs from V_MIN_MMS at the deadband edge up to the commanded speed)

// Wall following (all speeds in mm/s; base speed >= V_MIN_MMS)
float WALL_KP        = 6.5;     // mm/s of wheel-speed difference per cm of wall-distance error
float WALL_KD        = 10.0;    // mm/s per unit wall SLOPE (cm of wall-distance change per cm travelled x10, ~tan of the
                                // angle to the wall), measured from the encoders. Speed-independent, unlike a per-second rate.
float MAX_CORR       = 90.0;    // max steering AWAY from the wall, mm/s. The slow wheel is clamped at V_MIN_MMS and the extra
                                // differential comes from speeding the fast wheel up (capped at V_MAX_MMS).
float MAX_CORR_TOWARD = 90.0;   // max steering TOWARD the wall (convex curves need more authority)
float FRONT_STOP_CM  = 15.0;    // stop distance when (almost) standing still. It grows with MEASURED speed (STOP_CM_PER_MMS).
float STOP_CM_PER_MMS = 0.03;   // extra stop distance, cm per mm/s of measured speed: reaction time + coasting
float FRONT_STOP_MAX_CM = 22.0; // cap on the speed-scaled front slowdown threshold
int   MAX_MISSES     = 8;
float WALL_MIN_DS_MM = 8.0;     // need at least this much travel between slope samples (a tick is only a few mm)

// Corner handling
float FRONT_SLOW_CM      = 40.0;  // start slowing down when a wall is this close ahead, at standstill. Speed is ramped down to V_MIN_MMS at the stop distance.
float SLOW_CM_PER_MMS    = 0.08;  // extra slow-down start distance, cm per mm/s of measured speed
float OUTSIDE_JUMP_CM    = 25.0;  // reading jumps this far in ONE step vs. the filtered value = wall just ended (sharp outside corner)
float OUTSIDE_LOST_CM    = 60.0;  // reading this far beyond target = wall is gone (gradual loss); also lost after MAX_MISSES no-echoes
float OUTSIDE_FAR_CM     = 12.0;  // right reading this far beyond target counts as "lost" (no echo also counts as lost)
float WALL_FOUND_CM      = 25.0;  // after an outside-corner turn: wall found when right sensor reads < target + this, twice in a row

// --- Encoder-based distances / angles (these replaced the *_MS timers; all are starting guesses, TUNE) ---
float OUTSIDE_LOST_MM    = 40.0;  // right sensor lost the wall for this much TRAVEL = wall has ended      (was OUTSIDE_LOST_MS 250)
// Outside corner = (1) drive past the corner, (2) spin right IN PLACE, (3) drive straight until the new wall is seen.
// (A gentle arc can't work: the inner wheel can't go below V_MIN_MMS, so the arc would be far too wide.)
// Step 1 distance is computed from the wall standoff: the wheel axle must be one standoff past the corner before turning.
float OUTSIDE_FWD_OFFSET_MM = 0.0;    // extra forward travel: how far the right sensor sits AHEAD of the wheel axle, plus clearance. TUNE.
float OUTSIDE_FWD_MIN_MM    = 20.0;   // never drive less than this after the wall is lost
float OUTSIDE_TURN_DEG      = 50.0;   // first turn degree
float FIRST_RIGHT_TURN_CM   = 15.0;   // trigger first turn if front senses wall within this distance
float ROUTE_CROSS_FOUND_CM  = 15.0;
float POST_CROSS_FRONT_TRIGGER_CM = 2.0;  // trigger the one-time left correction at/inside this front distance
float POST_CROSS_LEFT_TURN_DEG = 20.0;   // encoder-estimated left correction angle after the cross-section.
float OUTSIDE_FIND_MAX_MM   = 800.0;
float OUTSIDE_FIND_MIN_MM   = 500.0;  
float POST_TURN_SETTLE_MM = 200.0;// after any corner, limit steering for this much travel                 (was POST_TURN_SETTLE_MS 800)

// --- Safety-net timeouts (only matter if an encoder dies) ---
unsigned long OUTSIDE_TIMEOUT_MS     = 4000;  // give up the outside turn / wall search after this long
unsigned long OUTSIDE_FWD_TIMEOUT_MS = 4000;
unsigned long OUTSIDE_FIND_TIMEOUT_MS = 12000;  // give up the straight run after this long

// --- Speeds, mm/s ---
float CORNER_SPIN_MMS = 120.0;   // wheel speed while spinning in place at inside AND outside corners (>= V_MIN_MMS).
                                 // The speed controller adds whatever PWM it takes to hold this, even against the extra torque a spin needs.
float SETTLE_MAX_CORR = 30.0;    // max steering (either way, mm/s) during the post-corner settling distance

// Captured wall target
float TARGET_MIN_CM  = 8.0;
float TARGET_MAX_CM  = 40.0;
const int CAL_SAMPLES = 5;

// Wall-follow state (global so it can be reset)
float wallTarget  = -1;        // -1 = not captured yet
float wfFiltered  = -1;
float wfRate      = 0;         // wall slope (see WALL_KD)
float wfPrevD     = -1;        // filtered wall distance at the last slope sample (-1 = none yet)
float wfPrevDist  = 0;         // odoDist at the last slope sample
float wfLastGood  = -1;
int   wfMisses    = 0;
int   wfCalCount  = 0;
float wfCalSum    = 0;
unsigned long wfLastRun = 0;

// (plain ints, not an enum: Arduino's auto-generated prototypes can't see enum types across .ino tabs)
const int WF_FOLLOW = 0, WF_OUTSIDE_FWD = 2, WF_OUTSIDE_FIND = 3, WF_OUTSIDE_TURN = 4;
int wfState = WF_FOLLOW;
unsigned long wfStateStart = 0;
int   wfFoundCount = 0;          // consecutive 'new wall found' readings during the arc
bool  wfLost = false;            // right sensor currently doesn't see the wall
float wfLostAtMm = 0;            // odoDist when the wall was first lost
int   wfNearStreak = 0;          // consecutive good wall readings (a stray echo must not cancel 'lost')
float outsideFwdMm = 0;          // how far to drive past the corner before turning (computed when the wall is lost)
float wfSettleMm = 0;            // gentle-steering distance after a corner ends (0 = not settling)

// --- Wall-follow unstuck recovery ---
const float         WF_FRONT_STUCK_CM    = 4.0;  // front wall closer than this counts as blocked in front
const int           WF_FRONT_STUCK_HITS  = 5;     // consecutive checks (~180 ms at 60 ms interval) before backing up
int                 wfFrontStuckHits     = 0;
const unsigned long WF_STUCK_CHECK_MS    = 350;   // how often to check if commanded motion produced real travel
const float         WF_STUCK_MIN_MM      = 4.0;   // minimum |odoDist| change per check window before counting as stuck
const int           WF_STUCK_MAX_HITS    = 2;     // consecutive stuck windows (~700 ms) before triggering recovery
const float         WF_UNSTUCK_BACK_MM   = 80.0;  // distance to back up away from an obstacle/corner
const float         WF_UNSTUCK_TURN_DEG  = 35.0;  // spin left (away from right wall) after backing up
const unsigned long WF_UNSTUCK_BACK_MS   = 1500;  // safety timeout for backing up
const unsigned long WF_UNSTUCK_TURN_MS   = 2000;  // safety timeout for turning away
const unsigned long WF_STUCK_GRACE_MS    = 800;   // ignore stall checks right after a recovery or state change

const int WF_UNSTUCK_BACK = 5, WF_UNSTUCK_TURN = 6;

float         wfStuckMarkDist   = 0;
unsigned long wfStuckLastCheck  = 0;
int           wfStuckHits       = 0;
unsigned long wfStuckGraceUntil = 0;

// Known maze path: first right turn, continue straight through the right opening,
// then return to ordinary right-wall following for the gradual final corner.
bool mazeRouteEnabled = true;
int routeStage = 0;                 // 0 = initial straight, 1 = first corner/cross pending, 2 = after cross, 3/4 = correction turn/done
bool routeCrossing = false;
int routeCrossFoundCount = 0;
int routeCrossOpenCount = 0;
unsigned long routeDiagLastPrint = 0;

/** @brief Distance in cm from ultrasonic sensor, or -1 on no echo */
float readDistanceCm(int trig, int echo) {
    digitalWrite(trig, LOW);    delayMicroseconds(2);
    digitalWrite(trig, HIGH);   delayMicroseconds(10);
    digitalWrite(trig, LOW);
    unsigned long dur = pulseIn(echo, HIGH, 25000);  // 25 ms timeout
    if (dur == 0) return -1;
    return dur * 0.0343 / 2.0;
}

/** @brief Follow whatever is in front of the robot. Call often from loop().
 *         Uses the encoder-balanced straight driver so it doesn't veer while approaching/backing off. */
void followMe(float maxSpeed) {
    static unsigned long lastRun = 0;
    static float filtered = -1;
    static int lastDir = 0;      // 0 = stopped, +1 = forward, -1 = backward (restart the straight baseline on change)

    if (millis() - lastRun < FOLLOW_INTERVAL_MS) return;
    lastRun = millis();

    float d = readDistanceCm(trigF, echoF);
    if (d < 0 || d > MAX_RANGE_CM) {      // nothing in range: stop and wait
        filtered = -1;
        lastDir = 0;
        stopRobot();
        return;
    }

    filtered = (filtered < 0) ? d : 0.5 * filtered + 0.5 * d;

    float error = filtered - FOLLOW_DIST_CM;   // + = too far, - = too close
    Serial.print("front="); Serial.println(filtered);

    if (fabs(error) < DEADBAND_CM) {
        lastDir = 0;
        stopRobot();
        return;
    }

    // V_MIN_MMS at the edge of the deadband, rising with distance error up to the commanded speed
    float top   = fmaxf(maxSpeed, V_MIN_MMS);
    float power = V_MIN_MMS + FOLLOW_KP * (fabsf(error) - DEADBAND_CM);
    power = constrain(power, V_MIN_MMS, top);

    int dir = (error > 0) ? +1 : -1;
    if (dir != lastDir) {                 // (re)starting or reversing: forget old wheel mismatch
        resetStraight();
        lastDir = dir;
    }
    driveStraight(power, dir);
}

/** @brief Call when wall following starts; the next readings set the target. */
void resetWallFollow() {
    wfFrontStuckHits = 0;
    wfSettleMm = 0;
    wfLost     = false;
    wfNearStreak = 0;
    wfFoundCount = 0;
    wfStuckMarkDist = odoDist;
    wfStuckLastCheck = millis();
    wfStuckHits = 0;
    wfStuckGraceUntil = millis() + WF_STUCK_GRACE_MS;
    wallTarget = -1;
    wfFiltered = -1;
    wfRate     = 0;
    wfPrevD    = -1;
    wfLastGood = -1;
    wfMisses   = 0;
    wfCalCount = 0;
    wfCalSum   = 0;
    wfLastRun  = millis();
    wfState    = WF_FOLLOW;
    wfStateStart = millis();
    wfSettleMm = 0;
    wfLost     = false;
    wfNearStreak = 0;
    wfFoundCount = 0;
    routeStage = 0;
    routeCrossing = false;
    routeCrossFoundCount = 0;
    routeCrossOpenCount = 0;
    routeDiagLastPrint = 0;
    markMotion();
    resetStraight();                 // the target-capture run is driven straight
}

/** Choose maze route (F) or generic sensor-driven wall following (G). */
void setWallFollowMode(bool useMazeRoute) {
    mazeRouteEnabled = useMazeRoute;
    resetWallFollow();
    if (!useMazeRoute) routeStage = 2;
}

void enterWallState(int s) {
    wfState = s;
    wfStateStart = millis();
    markMotion();                    // turnedDeg() / travelledMm() now measure from here
    wfLost = false;
    wfNearStreak = 0;
    wfFoundCount = 0;
    if (s == WF_OUTSIDE_FWD || s == WF_OUTSIDE_FIND) resetStraight();
    if (s == WF_FOLLOW) {
        wfSettleMm = POST_TURN_SETTLE_MM;
        wfLastGood = -1;     // forget the OLD wall's distance, or the first reading on the new wall looks like a huge jump
    }
    // Reset the PD memory so we don't carry a stale derivative into FOLLOW
    wfFiltered = -1;
    wfRate = 0;
    wfPrevD = -1;
    wfMisses = 0;
    Serial.print("wallState="); Serial.println(s);
}

/** @brief Follow a wall on the robot's RIGHT, holding the distance it started at.
 *         Handles gradual corners (PD) and outside corners. Front walls no longer trigger a left spin.
 *         Corners are measured in encoder distance / angle, not time. */
void straightFollow(float speed) {
    unsigned long now = millis();
    if (now - wfLastRun < FOLLOW_INTERVAL_MS) return;
    wfLastRun = now;

    float front = readDistanceCm(trigF, echoF);
    float d     = readDistanceCm(trigR, echoR);

    // Front-wall stuck check (when not already in unstuck recovery)
    if (wfState != WF_UNSTUCK_BACK && wfState != WF_UNSTUCK_TURN) {
        if (now < wfStuckGraceUntil) {
            wfFrontStuckHits = 0;
        } else if (front > 0 && front <= WF_FRONT_STUCK_CM) {
            wfFrontStuckHits++;
            if (wfFrontStuckHits >= WF_FRONT_STUCK_HITS) {
                wfFrontStuckHits = 0;
                wfStuckHits = 0;
                stopRobot();
                wfState = WF_UNSTUCK_BACK;
                wfStateStart = now;
                markMotion();
                resetStraight();
                Serial.println("WF unstuck: wall in front, backing up");
                driveBackward(fmaxf(speed, V_MIN_MMS));
                return;
            }
        } else {
            wfFrontStuckHits = 0;
        }
    }

    // Stop / slow-down distances grow with how fast we are ACTUALLY going (encoder speed), so a faster robot reacts earlier.
    // (Spinning in place averages to ~0, so corner turns use the base distances.)
    float vNow    = fabsf(0.5f * (vRight + vLeft));                                       // mm/s
    float stopCm  = fminf(FRONT_STOP_CM + STOP_CM_PER_MMS * vNow, FRONT_STOP_MAX_CM);
    float slowCm  = FRONT_SLOW_CM + SLOW_CM_PER_MMS * vNow;
    bool frontBlocked = (front > 0 && front < stopCm);
    float approachSpeed = speed;
    if (front > 0 && front < slowCm) {
        float frac = constrain((front - stopCm) / (slowCm - stopCm), 0.0f, 1.0f);
        approachSpeed = V_MIN_MMS + (speed - V_MIN_MMS) * frac;
    }

    // The maze-specific F mode starts with a straight approach. Ignore right
    // sensor readings until the front sensor reaches the first-corner trigger.
    if (mazeRouteEnabled && routeStage == 0) {
        if (front > 0 && front <= FIRST_RIGHT_TURN_CM) {
            routeStage = 1;
            Serial.println("Route: first right turn at front threshold");
            enterWallState(WF_OUTSIDE_TURN);
            spinRight(CORNER_SPIN_MMS);
        } else {
            driveStraight(approachSpeed, +1);
        }
        return;
    }

    if (mazeRouteEnabled && routeCrossing) {
        bool wallNear = (d > 0 && d < wallTarget + ROUTE_CROSS_FOUND_CM);
        if (wallNear) routeCrossFoundCount++;
        else routeCrossFoundCount = 0;

        // Normally resume PD following once the right wall returns. If the
        // wall stays open into the gradual left bend, use the existing front
        // slowdown range as a fallback so the robot does not keep driving
        // straight toward the wall at the end of the cross-section.
        bool frontApproaching = (front > 0 && front < slowCm);
        if (routeCrossFoundCount >= 2 || frontApproaching) {
            routeCrossing = false;
            routeStage = 2;
            enterWallState(WF_FOLLOW);
            if (frontApproaching) {
                Serial.println("Route: right-wall follow active; front wall approaching");
            } else {
                Serial.println("Route: right-wall follow active; right wall reacquired");
            }
            return;
        }
        driveStraight(approachSpeed, +1);
        if (now - routeDiagLastPrint >= 250) {
            routeDiagLastPrint = now;
            Serial.print("Route cross right="); Serial.print(d);
            Serial.print(" front="); Serial.print(front);
            Serial.print(" travelMm="); Serial.println(travelledMm());
        }
        return;
    }

    // After the cross-section, make one small left correction if the front
    // sensor detects a wall at the close trigger, then resume wall following.
    if (mazeRouteEnabled && routeStage == 2 && wfState == WF_FOLLOW
        && front > 0 && front <= POST_CROSS_FRONT_TRIGGER_CM) {
        routeStage = 3;
        markMotion();
        Serial.print("Route: front wall within trigger; turn left ");
        Serial.print(POST_CROSS_LEFT_TURN_DEG);
        Serial.println(" degrees");
        spinLeft(CORNER_SPIN_MMS);
        return;
    }
    if (mazeRouteEnabled && routeStage == 3) {
        if (turnedDeg() >= POST_CROSS_LEFT_TURN_DEG) {
            routeStage = 4;
            enterWallState(WF_FOLLOW);
            Serial.println("Route: left correction complete; resume wall follow");
        } else {
            spinLeft(CORNER_SPIN_MMS);
        }
        return;
    }

    // ---------------- Corner states ----------------

    // ---------------- Unstuck recovery states ----------------
    if (wfState == WF_UNSTUCK_BACK) {
        if (travelledMm() >= WF_UNSTUCK_BACK_MM || now - wfStateStart > WF_UNSTUCK_BACK_MS) {
            stopRobot();
            wfState = WF_UNSTUCK_TURN;
            wfStateStart = now;
            markMotion();
            Serial.println("WF unstuck: spinning left away from wall");
            spinLeft(CORNER_SPIN_MMS);
        } else {
            driveBackward(fmaxf(speed, V_MIN_MMS));
        }
        return;
    }

    if (wfState == WF_UNSTUCK_TURN) {
        if (turnedDeg() >= WF_UNSTUCK_TURN_DEG || now - wfStateStart > WF_UNSTUCK_TURN_MS) {
            stopRobot();
            routeCrossing = false;
            routeCrossFoundCount = 0;
            routeCrossOpenCount = 0;
            wfStuckHits = 0;
            wfFrontStuckHits = 0;
            wfStuckMarkDist = odoDist;
            wfStuckLastCheck = now;
            wfStuckGraceUntil = now + WF_STUCK_GRACE_MS;
            enterWallState(WF_FOLLOW);
            Serial.println("WF unstuck: resuming wall follow");
        } else {
            spinLeft(CORNER_SPIN_MMS);
        }
        return;
    }

    if (wfState == WF_OUTSIDE_FWD) {
        if (travelledMm() >= outsideFwdMm || now - wfStateStart > OUTSIDE_FWD_TIMEOUT_MS) {
            if (mazeRouteEnabled && routeStage == 0) {
                routeStage = 1;
                Serial.println("Route: first right turn");
            }
            enterWallState(WF_OUTSIDE_TURN);
        } else {
            driveStraight(approachSpeed, +1);
            return;
        }
    }

    if (wfState == WF_OUTSIDE_TURN) {
        // Spin right in place (same proven mechanism as the inside corner, measured by the encoders)
        float turned = turnedDeg();
        if (turned >= OUTSIDE_TURN_DEG || now - wfStateStart > OUTSIDE_TIMEOUT_MS) {
            Serial.print("outside turn done, deg="); Serial.println(turned);
            enterWallState(WF_OUTSIDE_FIND);
        } else {
            spinRight(CORNER_SPIN_MMS);
            return;
        }
    }

    if (wfState == WF_OUTSIDE_FIND) {
        // First maze corner: drive a fixed distance after the turn before
        // reacquiring the right wall. This was the pre-scripted route behavior.
        if (mazeRouteEnabled && routeStage == 1) {
            if (travelledMm() >= OUTSIDE_FIND_MIN_MM) {
                wallTarget = -1;
                wfCalCount = 0;
                wfCalSum = 0;
                enterWallState(WF_FOLLOW);
                resetStraight();
                driveStraight(speed, +1);
            } else {
                driveStraight(speed, +1);
            }
            return;
        }

        // Generic outside-corner recovery for subsequent openings.
        bool movedPastCorner = travelledMm() >= OUTSIDE_FIND_MIN_MM;
        bool wallNear = movedPastCorner && (d > 0 && d < wallTarget + WALL_FOUND_CM);
        if (wallNear) wfFoundCount++; else wfFoundCount = 0;
        if (wfFoundCount >= 2 || travelledMm() > OUTSIDE_FIND_MAX_MM
            || now - wfStateStart > OUTSIDE_FIND_TIMEOUT_MS) {
            enterWallState(WF_FOLLOW);
        } else {
            driveStraight(speed, +1);
            return;
        }
    }

    // 1. Stuck detector (once wall target is captured and outside recovery states)
    if (wallTarget >= 0) {
        if (now < wfStuckGraceUntil) {
            wfStuckMarkDist = odoDist;
            wfStuckLastCheck = now;
            wfStuckHits = 0;
        } else if (now - wfStuckLastCheck >= WF_STUCK_CHECK_MS) {
            float moved = fabsf(odoDist - wfStuckMarkDist);
            wfStuckMarkDist = odoDist;
            wfStuckLastCheck = now;

            if (moved < WF_STUCK_MIN_MM) {
                wfStuckHits++;
                if (wfStuckHits >= WF_STUCK_MAX_HITS) {
                    stopRobot();
                    wfState = WF_UNSTUCK_BACK;
                    wfStateStart = now;
                    wfStuckHits = 0;
                    markMotion();
                    resetStraight();
                    Serial.println("WF unstuck: motion stalled, backing up");
                    driveBackward(fmaxf(speed, V_MIN_MMS));
                    return;
                }
            } else {
                wfStuckHits = 0;
            }
        }
    }

    // ---------------- WF_FOLLOW ----------------

    // Front distance scales speed. Front walls no longer trigger a generic
    // left turn; the route-only left correction above uses right distance.
    bool rightOpen = (d < 0) || (wallTarget > 0 && d > wallTarget + OUTSIDE_FAR_CM);
    if (mazeRouteEnabled && frontBlocked && routeStage == 0) {
        if (front > 0 && front <= FIRST_RIGHT_TURN_CM) {
            routeStage = 1;
            Serial.println("Route: first right turn");
            enterWallState(WF_OUTSIDE_TURN);
            spinRight(CORNER_SPIN_MMS);
        } else {
            // The general slowdown distance can be farther than the route's
            // right-turn trigger. Keep approaching instead of taking the
            // generic left inside-corner turn.
            driveStraight(approachSpeed, +1);
        }
        return;
    }
    if (mazeRouteEnabled && frontBlocked && routeStage == 1) {
        driveStraight(approachSpeed, +1);
        return;
    }

    // Slow down smoothly as a wall approaches: full speed at slowCm, down to V_MIN_MMS at the stop distance
    float driveSpeed = speed;
    if (front > 0 && front < slowCm) {
        float frac = constrain((front - stopCm) / (slowCm - stopCm), 0.0f, 1.0f);
        driveSpeed = V_MIN_MMS + (speed - V_MIN_MMS) * frac;
    }

    // 2. Capture the target: drive straight (encoder-balanced) and average the first valid readings
    if (wallTarget < 0) {
        if (d > 0) {
            wfCalSum += d;
            wfCalCount++;
            if (wfCalCount >= CAL_SAMPLES) {
                wallTarget = constrain(wfCalSum / wfCalCount, TARGET_MIN_CM, TARGET_MAX_CM);
                wfLastGood = wallTarget;
                Serial.print("target="); Serial.println(wallTarget);
            }
        }
        driveStraight(speed, +1);
        return;
    }

    // 3. Outside (convex) corner: the right sensor loses the wall.
    //    Lost = no echo OR a reading well beyond the target. If it stays lost for OUTSIDE_LOST_MM of travel
    //    (or jumps a long way in one step) the wall has ended -> drive forward, then arc around it.
    if (d < 0) {
        wfMisses++;
    } else {
        wfMisses = 0;
    }
    bool sharpJump = (d > 0 && wfLastGood > 0 && (d - wfLastGood) > OUTSIDE_JUMP_CM);
    bool lostReading = (d < 0) || (d > wallTarget + OUTSIDE_FAR_CM);
    if (lostReading) {
        wfNearStreak = 0;
        if (!wfLost) { wfLost = true; wfLostAtMm = odoDist; }
    } else {
        if (wfNearStreak < 100) wfNearStreak++;
        if (wfNearStreak >= 2) wfLost = false; // two good readings in a row: the wall is really still there (one stray echo doesn't count)
    }
    bool wallGone = (wfLost && fabs(odoDist - wfLostAtMm) >= OUTSIDE_LOST_MM)
                    || (d > 0 && d > wallTarget + OUTSIDE_LOST_CM)
                    || (wfMisses > MAX_MISSES);
    if (mazeRouteEnabled && routeStage == 1 && rightOpen && (sharpJump || wallGone)) {
        if (routeCrossOpenCount < 100) routeCrossOpenCount++;
    } else {
        routeCrossOpenCount = 0;
    }
    if (mazeRouteEnabled && (sharpJump || wallGone) && routeStage == 1 && routeCrossOpenCount >= 2) {
        routeCrossing = true;
        routeCrossFoundCount = 0;
        routeCrossOpenCount = 0;
        markMotion();
        resetStraight();
        Serial.println("Cross-section: continuing straight");
        driveStraight(speed, +1);
        return;
    }
    if (mazeRouteEnabled && (sharpJump || wallGone) && routeStage == 1) {
        driveStraight(speed, +1);
        return;
    }
    if (sharpJump || wallGone) {
        // Drive on until the axle is one standoff (wallTarget) past the corner, minus what we've already covered since losing it
        float lostTravel = wfLost ? fabs(odoDist - wfLostAtMm) : 0;
        outsideFwdMm = fmaxf(OUTSIDE_FWD_MIN_MM, wallTarget * 10.0f + OUTSIDE_FWD_OFFSET_MM - lostTravel);
        Serial.print("outside corner: driving on mm="); Serial.println(outsideFwdMm);
        enterWallState(WF_OUTSIDE_FWD);
        driveStraight(speed, +1);
        return;
    }

    // 4. Normal PD wall following (also handles gradual corners)
    float error;
    if (d < 0) {
        error = (wfLastGood > 0) ? (wfLastGood - wallTarget) : 0;   // brief dropout: hold last good value (0 if none yet)
    } else {
        wfFiltered = (wfFiltered < 0) ? d : 0.6 * wfFiltered + 0.4 * d;
        wfLastGood = wfFiltered;
        error = wfFiltered - wallTarget;           // + too far, - too close

        // Wall slope from the encoders: how much the wall distance changed per mm actually driven.
        // (cm -> mm factor of 10 makes it dimensionless, roughly tan of the angle to the wall.)
        if (wfPrevD < 0) {
            wfPrevD = wfFiltered;
            wfPrevDist = odoDist;
        } else {
            float ds = fabs(odoDist - wfPrevDist);
            if (ds >= WALL_MIN_DS_MM) {
                float slope = (wfFiltered - wfPrevD) * 10.0 / ds;
                wfRate = 0.7 * wfRate + 0.3 * slope;
                wfPrevD = wfFiltered;
                wfPrevDist = odoDist;
            }
        }
    }

    // Right after a corner the robot is rarely parallel to the wall and the reading is off.
    // Cap steering for a short DISTANCE so it eases back instead of pivoting hard (the "diagonal" swing).
    bool settling = (wfSettleMm > 0 && travelledMm() < wfSettleMm);
    float capAway   = settling ? fminf(MAX_CORR, SETTLE_MAX_CORR)        : MAX_CORR;
    float capToward = settling ? fminf(MAX_CORR_TOWARD, SETTLE_MAX_CORR) : MAX_CORR_TOWARD;
    float corr = constrain(WALL_KP * error + WALL_KD * wfRate, -capAway, capToward);   // mm/s of wheel-speed difference

    // Steer by speeding up the outer wheel and slowing the inner one. The inner wheel can't go
    // below V_MIN_MMS (it can't hold a lower speed), so whatever it can't give is added to the outer wheel.
    float mag  = fabsf(corr);
    float slow = driveSpeed - mag;
    float fast = driveSpeed + mag * 0.5f;
    if (slow < V_MIN_MMS) {
        fast += (V_MIN_MMS - slow);
        slow = V_MIN_MMS;
    }
    fast = fminf(fast, V_MAX_MMS);

    float leftSpeed, rightSpeed;
    if (corr < 0) {                        // too close: steer away (left)
        leftSpeed  = slow;
        rightSpeed = fast;
    } else {                               // too far: steer toward (right)
        leftSpeed  = fast;
        rightSpeed = slow;
    }
    setWheelSpeeds(leftSpeed, rightSpeed);

    Serial.print("front="); Serial.print(front);
    Serial.print(" right="); Serial.print(d);
    Serial.print(" target="); Serial.print(wallTarget);
    Serial.print(" lostMm="); Serial.print(wfLost ? fabs(odoDist - wfLostAtMm) : 0);
    Serial.print(" slope="); Serial.print(wfRate);
    Serial.print(" v="); Serial.print(vNow);
    Serial.print(" miss="); Serial.println(wfMisses);
}

// ---------------------------------------------------------------------
// Three-sensor line following for gradual bends and 90-degree corners.
// ---------------------------------------------------------------------
// IR polarity: true = the module reads LOW over white tape (the v7 value, where line following was tested).
// The wall-follow-only version had false. If tape is detected INVERTED (line follow, or the arena-tape checks in
// RunMaze.ino / ObjectDetect.ino), flip this one constant.
const bool LINE_SENSOR_ACTIVE_LOW = true;
const float LINE_GENTLE_TURN_FACTOR = 0.30f;  // inner wheel fraction on gradual bends
const unsigned long LINE_SEARCH_TIMEOUT_MS = 2500;
int lineLastSide = 0;                   // -1 = bend/search left, +1 = right
unsigned long lineLastRun = 0;
unsigned long lineLastPrint = 0;
unsigned long lineSearchStart = 0;
bool lineSearchStopped = false;

bool lineSensorOnTape(int pin) {
    int value = digitalRead(pin);
    return LINE_SENSOR_ACTIVE_LOW ? (value == LOW) : (value == HIGH);
}

void resetLineFollow() {
    lineLastSide = 0;
    lineLastRun = 0;
    lineLastPrint = 0;
    lineSearchStart = 0;
    lineSearchStopped = false;
}

/** Follow white tape. Side+middle patterns steer gradual bends; a lone side
 *  sensor triggers a sharper pivot for a 90-degree corner. */
void lineFollow(float speed) {
    unsigned long now = millis();
    if (now - lineLastRun < 30) return;
    lineLastRun = now;

    bool leftOn = lineSensorOnTape(in5);
    bool midOn  = lineSensorOnTape(in6);
    bool rightOn = lineSensorOnTape(in7);

    float base = constrain(speed, V_MIN_MMS, V_MAX_MMS);
    float inside = fmaxf(V_MIN_MMS, base * LINE_GENTLE_TURN_FACTOR);
    bool anyOn = leftOn || midOn || rightOn;

    if (anyOn) {
        lineSearchStart = 0;
        lineSearchStopped = false;

        if (leftOn && !midOn && !rightOn) {
            // The tape is far to the left: pivot left to negotiate a sharp corner.
            lineLastSide = -1;
            spinLeft(CORNER_SPIN_MMS);
        } else if (rightOn && !midOn && !leftOn) {
            // The tape is far to the right: pivot right to negotiate a sharp corner.
            lineLastSide = +1;
            spinRight(CORNER_SPIN_MMS);
        } else if (leftOn && midOn && !rightOn) {
            // Gradual left bend: arc left while continuing forward.
            lineLastSide = -1;
            setWheelSpeeds(inside, base);
        } else if (rightOn && midOn && !leftOn) {
            // Gradual right bend: arc right while continuing forward.
            lineLastSide = +1;
            setWheelSpeeds(base, inside);
        } else if (midOn) {
            // Centered on the tape (including broad tape): proceed straight.
            setWheelSpeeds(base, base);
        } else if (leftOn && rightOn) {
            // Split/ambiguous pattern: retain the last bend direction if known.
            if (lineLastSide < 0) setWheelSpeeds(inside, base);
            else if (lineLastSide > 0) setWheelSpeeds(base, inside);
            else setWheelSpeeds(base, base);
        }
    } else {
        // All sensors lost the tape. Search toward the last side where the tape
        // was detected; stop after a bounded search if it cannot be reacquired.
        if (lineLastSide == 0 || lineSearchStopped) {
            stopRobot();
        } else {
            if (lineSearchStart == 0) lineSearchStart = now;
            if (now - lineSearchStart >= LINE_SEARCH_TIMEOUT_MS) {
                stopRobot();
                lineSearchStopped = true;
                Serial.println("Line not reacquired; stopped");
            } else if (lineLastSide < 0) {
                spinLeft(CORNER_SPIN_MMS);
            } else {
                spinRight(CORNER_SPIN_MMS);
            }
        }
    }

    if (now - lineLastPrint >= 200) {
        lineLastPrint = now;
        Serial.print("IR L/M/R=");
        Serial.print(leftOn); Serial.print('/');
        Serial.print(midOn); Serial.print('/');
        Serial.println(rightOn);
    }
}
