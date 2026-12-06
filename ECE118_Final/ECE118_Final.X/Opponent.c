#include <stdio.h>
/* OPPONENT BYPASS (12 STEP sequence)
 *
 * STEP | State / phase                 | Action                           | Next
 * -----+-------------------------------+----------------------------------+----------------------
 *   1  | FIND_TAPE / FOLLOW_TAPE       | Search for or follow tape        | FB=1 -> STEP 2
 *   2  | OPP_BYPASS_1                  | Start first opponent bypass      | STEP 3
 *   3  | OPP_BACK_UP                   | Reverse 400 ms, check V4         | STEP 4
 *   4  | OPP_BYPASS_1 / EXIT_TURN      | Turn right 90 deg                | V4 shot or STEP 5
 *      | OPP_SHOT                      | If V4 found, shoot twice         | STEP 5
 *   5  | EXIT_SIDE                     | Forward 550 ms, check FB         | STEP 6
 *   6  | EXIT_TURN_LEFT                | Turn left 90 deg                 | STEP 7
 *   7  | EXIT_FORWARD                  | Forward 700 ms, check FB         | FB=1 -> STEP 2
 *      |                               | Stop 200 ms, check FB again      | FB=0 -> STEP 8
 *   8  | OPP_BYPASS_2 / EXIT_FINAL_LEFT| Turn left 90 deg, ignore FB      | STEP 9
 *   9  | FIND_TAPE                     | Search for tape, tape sensors ON | FB=1 -> STEP 10
 *  10  | OPP_BYPASS_2                  | Start second bypass after FB     | STEP 11
 *  11  | OPP_BACK_UP                   | Reverse 400 ms                   | STEP 12
 *  12  | OPP_BYPASS_3 / EXIT_RETRY_RIGHT | Turn right 90 deg               | STEP 7
 *
 * TAPE SENSORS
 * - ON: STEP 1, STEP 9
 * - OFF: STEP 2-8, STEP 10-12 when ENABLE_COMPETITION_MODE=0
 * - FB, TOP and analog V4 remain active
 *
 * FIRST CONTACT V4 (CONTACT OR SEARCH)
 * - After STEP 3 finishes and FB=0, check V4
 * - V4 confirmed -> STEP 4 -> OPP_SHOT -> STEP 5
 * - No V4 confirmation -> STEP 4 -> STEP 5
 * - STEP 7: FB=1 -> STEP 2; 700 ms forward + 200 ms FB check -> STEP 8
 * - STEP 8: Ignore FB; finish turn and enter STEP 9
 * - STEP 12 -> STEP 7 (retry), then STEP 8 and STEP 9
 */

/* Single opponent implementation; exit behavior selected by ENABLE_BACK_SENSORS. */
// Search for the opponent and run the two-shot sequence
#include <xc.h>
#include <IO_Ports.h>
#include "Opponent.h"
#include "Logger.h"
#include "Motor.h"
#include "Servo.h"
#include "TapeSensor.h"
#include "ES_Configure.h"
#include "BeaconDetector.h"

static int contactActive, contactSecondSide; // A bumper contact is being classified
static int opponentShotClaimed; // Prevents triggering the same opponent shot twice
static int enabled, samples, shots;  // Beam gate, hit count, shot count.
static int approachAfterScan;        // Require a new bumper contact after both towers.
static int lastWasTurning;           // Whether last tick commanded a rotation.
static int headingValid;             // Simulator provides measured YAW when available.
static int lastHeading;              // Previous simulator heading in 0.1 degree units.
static int headingTravel;            // Accumulated rightward turn in 0.1 degree units.
static int exitHeadingTravel;        // Distance traveled while leaving the boundary
static int exitHeadingValid;         // Indicates whether the exit heading is valid
static int rearTapeSamples;          // Number of consecutive rear tape detections
static int earlyScan;                // Short confirmation after FB; otherwise full scan.
static int scanLeg;                  // 0=left 45, 1=right 90 for early scan.
static int contactVerifyActive;      // Flag indicating whether post-tower V4 contact verification is active
static int bypassYawValid, bypassLastYaw, bypassTurnTenths; // Measured yaw is available for bypass turns
static uint32_t phaseSince;          // Start time of current opponent stage.
static uint32_t scanStartedAt;       // Time the latest opponent search began.
static uint32_t turningMs;           // Accumulated active rotation time (PIC32 estimate).
static uint32_t lastScanTick;        // Previous time used for rotation accounting.
static uint32_t scanPauseSince;      // Time at which the current V4 sampling pause started
static uint32_t contactSweepSince;   // Start time of the current sweep phase in milliseconds
static uint32_t bypassSince;         // Start time of the active bypass phase
static unsigned char scanStepIndex;  // Number of completed 5-degree search steps
static unsigned char scanStepPaused; // Whether the motors are stopped for the 150-ms V4 check
static unsigned char contactSweepPhase;  // Sweep phase: 0=center, 1=left 45�, 2=right 90�, 3=return left 45�
static Phase phase;                      // Private opponent/feeder stage.
static OpponentStatus opponentStatus;    // Accumulated classification of opponent contact sides
static BypassPhase bypassPhase = BYPASS_IDLE;

/* Simulator-only forward proximity-ray evidence. The PIC32 still uses analog V4. */
static unsigned char forwardRayBeaconHit;

/* Receive whether the actual CoppeliaSim Forward sensor hit /Beacon. */
void Opponent_SetForwardRayBeaconHit(unsigned char hit) {
    forwardRayBeaconHit = hit ? 1 : 0;
}

/* Read the latest Forward-ray target identity without changing scan state. */
int Opponent_ForwardRayBeaconHit(void) {
    return forwardRayBeaconHit != 0;
}

/* A contact is first-side until STEP 9 has been reached, then second-side */
void Opponent_ContactBegin(int secondSide) {
    contactSecondSide = secondSide;
    contactActive = 1;
    Opponent_ContactSample();
}

/* Return a readable name for the opponent contact status */
const char *Opponent_StatusName(void) {
    switch (opponentStatus) {
        case OPPONENT_SIDE_ONE: return "SIDE_ONE";
        case OPPONENT_SIDE_TWO: return "SIDE_TWO";
        case OPPONENT_BOTH: return "BOTH";
        default: return "NONE";
    }
}

/* Return the current opponent contact classification */
OpponentStatus Opponent_GetStatus(void) { return opponentStatus; }

/* Report an opponent status change over the logger */
static void Opponent_LogStatus(const char *reason) {
    char msg[128];
    snprintf(msg, sizeof(msg), "OPPONENT STATUS=%u (%s) REASON=%s\r\n",
             (unsigned)opponentStatus, Opponent_StatusName(), reason);
    Logger_Send(msg);
}

/* Accept a valid V4 beacon sample for the current contact */
void Opponent_ContactSample(void) {
    if (!contactActive || !Beacon_Valid() || !Beacon_Present()) return;
    OpponentStatus side = contactSecondSide ? OPPONENT_SIDE_TWO : OPPONENT_SIDE_ONE;
    if (!(opponentStatus & side)) {
        Logger_Send(contactSecondSide ? "BEACON SIDE TWO: OPPONENT\r\n" :
                                      "BEACON SIDE ONE: OPPONENT\r\n");
        opponentStatus = (OpponentStatus)(opponentStatus | side);
        Opponent_LogStatus("BEACON CONFIRMED");
    }
}

/* Close contact classification and report its V4 result */
void Opponent_ContactEnd(void) {
    char msg[150];
    OpponentStatus side = contactSecondSide ? OPPONENT_SIDE_TWO : OPPONENT_SIDE_ONE;
    if (contactActive) {
        if (!Beacon_Valid()) {
            Logger_Send("BEACON CONTACT: UNKNOWN (ADC INVALID)\r\n");
        } else if (!(opponentStatus & side)) {
            Logger_Send(contactSecondSide ? "BEACON SIDE TWO: OBSTACLE (NO SIGNAL)\r\n" :
                                          "BEACON SIDE ONE: OBSTACLE (NO SIGNAL)\r\n");
        }
    }
    snprintf(msg, sizeof(msg),
             "BEACON CONTACT RESULT: side=%s OPPONENT STATUS=%u (%s) V4=%s\r\n",
             contactSecondSide ? "TWO" : "ONE", (unsigned)opponentStatus,
             Opponent_StatusName(),
             Beacon_Valid() ? (Beacon_Present() ? "PRESENT" : "ABSENT") : "INVALID");
    Logger_Send(msg);
    contactActive = 0;
}

/* A new tape path or completed opponent shot starts a new classification */
void Opponent_ResetSides(void) {
    if (opponentStatus != OPPONENT_NONE) Opponent_LogStatus("RESET REQUESTED");
    opponentStatus = OPPONENT_NONE;
    contactActive = contactSecondSide = 0;
    opponentShotClaimed = 0;
    Opponent_LogStatus("RESET");
}
/* Report whether both sides were classified as opponent contacts */
int Opponent_SidesConfirmed(void) { return opponentStatus == OPPONENT_BOTH; }

/* Claim the opponent shot sequence once per encounter */
int Opponent_ShotClaim(void) {
    if (!(opponentStatus & OPPONENT_SIDE_TWO) || opponentShotClaimed) return 0;
    opponentShotClaimed = 1;
    Opponent_LogStatus("SHOT CLAIMED");
    return 1;
}

/* Preserve 12-step obstacle maneuver without changing opponent shooting */
void Opponent_BypassCancel(void) {
    bypassPhase = BYPASS_IDLE;
    bypassYawValid = bypassTurnTenths = 0;
}

/* Select the next bypass phase and reset its elapsed timer */
static void BypassNext(BypassPhase next, uint32_t now) {
    Motor_Stop();
    bypassPhase = next;
    bypassSince = now;
    bypassYawValid = bypassTurnTenths = 0;
}

/* Start the first bumper bypass maneuver */
void Opponent_StartBypass(uint32_t now) {
    Opponent_Cancel();
    BypassNext(BYPASS_RIGHT, now);
}

/* Continue the first bypass after a shot, starting STEP 5 timing now. */
void Opponent_ResumeBypassSide(uint32_t now) {
    BypassNext(BYPASS_SIDE, now);
}

/* Start the second-side bypass retry after STEP 9 */
void Opponent_StartBypassRetry(uint32_t now) {
    Opponent_Cancel();
    BypassNext(BYPASS_RETRY_RIGHT, now);
}

/* Provide Navigation with the active maneuver using the existing BypassPhase enum.
 * STEP 7 includes forward movement and a stopped FB confirmation; they
 * share one externally visible phase so STEP 7 is logged only once.
 * The public 12-STEP sequence remains documented in Navigation/Opponent logs.
 */
BypassPhase Opponent_BypassNavigationPhase(void) {
    switch (bypassPhase) {
        case BYPASS_FORWARD:
        case BYPASS_FORWARD_CONFIRM:
        case BYPASS_RETRY_FORWARD:
        case BYPASS_RETRY_FORWARD_CONFIRM:
            return BYPASS_FORWARD;
        default:
            return bypassPhase;
    }
}

/* Determine whether the current bypass turn is leftward */
static void BypassTurnLeft(void) {
    Motor_SetLeftDirection(REVERSE);
    Motor_SetRightDirection(FORWARD);
    Motor_Speed(SLOW_PWM);
}

/* Advance the timed bumper bypass sequence */
OpponentResult Opponent_BypassUpdate(uint32_t now) {
    uint32_t elapsed = now - bypassSince;
    int turnDone = (bypassYawValid && bypassTurnTenths >= OPP_BYPASS_TURN_DEG10) ||
            (!bypassYawValid && elapsed >= OPP_BYPASS_TURN_MS) ||
            elapsed >= EXIT_TURN_MAX_MS;
    switch (bypassPhase) {
        case BYPASS_RIGHT:
            if (turnDone) { BypassNext(BYPASS_SIDE, now); return OPP_BUSY; }
            Motor_TurnRight(SLOW_PWM); return OPP_BUSY;
        case BYPASS_SIDE:
            if (elapsed >= OPP_BYPASS_SIDE_MS) { BypassNext(BYPASS_LEFT, now); return OPP_BUSY; }
            Motor_Forward(NORMAL_PWM); return OPP_BUSY;
        case BYPASS_LEFT:
            if (turnDone) { BypassNext(BYPASS_FORWARD, now); return OPP_BUSY; }
            BypassTurnLeft(); return OPP_BUSY;
        case BYPASS_FORWARD:
        case BYPASS_RETRY_FORWARD:
            if (elapsed >= OPP_BYPASS_FORWARD_MS) {
                // Hold at STEP 7 while the bumper has time to register.
                BypassNext(bypassPhase == BYPASS_FORWARD ?
                        BYPASS_FORWARD_CONFIRM : BYPASS_RETRY_FORWARD_CONFIRM, now);
                Logger_Send("STEP 7 FORWARD COMPLETE: STOP 200 ms / CHECK FB\r\n");
                return OPP_BUSY;
            }
            Motor_Forward(NORMAL_PWM); return OPP_BUSY;
        case BYPASS_FORWARD_CONFIRM:
        case BYPASS_RETRY_FORWARD_CONFIRM:
            Motor_Stop();
            if (elapsed >= OPP_STEP7_FB_CONFIRM_MS)
                BypassNext(BYPASS_FINAL_LEFT, now);
            return OPP_BUSY;
        case BYPASS_RETRY_RIGHT:
            if (turnDone) { BypassNext(BYPASS_RETRY_FORWARD, now); return OPP_BUSY; }
            Motor_TurnRight(SLOW_PWM); return OPP_BUSY;
        case BYPASS_FINAL_LEFT:
            if (turnDone) { BypassNext(BYPASS_FINISHED, now); return OPP_FINISHED; }
            BypassTurnLeft(); return OPP_BUSY;
        case BYPASS_FINISHED: return OPP_FINISHED;
        default: return OPP_NOT_FOUND;
    }
}

/* Turn toward the current scan leg: left first, then right. */
static void Opponent_PivotScan(void) {
    if (earlyScan && scanLeg == 0) {
        Motor_SetLeftDirection(REVERSE);
        Motor_SetRightDirection(FORWARD);
        Motor_Speed(SLOW_PWM);
    } else {
        Motor_TurnRight(OPP_POST_TOWER_SCAN_PWM);
    }
}

/* End a scan that did not confirm an opponent. */
static OpponentResult Opponent_FailScan(void) {
    /* Scan failure fallback: not seen because the tested scans did not exhaust detection; returns OPP_NOT_FOUND safely. */
    Logger_Send("BRANCH OPP 1: scan failed without target\r\n");
    Motor_Stop();
    lastWasTurning = 0;
    enabled = 0;
    Beacon_Stop(); // Stop V4 when a complete scan finds no opponent
    phase = FAILED;
    return OPP_NOT_FOUND;
}

/* Reset opponent state and configure the IR filter input */
void Opponent_Init(void) {
    opponentStatus = OPPONENT_NONE;
    contactActive = contactSecondSide = 0;
    opponentShotClaimed = 0;
    enabled = samples = shots = approachAfterScan = 0;
    phaseSince = scanStartedAt = lastScanTick = turningMs = 0;
    headingValid = lastWasTurning = lastHeading = headingTravel = 0;
    exitHeadingTravel = exitHeadingValid = rearTapeSamples = 0;
    earlyScan = scanLeg = 0;
    scanPauseSince = 0;
    scanStepIndex = scanStepPaused = 0;
    Opponent_ContactVerifyCancel();
    forwardRayBeaconHit = 0;
    phase = IDLE;
    Opponent_BypassCancel();
}

/* Disable the forward-beam gate. */
void Opponent_Disable(void) {
    enabled = 0;
}

/* Analog V4 beacon detection works independently of the forward proximity sensor. */
static int Opponent_Detected(void) {
    return enabled && Beacon_Present();
}

/* Return completed feed-cycle count. */
void Opponent_RecordCompletedShot(void) {
    ++shots;
}

/* Return the number of completed opponent feeder cycles */
unsigned char Opponent_ShotsCompleted(void) {
    return shots;
}

/* Stop motion and close both gates */
void Opponent_Cancel(void) {
    Motor_Stop();
    Servo_CancelShot();
    enabled = samples = 0;
    Opponent_ContactVerifyCancel();
    phase = IDLE;
    approachAfterScan = 0;
    Beacon_Stop(); // Cancel active analog scan before changing phases
    lastWasTurning = 0;
    exitHeadingTravel = exitHeadingValid = rearTapeSamples = 0;
    Opponent_BypassCancel();
}

/* Begin a fresh search after a front bumper hit. */
void Opponent_Start(uint32_t now) {
    Opponent_Cancel();
    enabled = 1;
    shots = 0;
    phaseSince = scanStartedAt = lastScanTick = now;
    turningMs = 0;
    lastWasTurning = headingValid = headingTravel = 0;
    scanPauseSince = 0;
    scanStepIndex = scanStepPaused = 0;
    approachAfterScan = 0;
    earlyScan = 1;
    scanLeg = 0;
    Beacon_Start(now); // Read analog V4 continuously during opponent search
    phase = SCAN;
}

/* After both towers, scan 360 degrees to locate the opponent before approaching. */
void Opponent_StartAfterTowers(uint32_t now) {
    Opponent_Start(now);
    earlyScan = 0;  // Full initial search; short confirmation happens after FB.
    approachAfterScan = 1;
    /* Final acquisition is fresh at each stationary 10-degree checkpoint. */
    Beacon_Stop();
}

/* Enter the original exit manoeuvre after Navigation completes both shots. */
void Opponent_StartExit(uint32_t now) {
    Motor_Stop();
    enabled = 0;
    samples = 0;
    lastWasTurning = 0;
    approachAfterScan = 0;
    phaseSince = now;
    rearTapeSamples = 0;
    exitHeadingTravel = exitHeadingValid = 0;
    phase = ENABLE_BACK_SENSORS ? EXIT_REVERSE : EXIT_TURN;
}

/* Track 90 degree bypass turns using YAW in tenths of a degree
 * Normalize wraparound at +/-180 degrees before accumulating rotation
 * Count negative changes for right turns and positive changes for left
 * Simulator provides YAW; PIC32 uses the timed fallback
 */
void Opponent_SetHeadingTenths(int heading) {
    if (bypassPhase != BYPASS_IDLE && bypassPhase != BYPASS_FINISHED) {
        if (!bypassYawValid) {
            bypassLastYaw = heading;
            bypassYawValid = 1;
        } else {
            int delta = heading - bypassLastYaw;
            while (delta > 1800) delta -= 3600;
            while (delta < -1800) delta += 3600;
            bypassLastYaw = heading;
            if (bypassPhase == BYPASS_RIGHT || bypassPhase == BYPASS_RETRY_RIGHT) {
                if (delta < 0) bypassTurnTenths -= delta;
            } else if (bypassPhase == BYPASS_LEFT || bypassPhase == BYPASS_FINAL_LEFT) {
                if (delta > 0) bypassTurnTenths += delta;
            }
        }
        return;
    }
    if (phase != SCAN && phase != EXIT_TURN) return;
    if (phase == EXIT_TURN && !exitHeadingValid) {
        lastHeading = heading;
        exitHeadingValid = 1;
        return;
    }
    if (phase == SCAN && !headingValid) {
        lastHeading = heading;
        headingValid = 1;
        return;
    }
    int delta = heading - lastHeading;
    while (delta > 1800) delta -= 3600; /* Handle +180 to -180 wrap. */
    while (delta < -1800) delta += 3600;
    lastHeading = heading;
    /* Simulator yaw increases on left pivots and decreases on right pivots. */
    if (phase == SCAN) {
        if (earlyScan && scanLeg == 0) {
            if (delta > 0) headingTravel += delta; /* Left turn. */
        } else if (delta < 0) {
            headingTravel -= delta;  // Right turn.
        }
    } else if (delta < 0) {
        exitHeadingTravel -= delta;
    }
}

/* Advance opponent search and exit manoeuvres without blocking. */
OpponentResult Opponent_Update(uint32_t now) {
    uint32_t elapsed = (now - phaseSince);
    // Keep the motors turning continuously in SCAN; stop for other phases
    if (phase != SCAN) Motor_Stop();
    /* Each phase determines scanning, shooting, or exit behavior. */
    switch (phase) {
        case SCAN:
        {
            /* Read the analog beacon continuously only in the early-contact scan.
             * For the final 360-degree scan, each 5-degree step is followed
             * by a stationary V4 check using a freshly reset filter. */
            if (earlyScan || scanStepPaused) Beacon_Poll(now);
            /* Keep one active-pivot timer for the PIC32 fallback; pauses do not count. */
            uint32_t dt = now - lastScanTick;
            if (lastWasTurning) {
                turningMs += dt;
            }
            lastScanTick = now;
            /* Do not accumulate evidence from a moving final-search robot. */
            int eligible = earlyScan || scanStepPaused;
            int detected = eligible && Opponent_Detected();
            /* The simulation must also observe a ray hit on the Beacon target
             * before leaving the FINAL scan. This does not affect PIC32. */
            if (!earlyScan && detected && !forwardRayBeaconHit) detected = 0;
            if (detected) {
                if (samples < OPP_CONFIRM_SAMPLES) ++samples;
            } else samples = 0;
            if (samples >= OPP_CONFIRM_SAMPLES) {
                Beacon_Stop(); // Keep the verified stationary heading before approach
                lastWasTurning = 0;
                phaseSince = now;
                if (approachAfterScan) {
                    phase = APPROACH;
                    Motor_Stop();
                    Logger_Send("POST-TOWER TARGET: STATIONARY V4 PRESENT + FORWARD RAY BEACON HIT\r\n");
                    return OPP_TARGET_FOUND;
                }
                phase = AIM_CONFIRMED;
                return OPP_BUSY;
            }
            /* After FB: confirm with 45 left, then 90 right. Simulator uses yaw; PIC32 uses active pivot time. / */
            if (earlyScan) {
                int targetAngle = scanLeg == 0 ? OPP_EARLY_LEFT_DEG10 : OPP_EARLY_RIGHT_DEG10;
                uint32_t targetTime = scanLeg == 0 ? OPP_EARLY_LEFT_MS : OPP_EARLY_RIGHT_MS;
                if ((headingValid && headingTravel >= targetAngle) ||
                        (!headingValid && turningMs >= targetTime)) {
                    if (scanLeg == 0) {
                        /* Early scan completes 45-degree left leg: not seen because target detection ended the scan early; switches to the right leg. */
                        Logger_Send("BRANCH OPP 2: short scan left done, start right\r\n");
                        /* Change direction after the 45-degree left leg. */
                        scanLeg = 1;
                        headingTravel = 0;
                        turningMs = 0;
                        lastScanTick = now;
                        lastWasTurning = 0;
                        Motor_Stop();
                        return OPP_BUSY;
                    }
                    /* Early scan completes 90-degree right leg without target: not seen because target was found early; ends an unsuccessful short scan. */
                    Logger_Send("BRANCH OPP 3: short scan right finished no target\r\n");
                    return Opponent_FailScan();
                }
            } else {
                /* Final search: use YAW for 5-degree steps, or cumulative turningMs
                 * on PIC32; stop for 150 ms to confirm V4 at each heading. */
                if (scanStepPaused) {
                    Motor_Stop();
                    lastWasTurning = 0;
                    if ((uint32_t)(now - scanPauseSince) < OPP_POST_TOWER_PAUSE_MS)
                        return OPP_BUSY;
                    scanStepPaused = 0;
                    Beacon_Stop(); // Ignore V4 during the next moving 5-degree leg
                    samples = 0;
                    ++scanStepIndex;
                    if (scanStepIndex >= OPP_POST_TOWER_STEP_COUNT) {
                        Logger_Send("BRANCH OPP 4: 72 x 5 deg scan finished no target\r\n");
                        return Opponent_FailScan();
                    }
                    /* The next motor command starts the following 5-degree step. */
                } else if ((headingValid && headingTravel >=
                            (int)((scanStepIndex + 1u) * OPP_POST_TOWER_STEP_DEG10)) ||
                           (!headingValid && turningMs >=
                            (uint32_t)(scanStepIndex + 1u) * OPP_POST_TOWER_STEP_MS)) {
                    Motor_Stop();
                    lastWasTurning = 0;
                    scanStepPaused = 1;
                    scanPauseSince = now;
                    samples = 0;
                    Beacon_Start(now); // Fresh confirmation at a stationary heading
                    return OPP_BUSY;
                }
            }
            /* Absolute safety timeout for a stalled sensor or scan. */
            if (now - scanStartedAt >= OPP_SCAN_SAFETY_MS) {
                /* Scan safety timeout: not seen because scans finished before the deadline; prevents an indefinitely stalled scan. */
                Logger_Send("BRANCH OPP 5: scan safety timeout\r\n");
                return Opponent_FailScan();
            }
            // Use PWM 500 for each 5-degree step; pause 150 ms between steps for V4 confirmation
            Opponent_PivotScan();
            lastWasTurning = 1;
            return OPP_BUSY;
        }
        case APPROACH:
            /* Face the detected opponent and drive until the FRONT bumper hits. */
            if (elapsed >= OPP_APPROACH_MAX_MS) {
                /* Approach timeout without front bumper: not seen because approach did not overrun its time limit; stops unsafe prolonged forward driving. */
                Logger_Send("BRANCH OPP 6: approach timeout no FB\r\n");
                Motor_Stop();
                enabled = 0;
                phase = FAILED;
                return OPP_NOT_FOUND;
            }
            Motor_Forward(FAST_PWM);
            return OPP_BUSY;
        case AIM_CONFIRMED:
            // Navigation owns the shared OPP_SHOT servo sequence.
            phase = IDLE;
            return OPP_SHOT_STARTED;
        case EXIT_REVERSE:
        {
            unsigned char tape[6] = {0};
            int detected = 0;
            if (TapeSensor_ReadDirection(1, tape) == SUCCESS)
                detected = tape[3] || tape[4] || tape[5];
            if (detected) {
                if (rearTapeSamples < EXIT_TAPE_SAMPLES) ++rearTapeSamples;
            } else {
                rearTapeSamples = 0;
            }
            if (rearTapeSamples >= EXIT_TAPE_SAMPLES) {
                Motor_Stop();
                phase = FINISHED;
                return OPP_FINISHED;
            }
            if (elapsed >= EXIT_REVERSE_MAX_MS) {
                Motor_Stop();
                phase = FAILED;
                return OPP_NOT_FOUND;
            }
            Motor_Reverse(NORMAL_PWM);
            return OPP_BUSY;
        }
        case EXIT_TURN:
            /* Simulated yaw is accurate; real robot uses a timed approximation. */
            if ((exitHeadingValid && exitHeadingTravel >= EXIT_TURN_DEG10) ||
                    (!exitHeadingValid && elapsed >= EXIT_TURN_REAL_MS) ||
                    elapsed >= EXIT_TURN_MAX_MS) {
                Motor_Stop();
                phase = FINISHED;
                return OPP_FINISHED;
            }
            Motor_TurnRight(SLOW_PWM);
            return OPP_BUSY;
        case FINISHED: return OPP_FINISHED;
        case FAILED: return OPP_NOT_FOUND;
        default: return OPP_NOT_FOUND;
    }
}

/* Start with fresh V4 samples at the contact heading. */
void Opponent_ContactVerifyStart(uint32_t now) {
    Beacon_Start(now);
    contactSweepSince = now;
    contactSweepPhase = 0;
    contactVerifyActive = 1;
    Logger_Send("POST-TOWERS FB: FRESH V4 VERIFY, CENTER THEN LEFT/RIGHT 45 DEG\r\n");
}

/* Check the beacon while scanning across the original contact direction. */
OpponentContactVerifyResult Opponent_ContactVerifyUpdate(uint32_t now) {
    uint32_t elapsed;
    if (!contactVerifyActive) return OPP_CONTACT_VERIFY_ABSENT;
    Beacon_Poll(now);
    if (Beacon_Present()) {
        Motor_Stop();
        Beacon_Stop();
        contactVerifyActive = 0;
        return OPP_CONTACT_VERIFY_PRESENT;
    }
    elapsed = (uint32_t)(now - contactSweepSince);
    switch (contactSweepPhase) {
        case 0: // Hold initial contact angle while ADC settles
            Motor_Stop();
            if (elapsed >= POST_SCAN_CENTER_MS) {
                contactSweepPhase = 1;
                contactSweepSince = now;
                Logger_Send("POST-TOWERS FB: V4 ABSENT AT CENTER, SCAN LEFT 45\r\n");
            }
            break;
        case 1: // Turn left 45 degrees
            Motor_SetLeftDirection(REVERSE);
            Motor_SetRightDirection(FORWARD);
            Motor_SetLeftSpeed(SLOW_PWM);
            Motor_SetRightSpeed(SLOW_PWM);
            if (elapsed >= POST_SCAN_HALF_TURN_MS) {
                contactSweepPhase = 2;
                contactSweepSince = now;
                Logger_Send("POST-TOWERS FB: SCAN RIGHT 90\r\n");
            }
            break;
        case 2: // Sweep across original heading to right 45 degrees
            Motor_TurnRight(SLOW_PWM);
            if (elapsed >= OPP_BYPASS_TURN_MS) {
                contactSweepPhase = 3;
                contactSweepSince = now;
                Logger_Send("POST-TOWERS FB: RETURN LEFT 45\r\n");
            }
            break;
        default: // Return to approximately original heading
            Motor_SetLeftDirection(REVERSE);
            Motor_SetRightDirection(FORWARD);
            Motor_SetLeftSpeed(SLOW_PWM);
            Motor_SetRightSpeed(SLOW_PWM);
            if (elapsed >= POST_SCAN_HALF_TURN_MS) {
                Motor_Stop();
                Beacon_Stop();
                contactVerifyActive = 0;
                return OPP_CONTACT_VERIFY_ABSENT;
            }
            break;
    }
    return OPP_CONTACT_VERIFY_BUSY;
}

/* Stop any unfinished verification before restarting opponent search. */
void Opponent_ContactVerifyCancel(void) {
    contactVerifyActive = 0;
    contactSweepPhase = 0;
}

/* Execute the original timed alignment, keeping motion PWM and durations unchanged. */
int Opponent_FirstContactAlignUpdate(uint32_t elapsed, int fb) {
    if (elapsed < FIRST_FB_CLEAR_MS) {
        Motor_Reverse(NORMAL_PWM);
        return 0;
    }
    if (elapsed < FIRST_FB_CLEAR_MS + FIRST_FB_PIVOT_MS) {
        if (!fb) {
            Motor_SetLeftDirection(FORWARD);
            Motor_SetRightDirection(FORWARD);
            Motor_SetLeftSpeed(FIRST_FB_PIVOT_PWM);
            Motor_SetRightSpeed(0);
        } else {
            Motor_Reverse(NORMAL_PWM);
        }
        return 0;
    }
    Motor_Stop();
    return 1;
}
