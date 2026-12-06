/* FRONT TAPE SENSOR DECISION TABLE (forward direction, bench test)
 *
 * FL FM FR  | State          | Left PWM | Right PWM
 * ----------+----------------+----------+----------
 *  0  0  0  | FIND_TAPE      | +800     | +800
 *  1  0  0  | FOLLOW_TAPE    | +500     | +600
 *  1  1  0  | FOLLOW_TAPE    | +600     | +600
 *  0  1  0  | FOLLOW_TAPE    | +600     | +500
 *  *  *  1  | BOUNDARY_TURN  | +600     | -600
 *
 * FR takes priority over FL and FM and starts a right pivot.
 * Bypass tape checks are optional (ENABLE_COMPETITION_MODE).
 */
#include <xc.h>

#include <IO_Ports.h>
#include "Navigation.h"
#include "Motor.h"
#include "TapeSensor.h"
#include "Logger.h"
#include "Opponent.h"
#include "Tower.h"
#include "Servo.h"
#include "ES_Configure.h"
#include "ES_Framework.h"
#include "ES_Timers.h"
#include "BeaconDetector.h"

static int lastTrackLeft = 0, lastTrackMid = 1; // Last known tape tracking position
static int reverseDrive = 0; // 0=front leading, 1=rear leading
static int bumperWasPressed = 0; // Detect new FB presses only

// Only the first contact after both towers gets a one-wheel alignment.
static int firstContactAligned = 0; // First post-tower bumper alignment has been completed
static int firstContactAligning = 0; // Initial bumper alignment is still in progress

static int clearSamples = 0; // Consecutive right-edge clear samples
static int recentlyTurned = 0; // Enable short reentry protection
static int reacquiringAfterTower;      // Use normal PWM until the tape is reacquired
static int recoverySearch = 0; // Search slowly after a failed turn
static int lostTapePending = 0; // Debounce brief gaps without losing tracking
static int runWasEnabled = 0; // Detect inferred OFF -> ON transition
static int opponentDone = 0; // Normal-mode opponent objective completion; competition finishes at Beacon
static int opponentPending = 0; // FB arrived while a tower was firing

// Keep only state not already available from bypassRetry or Opponent_GetStatus
static int bypassRetry = 0;         // STEP 10-12 retry is active
static int bypassSecondReached = 0; // STEP 9 reached, next FB is second-side contact
static int bumpBeaconChecking; // Early bumper contact is awaiting V4 classification
static int legacyShotExit; // Return through original exit manoeuvre after the shared opponent shot
static int beaconShotServoStarted; // Opponent feeder sequence has already been started
static int beaconShotFromBackup; // Shot scheduled after STEP 4, before STEP 5
static int postScanContact; // Confirmed post-tower V4: turn, shoot, then DONE
static int competitionShotActive; // First non-Beacon bumper contact is firing one shot
static int competitionShotDone; // Prevent any additional competition opponent shots
static int competitionShotPostTowers; // Resume Beacon search after the shot when towers are complete
static int postScanVerify; // FB contact awaiting independent V4 verification
static int postScanVerifyStarted; // Fresh post-tower V4 verification has begun
static int postScanRetryAfterReverse; // Never restart scanning before the 400-ms retreat
static int fbRetreatForOpponent = 0; // This BACK_UP precedes opponent action
static int boundaryKnown = 0; // Boundary status for diagnostics
static int boundaryTurnsWithoutFind = 0; // Count boundary turns since the last FIND_TAPE

static uint32_t legacyShotNextSince; // Start time of optional pause between legacy shot cycles
static uint32_t bumpBeaconSince; // Start time of the early-contact V4 verification window
static uint32_t lostTapeSince = 0; // Time when the robot lost the tape
static uint32_t stepSince = 0; // Start time of current mode
static uint32_t lastRecoveryAt = 0; // Start of slower recovery search
static uint32_t lastTurnExitAt = 0; // Time of last completed boundary pivot
static uint8_t priority; // ES service priority
static BypassPhase bypassStepReported = BYPASS_IDLE;  // Last logged STEP, avoids duplicate messages
static RobotState state = FIND_TAPE; // Current global navigation mode

/* Report whether the next tape is marked as a boundary */
int Navigation_BoundaryKnown(void) {
    return boundaryKnown;
}

/* Read front bumpers only when enabled */
static int FrontBumper(void) {
    if (!ENABLE_BUMPER) return 0;
    return !FRONT_BUMPER_LEFT || !FRONT_BUMPER_RIGHT;
}

/* Set motor direction and speed from its signed PWM command */
static void SetPWM(int left, int right) {
    Motor_SetLeftDirection(left >= 0);
    Motor_SetRightDirection(right >= 0);
    Motor_SetLeftSpeed(left >= 0 ? left : -left);
    Motor_SetRightSpeed(right >= 0 ? right : -right);
}

/* Apply PWM relative to the current travel direction */
static void MoveAlong(int leftPWM, int rightPWM) {
    if (reverseDrive) SetPWM(-leftPWM, -rightPWM);
    else SetPWM(leftPWM, rightPWM);
}

/* Set the new navigation state, reset its timer, and clear-sample count */
static void SetState(RobotState next, uint32_t now) {
    if (state != next) {
        // Keep boundaryKnown unchanged after finishing a boundary turn
        // Two boundary turns without FIND_TAPE identify a boundary
        if (next == FIND_TAPE) {
            boundaryTurnsWithoutFind = 0;
        } else if (next == BOUNDARY_TURN) {
            if (boundaryTurnsWithoutFind < 2) ++boundaryTurnsWithoutFind;
            if (boundaryTurnsWithoutFind >= 2) boundaryKnown = 1;
        }
        if (next == FOLLOW_TAPE) {
            // Reacquiring FOLLOW_TAPE starts a fresh STEP 1 cycle.
            // A later FB must start STEP 2, never the old STEP 10 retry.
            if (bypassSecondReached || bypassRetry) {
                bypassSecondReached = 0;
                bypassRetry = 0;
                Logger_Send("RESET STEP 1: FOLLOW_TAPE REACQUIRED\r\n");
            }
            bypassStepReported = 0;
        }
        state = next;
        stepSince = now;
        clearSamples = 0;
    }
}

/* Reset navigation on a kill switch OFF-to-ON transition and keep UART running */
static void StartNewRun(uint32_t now) {
    Logger_Send("CALL StartNewRun()\r\n");
    Motor_Stop();
    if (ENABLE_BUMPER) Opponent_Cancel();
    if (ENABLE_TOP_SENSOR) Tower_Cancel();
    if (ENABLE_BUMPER && !opponentDone) Opponent_Init();
    if (ENABLE_TOP_SENSOR) Tower_Init();
    opponentPending = 0;
    fbRetreatForOpponent = 0;
    bypassRetry = bypassStepReported = bypassSecondReached = 0;
    firstContactAligned = firstContactAligning = 0;
    Opponent_BypassCancel();
    Beacon_Reset(now);
    bumpBeaconChecking = 0;
    beaconShotFromBackup = 0;
    postScanContact = 0;
    competitionShotActive = competitionShotDone = competitionShotPostTowers = 0;
    legacyShotExit = 0;
    legacyShotNextSince = 0;
    postScanVerify = postScanVerifyStarted = 0;
    Opponent_ContactVerifyCancel();
    postScanRetryAfterReverse = 0;
    Logger_Send("STEP 1 FIND_TAPE / FOLLOW_TAPE\r\n");
    reacquiringAfterTower = 0;
    reverseDrive = 0;
    bumperWasPressed = FrontBumper();
    if (bumperWasPressed) {
        Logger_RawReply(!FRONT_BUMPER_LEFT ?
                "[RUN] START BLOCKED: LEFT BUMPER W07 LOW\r\n" :
                "[RUN] START BLOCKED: RIGHT BUMPER W05 LOW\r\n");
    }
    state = FIND_TAPE;
    boundaryKnown = 0;
    boundaryTurnsWithoutFind = 0;
    clearSamples = 0;
    stepSince = now;
    lastRecoveryAt = 0;
    lastTurnExitAt = 0;
    recentlyTurned = 0;
    recoverySearch = 0;
    lostTapePending = 0;
    lostTapeSince = 0;
    lastTrackLeft = 0;
    lastTrackMid = 1;
    Logger_Send("INIT\r\n");
}

/* After both towers, the opponent remains the only unfinished objective. */
static void RestartPostTowerSearch(uint32_t now, const char *reason) {
    Motor_Stop();
    Opponent_BypassCancel();
    Opponent_Cancel();
    postScanContact = 0;
    postScanVerify = postScanVerifyStarted = 0;
    Opponent_ContactVerifyCancel();
    postScanRetryAfterReverse = 0;
    bypassRetry = bypassSecondReached = bypassStepReported = 0;
    fbRetreatForOpponent = opponentPending = 0;
    firstContactAligning = 0;
    reverseDrive = 0;
    Beacon_Stop();
    Opponent_StartAfterTowers(now);
    SetState(OPP_SEARCH, now);
    Logger_Send(reason);
}

/* Handle Beacon contact after both towers; competition mode completes on touch without firing. */
static int PostTowerApproachEvent(uint32_t now, int fb, unsigned char tape[6]) {
    if ((state != OPP_APPROACH && state != OPP_SEARCH) ||
            Tower_ShotsCompleted() < TOWER_TARGET_COUNT || opponentDone)
        return 0;

    if (fb && !bumperWasPressed) {
        /* Competition: after both towers, touching the actual Beacon completes
         * the game. Other collisions never count as reaching Beacon. */
        if (ENABLE_COMPETITION_MODE && state == OPP_APPROACH &&
                Opponent_ForwardRayBeaconHit()) {
            Motor_Stop();
            Opponent_Cancel();
            Beacon_Stop();
            bumperWasPressed = 1;
            SetState(DONE, now);
            Logger_Send("COMPETITION MODE: BEACON TOUCHED, DONE (NO SHOT)\r\n");
            Logger_Update(now, state, reverseDrive, fb, tape);
            return 1;
        }
        // Only an OPP_APPROACH collision requires the +/-45 degree V4 check.
        // A bumper hit during OPP_SEARCH merely clears the obstacle and rescans.
        postScanVerify = !ENABLE_COMPETITION_MODE && (state == OPP_APPROACH);
        postScanVerifyStarted = 0;
        postScanRetryAfterReverse = !postScanVerify;
        postScanContact = 0;
        beaconShotFromBackup = 0;
        beaconShotServoStarted = 0;
        bumpBeaconChecking = 0;
        firstContactAligning = 0;
        Opponent_Cancel();
        Opponent_BypassCancel();
        Motor_Stop();
        SetState(OPP_BACK_UP, now);
        bumperWasPressed = 1;
        Logger_Send(postScanVerify ?
                "POST-TOWERS OPP_APPROACH FB=1: VERIFY V4 +/-45 DEG\r\n" :
                "POST-TOWERS FB=1: REVERSE 400 ms, NO V4 SWEEP, RETRY SCAN\r\n");
        Logger_Update(now, state, reverseDrive, fb, tape);
        return 1;
    }

    // Keep the contact safety rule; held FB must not drive forward.
    if (fb) {
        Motor_Stop();
        Logger_Update(now, state, reverseDrive, fb, tape);
        return 1;
    }

    // After two towers, approach uses V4, FB and its timeout only.
    // Do not read or react to any tape sensors here.
    return 0;
}

/* Read sensors and update navigation, motor commands, and logging on each timer tick */
static void Tick(uint32_t now) {
    unsigned char tape[6] = {0}; // FL,FM,FR,RL,RM,RR: 1=black tape
    int fb = FrontBumper(); // Current front bumper status
    int left, mid, right; // Three sensors at leading end
    int banner; // Digital TOP sensor for tower detection
    int allowed;
    // Service UART and flash dumps before checking whether the run is enabled
    Logger_Service(now);
    allowed = Logger_RunEnabled(now); // Check whether the kill switch allows the run
    // Stop navigation and motors while the kill switch is OFF
    if (!allowed) {
        Logger_Send("BRANCH NAV 1: run disabled\r\n");
        if (runWasEnabled) {
            if (ENABLE_BUMPER) Opponent_Cancel();
            if (ENABLE_TOP_SENSOR) Tower_Cancel();
        }
        fbRetreatForOpponent = 0;
        if (ENABLE_FORWARD_SENSOR) Beacon_Stop();
        Motor_Stop();
        runWasEnabled = 0;
        Logger_Flush();
        return;
    }
    // Initialize only on a newly enabled run
    if (!runWasEnabled) {
        StartNewRun(now);
        runWasEnabled = 1;
        /* Begin navigation on the next tick */
        Logger_Flush();
        return;
    }

    // After both towers, continue searching until the Beacon objective is complete.
    // Also catches recovery from any obstacle bypass that ended at STEP 9 / FIND_TAPE.
    if (Tower_ShotsCompleted() >= TOWER_TARGET_COUNT && !opponentDone &&
            (state == FIND_TAPE || state == FOLLOW_TAPE ||
             state == BOUNDARY_TURN || state == BOUNDARY_BACK_UP)) {
        RestartPostTowerSearch(now, "POST-TOWERS SEARCH ONLY: RETURN FROM TAPE/BYPASS, RETRY 360 DEG V4 SCAN\r\n");
        TapeSensor_ReadDirection(0, tape);
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    /* Competition: fire only on the first new FB contact with a non-Beacon.
     * This is independent of V4, the two tower objectives, and final Beacon
     * acquisition. Complete the shot before beginning the usual backup. */
    if (ENABLE_COMPETITION_MODE && !competitionShotDone &&
            !competitionShotActive && fb && !bumperWasPressed &&
            !Opponent_ForwardRayBeaconHit() && state != TOWER_SHOT &&
            state != OPP_SHOT && state != DONE &&
            state != OPP_BACK_UP) {
        competitionShotActive = 1;
        competitionShotPostTowers = Tower_ShotsCompleted() >= TOWER_TARGET_COUNT;
        beaconShotServoStarted = 0;
        postScanContact = 0;
        beaconShotFromBackup = 0;
        bumpBeaconChecking = 0;
        Motor_Stop();
        Opponent_Cancel();
        bumperWasPressed = 1;
        SetState(OPP_SHOT, now);
        Logger_Send("COMPETITION MODE: FIRST NON-BEACON CONTACT, FIRE ONCE\r\n");
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Handle the final Beacon touch before generic post-tower collision recovery.
    // STEP 2-12 never enters this helper.
    if (PostTowerApproachEvent(now, fb, tape)) return;

    // STEP 8 always completes its left turn before STEP 9.
    // Ignore bumper presses during this turn; do not start STEP 2 or STEP 10.
    int step8Turning = state == OPP_BYPASS_2 && Opponent_BypassNavigationPhase() == BYPASS_FINAL_LEFT;

    // A fresh bumper press starts a bypass except during STEP 8 or the post-scan shot.
    if (fb && !bumperWasPressed && state != OPP_BACK_UP && !step8Turning &&
            !postScanContact && !competitionShotActive) {
        // STEP 10 is allowed only after STEP 9 has actually been reached.
        // STEP 7 bumper restarts STEP 2; STEP 8 ignores bumper until STEP 9.
        bypassRetry = bypassSecondReached;
        // One alignment only; never repeat it at STEP 10 or later FB presses.
        firstContactAligning = !firstContactAligned && !bypassRetry &&
                Tower_ShotsCompleted() >= TOWER_TARGET_COUNT;
        if (firstContactAligning) {
            firstContactAligned = 1;
            Logger_Send("OPPONENT ALIGN: FIRST FB, BACK OFF THEN ONE-WHEEL PIVOT\r\n");
        }
        if (ENABLE_FORWARD_SENSOR) Beacon_Stop();
        bumpBeaconChecking = 0;
        beaconShotFromBackup = 0;
        Logger_Send(bypassRetry ?
                "STEP 10 STATE=OPP_BYPASS_2 ACTION=FB=1 RETRY SECOND BYPASS\r\n" :
                "STEP 2 STATE=OPP_BYPASS_1 ACTION=START OPPONENT BYPASS FB=1\r\n");
        Logger_Send(bypassRetry ?
                "STEP 11 STATE=OPP_BACK_UP ACTION=REVERSE 400 ms\r\n" :
                "STEP 3 STATE=OPP_BACK_UP ACTION=REVERSE 400 ms\r\n");
        Opponent_BypassCancel();
        Opponent_Cancel();
        if (ENABLE_TOP_SENSOR && state == TOWER_SHOT) Tower_Cancel();
        if (state == OPP_SHOT) Servo_StopOpponentShot();
        opponentPending = 0;
        fbRetreatForOpponent = 0;
        bypassStepReported = 0;
        reverseDrive = 0;
        Motor_Stop();
        SetState(OPP_BACK_UP, now);
        bumperWasPressed = 1;
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }
    bumperWasPressed = fb;

    // Held FB must never allow forward motion or another state machine branch
    // The bounded 400-ms backup is the only permitted movement while pressed
    if (fb && state != OPP_BACK_UP && !step8Turning && !postScanContact &&
            !competitionShotActive) {
        Motor_Stop();
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Competition mode 1 retains tape sensing during bypass STEP 2-8 and STEP 10-12.
    // STEP 9 uses FIND_TAPE, so tape sensors work normally again.
    // FB, V4 beacon and TOP are independent and remain active.
    int bypassTapeOff = !ENABLE_COMPETITION_MODE &&
            (state == OPP_BACK_UP || state == OPP_BYPASS_1 ||
             state == OPP_BYPASS_2 || state == OPP_BYPASS_3);
    if (!bypassTapeOff && state != OPP_APPROACH)
        TapeSensor_ReadDirection(reverseDrive, tape);
    banner = TapeSensor_CheckBanner() == TOP_DETECTED_LEVEL;

    // Optional FR guard: disabled during STEP 2-8 and STEP 10-12 when macro is 0.
    if (!bypassTapeOff && !reverseDrive && tape[2] &&
            (state == OPP_BYPASS_1 || state == OPP_BYPASS_2 || state == OPP_BYPASS_3)) {
        Motor_Stop();
        Logger_Send("OPPONENT BYPASS GUARD: FR=1 STOP, BACK AWAY FROM TAPE\r\n");
        Opponent_BypassCancel();
        bypassRetry = bypassSecondReached = bypassStepReported = 0;
        lostTapePending = recoverySearch = 0;
        reacquiringAfterTower = 1;
        SetState(BOUNDARY_BACK_UP, now);
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Optional FL guard at STEP 7; bypassTapeOff also disables this branch.
    if (!bypassTapeOff && !reverseDrive && tape[0] &&
            (state == OPP_BYPASS_1 || state == OPP_BYPASS_2 || state == OPP_BYPASS_3) &&
            Opponent_BypassNavigationPhase() == BYPASS_FORWARD) {
        Motor_Stop();
        Logger_Send("OPPONENT BYPASS GUARD: FL=1 STEP 7 ABORT\r\n");
        bypassRetry = bypassSecondReached = 0;
        Opponent_BypassCancel();
        bypassStepReported = 0;
        lostTapePending = recoverySearch = 0;
        SetState(BOUNDARY_TURN, now);
        MoveAlong(NORMAL_PWM, -NORMAL_PWM);
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    if (state == OPP_BACK_UP) {
        // FB contact is not target proof. Scan +/-45 deg around the contact heading.
        // Never begin the next full search until the 400-ms retreat is complete.
        if (postScanVerify) {
            OpponentContactVerifyResult verified;
            if (!postScanVerifyStarted) {
                Opponent_ContactVerifyStart(now);
                postScanVerifyStarted = 1;
            }
            verified = Opponent_ContactVerifyUpdate(now);
            if (verified == OPP_CONTACT_VERIFY_PRESENT) {
                postScanVerify = postScanVerifyStarted = 0;
                postScanContact = 1;
                postScanRetryAfterReverse = 0;
                stepSince = now; // Full reverse 400 ms starts after confirmation
                Logger_Send("POST-TOWERS FB: V4 PRESENT, REVERSE 400 ms THEN SHOOT TWICE\r\n");
            } else if (verified == OPP_CONTACT_VERIFY_ABSENT) {
                postScanVerify = postScanVerifyStarted = 0;
                postScanRetryAfterReverse = 1;
                postScanContact = 0;
                stepSince = now;
                Logger_Send("POST-TOWERS FB: V4 ABSENT, REVERSE 400 ms BEFORE RESCAN\r\n");
            }
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }
        // Gentle alignment before the original STEP 3 400-ms reverse.
        if (firstContactAligning) {
            if (Opponent_FirstContactAlignUpdate((uint32_t)(now - stepSince), fb)) {
                firstContactAligning = 0;
                stepSince = now;
                Logger_Send("OPPONENT ALIGN COMPLETE: STEP 3 REVERSE 400 ms\r\n");
            }
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }
        if (now - stepSince < OPP_BYPASS_REVERSE_MS) {
            Motor_Reverse(NORMAL_PWM);
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }

        Motor_Stop();
        if (fb) {
            if (bumpBeaconChecking) Beacon_Stop();
            bumpBeaconChecking = 0;
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }

        if (postScanRetryAfterReverse) {
            postScanRetryAfterReverse = 0;
            RestartPostTowerSearch(now,
                    "POST-TOWERS FB: RETREAT COMPLETE, START NEW V4 360 DEG SCAN\r\n");
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }

        // Shooting is allowed only after contact V4 verification.
        if (postScanContact) {
            Opponent_StartBypass(now); // Reuse STEP 4's measured 90-degree turn
            bypassStepReported = 0;
            SetState(OPP_BYPASS_1, now);
            Logger_Send("POST-TOWERS CONTACT: TURN RIGHT 90 deg BEFORE SHOT\r\n");
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }

        if (!ENABLE_COMPETITION_MODE && ENABLE_FORWARD_SENSOR && !opponentDone && !beaconShotFromBackup) {
            if (!bumpBeaconChecking) {
                Beacon_Start(now);
                bumpBeaconSince = now;
                bumpBeaconChecking = 1;
            }

            Beacon_Poll(now);
            if (Beacon_Present()) {
                Beacon_Stop();
                bumpBeaconChecking = 0;
                Logger_Send("OPPONENT SHOT: BEACON CONFIRMED AFTER BACKUP\r\n");
                // Save confirmation and finish STEP 4 before shooting.
                beaconShotFromBackup = 1;
            }

            if (now - bumpBeaconSince < BEACON_ADC_TIMEOUT_MS) {
                Logger_Update(now, state, reverseDrive, fb, tape);
                return;
            }

            Beacon_Stop();
            bumpBeaconChecking = 0;
        }

        if (bypassRetry) {
            Opponent_StartBypassRetry(now);
            SetState(OPP_BYPASS_3, now);
        } else {
            Opponent_StartBypass(now);
            SetState(OPP_BYPASS_1, now);
        }
        bypassStepReported = 0;
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    if (state == OPP_BYPASS_1 || state == OPP_BYPASS_2 || state == OPP_BYPASS_3) {
        BypassPhase step = Opponent_BypassNavigationPhase();
        if (!postScanContact && step != BYPASS_IDLE && step != bypassStepReported) {
            switch (step) {
                case BYPASS_RIGHT: Logger_Send("STEP 4 STATE=OPP_BYPASS_1 ACTION=TURN RIGHT 90 deg\r\n"); break;
                case BYPASS_SIDE: Logger_Send("STEP 5 STATE=OPP_BYPASS_1 ACTION=FORWARD 550 ms / CHECK FB\r\n"); break;
                case BYPASS_LEFT: Logger_Send("STEP 6 STATE=OPP_BYPASS_1 ACTION=TURN LEFT 90 deg\r\n"); break;
                case BYPASS_FORWARD: Logger_Send(ENABLE_COMPETITION_MODE ?
                        "STEP 7 STATE=OPP_BYPASS_1 ACTION=FORWARD 700 ms / CHECK FB / FL\r\n" :
                        "STEP 7 STATE=OPP_BYPASS_1 ACTION=FORWARD 700 ms / CHECK FB (TAPE OFF)\r\n"); break;
                case BYPASS_FINAL_LEFT: Logger_Send("STEP 8 STATE=OPP_BYPASS_2 ACTION=TURN LEFT 90 deg\r\n"); break;
                case BYPASS_RETRY_RIGHT: Logger_Send("STEP 12 STATE=OPP_BYPASS_3 ACTION=TURN RIGHT 90 deg THEN OPP_BYPASS_2\r\n"); break;
                default: break; // Other numbered stages are handled by Navigation itself.
            }
            bypassStepReported = step;
        }
        OpponentResult result = Opponent_BypassUpdate(now);
        if (!ENABLE_COMPETITION_MODE && (beaconShotFromBackup || postScanContact) && step == BYPASS_RIGHT &&
                Opponent_BypassNavigationPhase() == BYPASS_SIDE) {
            // Pause STEP 5 until the V4 shot is finished.
            Motor_Stop();
            beaconShotServoStarted = 0;
            SetState(OPP_SHOT, now);
            Logger_Send(postScanContact ?
                    "POST-TOWERS TURN COMPLETE: OPP_SHOT, THEN DONE\r\n" :
                    "STEP 4 COMPLETE: V4 CONFIRMED, OPP_SHOT BEFORE STEP 5\r\n");
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }
        // STEP 8 starts only after 700 ms forward and 200 ms stopped FB check.
        if (step == BYPASS_FORWARD && Opponent_BypassNavigationPhase() == BYPASS_FINAL_LEFT)
            Logger_Send("STEP 7 COMPLETE: 200 ms FB=0, ADVANCE TO STEP 8\r\n");
        if (result == OPP_FINISHED) {
            Opponent_BypassCancel();
            // STEP 8 finished. STEP 9 must always re-enable tape sensors.
            // The NEXT FB during STEP 9 starts STEP 10/11/12, even after a shot.
            bypassRetry = 0;
            bypassSecondReached = 1;
            bypassStepReported = 0;
            lostTapePending = recoverySearch = 0;
            reacquiringAfterTower = 1;
            SetState(FIND_TAPE, now);
            Logger_Send("STEP 8 COMPLETE: TURN LEFT 90 deg\r\n");
            Logger_Send("STEP 9 STATE=FIND_TAPE ACTION=TAPE ON, WAIT FB FOR STEP 10\r\n");
        } else if (result == OPP_NOT_FOUND) {
            Opponent_BypassCancel();
            SetState(FIND_TAPE, now);
        } else if (Opponent_BypassNavigationPhase() == BYPASS_FINAL_LEFT ||
                (Opponent_BypassNavigationPhase() == BYPASS_FORWARD && bypassRetry)) {
            SetState(OPP_BYPASS_2, now);
        } else if (Opponent_BypassNavigationPhase() == BYPASS_RETRY_RIGHT) {
            SetState(OPP_BYPASS_3, now);
        } else {
            SetState(OPP_BYPASS_1, now);
        }
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    if (state == OPP_SHOT) {
        if (!beaconShotFromBackup && !postScanContact && !competitionShotActive &&
                !legacyShotExit && !beaconShotServoStarted &&
                now - stepSince < OPP_BYPASS_TURN_MS) {
            if (fb) Motor_Stop();
            else Motor_TurnRight(SLOW_PWM);
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }
        if (!beaconShotServoStarted) {
            Motor_Stop();
            if (legacyShotExit && legacyShotNextSince &&
                    now - legacyShotNextSince < BETWEEN_SHOTS_MS) {
                Logger_Update(now, state, reverseDrive, fb, tape);
                return;
            }
            Servo_StartOpponentShot(now);
            beaconShotServoStarted = 1;
            legacyShotNextSince = 0;
        }
        if (!legacyShotExit && !beaconShotFromBackup && !postScanContact && opponentDone && !fb &&
                now - stepSince < OPP_BYPASS_TURN_MS) {
            SetPWM(-SLOW_PWM, SLOW_PWM);
        } else {
            Motor_Stop();
            if (opponentDone) {
                if (postScanContact) {
                    // Same two-shot feeder, different final destination.
                    postScanContact = 0;
                    Opponent_BypassCancel();
                    Motor_Stop();
                    SetState(DONE, now);
                    Logger_Send("POST-TOWERS OPPONENT SHOT COMPLETE: GAME OVER - DONE\r\n");
                } else if (beaconShotFromBackup) {
                    // Resume STEP 5 with a fresh 550-ms timer, without another turn.
                    beaconShotFromBackup = 0;
                    bypassRetry = 0;
                    bypassStepReported = BYPASS_RIGHT;
                    Opponent_ResumeBypassSide(now);
                    SetState(OPP_BYPASS_1, now);
                    Logger_Send("OPPONENT SHOT COMPLETE: RESUME STEP 5 FORWARD\r\n");
                } else if (ENABLE_TOP_SENSOR && Tower_ShotsCompleted() >= TOWER_TARGET_COUNT) {
                    SetState(DONE, now);
                } else {
                    SetState(FIND_TAPE, now);
                }
            } else if (Servo_UpdateShot(now)) {
                Servo_StopOpponentShot();
                Opponent_RecordCompletedShot();
                if (ENABLE_COMPETITION_MODE && competitionShotActive) {
                    /* A single feeder cycle is allowed. Continue navigating
                     * toward the towers or Beacon; do not mark the game DONE. */
                    competitionShotDone = 1;
                    competitionShotActive = 0;
                    Motor_Stop();
                    Logger_Send("COMPETITION MODE: ONE NON-BEACON SHOT COMPLETE\r\n");
                    if (competitionShotPostTowers) {
                        competitionShotPostTowers = 0;
                        RestartPostTowerSearch(now,
                                "COMPETITION MODE: RESUME BEACON SEARCH AFTER SHOT\r\n");
                    } else {
                        bypassRetry = bypassSecondReached;
                        bypassStepReported = 0;
                        reverseDrive = 0;
                        SetState(OPP_BACK_UP, now);
                        Logger_Send(bypassRetry ?
                                "STEP 11 STATE=OPP_BACK_UP ACTION=REVERSE 400 ms\r\n" :
                                "STEP 2 STATE=OPP_BYPASS_1 ACTION=START OPPONENT BYPASS FB=1\r\n"
                                "STEP 3 STATE=OPP_BACK_UP ACTION=REVERSE 400 ms\r\n");
                    }
                    Logger_Update(now, state, reverseDrive, fb, tape);
                    return;
                }
                Logger_Send(Opponent_ShotsCompleted() < SHOT_COUNT ?
                    "OPPONENT SHOT 1/2 FEED CYCLE COMPLETE\r\n" :
                    "OPPONENT SHOT 2/2 FEED CYCLE COMPLETE\r\n");
                if (Opponent_ShotsCompleted() < SHOT_COUNT) {
                    if (legacyShotExit) {
                        beaconShotServoStarted = 0;
                        legacyShotNextSince = now;
                    } else {
                        Servo_StartOpponentShot(now);
                    }
                } else if (legacyShotExit) {
                    // Preserve the original rear-tape/exit-turn sequence after two shots.
                    legacyShotExit = 0;
                    beaconShotServoStarted = 0;
                    Opponent_StartExit(now);
                    SetState(OPP_APPROACH, now);
                    Logger_Send("OPPONENT: TWO SHOTS COMPLETE, EXIT MANOEUVRE\r\n");
                    Logger_Update(now, state, reverseDrive, fb, tape);
                    return;
                } else {
                    opponentDone = 1;
                    Opponent_ResetSides();
                    Beacon_Stop();
                    bypassSecondReached = 0;
                    stepSince = now;
                    Logger_Send(postScanContact ?
                            "POST-TOWERS OPPONENT: TWO SHOTS COMPLETE, DONE\r\n" :
                            beaconShotFromBackup ?
                            "OPPONENT: TWO SHOTS COMPLETE, RESUME STEP 5\r\n" :
                            "OPPONENT: TWO SHOTS COMPLETE, TURN LEFT\r\n");
                }
            }
        }
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Back away after the front bumper hits the opponent
    if (ENABLE_BUMPER && state == BOUNDARY_BACK_UP && fbRetreatForOpponent) {
        if (reverseDrive && tape[5]) {
            // Stop the retreat when the rear-right sensor sees tape
            Logger_Send("BRANCH NAV 4: rear right blocks retreat\r\n");
            Motor_Stop();
        } else {
            Motor_Reverse(NORMAL_PWM);
        }
        if ((now - stepSince) >= FB_RETREAT_MS) {
            Motor_Stop();
            fbRetreatForOpponent = 0;
            if (!ENABLE_FORWARD_SENSOR) {
                // Skip scan when the forward sensor is disabled
                // The shared OPP_SHOT state owns all opponent feeder cycles.
                Opponent_Cancel();
                legacyShotExit = 1;
                legacyShotNextSince = 0;
                beaconShotServoStarted = 0;
                SetState(OPP_SHOT, now);
            } else {
                // Scan 45 degrees left, then 90 degrees right
                Opponent_Start(now);
                SetState(OPP_SEARCH, now);
            }
        }
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // After two towers, V4 search/approach is independent of bypass STEPS 2-12.
    if (state == OPP_SEARCH || state == OPP_APPROACH) {
        OpponentResult result = Opponent_Update(now);
        if (result == OPP_TARGET_FOUND) {
            SetState(OPP_APPROACH, now);
            Logger_Send("POST-TOWERS V4 FOUND: APPROACH START, TAPE IGNORED UNTIL FB OR TIMEOUT\r\n");
        } else if (result == OPP_SHOT_STARTED) {
            // Use the same servo controller as post-tower and competition shots.
            legacyShotExit = 1;
            legacyShotNextSince = 0;
            beaconShotServoStarted = 0;
            SetState(OPP_SHOT, now);
        } else if (result == OPP_FINISHED) {
            opponentDone = 1;
            Opponent_Disable();
            // Resume tape navigation in reverse when rear sensors are enabled
            reverseDrive = ENABLE_BACK_SENSORS ? 1 : 0;
            if (Tower_ShotsCompleted() >= TOWER_TARGET_COUNT) SetState(DONE, now);
            else SetState(FIND_TAPE, now);
        } else if (result == OPP_NOT_FOUND) {
            Opponent_Disable();
            if (state == OPP_APPROACH &&
                    Tower_ShotsCompleted() >= TOWER_TARGET_COUNT && !opponentDone) {
                RestartPostTowerSearch(now, "POST-TOWERS APPROACH TIMEOUT: RETRY 360 DEG V4 SCAN\r\n");
            } else if (Opponent_ShotsCompleted() >= 2) {
                // Exit timed out after two shots: keep searching for missing towers
                opponentDone = 1;
                reverseDrive = ENABLE_BACK_SENSORS ? 1 : 0;
                if (Tower_ShotsCompleted() >= TOWER_TARGET_COUNT) {
                    Motor_Stop();
                    SetState(DONE, now);
                } else {
                    SetState(FIND_TAPE, now);
                }
            } else if (Tower_ShotsCompleted() >= TOWER_TARGET_COUNT && !opponentDone) {
                RestartPostTowerSearch(now, "POST-TOWERS SCAN NOT FOUND: RETRY 360 DEG V4 SCAN\r\n");
            } else {
                Logger_Send("BRANCH NAV 5: scan failed\r\n");
                SetState(FIND_TAPE, now);
            }
        }
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Select the three leading-end tape sensor readings
    left = tape[reverseDrive ? 3 : 0];
    mid = tape[reverseDrive ? 4 : 1];
    right = tape[reverseDrive ? 5 : 2];

    // Tower shots are allowed only while following the tape with a valid line.
    // Never treat TOP as a tower trigger during FIND_TAPE, boundary turns or FB contact.
    if (ENABLE_TOP_SENSOR) {
        int eligible = !fb && state == FOLLOW_TAPE &&
                !right && (left || mid);
        TowerBannerResult result = Tower_Detect(now, banner, eligible);
        if (result != TOWER_BANNER_NONE) {
            if (result == TOWER_BANNER_CONFIRMED) {
                Tower_StartShot(now);
                SetState(TOWER_SHOT, now);
            } else {
                Motor_Stop();
            }
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }
    }

    // Apply front sensor priority
    int frontBenchActive = !reverseDrive &&
            state != BOUNDARY_TURN && state != BOUNDARY_BACK_UP &&
            state != DONE && state != TOWER_SHOT &&
            state != OPP_SHOT &&
            state != OPP_SEARCH && state != OPP_APPROACH;

    // FR=1 overrides tracking and immediately pivots right
    if (frontBenchActive && tape[2]) {
        lostTapePending = 0;
        recoverySearch = 0;
        SetState(BOUNDARY_TURN, now);
        MoveAlong(NORMAL_PWM, -NORMAL_PWM);
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Use FAST_PWM when all three front sensors are clear
    if (frontBenchActive && state != FOLLOW_TAPE && !recoverySearch &&
            !left && !mid && !right) {
        recoverySearch = 0;
        lostTapePending = 0;
        SetState(FIND_TAPE, now);
        int searchPWM = reacquiringAfterTower ? NORMAL_PWM : FAST_PWM;
        MoveAlong(searchPWM, searchPWM);
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Block forward drive while the front bumper is held and allow the robot to back away
    if (fb && !reverseDrive && !fbRetreatForOpponent &&
            state != OPP_SEARCH && state != OPP_APPROACH) {
        Logger_Send("BRANCH NAV 6: held FB prevents forward movement\r\n");
        Motor_Stop();
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Keep the motors stopped after completing all objectives 
    if (state == DONE) {
        Motor_Stop();
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Tower.c controls the motors until the servo finishes releasing the ball
    if (ENABLE_TOP_SENSOR && state == TOWER_SHOT) {
        if (Tower_Update(now)) {
            if (Tower_ShotsCompleted() >= TOWER_TARGET_COUNT && opponentDone) {
                SetState(DONE, now);
            } else if (Tower_ShotsCompleted() >= TOWER_TARGET_COUNT && !opponentDone) {
                // After tower two, rotate 360 degrees and sample analog V4.
                Motor_Stop();
                opponentPending = 0;
                reverseDrive = 0;
                Beacon_Stop();
                Opponent_StartAfterTowers(now);
                Logger_Send("TOWERS 2/2 COMPLETE: OPP_SEARCH 360 DEG V4 START\r\n");
                SetState(OPP_SEARCH, now);
            } else if (!opponentDone && opponentPending) {
                // Finish releasing the ball before backing away from the opponent
                Logger_Send("BRANCH NAV 7: deferred FB after tower feed\r\n");
                opponentPending = 0;
                fbRetreatForOpponent = 1;
                SetState(BOUNDARY_BACK_UP, now);
            } else {
                // Resume tracking when the leading sensors still see the line
                lostTapePending = 0;
                recoverySearch = 0;
                reacquiringAfterTower = right || !(left || mid);
                if (reacquiringAfterTower) {
                    SetState(FIND_TAPE, now);
                } else {
                    lastTrackLeft = left;
                    lastTrackMid = mid;
                    SetState(FOLLOW_TAPE, now);
                }
            }
        }
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Start boundary recovery when the leading right sensor sees tape
    if (state != BOUNDARY_BACK_UP && state != BOUNDARY_TURN && right) {
        Motor_Stop();
        recoverySearch = 0;
        // Turn again without backing up if the right sensor sees tape soon after a turn
        if (recentlyTurned && (now - lastTurnExitAt) < TURN_REENTRY_MS)
            SetState(BOUNDARY_TURN, now);
        else
            SetState(BOUNDARY_BACK_UP, now);
    }

    // Boundary recovery must finish before resuming normal line tracking
    if (state == BOUNDARY_BACK_UP) {
        // Back away
        MoveAlong(-NORMAL_PWM, -NORMAL_PWM);
        if ((now - stepSince) >= BACK_AWAY_MS) {
            Motor_Stop();
            SetState(BOUNDARY_TURN, now);
        }
        // Turn until the tape clearance or timeout conditions are met
    } else if (state == BOUNDARY_TURN) {
        // RIGHT pivot relative to travel, mirrored in reverse
        MoveAlong(NORMAL_PWM, -NORMAL_PWM);
        if (!right) {
            if (clearSamples < TURN_CLEAR_SAMPLES) ++clearSamples;
        } else clearSamples = 0;

        // End the turn early if the leading left or middle sensor sees tape and the right sensor stays clear
        if ((now - stepSince) >= TURN_MIN_MS &&
                clearSamples >= TURN_CLEAR_SAMPLES && (left || mid)) {
            Motor_Stop();
            recoverySearch = 0;
            lostTapePending = 0;
            lastTurnExitAt = now;
            recentlyTurned = 1;
            reacquiringAfterTower = 0;
            SetState(FOLLOW_TAPE, now);
        } else if ((now - stepSince) >= TURN_MAX_MS) {
            Motor_Stop();
            if (right) {
                // Back up again if the leading right sensor still sees tape
                SetState(BOUNDARY_BACK_UP, now);
            } else {
                // Start a short, slow search if the turn times out with the right sensor clear
                lastRecoveryAt = now;
                recoverySearch = 1;
                SetState(FIND_TAPE, now);
            }
        }
    } else if (right) {
        // Stop both motors if the leading right sensor detects boundary tape
        Motor_Stop();
    } else if (!left && !mid && state == FOLLOW_TAPE) {
        // Stay in FOLLOW_TAPE until tape loss is confirmed
        if (!lostTapePending) {
            lostTapePending = 1;
            lostTapeSince = now;
        }
        if ((now - lostTapeSince) < TAPE_LOSS_CONFIRM_MS) {
            if (lastTrackLeft && !lastTrackMid) MoveAlong(SLOW_PWM, NORMAL_PWM);
            else if (!lastTrackLeft && lastTrackMid) MoveAlong(NORMAL_PWM, SLOW_PWM);
            else MoveAlong(NORMAL_PWM, NORMAL_PWM);
        } else {
            lostTapePending = 0;
            recoverySearch = 1;
            lastRecoveryAt = now;
            SetState(FIND_TAPE, now);
            MoveAlong(NORMAL_PWM, NORMAL_PWM);
        }
    } else if (left || mid) {
        // Save the current tape readings and continue following the tape
        lostTapePending = 0;
        lastTrackLeft = left;
        lastTrackMid = mid;
        recoverySearch = 0;
        reacquiringAfterTower = 0;
        SetState(FOLLOW_TAPE, now);
        if (left && mid) {
            // Both sensors on tape: drive straight
            MoveAlong(NORMAL_PWM, NORMAL_PWM);
        } else if (left) {
            // Left-only tape: slow left wheel
            MoveAlong(SLOW_PWM, NORMAL_PWM);
        } else {
            // Middle-only tape: slow right wheel
            MoveAlong(NORMAL_PWM, SLOW_PWM);
        }
    } else {
        // Search for tape at normal or reduced speed after losing it
        lostTapePending = 0;
        SetState(FIND_TAPE, now);
        if (recoverySearch && (now - lastRecoveryAt) < SEARCH_SLOW_MS) {
            // Arc right during the short recovery search
            MoveAlong(NORMAL_PWM, SLOW_PWM);
        } else {
            recoverySearch = 0;
            MoveAlong(NORMAL_PWM, NORMAL_PWM);
        }
    }

    Logger_Update(now, state, reverseDrive, fb, tape);
}

/* Queue navigation events from ES_Timers.c or InitNavigation() */
uint8_t CheckNavigationEvents(void) {
    return 0;
}

/* Post an event to the navigation service */
uint8_t PostNavigation(ES_Event event) {
    return ES_PostToService(priority, event);
}

/* Set service priority and queue ES_INIT */
uint8_t InitNavigation(uint8_t p) {
    priority = p;

    return PostNavigation((ES_Event) {
        ES_INIT, 0
    });
}

/* Initialize navigation on ES_INIT and update it every 10 ms */
ES_Event RunNavigation(ES_Event event) {
    if (event.EventType == ES_INIT) {
        if (ENABLE_BUMPER) {
            FRONT_BUMPER_L_TRIS = 1;
            FRONT_BUMPER_R_TRIS = 1;
        }
        reverseDrive = 0;
        bumperWasPressed = FrontBumper(); // Save the startup bumper state to detect new presses
        state = FIND_TAPE;
        boundaryKnown = 0;
        reacquiringAfterTower = 0;
        clearSamples = 0;
        recoverySearch = 0;
        lostTapePending = 0;
        lastTrackLeft = 0;
        lastTrackMid = 1;
        fbRetreatForOpponent = 0;
        lastRecoveryAt = 0;
        lastTurnExitAt = 0;
        recentlyTurned = 0;
        stepSince = ES_Timer_GetTime();
        if (ENABLE_BUMPER || ENABLE_TOP_SENSOR) Servo_Init();
        if (ENABLE_BUMPER) Opponent_Init();
        if (ENABLE_TOP_SENSOR) Tower_Init();
        opponentDone = 0;
        Logger_Init();
        if (ENABLE_FORWARD_SENSOR) Beacon_Init(stepSince);
        // Reset ON/OFF launch state
        runWasEnabled = 0;
        ES_Timer_InitTimer(NAV_TIMER, TICK_MS);
    } else if (event.EventType == ES_TIMEOUT && event.EventParam == NAV_TIMER) {
        Tick(ES_Timer_GetTime());
        ES_Timer_InitTimer(NAV_TIMER, TICK_MS);
    }

    return (ES_Event) {
        ES_NO_EVENT, 0
    };
}