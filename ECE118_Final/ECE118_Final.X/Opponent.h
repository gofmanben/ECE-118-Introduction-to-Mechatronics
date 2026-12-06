#ifndef OPPONENT_H
#define OPPONENT_H
#include <stdint.h>

/* Beacon analog input is V4 (RB3/AN3), owned by BeaconDetector.c */

#define OPP_RETRY_MS  3000                         // Retry scan if both towers are already finished
#define OPP_FULL_TURN_MS 5000                      // PIC32 estimate for 360 degrees of active pivot
#define OPP_POST_TOWER_SCAN_PWM SLOW_PWM            // Use the normal slow pivot PWM (500) during final search
#define OPP_POST_TOWER_STEP_DEG10 50               // Rotate 5 degrees (YAW is measured in tenths of a degree)
#define OPP_POST_TOWER_STEP_COUNT 72                // 72 steps form one complete 360-degree search
#define OPP_POST_TOWER_PAUSE_MS 150u                // Stop for fresh V4 samples after each 5-degree step
#define OPP_POST_TOWER_FULL_TURN_MS 8000u         // Estimated active pivot time for final 360-degree V4 search at PWM 500
#define OPP_POST_TOWER_STEP_MS (OPP_POST_TOWER_FULL_TURN_MS / OPP_POST_TOWER_STEP_COUNT) // Estimated active pivot time per 5-degree step without YAW
#define OPP_EARLY_LEFT_DEG10 450                   // First scan leg: 45 degrees left
#define OPP_EARLY_RIGHT_DEG10 900                  // Second scan leg: 90 degrees right
#define OPP_EARLY_LEFT_MS (OPP_FULL_TURN_MS / 8)   // PIC32 timed fallback for 45 degrees
#define OPP_EARLY_RIGHT_MS (OPP_FULL_TURN_MS / 4)  // PIC32 timed fallback for 90 degrees
#define OPP_SCAN_SAFETY_MS 40000                   // Upper limit for any scan
#define OPP_CONFIRM_SAMPLES 3                      // Consecutive target detections
#define OPP_APPROACH_MAX_MS 5000                   // Maximum forward approach without bumper contact
#define BETWEEN_SHOTS_MS 200                       // Pause between feed cycles
#define SHOT_COUNT 2                               // Required feed cycles

#define EXIT_TURN_DEG10 900                        // 90 degrees measured in simulator (0.1 degree units)
#define EXIT_TURN_REAL_MS 1050                     // Calibrated estimate on PIC32: revise after testing
#define EXIT_TURN_MAX_MS 1800                      // Maximum turn duration
#define EXIT_REVERSE_MAX_MS 3000                   // Stop rather than reversing indefinitely
#define EXIT_TAPE_SAMPLES 3                        // Require stable tape detection while backing up

#define OPP_BYPASS_TURN_MS 800     // Estimated duration of a bypass turn in milliseconds
#define OPP_BYPASS_SIDE_MS 550     // Forward movement duration during STEP 5 in milliseconds
#define OPP_BYPASS_FORWARD_MS 700  // Forward movement duration during STEP 7 in milliseconds
#define OPP_BYPASS_TURN_DEG10 780  // Target bypass turn angle in tenths of a degree (78 degrees)
#define OPP_BYPASS_REVERSE_MS 400  // Reverse movement duration after front bumper contact in milliseconds

/* Timing and motor settings for post-tower beacon verification and initial contact alignment. */
#define POST_SCAN_CENTER_MS 150    // Time in ms to sample V4 while stopped and facing straight ahead after post-tower FB contact
#define POST_SCAN_HALF_TURN_MS (OPP_BYPASS_TURN_MS / 2) // Duration of an approximately 45-degree sweep turn, half of the normal 90-degree bypass turn
#define FIRST_FB_CLEAR_MS 120 // Time in milliseconds to allow the front bumper to clear after contact
#define FIRST_FB_PIVOT_MS 140 // Duration in milliseconds of the short corrective pivot
#define FIRST_FB_PIVOT_PWM 45 // Motor PWM power used during the corrective pivot

// Time in milliseconds to stop and confirm the front bumper state after STEP 7 forward movement
#define OPP_STEP7_FB_CONFIRM_MS 200

/* Opponent state machine; exit behavior follows ENABLE_BACK_SENSORS */
typedef enum {
    IDLE,
    SCAN,
    APPROACH,
    AIM_CONFIRMED,
    EXIT_REVERSE,
    EXIT_TURN,
    FINISHED,
    FAILED
} Phase;

/* Result returned by each nonblocking opponent update */
typedef enum {
    OPP_BUSY = 0,
    OPP_TARGET_FOUND,
    OPP_SHOT_STARTED,
    OPP_FINISHED,
    OPP_NOT_FOUND
} OpponentResult;

/* Opponent evidence is distinct from the analog beacon's PRESENT state.
 * Side two allows one shot during repeat STEP 7, with TOP optional. */
typedef enum {
    OPPONENT_NONE = 0,
    OPPONENT_SIDE_ONE = 1,
    OPPONENT_SIDE_TWO = 2,
    OPPONENT_BOTH = 3
} OpponentStatus;

/* Defines the internal phases of the opponent bypass sequence, including obstacle avoidance, 
 * forward movement, bumper confirmation, retry maneuvers, and completion of the bypass procedure. */
typedef enum {
    BYPASS_IDLE,                    // Bypass inactive
    BYPASS_RIGHT,                   // Turn right 90 degrees
    BYPASS_SIDE,                    // Move forward along the side of the obstacle
    BYPASS_LEFT,                    // Turn left 90 degrees
    BYPASS_FORWARD,                 // Move forward past the obstacle
    BYPASS_FORWARD_CONFIRM,         // Stop and confirm the front bumper state
    BYPASS_FINAL_LEFT,              // Turn left 90 degrees to resume tape search
    BYPASS_RETRY_RIGHT,             // Turn right 90 degrees during a bypass retry
    BYPASS_RETRY_FORWARD,           // Move forward during the retry sequence
    BYPASS_RETRY_FORWARD_CONFIRM,   // Stop and confirm the front bumper during retry
    BYPASS_FINISHED                 // Bypass sequence completed
} BypassPhase;

/* Simulator-only Forward ray hit bit; unavailable on hardware. */
void Opponent_SetForwardRayBeaconHit(unsigned char hit);

/* Report whether the Forward ray currently identifies the Beacon target. */
int Opponent_ForwardRayBeaconHit(void);

/* Results of the V4 verification sweep performed only after OPP_APPROACH contact. */
typedef enum {
    OPP_CONTACT_VERIFY_BUSY = 0,
    OPP_CONTACT_VERIFY_PRESENT,
    OPP_CONTACT_VERIFY_ABSENT
} OpponentContactVerifyResult;

/* Begin a fresh stationary V4 check followed by the +/-45-degree sweep if needed. */
void Opponent_ContactVerifyStart(uint32_t now);

/* Advance contact verification; motor commands and beacon sampling are owned here. */
OpponentContactVerifyResult Opponent_ContactVerifyUpdate(uint32_t now);

/* Cancel a pending contact verification sweep without changing other opponent state. */
void Opponent_ContactVerifyCancel(void);

/* Perform initial bumper alignment before the original 400-ms STEP 3 reverse. */
int Opponent_FirstContactAlignUpdate(uint32_t elapsed, int fb);

/* Advance the opponent state machine without blocking and report its current result. */
OpponentResult Opponent_Update(uint32_t now);

/* Initialize opponent search, bypass state and shot accounting. */
void Opponent_Init(void);

/* Disable opponent target acquisition and clear active detection state. */
void Opponent_Disable(void);

/* Start the opponent-search sequence at the given time. */
void Opponent_Start(uint32_t now);

/* Start the dedicated V4 opponent search after both tower shots. */
void Opponent_StartAfterTowers(uint32_t now);

/* Start the opponent feeder cycle after target confirmation. */
/* Begin the post-shot return manoeuvre after the shared shot controller finishes. */
void Opponent_StartExit(uint32_t now);

/* Provide the current yaw in tenths of a degree for turn tracking. */
void Opponent_SetHeadingTenths(int heading);

/* Cancel the opponent sequence and return the actuators to a safe state. */
void Opponent_Cancel(void);

/* Return the number of completed opponent feeder cycles. */
unsigned char Opponent_ShotsCompleted(void);

/* Increase the completed opponent shot count after a finished feed cycle. */
void Opponent_RecordCompletedShot(void);

/* Numbered opponent obstacle bypass, independent of target scanning */
void Opponent_StartBypass(uint32_t now);

/* Start the second-side bypass retry following another bumper contact. */
void Opponent_StartBypassRetry(uint32_t now);

/* Resume the side-forward segment of the bypass sequence. */
void Opponent_ResumeBypassSide(uint32_t now);

/* Advance the timed bypass phases and report whether the sequence is complete. */
OpponentResult Opponent_BypassUpdate(uint32_t now);

/* Return the current bypass maneuver as a BypassPhase.
 * Forward and confirmation/retry-forward phases all report BYPASS_FORWARD
 * to keep Navigation independent of the internal confirmation subphases. */
BypassPhase Opponent_BypassNavigationPhase(void);

/* Cancel the active bypass and reset its phase tracking. */
void Opponent_BypassCancel(void);

/* Return which sides have recorded opponent evidence. */
OpponentStatus Opponent_GetStatus(void);

/* Return the readable name for the current opponent evidence status. */
const char *Opponent_StatusName(void);

/* Record beacon evidence from one physical bumper contact */
void Opponent_ContactBegin(int secondSide);

/* Accumulate a beacon observation for the current physical contact. */
void Opponent_ContactSample(void);

/* Finish the current bumper contact and update confirmed side evidence. */
void Opponent_ContactEnd(void);

/* Clear previously recorded first-side and second-side opponent evidence. */
void Opponent_ResetSides(void);

/* Return whether opponent evidence has been confirmed on both sides. */
int Opponent_SidesConfirmed(void);

/* Return whether opponent evidence currently qualifies for a shot. */
int Opponent_ShotClaim(void);

#endif
