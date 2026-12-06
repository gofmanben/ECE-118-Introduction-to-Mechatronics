/* TOP banner tracking and one nonblocking feed cycle per tower. */
#include "Tower.h"
#include "Motor.h"
#include "Servo.h"

static int shots;            // Completed tower feed cycles: 0..2.
static int armed;            // A new distinct banner may trigger.
static int bannerSamples;    // Consecutive safe TOP detections.
static int clearTracking;    // Tracks continuous absence of a banner.
static int shotActive;       // A tower shot is in progress
static uint32_t clearSince;  // Time when banner became absent.
static uint32_t lastShotAt;  // Completion time of previous tower shot.

/* Clear counters on a fresh ON/INIT. */
void Tower_Init(void) {
    shotActive = 0;
    shots = 0;
    armed = 1;
    bannerSamples = 0;
    clearTracking = 0;
    clearSince = 0;
    lastShotAt = 0;
}

/* Cancel the tower shot and close both gates */
void Tower_Cancel(void) {
    Servo_CancelShot();
    shotActive = 0;
    bannerSamples = 0;
}

/* Validate a separate banner without repeatedly firing at one detection. */
TowerBannerResult Tower_Detect(uint32_t now, int banner, int eligible) {
    if (!banner) {
        if (!clearTracking) {
            clearTracking = 1;
            clearSince = now;
        }
        if (!armed && !shotActive &&
                (now - clearSince) >= BANNER_CLEAR_MS &&
                (now - lastShotAt) >= TOWER_REARM_MS) {
            armed = 1;
        }
        bannerSamples = 0;
        return TOWER_BANNER_NONE;
    }
    clearTracking = 0;
    if (!armed || !eligible || shots >= TOWER_TARGET_COUNT || shotActive) {
        bannerSamples = 0;
        return TOWER_BANNER_NONE;
    }
    if (bannerSamples < BANNER_CONFIRM_SAMPLES) ++bannerSamples;
    return bannerSamples >= BANNER_CONFIRM_SAMPLES ?
            TOWER_BANNER_CONFIRMED : TOWER_BANNER_PENDING;
}

/* Stop before firing; reserve this banner until it clears. */
void Tower_StartShot(uint32_t now) {
    if (!armed || shotActive || shots >= TOWER_TARGET_COUNT) return;
    Motor_Stop();
    Servo_StartShot(now);
    shotActive = 1;
    bannerSamples = 0;
    armed = 0;
}

/* Hold the robot still until both gates close and settle */
int Tower_Update(uint32_t now) {
    if (!shotActive) return 0;
    Motor_Stop();
    if (!Servo_UpdateShot(now)) return 0;
    ++shots;
    shotActive = 0;
    lastShotAt = now;
    clearTracking = 0; // Require a fresh 600-ms clear period after the shot
    clearSince = 0;
    return 1;
}

/* Two completed cycles satisfy the tower part of the win condition. */
int Tower_ShotsCompleted(void) {
    return shots;
}
