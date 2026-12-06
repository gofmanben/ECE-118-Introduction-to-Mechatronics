#ifndef TOWER_H
#define TOWER_H
#include <stdint.h>

#define TOWER_TARGET_COUNT 2      // Two distinct banner targets.
#define BANNER_CONFIRM_SAMPLES 3  // Reject short TOP glitches.
#define BANNER_CLEAR_MS 600       // A new banner requires clear TOP.
#define TOWER_REARM_MS 3000       // Minimum spacing between tower shots.

typedef enum {
    TOWER_BANNER_NONE,
    TOWER_BANNER_PENDING,
    TOWER_BANNER_CONFIRMED
} TowerBannerResult;

/* Reset banner tracking and shot count for a new match. */
void Tower_Init(void);

/* Track TOP and report whether a new banner is pending or confirmed. */
TowerBannerResult Tower_Detect(uint32_t now, int banner, int eligible);

/* Stop the robot and start a tower shot. */
void Tower_StartShot(uint32_t now);

/* Return 1 when the current tower feed cycle has completed. */
int Tower_Update(uint32_t now);

/* Read how many tower feed cycles have completed. */
int Tower_ShotsCompleted(void);

/* Cancel the shot and close both gates. */
void Tower_Cancel(void);

#endif
