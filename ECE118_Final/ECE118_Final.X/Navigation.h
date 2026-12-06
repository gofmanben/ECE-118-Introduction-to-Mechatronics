#ifndef NAVIGATION_H
#define NAVIGATION_H
#include <stdint.h>
#include "ES_Configure.h"
#include "ES_Events.h"

/* Front bumper reads LOW when pressed */
#define FRONT_BUMPER_LEFT  PORTW07_BIT    // Left bumper input
#define FRONT_BUMPER_RIGHT PORTW05_BIT    // Right bumper input
#define FRONT_BUMPER_L_TRIS PORTW07_TRIS  // Left bumper pin direction bit
#define FRONT_BUMPER_R_TRIS PORTW05_TRIS  // Right bumper pin direction bit

#define TICK_MS               10   // Navigation update period
#define BACK_AWAY_MS          50   // Short retreat before boundary pivot
#define FB_RETREAT_MS         200  // Give the robot time to clear FB before scanning
#define TURN_MIN_MS           130  // Minimum time to maintain right pivot
#define TURN_MAX_MS           300  // Maximum pivot time before recovery
#define TURN_CLEAR_SAMPLES    4    // Consecutive safe edge readings
#define SEARCH_SLOW_MS        500  // Slow search after boundary recovery
#define TURN_REENTRY_MS       250  // Avoid repeated backup just after turning
#define TAPE_LOSS_CONFIRM_MS  120  // Reject brief 000 gaps in tracking

/* 0=UNKNOWN, 1=next detected tape is BOUNDARY */
int Navigation_BoundaryKnown(void);

/* Global navigation states */
typedef enum {
    FIND_TAPE = 0,
    FOLLOW_TAPE,
    BOUNDARY_TURN,
    BOUNDARY_BACK_UP,
    OPP_BACK_UP,
    OPP_BYPASS_1,
    OPP_BYPASS_2,
    OPP_BYPASS_3,
    OPP_SEARCH,
    OPP_APPROACH,
    OPP_SHOT,
    TOWER_SHOT,
    DONE
} RobotState;

/* ES_Framework.c, ES_Initialize() calls this to save the service priority and queue ES_INIT. */
uint8_t InitNavigation(uint8_t priority);

/* ES_Timers.c, calls this to add timer events to the navigation queue. */
uint8_t PostNavigation(ES_Event event);

/* ES_Framework.c, ES_Run() calls this to handle one queued event. */
ES_Event RunNavigation(ES_Event event);

/* ES_CheckEvents.c, ES_CheckUserEvents() calls this to check for new events. */
uint8_t CheckNavigationEvents(void);

#endif
