#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>
#include "RC_Servo.h"

#define BRIDGE_SERVO_PIN RC_PORTY06  // Drawbridge
#define FEEDER_SERVO_PIN RC_PORTX03  // Ball feeder

// Calibrated pulse widths in microseconds
#define BACK_CLOSED_US   1200  // Feeder closed
#define BACK_OPEN_US     1800  // Feeder open
#define BRIDGE_CLOSED_US 1000  // Bridge raised
#define BRIDGE_OPEN_US   2000  // Bridge lowered

// Servo timing in milliseconds
#define BETWEEN_GATES_MS      300  // Wait after lowering or raising the bridge
#define BACK_OPEN_MS         2000  // Time the feeder stays open
#define BRIDGE_AFTER_FEED_MS 5000  // Time the bridge stays down after the feeder closes

#define OPP_FEEDER_OPEN_MS     700  // Time the feeder stays open for an opponent shot
#define OPP_BRIDGE_HOLD_MS     500  // Time the bridge stays down after the feeder closes

// Phases of one ball-release cycle
typedef enum {
    SERVO_IDLE,
    SERVO_BRIDGE_OPENING,
    SERVO_FEEDING,
    SERVO_BRIDGE_HOLD,
    SERVO_CLOSING
} ServoPhase;

/* Initialize both servos with the feeder closed and the bridge raised. */
void Servo_Init(void);

/* Lower the bridge to start a shot. */
void Servo_StartShot(uint32_t now);

/* Start the shorter opponent-specific servo feeder sequence. */
void Servo_StartOpponentShot(uint32_t now);

/* Advance the shot and return 1 after the bridge's closing delay. */
int Servo_UpdateShot(uint32_t now);

/* Stop a completed opponent shot and leave both servos in safe positions. */
void Servo_StopOpponentShot(void);

/* Cancel any active shot, close the feeder, and raise the bridge. */
void Servo_CancelShot(void);

#endif