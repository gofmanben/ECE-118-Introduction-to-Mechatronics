#include "Servo.h"

static ServoPhase phase = SERVO_IDLE; // Current nonblocking servo sequence stage
static uint32_t feederOpenMs; // Requested feeder-open pulse duration
static uint32_t bridgeHoldMs; // Requested bridge gate hold duration
static uint32_t phaseSince; // Start time of the current phase

/* Register both servo pins and put the gates in their starting positions */ 
void Servo_Init(void) { 
    RC_Init();
    RC_AddPins(BRIDGE_SERVO_PIN | FEEDER_SERVO_PIN);
    Servo_CancelShot();
}

/* Lower the bridge and start the delay before opening the feeder */
static void StartShot(uint32_t now, uint32_t openMs, uint32_t holdMs) {
    feederOpenMs = openMs;
    bridgeHoldMs = holdMs;
    RC_SetPulseTime(BRIDGE_SERVO_PIN, BRIDGE_OPEN_US);
    phase = SERVO_BRIDGE_OPENING;
    phaseSince = now;
}

/* Start the feeder timing for a tower shot */
void Servo_StartShot(uint32_t now) {
    StartShot(now, BACK_OPEN_MS, BRIDGE_AFTER_FEED_MS);
}

/* Start the feeder timing for an opponent shot */
void Servo_StartOpponentShot(uint32_t now) {
    StartShot(now, OPP_FEEDER_OPEN_MS, OPP_BRIDGE_HOLD_MS);
}

/* Advance the shot on each timer tick and return 1 after the bridge's closing delay */
int Servo_UpdateShot(uint32_t now) {
    uint32_t elapsed = now - phaseSince;

    switch (phase) {
        case SERVO_BRIDGE_OPENING:
            if (elapsed < BETWEEN_GATES_MS) return 0;

            RC_SetPulseTime(FEEDER_SERVO_PIN, BACK_OPEN_US);
            phase = SERVO_FEEDING;
            break;

        case SERVO_FEEDING:
            if (elapsed < feederOpenMs) return 0;

            // Close the feeder while the bridge stays down
            RC_SetPulseTime(FEEDER_SERVO_PIN, BACK_CLOSED_US);
            phase = SERVO_BRIDGE_HOLD;
            break;

        case SERVO_BRIDGE_HOLD:
            if (elapsed < bridgeHoldMs) return 0;

            RC_SetPulseTime(BRIDGE_SERVO_PIN, BRIDGE_CLOSED_US);
            phase = SERVO_CLOSING;
            break;

        case SERVO_CLOSING:
            if (elapsed < BETWEEN_GATES_MS) return 0;

            phase = SERVO_IDLE;
            return 1;

        case SERVO_IDLE:
            return 0;
    }

    // Start the timer for the phase just entered
    phaseSince = now;
    return 0;
}

/* End the shot immediately, close the feeder, and raise the bridge */
void Servo_CancelShot(void) {
    RC_SetPulseTime(FEEDER_SERVO_PIN, BACK_CLOSED_US);
    RC_SetPulseTime(BRIDGE_SERVO_PIN, BRIDGE_CLOSED_US);
    phase = SERVO_IDLE;
}
/* Finish an opponent shot by closing the feeder and bridge. */
void Servo_StopOpponentShot(void) {
    Servo_CancelShot();
}
