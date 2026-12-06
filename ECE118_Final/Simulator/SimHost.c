#include <stddef.h>
#include <stdio.h>
#include <string.h>
/* CoppeliaSim bridge for the SAME Navigation.c and TapeSensor.c as the PIC32.
 * This adapter supplies virtual pins, motors, timer and UART no-ops.
 * It contains no steering or boundary decisions.
 */
#include <stdint.h>
#include "Navigation.h"
#include "ES_Configure.h"
#include "Motor.h"
#include "TapeSensor.h"
#include "Logger.h"
#include "Opponent.h"
#include "Tower.h"
#include "Servo.h"
#include "AD.h"
#include "ES_Framework.h"
#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT __attribute__((visibility("default")))
#endif

unsigned char sim_tape_pins[7] = {0};
unsigned char sim_tape_tris[7] = {0};
unsigned char sim_bumper_input = 1;
unsigned char sim_bumper_left_tris = 1;
unsigned char sim_bumper_right_tris = 1;
unsigned char sim_rear_bumper_input = 1;
unsigned char sim_rear_bumper_tris = 1;
unsigned char sim_beacon_detected = 0;
unsigned char sim_opponent_tris = 1;
static uint16_t sim_beacon_raw = 550; // 1774 mV: ABSENT by default
static unsigned int sim_adc_pins;
EXPORT void SimHost_SetBeaconRaw(int raw) {
    if (raw >= 0 && raw <= 1023) sim_beacon_raw = (uint16_t)raw;
}
unsigned int AD_Init(void) { return 1; }
unsigned int AD_AddPins(unsigned int mask) { sim_adc_pins |= mask; return 1; }
unsigned int AD_ActivePins(void) { return sim_adc_pins; }
unsigned int AD_IsNewDataReady(void) { return 1; }
unsigned int AD_ReadADPin(unsigned int pin) { return pin == AD_PORTV4 ? sim_beacon_raw : 0xffffu; }
static int pwm_left, pwm_right;
static int dir_left = FORWARD, dir_right = FORWARD;
static uint32_t sim_clock_ms, next_nav_timer_ms;
static int timer_active;
static RobotState displayed_state = FIND_TAPE;
static int displayed_reverse = 0;
#define STEP_QUEUE_SIZE 32
static unsigned char step_queue[STEP_QUEUE_SIZE];
static unsigned int step_read, step_write;
EXPORT int SimHost_PopStep(void) {
    if (step_read == step_write) return 0;
    return step_queue[(step_read++) % STEP_QUEUE_SIZE];
}

/* Match Motor.h's hardware API; values are commanded PWM, not encoder RPM. */
/* Reset simulated motor PWM and directions. */
void Motor_Init(void) { pwm_left = pwm_right = 0; dir_left = dir_right = FORWARD; }
/* Set simulated left motor direction. */
void Motor_SetLeftDirection(unsigned char forward) { dir_left = forward ? FORWARD : REVERSE; }
/* Set simulated right motor direction. */
void Motor_SetRightDirection(unsigned char forward) { dir_right = forward ? FORWARD : REVERSE; }
/* Match the PIC32 Motor.c duty-cycle adjustment exactly: zero stays stopped. */
/* Apply the same acceleration offset and PWM limit as the PIC32. */
static int SimMotor_AdjustPWM(unsigned int speed) {
    if (speed > 0) {
        speed += ACCELERATE;
    }
    if (speed > 1000) {
        speed = 1000;
    }
    return (int)speed;
}
/* Set simulated left PWM after acceleration adjustment. */
void Motor_SetLeftSpeed(unsigned int speed) { pwm_left = SimMotor_AdjustPWM(speed); }
/* Set simulated right PWM after acceleration adjustment. */
void Motor_SetRightSpeed(unsigned int speed) { pwm_right = SimMotor_AdjustPWM(speed); }
/* Zero both simulated motor PWM values. */
void Motor_Stop(void) { pwm_left = pwm_right = 0; }
/* Read signed simulated left PWM. */
int Motor_GetSignedLeftPWM(void) { return dir_left == FORWARD ? pwm_left : -pwm_left; }
/* Read signed simulated right PWM. */
int Motor_GetSignedRightPWM(void) { return dir_right == FORWARD ? pwm_right : -pwm_right; }
/* Set both simulated motor directions. */
void Motor_Direction(unsigned char forward) { Motor_SetLeftDirection(forward); Motor_SetRightDirection(forward); }
/* Set both simulated motor speeds. */
void Motor_Speed(unsigned int speed) { Motor_SetLeftSpeed(speed); Motor_SetRightSpeed(speed); }
/* Drive both simulated motors forward. */
void Motor_Forward(unsigned int speed) { Motor_Direction(FORWARD); Motor_Speed(speed); }
/* Drive both simulated motors backward. */
void Motor_Reverse(unsigned int speed) { Motor_Direction(REVERSE); Motor_Speed(speed); }
/* Command a rightward simulated pivot. */
void Motor_TurnRight(unsigned int speed) { Motor_SetLeftDirection(FORWARD); Motor_SetRightDirection(REVERSE); Motor_Speed(speed); }

/* Simulator-only nonblocking timing for the two servo shot phases. */
static int sim_servo_phase;
static uint32_t sim_servo_since;
// The two shot types use different feeder and bridge timings.
static uint32_t sim_feeder_ms = BACK_OPEN_MS;
static uint32_t sim_bridge_ms = BRIDGE_AFTER_FEED_MS;
void Servo_Init(void) { sim_servo_phase = 0; sim_servo_since = 0; }
void Servo_StartShot(uint32_t now) {
    sim_feeder_ms = BACK_OPEN_MS;
    sim_bridge_ms = BRIDGE_AFTER_FEED_MS;
    sim_servo_phase = 1;
    sim_servo_since = now;
}
// Mirror the hardware opponent-shot API without linking RC_Servo.c.
void Servo_StartOpponentShot(uint32_t now) {
    sim_feeder_ms = OPP_FEEDER_OPEN_MS;
    sim_bridge_ms = OPP_BRIDGE_HOLD_MS;
    sim_servo_phase = 1;
    sim_servo_since = now;
}
int Servo_UpdateShot(uint32_t now) {
    uint32_t elapsed = now - sim_servo_since;
    switch (sim_servo_phase) {
        case 1:
            if (elapsed >= BETWEEN_GATES_MS) { sim_servo_phase = 2; sim_servo_since = now; }
            break;
        case 2:
            if (elapsed >= sim_feeder_ms) { sim_servo_phase = 3; sim_servo_since = now; }
            break;
        case 3:
            if (elapsed >= sim_bridge_ms) { sim_servo_phase = 4; sim_servo_since = now; }
            break;
        case 4:
            if (elapsed >= BETWEEN_GATES_MS) { sim_servo_phase = 0; return 1; }
            break;
        default: break;
    }
    return 0;
}
void Servo_CancelShot(void) { sim_servo_phase = 0; }
/* Stop the simulated opponent shot using the same reset as the hardware API. */
void Servo_StopOpponentShot(void) { Servo_CancelShot(); }

/* The hardware logger is not linked into the DLL. bridge.py prints telemetry. */
/* Initialize state displayed by simulator logging. */
void Logger_Init(void) { displayed_state = FIND_TAPE; displayed_reverse = 0; step_read = step_write = 0; }
/* No physical KILL SWITCH in CoppeliaSim. */
/* Allow navigation to run in simulation. */
unsigned char Logger_RunEnabled(uint32_t now) { (void)now; return 1; }
/* Show only branch diagnostics from the simulated UART stream. */
void Logger_Send(const char *message) {
    if (message && strncmp(message, "STEP ", 5) == 0) {
        int number = 0, consumed = 0;
        if (sscanf(message, "STEP %d%n", &number, &consumed) == 1 && number >= 1 && number <= 12) {
            if (step_write - step_read < STEP_QUEUE_SIZE)
                step_queue[(step_write++) % STEP_QUEUE_SIZE] = (unsigned char)number;
            printf("\033[5;97mSTEP %d\033[0m%s", number, message + consumed);
        } else fputs(message, stdout);
        fflush(stdout);
    } else if (message &&
               (strncmp(message, "BRANCH ", 7) == 0 ||
                strncmp(message, "BEACON ", 7) == 0 ||
                strncmp(message, "OPPONENT CONFIRMED:", 19) == 0 ||
                strncmp(message, "OPPONENT SHOT", 13) == 0 ||
                strncmp(message, "OPPONENT ALIGN", 14) == 0)) {
        fputs(message, stdout);
        fflush(stdout);
    }
}
// Match the UART-only logger API used by Navigation.c on startup.
void Logger_RawReply(const char *message) {
    if (message) { fputs(message, stdout); fflush(stdout); }
}
/* Complete the simulated logger flush. */
void Logger_Flush(void) {}
void Logger_Service(uint32_t now) { (void)now; }
/* Update the state and direction visible to Python. */
void Logger_Update(uint32_t now, RobotState state, unsigned char reverse,
                   unsigned char fb, const unsigned char tape[6]) {
    (void)now; (void)fb; (void)tape;
    displayed_state = state; displayed_reverse = reverse;
}

/* Simulator time drives the existing 10-ms ES navigation service. */
/* Return simulated clock time in milliseconds. */
uint32_t ES_Timer_GetTime(void) { return sim_clock_ms; }
/* Schedule the next simulated navigation tick. */
void ES_Timer_InitTimer(uint8_t slot, uint32_t duration) {
    if (slot == NAV_TIMER) { next_nav_timer_ms = sim_clock_ms + duration; timer_active = 1; }
}
/* Deliver framework events directly to navigation. */
uint8_t ES_PostToService(uint8_t priority, ES_Event event) {
    (void)priority; (void)RunNavigation(event); return 1;
}


/* Initialize simulator inputs, motors, and navigation. */
EXPORT void SimHost_Init(void) {
    sim_bumper_input = 1;
    sim_beacon_detected = 0;
    sim_beacon_raw = 550;
    sim_adc_pins = 0;
    sim_clock_ms = next_nav_timer_ms = 0;
    timer_active = 0;
    for (int i = 0; i < 7; ++i) sim_tape_pins[i] = 0;
    sim_tape_pins[6] = 1; /* TOP idle, active-low banner input. */
    Motor_Init();
    TapeSensor_Init();
    (void)RunNavigation((ES_Event){ES_INIT, 0});
}
/* Provide simulated tape and TOP sensor readings. */
EXPORT void SimHost_SetSensors(unsigned char fl, unsigned char fm,
    unsigned char fr, unsigned char rl, unsigned char rm, unsigned char rr,
    unsigned char top) {
    const unsigned char bits[7] = {fl,fm,fr,rl,rm,rr,top};
    for (int i = 0; i < 7; ++i) sim_tape_pins[i] = bits[i] ? 1 : 0;
}
/* Pass measured yaw to opponent scanning. */
EXPORT void SimHost_SetHeadingTenths(int yawTenths) {
    Opponent_SetHeadingTenths(yawTenths);
}
/* Set simulated forward-beam detection. */
EXPORT void SimHost_SetBeaconDetected(unsigned char detected) {
    sim_beacon_detected = detected ? 1 : 0;
    sim_beacon_raw = detected ? 610 : 550; /* 1968 mV vs 1774 mV */
}
/* Transfer the CoppeliaSim Forward proximity ray's object-identity result. */
EXPORT void SimHost_SetForwardRayBeaconHit(unsigned char hit) {
    Opponent_SetForwardRayBeaconHit(hit);
}
/* Return completed simulated opponent shots. */
EXPORT unsigned char SimHost_GetShotsCompleted(void) { return Opponent_ShotsCompleted(); }
/* Convert bumper pressed state to active-low input. */
EXPORT void SimHost_SetBumperPressed(unsigned char pressed) {
    sim_bumper_input = pressed ? 0 : 1; /* Physical FB is active-low. */
}
/* Advance simulation time and dispatch timer ticks. */
EXPORT void SimHost_Step(double seconds) {
    if (seconds < 0) return;
    uint32_t target = (seconds * 1000.0 + 0.5);
    if (target < sim_clock_ms) return;
    int budget = 1000;
    while (timer_active && target >= next_nav_timer_ms && budget-- > 0) {
        sim_clock_ms = next_nav_timer_ms;
        timer_active = 0;
        (void)RunNavigation((ES_Event){ES_TIMEOUT, NAV_TIMER});
    }
    sim_clock_ms = target;
}
/* Return signed PWM values to the simulator. */
EXPORT void SimHost_GetMotors(int *left, int *right) {
    if (left) *left = Motor_GetSignedLeftPWM();
    if (right) *right = Motor_GetSignedRightPWM();
}
/* Return current navigation state as text. */
EXPORT const char *SimHost_GetStateName(void) {
    static const char *const names[] = {
        "FIND_TAPE", "FOLLOW_TAPE", "BOUNDARY_TURN", "BOUNDARY_BACK_UP",
        "OPP_BACK_UP", "OPP_BYPASS_1", "OPP_BYPASS_2", "OPP_BYPASS_3",
        "OPP_SEARCH", "OPP_APPROACH", "OPP_SHOT", "TOWER_SHOT", "DONE"
    };
    return (size_t)displayed_state < sizeof(names)/sizeof(names[0])
        ? names[displayed_state] : "UNKNOWN";
}
/* Return the navigation direction flag. */
EXPORT unsigned char SimHost_IsDrivingInReverse(void) { return displayed_reverse; }

/* Expose the navigation boundary marker for simulator status lines */
EXPORT unsigned char SimHost_BoundaryKnown(void) { return (unsigned char) Navigation_BoundaryKnown(); }

/* Read completed tower feed cycles for CoppeliaSim telemetry. */
/* Return completed tower shots. */
EXPORT int SimHost_GetTowerShotsCompleted(void) { return Tower_ShotsCompleted(); }


EXPORT int SimHost_OpponentStatus(void) { return (int)Opponent_GetStatus(); }
