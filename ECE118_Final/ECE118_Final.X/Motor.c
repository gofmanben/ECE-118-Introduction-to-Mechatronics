#include <xc.h>
#include <IO_Ports.h>
#include <pwm.h>
#include "Motor.h"
#include "Logger.h"

// Last commanded values are used for UART/simulator reporting, not feedback
static int trackedLeftPWM = 0, trackedRightPWM = 0; // Commanded duty cycles
static int trackedLeftForward = FORWARD, trackedRightForward = FORWARD; // Motor directions

/* Report last signed left command */
int Motor_GetSignedLeftPWM(void) {
    return trackedLeftForward == FORWARD ? trackedLeftPWM : -trackedLeftPWM;
}

/* Report last signed right command */
int Motor_GetSignedRightPWM(void) {
    return trackedRightForward == FORWARD ? trackedRightPWM : -trackedRightPWM;
}

/* Configure direction GPIO and PWM outputs */
void Motor_Init(void) {
    // Set all direction pins as outputs
    LEFT_IN1_TRIS = 0;
    LEFT_IN2_TRIS = 0;
    RIGHT_IN3_TRIS = 0;
    RIGHT_IN4_TRIS = 0;

    trackedLeftPWM = trackedRightPWM = 0;
    trackedLeftForward = trackedRightForward = FORWARD;
    // Initialize direction inputs
    LEFT_IN1_LAT = 0;
    LEFT_IN2_LAT = 0;
    RIGHT_IN3_LAT = 0;
    RIGHT_IN4_LAT = 0;

    // Initialize PWM for both motors
    PWM_Init();
    PWM_SetFrequency(1000);

    // Add PWM pins for left and right motors
    PWM_AddPins(LEFT_PWM | RIGHT_PWM);

    // Start with both motors stopped
    PWM_SetDutyCycle(LEFT_PWM, 0);
    PWM_SetDutyCycle(RIGHT_PWM, 0);
}

/* Set left H-bridge polarity */
void Motor_SetLeftDirection(unsigned char forward) {
    // 10 = forward, 01 = reverse
    trackedLeftForward = forward ? FORWARD : REVERSE;
    LEFT_IN1_LAT = forward;
    LEFT_IN2_LAT = !forward;
}

/* Set right H-bridge polarity */
void Motor_SetRightDirection(unsigned char forward) {
    // 10 = forward, 01 = reverse
    trackedRightForward = forward ? FORWARD : REVERSE;
    RIGHT_IN3_LAT = forward;
    RIGHT_IN4_LAT = !forward;
}

/* Set both wheel directions */
void Motor_Direction(unsigned char direction) {
    Motor_SetLeftDirection(direction);
    Motor_SetRightDirection(direction);
}

/* Set left motor speed */
void Motor_SetLeftSpeed(unsigned int speed) {
    // Correct the motor speeds
    if (speed > 0) {
        speed += ACCELERATE;
    }
    // Limit speed to 1000 PWM
    if (speed > MAX_PWM) {
        speed = MAX_PWM;
    }

    if (!Logger_MotorsEnabled()) speed = 0;
    trackedLeftPWM = speed;
    PWM_SetDutyCycle(LEFT_PWM, speed);
}

/* Set right motor speed */
void Motor_SetRightSpeed(unsigned int speed) {
    // Correct the motor speeds
    if (speed > 0) {
        speed += ACCELERATE;
    }
    // Limit speed to 1000 PWM
    if (speed > MAX_PWM) {
        speed = MAX_PWM;
    }

    if (!Logger_MotorsEnabled()) speed = 0;
    trackedRightPWM = speed;
    PWM_SetDutyCycle(RIGHT_PWM, speed);
}

/* Set both motors to the same speed */
void Motor_Speed(unsigned int speed) {
    Motor_SetLeftSpeed(speed);
    Motor_SetRightSpeed(speed);
}

/* Drive both wheels forward */
void Motor_Forward(unsigned int speed) {
    Motor_Direction(FORWARD);
    Motor_Speed(speed);
}

/* Drive both wheels in reverse */
void Motor_Reverse(unsigned int speed) {
    Motor_Direction(REVERSE);
    Motor_Speed(speed);
}

/* Pivot right using opposing wheel directions */
void Motor_TurnRight(unsigned int speed) {
    Motor_SetLeftDirection(FORWARD);
    Motor_SetRightDirection(REVERSE);
    Motor_Speed(speed);
}

/* Stop both motors */
void Motor_Stop(void) {
    trackedLeftPWM = trackedRightPWM = 0;
    PWM_SetDutyCycle(LEFT_PWM, 0); // Left motor off
    PWM_SetDutyCycle(RIGHT_PWM, 0); // Right motor off
}
