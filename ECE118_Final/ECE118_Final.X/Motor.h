/*
 * Controls both drive motors through the L298 H-bridge,
 * allowing each motor to run at its own speed and direction.
 *
 * Uno32 -> L298
 * Left motor:
 * Z06 -> ENA
 * Z11 -> IN1
 * Z09 -> IN2
 *
 * Right motor:
 * Y04 -> ENB
 * Z07 -> IN3
 * Z05 -> IN4
 *
 * Connect all grounds together.
 */

#ifndef MOTOR_H
#define MOTOR_H

// Left motor pins
#define LEFT_PWM       PWM_PORTZ06
#define LEFT_IN1_TRIS  PORTZ11_TRIS
#define LEFT_IN1_LAT   PORTZ11_LAT
#define LEFT_IN2_TRIS  PORTZ09_TRIS
#define LEFT_IN2_LAT   PORTZ09_LAT

// Right motor pins
#define RIGHT_PWM      PWM_PORTY04
#define RIGHT_IN3_TRIS PORTZ07_TRIS
#define RIGHT_IN3_LAT  PORTZ07_LAT
#define RIGHT_IN4_TRIS PORTZ05_TRIS
#define RIGHT_IN4_LAT  PORTZ05_LAT

// Driving speeds (0 to 1000 PWM)
#define FAST_PWM       800 // 80%: initial tape search
#define NORMAL_PWM     600 // 60%: tracking and boundary pivot
#define SLOW_PWM       500 // 50%: corrections and short backup
#define ACCELERATE     200 // Adjust motor speeds

#define FORWARD 1 // Clockwise rotation
#define REVERSE 0 // Counterclockwise rotation

/* Return signed left motor PWM for simulator and logging. */
int Motor_GetSignedLeftPWM(void);

/* Return signed right motor PWM for simulator and logging. */
int Motor_GetSignedRightPWM(void);

/* Initialize motor PWM and direction outputs. */
void Motor_Init(void);

/* Set the left motor direction. */
void Motor_SetLeftDirection(unsigned char forward);

/* Set the right motor direction. */
void Motor_SetRightDirection(unsigned char forward);

/* Set left motor speed. */
void Motor_SetLeftSpeed(unsigned int speed);

/* Set right motor speed. */
void Motor_SetRightSpeed(unsigned int speed);

/* Set both motor directions. */
void Motor_Direction(unsigned char direction);

/* Set both motor speeds. */
void Motor_Speed(unsigned int speed);

/* Drive both motors forward. */
void Motor_Forward(unsigned int speed);

/* Drive both motors backward. */
void Motor_Reverse(unsigned int speed);

/* Pivot right in place. */
void Motor_TurnRight(unsigned int speed);

/* Stop both motors. */
void Motor_Stop(void);

#endif
