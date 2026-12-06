/*
 * Defines the 7 tape sensor inputs and functions.
 */

#ifndef TAPE_SENSOR_H
#define TAPE_SENSOR_H

#include <BOARD.h>
#include <IO_Ports.h>

#define FRONT_LEFT        PORTW08_BIT  // FL input.
#define FRONT_LEFT_TRIS   PORTW08_TRIS // FL direction.
#define FRONT_CENTER      PORTW06_BIT  // FM input.
#define FRONT_CENTER_TRIS PORTW06_TRIS // FM direction.
#define FRONT_RIGHT       PORTW04_BIT  // FR input.
#define FRONT_RIGHT_TRIS  PORTW04_TRIS // FR direction.
#define REAR_LEFT         PORTY12_BIT  // RL input.
#define REAR_LEFT_TRIS    PORTY12_TRIS // RL direction.
#define REAR_CENTER       PORTY11_BIT  // RM input.
#define REAR_CENTER_TRIS  PORTY11_TRIS // RM direction.
#define REAR_RIGHT        PORTY10_BIT  // RR input.
#define REAR_RIGHT_TRIS   PORTY10_TRIS // RR direction.
#define TOP               PORTY03_BIT  // Banner input.
#define TOP_TRIS          PORTY03_TRIS // Banner direction.

/* Configure the tape and TOP sensor inputs. */
char TapeSensor_Init(void);

/* Reads exactly one three-sensor group selected by direction.
 * Forward: FL/FM/FR; reverse: RL/RM/RR. Inactive readings stay zero.
 */
char TapeSensor_ReadDirection(int reverse, unsigned char tape[6]);

/* Read the TOP tower-detection input if enabled. */
unsigned char TapeSensor_CheckBanner(void);

#endif