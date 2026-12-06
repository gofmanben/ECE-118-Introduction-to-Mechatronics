/* Initializes and reads the tape sensor inputs / */

#include <xc.h>
#include <IO_Ports.h>
#include "TapeSensor.h"
#include "ES_Configure.h"

/* Only enabled groups get input pin configuration and reads. */
char TapeSensor_Init(void) {
    if (ENABLE_FRONT_SENSORS) {
        FRONT_LEFT_TRIS = 1;
        FRONT_CENTER_TRIS = 1;
        FRONT_RIGHT_TRIS = 1;
    }
    if (ENABLE_BACK_SENSORS) {
        REAR_LEFT_TRIS = 1;
        REAR_CENTER_TRIS = 1;
        REAR_RIGHT_TRIS = 1;
    }
    if (ENABLE_TOP_SENSOR) TOP_TRIS = 1;
    return SUCCESS;
}

/* Read ONLY the tape sensors at the leading end of the robot. */
char TapeSensor_ReadDirection(int reverse, unsigned char tape[6]) {
    if (!tape) return ERROR;
    for (int i = 0; i < 6; ++i) tape[i] = 0;

    if (reverse) {
        if (!ENABLE_BACK_SENSORS) return ERROR;
        tape[3] = REAR_LEFT ? 1 : 0;
        tape[4] = REAR_CENTER ? 1 : 0;
        tape[5] = REAR_RIGHT ? 1 : 0;
    } else {
        if (!ENABLE_FRONT_SENSORS) return ERROR;
        tape[0] = FRONT_LEFT ? 1 : 0;
        tape[1] = FRONT_CENTER ? 1 : 0;
        tape[2] = FRONT_RIGHT ? 1 : 0;
    }
    return SUCCESS;
}

/* Read the separate TOP/banner input. */
unsigned char TapeSensor_CheckBanner(void) {
    return ENABLE_TOP_SENSOR ? (TOP ? 1 : 0) : 0;
}
