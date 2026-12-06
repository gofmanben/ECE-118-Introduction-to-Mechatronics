#ifndef LOGGER_H
#define LOGGER_H

#include <stdint.h>
#include "Navigation.h"

/* Handles real-time UART logging and Kill Switch detection.
 * UART = Universal Asynchronous Receiver/Transmitter. */
#define LOG_BUFFER 512           // UART message buffer size
#define LOG_BUDGET 32            // Maximum bytes sent per UART update
#define LOG_PERIOD 500           // UART logging interval (500 ms)

#define KILL_ON_CONFIRM_MS 100   // Time to confirm Kill Switch ON
#define OFF_CONFIRM_MS 500       // Time to confirm Kill Switch OFF
#define CMD_SIZE 24              // Maximum UART command buffer size

// Print the firmware compilation date and time.
#define FW_BUILD_BANNER "[FIRMWARE BUILD] " __DATE__ " " __TIME__ " (compile time)\r\n"

/* Initialize the UART logger. */
void Logger_Init(void);

/* Send a message to the UART logger. */
void Logger_Send(const char *message);

/* Log robot state, direction, bumper, and tape sensors. */
void Logger_Update(uint32_t now, RobotState state, unsigned char reverse,
        unsigned char fb, const unsigned char tape[6]);

/* Send queued UART messages. */
void Logger_Service(uint32_t now);

/* Send pending UART messages. */
void Logger_Flush(void);

/* Check whether the Kill Switch allows the robot to run. */
unsigned char Logger_RunEnabled(uint32_t now);

/* Check whether the motors are allowed to run. */
unsigned char Logger_MotorsEnabled(void);

/* Send UART messages even when the Kill Switch is OFF. */
void Logger_RawReply(const char *message);

#endif
