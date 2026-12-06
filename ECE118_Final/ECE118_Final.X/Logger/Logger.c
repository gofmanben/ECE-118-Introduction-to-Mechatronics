#ifdef __XC32

#include <xc.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "Logger.h"
#include "ES_Configure.h"

#define RUN_SWITCH_MASK (1u << RUN_SWITCH_PORTB_BIT)
#include "Motor.h"
#include "TapeSensor.h"

// UART message queue
static int head, tail; // Positions for reading and writing UART messages
static int runEnabled; // Indicates whether the Kill Switch is ON
static int onCandidate; // Tracks possible Kill Switch changes
static int lastState = -1; // Last logged robot state
static int lastDir = -1; // Last logged robot direction
static uint32_t lastLog; // Time of the last UART log
static uint32_t onCandidateSince; // Time when each switch change was first detected
static char queue[LOG_BUFFER]; // Buffer for outgoing UART messages

/* Queue a UART reply even when the kill switch is OFF */
void Logger_RawReply(const char *message) {
    int i, n, used;

    if (!message) return;

    n = strlen(message);
    used = (head + LOG_BUFFER - tail) % LOG_BUFFER;

    // Drop the message if there is not enough space
    if (n > LOG_BUFFER - used - 1) return;

    for (i = 0; i < n; ++i) {
        queue[head] = message[i];
        head = (head + 1) % LOG_BUFFER;
    }
}

/* Print the firmware compilation date and time over UART */
static void Logger_PrintBuild(void) {
    Logger_RawReply(FW_BUILD_BANNER);
}

/* Send a message over UART when the robot run switch is enabled. */
void Logger_Send(const char *msg) {
    if (!msg || !runEnabled) return;
    Logger_RawReply(msg);
}

/* Initialize UART logging and Kill Switch tracking. */
void Logger_Init(void) {
    // Configure V06 as a digital input after ADC initialization
    AD1PCFGSET = RUN_SWITCH_MASK;
    TRISBSET = RUN_SWITCH_MASK;
    head = tail = 0;

    lastState = lastDir = -1;
    lastLog = 0;

    runEnabled = onCandidate = 0;
    onCandidateSince = 0;

    // Enable UART1 receive pin
    TRISFSET = (1 << 2);
    U1STASET = (1 << 12);

    if (U1STAbits.OERR) U1STAbits.OERR = 0;

    Logger_PrintBuild();
    Logger_RawReply((PORTB & RUN_SWITCH_MASK) ?
            "[RUN] BOOT V06=1\r\n" : "[RUN] BOOT V06=0\r\n");
}

/* Send pending UART messages. */
void Logger_Service(uint32_t now) {
    (void) now; // UART flushing does not require a timestamp
    Logger_Flush();
}

/* Check the Kill Switch with a short delay to avoid false changes */
unsigned char Logger_RunEnabled(uint32_t now) {
    const int switchOn = (PORTB & RUN_SWITCH_MASK) == RUN_SWITCH_MASK;

    // A low run input stops the motors on this tick
    if (!switchOn) {
        onCandidate = 0;
        if (runEnabled) {
            runEnabled = 0;
            Motor_Stop();
            head = tail = 0;
            Logger_RawReply("[RUN] OFF V06=0\r\n");
        }
        return 0;
    }

    if (!runEnabled) {
        // Robot is stopped, check whether the switch turned ON
        if (!onCandidate) {
            onCandidate = 1;
            onCandidateSince = now;

        } else if (now - onCandidateSince >= KILL_ON_CONFIRM_MS) {

            runEnabled = 1;

            onCandidate = 0;
            head = tail = 0;

            // Reset state tracking for the new run
            lastState = lastDir = -1;
            lastLog = now;

            Logger_RawReply("[RUN] ON V06=1\r\n");

            Logger_Send(
                    "ROBOT: time, state, dir, tape(FL,FM,FR|RL,RM,RR), FB, TOP, PWM_L, PWM_R\r\n");
        }

    }

    return runEnabled;
}

/* Return whether the robot motors are allowed to run */
unsigned char Logger_MotorsEnabled(void) {
    return runEnabled;
}

/* Convert a robot state into a readable name */
static const char *Logger_StateName(RobotState state) {
    static const char *const names[] = {
        "FIND_TAPE",
        "FOLLOW_TAPE",
        "BOUNDARY_TURN",
        "BOUNDARY_BACK_UP",
        "OPP_BACK_UP",
        "OPP_BYPASS_1",
        "OPP_BYPASS_2",
        "OPP_BYPASS_3",
        "OPP_SEARCH",
        "OPP_APPROACH",
        "OPP_SHOT",
        "TOWER_SHOT",
        "DONE"
    };

    int index = state;

    if (index < 0 || index >= sizeof (names) / sizeof (names[0]))
        return "UNKNOWN";

    return names[index];
}

/* Send queued UART messages. */
void Logger_Flush(void) {
    int left = LOG_BUDGET;

    if (!U1MODEbits.ON || !U1STAbits.UTXEN) return;

    // Send live UART messages first
    while (left && head != tail && !U1STAbits.UTXBF) {
        U1TXREG = queue[tail];
        tail = (tail + 1) % LOG_BUFFER;
        left--;
    }
}

/* Log the current robot state and sensor values over UART. */
void Logger_Update(uint32_t now, RobotState state, unsigned char reverse,
        unsigned char fb, const unsigned char tape[6]) {
    char uartLine[160];
    int uartLen, changed, dirChanged;

    if (!runEnabled) return;

    // Detect changes in robot state or direction
    changed = (state != lastState);
    dirChanged = (reverse != lastDir);

    // Log changes immediately, or print a periodic UART update
    if (changed || dirChanged || now - lastLog >= LOG_PERIOD) {

        // Format the periodic or state-change UART message
        uartLen = snprintf(uartLine, sizeof (uartLine),
                "t=%lu STATE=%s DIR=%c TAPE=%u%u%u|%u%u%u FB=%u TOP=%u PWM=%+d/%+d\r\n",
                (unsigned long) now,
                Logger_StateName(state),
                reverse ? 'R' : 'F',
                tape[0], tape[1], tape[2],
                tape[3], tape[4], tape[5],
                fb,
                TapeSensor_CheckBanner(),
                Motor_GetSignedLeftPWM(),
                Motor_GetSignedRightPWM());

        // Send the regular message to live UART
        if (uartLen > 0 && uartLen < sizeof (uartLine))
            Logger_RawReply(uartLine);

        // Remember the last logged state and time
        lastState = state;
        lastDir = reverse;
        lastLog = now;
    }

    Logger_Flush();
}

#endif
