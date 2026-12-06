#include <BOARD.h>
#include <AD.h>
#include "Motor.h"
#include "TapeSensor.h"
#include "Opponent.h"
#include "ES_Configure.h"
#include "ES_Framework.h"

/* Initialize the board, then run the timer-based navigation service. */
int main(void) {
    BOARD_Init(); /* Initializes the existing USB UART. */
    AD_Init();
    Motor_Init();
    TapeSensor_Init();
    Motor_Stop();

    /* Enter event loop only if the framework starts successfully. */
    if (ES_Initialize() == Success) ES_Run();
    Motor_Stop();

    return 1;
}
