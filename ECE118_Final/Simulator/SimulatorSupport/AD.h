#ifndef SIM_AD_H
#define SIM_AD_H
#include <stdint.h>
#define AD_PORTV4 0x0002u
unsigned int AD_Init(void);
unsigned int AD_AddPins(unsigned int mask);
unsigned int AD_ActivePins(void);
unsigned int AD_IsNewDataReady(void);
unsigned int AD_ReadADPin(unsigned int pin);
#endif
