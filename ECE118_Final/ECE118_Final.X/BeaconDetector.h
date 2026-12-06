#ifndef BEACON_DETECTOR_H
#define BEACON_DETECTOR_H
#include <stdint.h>

#define BEACON_ADC_PIN AD_PORTV4 // Analog input pin used to read the opponent beacon signal (V4)

/* Analog peak-detector output on Uno32 V4 (RB3/AN3), NOT digital W3 */
#define BEACON_ON_MV                1910 // Voltage required to begin confirming beacon presence
#define BEACON_OFF_MV               1895 // Voltage below which an existing detection can be cleared
#define BEACON_CONFIRM_MS            100 // Continuous qualifying time required to change detection state
#define BEACON_ADC_REFERENCE_MV     3300 // ADC reference voltage used when converting samples to millivolts
#define BEACON_SAMPLE_MS             10  // Expected interval between V4 ADC samples
#define BEACON_ADC_TIMEOUT_MS       500  // Maximum wait for fresh ADC data before reporting a fault
#define BEACON_ADC_MAX             1023  // Highest valid raw reading from the 10-bit ADC

// Maximum allowed time between valid ADC samples before resetting beacon detection
#define BEACON_MAX_SAMPLE_GAP_MS (3 * BEACON_SAMPLE_MS)

#if BEACON_OFF_MV >= BEACON_ON_MV || BEACON_ON_MV >= BEACON_ADC_REFERENCE_MV
#error "Require OFF < ON < ADC reference"
#endif

/* Describe a change in beacon presence after filtering and confirmation. */
typedef enum {
    BeaconUnchanged, // Filtered reading has not confirmed a new detection state
    BeaconFound, // V4 beacon presence has just been confirmed
    BeaconLost // Previously confirmed V4 beacon presence has ended
} BeaconChange;

/* Keep the filtered ADC reading and timing history for one beacon detector. */
typedef struct {
    uint32_t filteredQ8, lastSampleMs, candidateSinceMs; // Q8 filter accumulator, last sample time, threshold candidate start
    uint16_t raw, filteredMv; // Latest raw ADC sample and its filtered millivolt value
    uint8_t initialized, present, qualifying; // Initialization, confirmed detection and pending transition flags
} BeaconDetector;

/* Clear a detector's filtered value, state and timing history. */
void BeaconDetector_Reset(BeaconDetector *detector);

/* Convert a raw 10-bit ADC sample into millivolts. */
uint16_t BeaconDetector_Millivolts(uint16_t raw);

/* Update filtering and hysteresis for one V4 sample; return any confirmed state change. */
BeaconChange BeaconDetector_Update(BeaconDetector *detector, uint16_t raw, uint32_t nowMs);

/* Register analog V4 with the ADC and initialize the persistent detector. */
int Beacon_Init(uint32_t now);

/* Clear previously detected beacon data and restart acquisition timing. */
void Beacon_Reset(uint32_t now);

/* Begin monitoring fresh V4 readings for contact verification or target search. */
void Beacon_Start(uint32_t now);

/* End V4 monitoring and discard the previous detection state. */
void Beacon_Stop(void);

/* Read available ADC data, update the detector and report timeout errors. */
void Beacon_Poll(uint32_t now);

/* Return whether the last V4 ADC data is valid and no sampling fault is active. */
int Beacon_Valid(void);

/* Return whether valid V4 samples have confirmed the opponent's beacon. */
int Beacon_Present(void);

/* Return the latest low-pass-filtered V4 voltage in millivolts. */
uint16_t Beacon_FilteredMv(void);

#endif
