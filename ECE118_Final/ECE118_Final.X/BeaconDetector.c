#include <string.h>
#include <stdio.h>
#include <BOARD.h>
#include <AD.h>
#include "BeaconDetector.h"
#include "Logger.h"
#include "ES_Configure.h"

static uint32_t startedAt, lastValidAt, lastReportAt; // Acquisition start, last valid sample, last report time
static uint8_t valid, fault, adcRequested, monitoring; // Sample validity, ADC fault, request and monitor flags
static BeaconDetector detector; // Current filtered analog V4 beacon state

/* Report V4 samples during either contact confirmation or 360-degree search */
static void Beacon_Report(const char *label) {
    char msg[164];
    if (valid) {
        snprintf(msg, sizeof(msg),
                "BEACON %s: V4 raw=%u now=%umV filtered=%umV %s valid=1\r\n",
                label, (unsigned)detector.raw,
                (unsigned)BeaconDetector_Millivolts(detector.raw),
                (unsigned)detector.filteredMv,
                detector.present ? "PRESENT" : "ABSENT");
    } else {
        snprintf(msg, sizeof(msg), "BEACON %s: V4 %s valid=0\r\n",
                label, fault ? "FAULT" : "WAIT_ADC");
    }
    Logger_Send(msg);
}

/* Preserve the tested Q8 filter, 1910/1895 mV hysteresis and 100-ms confirmation */
void BeaconDetector_Reset(BeaconDetector *d) { memset(d, 0, sizeof(*d)); }

/* Convert a raw ADC reading into millivolts */
uint16_t BeaconDetector_Millivolts(uint16_t raw) {
    return (uint16_t)(((uint32_t)raw * BEACON_ADC_REFERENCE_MV + BEACON_ADC_MAX / 2u) / BEACON_ADC_MAX);
}

/* Filter the latest V4 sample and update hysteresis-based detection */
BeaconChange BeaconDetector_Update(BeaconDetector *d, uint16_t raw, uint32_t now) {
    uint8_t qualifies;
    if (raw > BEACON_ADC_MAX) {
        const uint8_t wasPresent = d->present;
        BeaconDetector_Reset(d);
        return wasPresent ? BeaconLost : BeaconUnchanged;
    }
    if (!d->initialized || (uint32_t)(now - d->lastSampleMs) > BEACON_MAX_SAMPLE_GAP_MS) {
        d->filteredQ8 = (uint32_t)raw * 256u;
        d->qualifying = 0;
    } else {
        const int32_t error = (int32_t)raw * 256 - (int32_t)d->filteredQ8;
        d->filteredQ8 = (uint32_t)((int32_t)d->filteredQ8 + error / 4);
    }
    d->initialized = 1;
    d->lastSampleMs = now;
    d->raw = raw;
    d->filteredMv = BeaconDetector_Millivolts((uint16_t)((d->filteredQ8 + 128u) / 256u));
    qualifies = d->present ? (d->filteredMv <= BEACON_OFF_MV) :
                             (d->filteredMv >= BEACON_ON_MV);
    if (!qualifies) { d->qualifying = 0; return BeaconUnchanged; }
    if (!d->qualifying) { d->qualifying = 1; d->candidateSinceMs = now; }
    if ((uint32_t)(now - d->candidateSinceMs) < BEACON_CONFIRM_MS) return BeaconUnchanged;
    d->present = !d->present;
    d->qualifying = 0;
    return d->present ? BeaconFound : BeaconLost;
}

/* BOARD_Init is built with DISABLE_ADINIT in this project; main calls AD_Init once */
int Beacon_Init(uint32_t now) {
    BeaconDetector_Reset(&detector);
    valid = fault = adcRequested = monitoring = 0;
    startedAt = lastValidAt = lastReportAt = now;
    if (AD_AddPins(BEACON_ADC_PIN) != SUCCESS) {
        fault = 1;
        Logger_Send("BEACON FAULT: V4 AD_AddPins failed\r\n");
        return 0;
    }
    adcRequested = 1;
    return 1;
}

/* Clear beacon history and restart its detection timing */
void Beacon_Reset(uint32_t now) {
    BeaconDetector_Reset(&detector);
    valid = 0;
    fault = !adcRequested;
    monitoring = 0;
    startedAt = lastValidAt = lastReportAt = now;
}

/* Start ADC sample processing for bumper release or post-tower search */
void Beacon_Start(uint32_t now) {
    Beacon_Reset(now);
    monitoring = adcRequested;
    if (monitoring) {
        Logger_Send("BEACON V4 SCAN START (CONTACT OR SEARCH)\r\n");
        Beacon_Report("START");
    } else {
        Logger_Send("BEACON V4 SCAN UNAVAILABLE (ADC NOT READY)\r\n");
    }
}

/* Stop collecting analog V4 samples */
void Beacon_Stop(void) {
    if (monitoring) Beacon_Report("END");
    monitoring = 0;
    valid = 0;
    BeaconDetector_Reset(&detector);
}

/* Poll the ADC and process valid beacon readings */
void Beacon_Poll(uint32_t now) {
    unsigned int raw;
    BeaconChange change;
    if (!monitoring || !adcRequested || fault) return;
    /* AD_IsNewDataReady is consumed only here; no other code may consume it */
    if ((AD_ActivePins() & BEACON_ADC_PIN) && AD_IsNewDataReady()) {
        raw = AD_ReadADPin(BEACON_ADC_PIN);
        if (raw <= BEACON_ADC_MAX) {
            change = BeaconDetector_Update(&detector, (uint16_t)raw, now);
            valid = 1;
            lastValidAt = now;
            if (change == BeaconFound) Logger_Send("BEACON FOUND V4\r\n");
            if (change == BeaconLost) Logger_Send("BEACON LOST V4\r\n");
        }
    }
    if ((uint32_t)(now - lastReportAt) >= 100u) {
        Beacon_Report("SAMPLE");
        lastReportAt = now;
    }
    if ((uint32_t)(now - (valid ? lastValidAt : startedAt)) >= BEACON_ADC_TIMEOUT_MS) {
        valid = 0;
        fault = 1;
        BeaconDetector_Reset(&detector);
        Logger_Send("BEACON FAULT: no fresh ADC sample on V4\r\n");
    }
}

/* Report whether the beacon has a valid fresh ADC reading */
int Beacon_Valid(void) { return valid && !fault; }

/* Report whether the V4 beacon passed the detection threshold */
int Beacon_Present(void) { return Beacon_Valid() && detector.present; }

/* Return the filtered beacon voltage in millivolts */
uint16_t Beacon_FilteredMv(void) { return detector.filteredMv; }
