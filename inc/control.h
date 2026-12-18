#ifndef __CONTROL_H__
#define __CONTROL_H__

#include <stdint.h>

void CONTROL_Initialize();

/* Speed target in real mechanical rpm (CCW only), clamped to 0..3428. 
 * Resets the setpoint on timeout */
void CONTROL_SetSpeed(int16_t rpm);

/* Ramp rate of the speed reference (rpm/s)
 *clamped to CONTROL_RAMP_MIN..MAX */
#define CONTROL_RAMP_MIN (100)
#define CONTROL_RAMP_MAX (10000)
void CONTROL_SetRamp(uint16_t rpm_per_s);

// Control flags for payload telemetry
#define CONTROL_FLAG_OVERCURRENT (0x01)  /* Fets off on overcurrent (until reset) */
#define CONTROL_FLAG_TIMEOUT (0x02)      /* setpoint timed out */
#define CONTROL_FLAG_NO_HALL (0x04)      /* Invalid Hall read */
#define CONTROL_FLAG_ISR_OVERRUN (0x08)  /* Persistent count on when ISR overruns (50us) */
#define CONTROL_FLAG_LEARNING (0x10)     /* Dynamic Hall offset configuration */

typedef struct {
	int16_t rpm;        /* measured rpm */
	int16_t target_rpm; /* SP */
	int16_t iq_ca;      /* q-axis current */
	uint8_t flags;      /* CONTROL_FLAG_* */
} control_status_t;

void CONTROL_GetStatus(control_status_t* st);

/* With current test setup, live current reading is not implemented
 * CONTROL_CAP_N acquires N samples of ia, ic, id, iq in ADC counts
 */
#define CONTROL_CAP_N (256) /* a power of 2 */
uint8_t CONTROL_CaptureStart(uint8_t decimation);
uint8_t CONTROL_CaptureReady(uint8_t* decimation, int16_t* rpm, uint16_t* trigger);
const int16_t* CONTROL_CaptureSample(uint16_t i);
void CONTROL_CaptureDone(void);

uint16_t CONTROL_Millis(void);

/* Main loop service */
void CONTROL_Service(void);

#endif /*__CONTROL_H__*/
