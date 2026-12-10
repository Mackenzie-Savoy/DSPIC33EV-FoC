#ifndef __FOCALGO_H__
#define __FOCALGO_H__

#include <stdint.h>

/* angle: 16 bits per electrical turn. Results Q15 (32767 = 1.0) */
int16_t foc_sin(uint16_t angle);
int16_t foc_cos(uint16_t angle);

/* Phase A and C currents (same units in and out) to id/iq, theta = q-axis field angle */
void foc_clarke_park(int16_t ia, int16_t ic, uint16_t theta, int16_t* id, int16_t* iq);

/* Integer square root, floor */
uint16_t foc_isqrt(uint32_t x);

/* PI controller. Gains Q8 (256 = 1.0), integrator Q8 in output units. */
typedef struct {
	int16_t kp, ki;
	int32_t integ;
} foc_pi_t;

/* One step: returns kp*err + integral, clamped to +-limit, with anti-windup */
int16_t foc_pi(foc_pi_t* pi, int16_t err, int16_t limit);

/* Same, output and integrator clamped to [lo, hi] */
int16_t foc_pi_range(foc_pi_t* pi, int16_t err, int16_t lo, int16_t hi);

#endif /*__FOCALGO_H__*/
