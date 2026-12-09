#ifndef __FOCALGO_H__
#define __FOCALGO_H__

#include <stdint.h>

/* angle: 16 bits per electrical turn. Results Q15 (32767 = 1.0) */
int16_t foc_sin(uint16_t angle);
int16_t foc_cos(uint16_t angle);

/* Phase A and C currents (same units in and out) to id/iq, theta = q-axis field angle */
void foc_clarke_park(int16_t ia, int16_t ic, uint16_t theta, int16_t* id, int16_t* iq);

#endif /*__FOCALGO_H__*/
