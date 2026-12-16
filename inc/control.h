#ifndef __CONTROL_H__
#define __CONTROL_H__

#include <stdint.h>

void CONTROL_Initialize();

/* Speed-loop target, rpm; clamped to 0..SPD_MAX_RPM. The reference ramps to it at SPD_RAMP. */
void CONTROL_SetSpeed(int16_t rpm);

#endif /*__CONTROL_H__*/
