#ifndef __FOCALGO_H__
#define __FOCALGO_H__

#include <stdint.h>

void foc_get_offset(int16_t curr_1, int16_t curr_2, uint16_t angle, _Q16* mag_angle, int32_t hall_speed);

#endif /*__FOCALGO_H__*/
