/* 
 * File:   focalgo.h
 * Author: Mackenzie Savoy
 *
 * Created on July 4, 2022, 9:52 AM
 */

#ifndef FOCALGO_H
#define	FOCALGO_H

#ifdef	__cplusplus
extern "C" {
#endif
#include <stdio.h>
#include <stdint.h>
#include <libq.h>
    
void foc_get_offset(int16_t curr_1, int16_t curr_2, uint16_t angle, _Q16* mag_angle, int32_t hall_speed);

#ifdef	__cplusplus
}
#endif

#endif	/* FOCALGO_H */

