/* 
 * File:   svpwm.h
 * Author: Macke
 *
 * Created on September 8, 2022, 11:36 AM
 */

#ifndef SVPWM_H
#define	SVPWM_H

#ifdef	__cplusplus
extern "C" {
#endif
#include <stdint.h>

 void get_table(uint16_t index,int32_t* table_values);

#ifdef	__cplusplus
}
#endif

#endif	/* SVPWM_H */

