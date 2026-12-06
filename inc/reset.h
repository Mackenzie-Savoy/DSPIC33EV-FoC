#ifndef __RESET_H__
#define __RESET_H__

#include <stdint.h>

uint16_t RESET_GetCause(void);
void RESET_CauseHandler(void);
void RESET_CauseClearAll();

#endif /*__RESET_H__*/
