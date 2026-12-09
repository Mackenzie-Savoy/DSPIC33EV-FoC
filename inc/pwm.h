#ifndef __PWM_H__
#define __PWM_H__

/* Back-EMF test build: set BEMF_TEST to 1 to hold all six PWM outputs low with the
 * output override (OVRENH/OVRENL = 1, OVRDAT = 0) */
#ifndef BEMF_TEST
#define BEMF_TEST 0
#endif

#if BEMF_TEST
#warning "BEMF_TEST build: all PWM outputs forced off, the motor will not be driven"
#define PWM_ALL_OFF 1
#else
#define PWM_ALL_OFF 0
#endif

void PWM_Initialize(void);

#endif //__PWM_H__
