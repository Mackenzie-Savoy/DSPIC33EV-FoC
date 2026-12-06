#ifndef __CLOCK_H__
#define __CLOCK_H__

/* 1: 16 MHz crystal + PLL (60 MIPS), 0: FRC + PLL (59.88 MIPS) */
#ifndef CLOCK_USE_CRYSTAL
#define CLOCK_USE_CRYSTAL 0
#endif

#ifndef _XTAL_FREQ
#define _XTAL_FREQ 120000000UL
#endif

#define CLOCK_SystemFrequencyGet() (120000000UL)
#define CLOCK_PeripheralFrequencyGet() (CLOCK_SystemFrequencyGet() / 2)
#define CLOCK_InstructionFrequencyGet() (CLOCK_SystemFrequencyGet() / 2)

void CLOCK_Initialize(void);

#endif /*__CLOCK_H__*/
