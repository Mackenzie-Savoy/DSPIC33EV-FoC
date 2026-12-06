#include <xc.h>
#include "interrupt_manager.h"

void INTERRUPT_Initialize(void)
{
	IPC14bits.PSEMIP = 6; // PWM Special Event Match @ Priority 6
	IPC23bits.PWM1IP = 7; // PWM Generator 1 @ Priority 7
	IPC3bits.AD1IP = 5; // ADC1 Convert Done @ Priority 5
}
