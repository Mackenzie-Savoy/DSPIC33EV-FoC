#include <xc.h>
#include "system.h"
#include "pin_manager.h"
#include "uart1.h"

int main(void)
{
	SYSTEM_Initialize();
	LED_ORG_SetLow();
	LED_RED_SetLow();

	while (1)
		TELEM_Service(); /* telemetry frames come from the ADC ISR */
	return 1;
}
