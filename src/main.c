#include <xc.h>
#include "system.h"
#include "pin_manager.h"
#include "uart1.h"
#include "can1.h"
#include "control.h"

int main(void)
{
	SYSTEM_Initialize();
	LED_ORG_SetLow();
	LED_RED_SetLow();
	{
		static const uint8_t banner[8] = {'A', 'p', 'p', 'l', 'e', 'F', 'O', 'C'};
		CAN1_Send(CAN_BANNER_SID, banner, sizeof(banner));
	}

	while (1) {
		TELEM_Service(); /* telemetry frames come from the ADC ISR */
		CAN1_Service();
		CONTROL_Service();
	}
	return 1;
}
