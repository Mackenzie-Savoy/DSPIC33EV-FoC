#include <xc.h>
#include <stdio.h>
#include <libq.h>
#include "system.h"
#include "pin_manager.h"
#include "control.h"

char msg[256];

void send_string(char* str)
{
	while (*str != 0) {
		while (U1STAbits.UTXBF == 1)
			;
		U1TXREG = *str++;
	}
}

int main(void)
{
	SYSTEM_Initialize();
	LED_ORG_SetLow();
	LED_RED_SetLow();

	while (1) {
		if (logdata.ready) {
			sprintf(msg, "%08lX: %04X %04lX %04lX %04X %04X\r\n",
			    logdata.tick,
			    logdata.amp,
			    logdata.hall_speed,
			    logdata.bigind,
			    logdata.curr_1,
			    logdata.curr_2);
			logdata.ready = 0;
			send_string(msg);
		}
	}
	return 1;
}

/**
 End of File
 */

