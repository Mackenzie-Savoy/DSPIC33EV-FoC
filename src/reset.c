#include <xc.h>
#include <stdint.h>
#include "reset.h"

static int RESET_CauseFromSoftware(uint16_t resetCause);
static int RESET_CauseFromWatchdogTimer(uint16_t resetCause);
static int RESET_CauseFromConfigurationMismatch(uint16_t resetCause);
static int RESET_CauseFromIllegalOpcode(uint16_t resetCause);
static int RESET_CauseFromExternal(uint16_t resetCause);
static int RESET_CauseFromTrap(uint16_t resetCause);
static void RESET_CauseClear(uint16_t resetFlagMask);

uint16_t RESET_GetCause(void)
{
	return RCON;
}

void __attribute__((weak)) RESET_CauseHandler(void)
{
	uint16_t resetCause = RESET_GetCause();
	if (RESET_CauseFromTrap(resetCause)) {
		RCONbits.TRAPR = 0;
		//Do something
	}
	if (RESET_CauseFromIllegalOpcode(resetCause)) {
		RCONbits.IOPUWR = 0;
		//Do something
	}
	if (RESET_CauseFromConfigurationMismatch(resetCause)) {
		RCONbits.CM = 0;
		//Do something
	}
	if (RESET_CauseFromExternal(resetCause)) {
		RCONbits.EXTR = 0;
		//Do something
	}
	if (RESET_CauseFromSoftware(resetCause)) {
		RCONbits.SWR = 0;
		//Do something
	}
	if (RESET_CauseFromWatchdogTimer(resetCause)) {
		RCONbits.WDTO = 0;
		//Do something
	}
}

static int RESET_CauseFromTrap(uint16_t resetCause)
{
	if (resetCause & _RCON_TRAPR_MASK)
		return 1;
	return 0;
}

static int RESET_CauseFromIllegalOpcode(uint16_t resetCause)
{
	if (resetCause & _RCON_IOPUWR_MASK)
		return 1;
	return 0;
}

static int RESET_CauseFromConfigurationMismatch(uint16_t resetCause)
{
	if (resetCause & _RCON_CM_MASK)
		return 1;
	return 0;
}

static int RESET_CauseFromExternal(uint16_t resetCause)
{
	if (resetCause & _RCON_EXTR_MASK)
		return 1;
	return 0;
}

static int RESET_CauseFromSoftware(uint16_t resetCause)
{
	if (resetCause & _RCON_SWR_MASK)
		return 1;
	return 0;
}

static int RESET_CauseFromWatchdogTimer(uint16_t resetCause)
{
	if (resetCause & _RCON_WDTO_MASK)
		return 1;
	return 0;
}

void RESET_CauseClearAll()
{
	RCON = 0x00;
}
