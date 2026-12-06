#include <xc.h>
#include "uart1.h"
#include "helpers.h"

void UART1_Initialize(void)
{
	// STSEL 1; IREN disabled; PDSEL 8N; UARTEN disabled; RTSMD disabled; USIDL disabled; WAKE disabled; ABAUD disabled; LPBACK disabled; BRGH enabled; URXINV disabled; UEN TX_RX;
	// Data Bits = 8; Parity = None; Stop Bits = 1;
	U1MODE =
		BITFIELD(U1MODE_STSEL, 0) |
		BITFIELD(U1MODE_IREN, 0) |
		BITFIELD(U1MODE_PDSEL, 0) |
		BITFIELD(U1MODE_RTSMD, 0) |
		BITFIELD(U1MODE_USIDL, 0) |
		BITFIELD(U1MODE_WAKE, 0) |
		BITFIELD(U1MODE_ABAUD, 0) |
		BITFIELD(U1MODE_LPBACK, 0) |
		BITFIELD(U1MODE_BRGH, 1) |
		BITFIELD(U1MODE_URXINV, 0) |
		BITFIELD(U1MODE_UEN, 0);
	// UTXISEL0 TX_ONE_CHAR; UTXINV disabled; OERR NO_ERROR_cleared; URXISEL RX_ONE_CHAR; UTXBRK COMPLETED; UTXEN disabled; ADDEN disabled;
	U1STA =
	    BITFIELD(U1STA_UTXISEL0, 0) |
	    BITFIELD(U1STA_UTXINV, 0) |
	    BITFIELD(U1STA_OERR, 0) |
	    BITFIELD(U1STA_URXISEL, 0) |
	    BITFIELD(U1STA_UTXBRK, 0) |
	    BITFIELD(U1STA_UTXEN, 0) |
	    BITFIELD(U1STA_ADDEN, 0);
	// BaudRate = 115200; Frequency = 60000000 Hz; BRG 129;
	U1BRG = 129;

	U1MODEbits.UARTEN = 1; // enabling UART ON bit
	U1STAbits.UTXEN = 1;
}
