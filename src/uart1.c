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
	// BaudRate = 3000000; Frequency = 60000000 Hz; BRGH: FCY / (4 * (BRG + 1)), exact
	U1BRG = 4;

	U1MODEbits.UARTEN = 1; // enabling UART ON bit
	U1STAbits.UTXEN = 1;
}

/* Telemetry ring, 256 bytes so the uint8_t indices wrap for free. The ADC ISR is the
 * only writer of head, the main loop the only writer of tail; byte stores are atomic. */
static volatile uint8_t ring[256];
static volatile uint8_t head;
static volatile uint8_t tail;
static uint8_t seq;

static void put16(uint8_t* p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

void TELEM_Push(const telem_sample_t* s)
{
	uint8_t f[TELEM_FRAME_LEN];
	uint8_t i, sum = 0, h = head;

	f[0] = 0xA5;
	f[1] = 0x5A;
	f[2] = seq++;
	f[3] = s->flags;
	put16(&f[4], s->tick);
	put16(&f[6], (uint16_t)s->ia);
	put16(&f[8], (uint16_t)s->ic);
	put16(&f[10], (uint16_t)s->id);
	put16(&f[12], (uint16_t)s->iq);
	put16(&f[14], s->theta_f);
	put16(&f[16], s->theta_q);
	put16(&f[18], s->amp);
	for (i = 2; i < TELEM_FRAME_LEN - 1; i++)
		sum += f[i];
	f[TELEM_FRAME_LEN - 1] = sum;

	/* Drop the frame if it doesn't fit (one slot stays empty to tell full from empty) */
	if ((uint8_t)(tail - h - 1) < TELEM_FRAME_LEN)
		return;
	for (i = 0; i < TELEM_FRAME_LEN; i++)
		ring[h++] = f[i];
	head = h;
}

void TELEM_Service(void)
{
	uint8_t t = tail;
	while (t != head && !U1STAbits.UTXBF)
		U1TXREG = ring[t++];
	tail = t;
}
