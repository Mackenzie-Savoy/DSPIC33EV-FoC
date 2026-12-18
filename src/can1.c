#include <xc.h>
#include <stdint.h>
#include "can1.h"
#include "control.h"

/* Bit timing: FCAN = FP = 60 MHz (CANCKS 0). TQ = 2 * (BRP + 1) / FCAN = 133 ns with BRP 3,
 * 15 TQ per bit = 500 kbit/s: sync 1 + prop 5 + phase1 6 + phase2 3, sampled at 80%. */
#define CAN_BRP (3)
#define CAN_PRSEG (5)
#define CAN_SEG1PH (6)
#define CAN_SEG2PH (3)
#define CAN_SJW (1)

#define CAN_DMA_REQ_TX (70)   /* DMA request number: ECAN1 TX data */
#define CAN_DMA_REQ_RX (34)   /* DMA request number: ECAN1 RX data ready */
#define CAN_RX_BUF (1)        /* filter 0 hits land in buffer 1 */
#define CAN_NUM_BUF (4)       /* DMABS 0: 4 message buffers of 8 words */
#define CAN_MODE_NORMAL (0)
#define CAN_MODE_CONFIG (4)

static uint16_t can_buf[CAN_NUM_BUF][8] __attribute__((aligned(CAN_NUM_BUF * 16)));

static uint8_t can_set_mode(uint8_t mode)
{
	uint16_t n = 0;
	C1CTRL1bits.REQOP = mode;
	while (C1CTRL1bits.OPMODE != mode)
		if (++n == 0)
			return 0; 
	return 1;
}

void CAN1_Initialize(void)
{
	can_set_mode(CAN_MODE_CONFIG);
	C1CTRL1bits.CANCKS = 0; /* FCAN = FP */
	C1CTRL1bits.WIN = 0;

	C1CFG1 = 0;
	C1CFG1bits.BRP = CAN_BRP;
	C1CFG1bits.SJW = CAN_SJW - 1;
	C1CFG2 = 0;
	C1CFG2bits.PRSEG = CAN_PRSEG - 1;
	C1CFG2bits.SEG1PH = CAN_SEG1PH - 1;
	C1CFG2bits.SEG2PHTS = 1; /* phase 2 set by SEG2PH */
	C1CFG2bits.SEG2PH = CAN_SEG2PH - 1;
	C1CFG2bits.SAM = 0;      /* one sample per bit */

	C1FCTRL = 0;             /* DMABS 0: 4 buffers */
	C1FEN1 = 0;

	/* Filter 0: standard IDs CAN_SPEED_SID and CAN_CAPTURE_SID -> buffer 1 */
	C1CTRL1bits.WIN = 1;
	C1RXF0SID = (uint16_t)(CAN_SPEED_SID << 5); /* EXIDE 0 */
	C1RXF0EID = 0;
	C1RXM0SID = (uint16_t)(0x7FE << 5) | 0x0008; /* MIDE 1 */
	C1RXM0EID = 0;
	C1FMSKSEL1bits.F0MSK = 0;
	C1BUFPNT1bits.F0BP = CAN_RX_BUF;
	C1CTRL1bits.WIN = 0;
	C1FEN1bits.FLTEN0 = 1;
	C1RXFUL1 = 0;
	C1RXOVF1 = 0;

	C1TR01CON = 0;
	C1TR01CONbits.TXEN0 = 1; /* buffer 0 transmits */
	C1TR01CONbits.TX0PRI = 3;
	C1TR01CONbits.TXEN1 = 0; /* buffer 1 receives */

	/* DMA0: RAM -> C1TXD, words, peripheral indirect (the ECAN picks the buffer), continuous */
	DMA0CON = 0;
	DMA0CONbits.SIZE = 0;
	DMA0CONbits.DIR = 1;
	DMA0CONbits.AMODE = 2;
	DMA0CONbits.MODE = 0;
	DMA0REQ = CAN_DMA_REQ_TX;
	DMA0CNT = 7;
	DMA0PAD = (uint16_t)&C1TXD;
	DMA0STAL = (uint16_t)can_buf;
	DMA0STAH = 0;
	DMA0CONbits.CHEN = 1;

	/* DMA1: C1RXD -> RAM, same buffer area */
	DMA1CON = 0;
	DMA1CONbits.SIZE = 0;
	DMA1CONbits.DIR = 0;
	DMA1CONbits.AMODE = 2;
	DMA1CONbits.MODE = 0;
	DMA1REQ = CAN_DMA_REQ_RX;
	DMA1CNT = 7;
	DMA1PAD = (uint16_t)&C1RXD;
	DMA1STAL = (uint16_t)can_buf;
	DMA1STAH = 0;
	DMA1CONbits.CHEN = 1;

	can_set_mode(CAN_MODE_NORMAL);
}

uint8_t CAN1_Send(uint16_t sid, const uint8_t* data, uint8_t len)
{
	uint8_t i;

	if (C1TR01CONbits.TXREQ0)
		return 0;
	if (len > 8)
		len = 8;
	can_buf[0][0] = (sid & 0x7FF) << 2; /* SID, SRR 0, IDE 0 (standard) */
	can_buf[0][1] = 0;                  /* EID 17:6 */
	can_buf[0][2] = len;                /* EID 5:0 0, RTR 0, DLC */
	for (i = 0; i < 4; i++)
		can_buf[0][3 + i] = 0;
	for (i = 0; i < len; i++)
		can_buf[0][3 + i / 2] |= (uint16_t)data[i] << ((i & 1) ? 8 : 0);
	C1TR01CONbits.TXREQ0 = 1;
	return 1;
}

uint8_t CAN1_Receive(uint16_t* sid, uint8_t* data)
{
	uint8_t i, len;

	if (!C1RXFUL1bits.RXFUL1)
		return 0xFF;
	*sid = (can_buf[CAN_RX_BUF][0] >> 2) & 0x7FF;
	len = can_buf[CAN_RX_BUF][2] & 0x0F;
	if (len > 8)
		len = 8;
	for (i = 0; i < len; i++)
		data[i] = (uint8_t)(can_buf[CAN_RX_BUF][3 + i / 2] >> ((i & 1) ? 8 : 0));
	C1RXFUL1bits.RXFUL1 = 0;
	C1RXOVF1bits.RXOVF1 = 0; 
	return len;
}

void CAN1_Service(void)
{
	static uint16_t last_status, last_cap;
	static uint8_t count;
	static int16_t cap_next = -1; /* next capture frame: -1 none, 0 header, 1.. sample + 1 */
	uint8_t d[8], len;
	uint16_t now, sid;

	len = CAN1_Receive(&sid, d);
	if ((len == 2 || len == 4) && sid == CAN_SPEED_SID) {
		if (len == 4)
			CONTROL_SetRamp((uint16_t)d[2] | ((uint16_t)d[3] << 8));
		CONTROL_SetSpeed((int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8)));
	}
	else if (len >= 1 && len <= 8 && sid == CAN_CAPTURE_SID)
		CONTROL_CaptureStart(d[0]);

	now = CONTROL_Millis();
	if ((uint16_t)(now - last_status) >= CAN_STATUS_MS) {
		control_status_t st;
		last_status = now;
		CONTROL_GetStatus(&st);
		d[0] = (uint8_t)st.rpm;
		d[1] = (uint8_t)((uint16_t)st.rpm >> 8);
		d[2] = (uint8_t)st.target_rpm;
		d[3] = (uint8_t)((uint16_t)st.target_rpm >> 8);
		d[4] = (uint8_t)st.iq_ca;
		d[5] = (uint8_t)((uint16_t)st.iq_ca >> 8);
		d[6] = st.flags;
		d[7] = count++;
		CAN1_Send(CAN_STATUS_SID, d, 8); /* skipped if the last one is still unacknowledged */
		return;
	}

	/* Capture read-out */
	if ((uint16_t)(now - last_cap) < CAN_CAP_GAP_MS)
		return;
	if (cap_next < 0) {
		uint8_t dec;
		int16_t rpm;
		uint16_t trig;
		if (!CONTROL_CaptureReady(&dec, &rpm, &trig))
			return;
		cap_next = 0;
	}
	if (cap_next == 0) {
		uint8_t dec;
		int16_t rpm;
		uint16_t trig;
		CONTROL_CaptureReady(&dec, &rpm, &trig);
		d[0] = (uint8_t)CONTROL_CAP_N;
		d[1] = (uint8_t)(CONTROL_CAP_N >> 8);
		d[2] = dec;
		d[3] = trig != 0xFFFFu; /* 1: overcurrent fault capture */
		d[4] = (uint8_t)rpm;
		d[5] = (uint8_t)((uint16_t)rpm >> 8);
		d[6] = (uint8_t)trig;
		d[7] = (uint8_t)(trig >> 8);
		len = CAN1_Send(CAN_CAP_HEADER_SID, d, 8);
	} else {
		const int16_t* p = CONTROL_CaptureSample((uint16_t)(cap_next - 1));
		uint8_t i;
		for (i = 0; i < 4; i++) {
			d[2 * i] = (uint8_t)p[i];
			d[2 * i + 1] = (uint8_t)((uint16_t)p[i] >> 8);
		}
		len = CAN1_Send((uint16_t)(CAN_CAP_DATA_SID + cap_next - 1), d, 8);
	}
	if (!len)
		return; /* transmitter busy: retry next pass */
	last_cap = now;
	if (++cap_next > CONTROL_CAP_N) {
		cap_next = -1;
		CONTROL_CaptureDone();
	}
}
