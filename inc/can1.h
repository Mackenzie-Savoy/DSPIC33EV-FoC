#ifndef __CAN1_H__
#define __CAN1_H__

#include <stdint.h>

/* ECAN1 on C1TX = RC1 (RP49), C1RX = RC0 (RP48), 500 kbit/s, standard IDs.
 * Transmit: buffer 0 over DMA channel 0. Receive: IDs CAN_SPEED_SID and CAN_CAPTURE_SID,
 * buffer 1 over DMA channel 1. */

#define CAN_BANNER_SID (0x100) /* start up banner*/

#define CAN_STATUS_SID (0x101) /* status (every CAN_STATUS_MS), DLC 8, little-endian:
				* int16 rpm, int16 target rpm, int16 iq (0.01 A), uint8 flags
				* (CONTROL_FLAG_*), uint8 counter */
#define CAN_STATUS_MS (100)

#define CAN_CAPTURE_SID (0x201) /* capture request */
#define CAN_CAP_HEADER_SID (0x103) /* capture read-out header: uint16 N, uint8 decimation,
				    * uint8 fault (1: sent by itself after an overcurrent trip),
				    * int16 real rpm at the start, uint16 trip sample index */
#define CAN_CAP_DATA_SID (0x400) /* + sample index: int16 ia, ic, id, iq */

#define CAN_CAP_GAP_MS (12)    /* the Nucleo's bit-banged SPI needs ~9 ms per frame */
#define CAN_SPEED_SID (0x200)  /* speed setpoint: int16 real mechanical rpm, little-endian, DLC 2,
				* or DLC 4 with a uint16 ramp rate in real rpm/s */

void CAN1_Initialize(void);

uint8_t CAN1_Send(uint16_t sid, const uint8_t* data, uint8_t len);

uint8_t CAN1_Receive(uint16_t* sid, uint8_t* data);

/* Service for main */
void CAN1_Service(void);

#endif /*__CAN1_H__*/
