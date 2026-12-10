#ifndef __UART1_H__
#define __UART1_H__

#include <stdint.h>

void UART1_Initialize(void);

/* Binary telemetry on U1TX (TP4 / RB5, and RC1), 3 Mbaud 8N1. Frame, 21 bytes, little-endian:
 *   [0]  0xA5, [1] 0x5A  sync
 *   [2]  seq    u8   +1 per frame attempted (gaps = dropped frames)
 *   [3]  flags  u8   bits 0-2 raw hall (A<<2|B<<1|C), bit 3 forward-locked, bit 4 overcurrent fault,
 *                    bit 5 speed-loop build, bit 6 FOC build, bit 7 offsets calibrated
 *   [4]  tick   u16  PWM tick (low 16 bits)
 *   [6]  ia     i16  phase A current, ADC counts, offset removed (INA240A4, 0.5 mOhm: 48.8 mA/count)
 *   [8]  ic     i16  phase C current, same scale
 *   [10] id     i16  d-axis current, same scale (positive = current lagging the q axis)
 *   [12] iq     i16  q-axis (torque) current, same scale
 *   [14] theta_f u16 applied field angle, 65536 per electrical turn (FOC: vd, i16 duty counts;
 *                    speed loop: speed reference, i16 rpm)
 *   [16] theta_q u16 estimated rotor q-axis angle, same scale
 *   [18] amp    u16  voltage amplitude command (FOC: vq, i16 duty counts)
 *   [20] csum   u8   sum of bytes [2..19], mod 256 */
#define TELEM_FRAME_LEN (21u)

typedef struct {
	uint8_t flags;
	uint16_t tick;
	int16_t ia, ic, id, iq;
	uint16_t theta_f, theta_q;
	uint16_t amp;
} telem_sample_t;

/* From the ADC ISR. frame is dropped if the ring is full. */
void TELEM_Push(const telem_sample_t* s);

/* From the main loop. Moves buffered bytes into the TX FIFO without blocking. */
void TELEM_Service(void);

#endif /*__UART1_H__*/
