#include <xc.h>
#include <libq.h>
#include <stdint.h>
#include "control.h"
#include "pin_manager.h"
#include "svpwm.h"
#include "focalgo.h"
#include "uart1.h"
#include <libpic30.h>

/* Voltage amplitude (65000 FS) */
#define AMP_MAX (8000) /* was 20000: kept low so phase current stays inside the INA240A4's +-25 A range */
#define AMP_START (1500)   /* ~35 mOhm/phase motor */
#define AMP_RAMP_DIV (20)  /* ISR ticks per +1 amp */
#define STALL_TICKS (1000) /* 50 ms for stall detection */

/* Field angles (360 deg = 71582788) */
#define DEG_TO_BIGIND(d) ((uint32_t)((d) * 198841UL))
/* Only forward (CCW, hall steps along dup_LU) is driven */
#ifndef HALL_FIELD_FWD_DEG
#define HALL_FIELD_FWD_DEG 305              /* field angle at a forward hall edge, electrical degrees. derived from sweep */
#endif
#define HALL_FIELD_FWD DEG_TO_BIGIND(HALL_FIELD_FWD_DEG)   /* set at each forward hall edge, then extrapolated */
#define HALL_FIELD_START DEG_TO_BIGIND(350) /* static field giving forward torque anywhere in the sector */
#define SECTOR_ANGLE (11930465UL)           /* 60 deg */

/* Rotor q axis, as a field angle at a forward hall edge */
#define HALL_Q_DEG 305
#define HALL_Q DEG_TO_BIGIND(HALL_Q_DEG)

/* Current-offset calibration at power-up, output held at zero volts meanwhile */
#define CAL_SKIP (256)  /* ADC samples left to settle first */
#define CAL_N (1024)    /* ADC samples averaged */
#define TELEM_DIV (2)   /* send every Nth ADC sample */

/* Startup hall read: need HALL_READ_STABLE identical valid reads, ~1 ms apart */
#define HALL_READ_TRIES (100)
#define HALL_READ_STABLE (3)
#define HALL_READ_DELAY_CYCLES (60000UL) /* ~1 ms at FCY = 60 MHz */

static uint8_t curr_hall_pos;
static uint8_t hall_pos;
static int32_t indinc;
static uint32_t bigind;
static uint32_t rotind; /* estimated rotor q-axis angle, same units as bigind */
static uint32_t tick;
static uint8_t start_foc;
static uint8_t adc_ran;
static uint16_t angle;
static uint16_t amp;
static uint8_t prev_hall_pos;
static int32_t hall_delta;
static int32_t hall_speed;
static int32_t angleoffset;
static int32_t time_delta;
static uint16_t curr_1;
static uint16_t curr_2;
static uint16_t vref; // INA240 zero-current reference (U12), sampled with the currents
static uint8_t switching;
static _Q16 mag_angle[3];
static uint8_t over_f;
static uint8_t pwm_trigger;
static uint8_t hall_valid; /* a trustworthy hall state has been read */
static uint8_t dir_ok;     /* last hall edge was forward */

/* Shared with the ADC ISR */
static volatile uint16_t theta_f16; /* applied field angle, 65536 per electrical turn */
static volatile uint16_t theta_q16; /* estimated rotor q-axis angle, same scale */
static volatile uint16_t tick16;
static volatile uint8_t telem_flags; /* hall and lock bits, see uart1.h */
static volatile uint8_t cal_done;
static int16_t off_a, off_c; /* zero-current offsets, ADC counts relative to VREF */
static int16_t meas_id, meas_iq;

/* Hall position decoding lookups*/
static const uint8_t pos_LU[] = {2, 0, 1, 4, 3, 5};
static const int8_t dup_LU[] = {1, 2, 3, 4, 5, 0};
static const int8_t ddn_LU[] = {5, 0, 1, 2, 3, 4};

static uint8_t read_hall(void)
{
	return (((uint8_t)HALL_A_GetValue()) << 2) | (((uint8_t)HALL_B_GetValue()) << 1) | ((uint8_t)HALL_C_GetValue());
}

/* Static forward-torque field for the rotor's current sector, no extrapolation */
static void hold_start_field(void)
{
	indinc = 0;
	bigind = HALL_FIELD_START + SECTOR_ANGLE * curr_hall_pos;
	rotind = HALL_Q + SECTOR_ANGLE / 2 + SECTOR_ANGLE * curr_hall_pos; /* mid-sector: within +-30 deg */
	dir_ok = 0;
}

static void hall_sync(uint8_t h)
{
	curr_hall_pos = prev_hall_pos = pos_LU[h - 1];
	hold_start_field();
	hall_valid = 1;
}

void CONTROL_Initialize(void)
{
	amp = 0;
	tick = 0;
	curr_1 = 0;
	curr_2 = 0;
	time_delta = 1;
	hall_delta = 0;
	hall_speed = 0;
	switching = 0;
	adc_ran = 0;
	mag_angle[0] = 0;
	mag_angle[1] = 0;
	mag_angle[2] = 0;
	start_foc = 0;
	cal_done = 0;
	off_a = off_c = 0;
	over_f = 0;
	pwm_trigger = 1;
	hall_valid = 0;
	curr_hall_pos = prev_hall_pos = 0;
	hold_start_field();
	{
		uint8_t last = 0, same = 0;
		for (uint8_t i = 0; i < HALL_READ_TRIES && same < HALL_READ_STABLE; i++) {
			uint8_t h = read_hall();
			if (h == 0 || h == 7)
				same = 0;
			else if (h == last)
				same++;
			else
				same = 1;
			last = h;
			if (same < HALL_READ_STABLE)
				__delay32(HALL_READ_DELAY_CYCLES);
		}
		if (same >= HALL_READ_STABLE)
			hall_sync(last);
	}
}

void __attribute__((__interrupt__, auto_psv)) _AD1Interrupt(void)
{
	IFS0bits.AD1IF = 0;

	/* CH1 AN0 IA, CH2 AN1 VREF, CH3 AN2 IC. Zero current reads ~VREF */
	LED_RED_SetLow();
	curr_2 = ADC1BUF1;
	curr_1 = ADC1BUF3;
	vref = ADC1BUF2;

	/* 10-bit results, left-justified */
	int16_t ia = (int16_t)(curr_2 >> 6) - (int16_t)(vref >> 6);
	int16_t ic = (int16_t)(curr_1 >> 6) - (int16_t)(vref >> 6);

	if (!cal_done) {
		/* The PWM ISR holds zero volts until this finishes, so no current flows */
		static uint16_t n;
		static int32_t sum_a, sum_c;
		if (n >= CAL_SKIP) {
			sum_a += ia;
			sum_c += ic;
		}
		if (++n == CAL_SKIP + CAL_N) {
			off_a = (int16_t)((sum_a + CAL_N / 2) / CAL_N);
			off_c = (int16_t)((sum_c + CAL_N / 2) / CAL_N);
			cal_done = 1;
		}
	}
	ia -= off_a;
	ic -= off_c;
	foc_clarke_park(ia, ic, theta_q16, &meas_id, &meas_iq);

	static uint8_t div;
	if (++div >= TELEM_DIV) {
		telem_sample_t t;
		div = 0;
		t.flags = telem_flags | (cal_done ? 0x80 : 0);
		t.tick = tick16;
		t.ia = ia;
		t.ic = ic;
		t.id = meas_id;
		t.iq = meas_iq;
		t.theta_f = theta_f16;
		t.theta_q = theta_q16;
		t.amp = amp;
		TELEM_Push(&t);
	}
}

void __attribute__((interrupt, no_auto_psv)) _PWM1Interrupt()
{
	IFS5bits.PWM1IF = 0;

	if (!AD1CON1bits.DONE)
		return;
	LED_RED_SetHigh();
	AD1CON1bits.SAMP = 1;
}
void __attribute__((interrupt, no_auto_psv)) _PWM2Interrupt()
{
	IFS5bits.PWM2IF = 0;

	if (!AD1CON1bits.DONE)
		return;
	LED_RED_SetHigh();
	AD1CON1bits.SAMP = 1;
}

void __attribute__((interrupt, no_auto_psv)) _PWM3Interrupt()
{
	IFS6bits.PWM3IF = 0;

	// Faulty walty
	if (amp > 10) {
		amp = amp - 10;
	} else
		amp = 0;
}

void __attribute__((interrupt, no_auto_psv)) _PWMSpEventMatchInterrupt()
{
	IFS3bits.PSEMIF = 0;

	int32_t sin_val[3];
	uint16_t duty_c[3];
	//uint8_t hall_pos;
	uint8_t i;
	static uint8_t run_foc = 0;

	if (run_foc == 1) {
		start_foc = 1;
		run_foc = 0;
	} else
		run_foc++;
	adc_ran = 0;
	tick++;
	bigind += indinc;
	rotind += indinc;

	// Read all 3 hall sensors as a value from 0 to 7
	hall_pos = (((uint8_t)HALL_A_GetValue()) << 2) | (((uint8_t)HALL_B_GetValue()) << 1) | (((uint8_t)HALL_C_GetValue()) << 0);

	/* 0 / 7 invalid, keep last position */
	if (!hall_valid) {
		/* Startup found no valid hall state: sync on the first one that shows up */
		if (hall_pos != 0 && hall_pos != 7)
			hall_sync(hall_pos);
	} else if (hall_pos != 0 && hall_pos != 7) {
		curr_hall_pos = pos_LU[hall_pos - 1]; // Look up the phase from LUT
		if (curr_hall_pos != prev_hall_pos) { // Check if we have moved and decide to...
			if (dup_LU[prev_hall_pos] == curr_hall_pos)
				hall_delta++; // Increment, or
			if (ddn_LU[prev_hall_pos] == curr_hall_pos)
				hall_delta--;              // Decrement.
			prev_hall_pos = curr_hall_pos; // And overwrite old position
		}
	}

	// If hall sensors have changed, we re-lock phase and update speed
	if (hall_delta == 0) {
		/* No edge: after STALL_TICKS stop extrapolating and fall back to the static start field */
		if (++time_delta == STALL_TICKS)
			hold_start_field();
	} else {
		hall_speed = (hall_delta * 11930465) / time_delta;
		if (hall_delta > 0) {
			/* Forward (CCW): lock the field to the rotor and extrapolate between edges */
			indinc = hall_speed;
			bigind = HALL_FIELD_FWD + SECTOR_ANGLE * curr_hall_pos;
			rotind = HALL_Q + SECTOR_ANGLE * curr_hall_pos; /* edge = start of the sector */
			dir_ok = 1;
		} else {
			/* Backward (CW): keep a static forward-torque field, which brakes the rotor
			 * and turns it around, instead of following it */
			hold_start_field();
		}
		hall_delta = 0; // Reset delta
		time_delta = 1; // Also reset delta
	}

	{
		static uint8_t amp_div = 0;
		if (!hall_valid || !cal_done) {
			amp = 0; /* no hall state yet, or current offsets still being measured: zero voltage */
		} else if (time_delta > STALL_TICKS || !dir_ok) {
			amp = AMP_START; /* stalled: no ramp */
		} else {
			if (amp < AMP_START)
				amp = AMP_START;
			if (amp < AMP_MAX && ++amp_div >= AMP_RAMP_DIV) {
				amp_div = 0;
				amp++;
			}
		}
	}



	// Generating the phase and duty
	angle = (uint16_t)(bigind >> 16);
	// 2pi*#poles / #lookupsize * #of decimal points = 377
	// 2*pi*15/2^14/2^-16 = 377
	// 174 = 1/377 * 2^16

	get_table(angle + angleoffset, sin_val);

	int32_t min_val = INT32_MAX;
	for (int i = 0; i < 3; i++) {
		sin_val[i] *= amp;
		if (sin_val[i] < min_val) min_val = sin_val[i];
	}
	for (i = 0; i < 3; i++) {
		duty_c[i] = (uint16_t)(((uint32_t)(sin_val[i] - min_val)) >> 19);
	}

	PDC1 = duty_c[0];
	PDC2 = duty_c[1];
	PDC3 = duty_c[2];

	if (duty_c[0] > duty_c[1]) {
		TRIG1 = duty_c[0] + 500;
		PWMCON1bits.FLTIEN = 1;
		PWMCON2bits.FLTIEN = 0;
	} else {
		TRIG2 = (duty_c[0] >> 1) + (duty_c[1] >> 1) + 500;
		PWMCON1bits.FLTIEN = 0;
		PWMCON2bits.FLTIEN = 1;
	}

	/* bigind wraps every 60 electrical turns: *60 (mod 2^32) gives one turn per 2^32 */
	theta_f16 = (uint16_t)((bigind * 60UL) >> 16);
	theta_q16 = (uint16_t)((rotind * 60UL) >> 16);
	tick16 = (uint16_t)tick;
	telem_flags = (hall_pos & 0x07) | (dir_ok ? 0x08 : 0);
}
