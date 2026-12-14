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
#define CDEG_TO_BIGIND(cd) ((int32_t)(cd) * 1988L) /* hundredths of a degree, 0.02% low */

/* Hall edge correction. The sensors are not 60 deg apart: the forward edge entering each
 * sector is at 60 deg * pos + edge_corr[pos], and the sector is sector_width[pos] wide.
 * Measured 2026-12-09 from telemetry at the 305 deg setting, ~250 rpm, 448 electrical
 * cycles in two captures (repeatable to ~0.2 deg). The corrections average to zero, so
 * HALL_FIELD_FWD and HALL_Q keep the meaning they had in the angle sweep.
 * Build with -DHALL_EDGE_CORR=0 for the plain 60 deg grid. */
#ifndef HALL_EDGE_CORR
#define HALL_EDGE_CORR 1
#endif
#if HALL_EDGE_CORR
static const int32_t edge_corr[6] = {
	CDEG_TO_BIGIND(-168), CDEG_TO_BIGIND(-134), CDEG_TO_BIGIND(265),
	CDEG_TO_BIGIND(-136), CDEG_TO_BIGIND(-201), CDEG_TO_BIGIND(371)};
static const uint32_t sector_width[6] = {
	CDEG_TO_BIGIND(6034), CDEG_TO_BIGIND(6399), CDEG_TO_BIGIND(5599),
	CDEG_TO_BIGIND(5935), CDEG_TO_BIGIND(6572), CDEG_TO_BIGIND(5461)};
#else
static const int32_t edge_corr[6] = {0, 0, 0, 0, 0, 0};
static const uint32_t sector_width[6] = {SECTOR_ANGLE, SECTOR_ANGLE, SECTOR_ANGLE,
					 SECTOR_ANGLE, SECTOR_ANGLE, SECTOR_ANGLE};
#endif

/* Rotor q axis in the current-measurement frame, as an angle at a forward hall edge.
 * The phase sensed on IA is the one PDC3 drives, and IC is on PDC1's phase (frame test,
 * 2026-12-09: with the rotor still, a voltage commanded in the drive-table frame produced
 * current 120 deg behind it). So the measurement frame is 120 deg behind the drive table:
 * the open-loop optimum of 305 deg in the drive table is 305 - 120 = 185 deg here. */
#ifndef HALL_Q_DEG
#define HALL_Q_DEG 185
#endif
#define MEAS_TO_DRIVE (21845u) /* +120 deg: measurement-frame angle -> drive-table angle */
#define HALL_Q DEG_TO_BIGIND(HALL_Q_DEG)

/* Current-offset calibration at power-up, output held at zero volts meanwhile */
#define CAL_SKIP (256)  /* ADC samples left to settle first */
#define CAL_N (1024)    /* ADC samples averaged */

/* ADC sample point. The PWM is centre-aligned: the pulses sit around PWM1's counter = 0 and
 * the middle of the zero vector is at counter = PHASE1 (6000). The phase current (inline
 * INA240) ramps several amps across the pulses with only 7.4 uH per phase, and for this
 * symmetric PWM it equals its period average at the middle of the zero vector. So the ADC is
 * triggered once per period there (10 kHz) */
#define ADC_TRIG (5910)
#define TELEM_DIV (1)   /* every ADC sample: 10 kHz frames */

/* Current control (FOC). FOC_MODE 0 keeps the open-loop drive (AMP_MAX, HALL_FIELD_FWD).
 * Units: currents in ADC counts (48.8 mA), voltages in duty counts (6000 = the supply,
 * 3.33 mV at 20 V), as the amplitude of the phase voltage.
 * Gains from the 2026-12-09 pulse test, corrected for the sensor sitting on the half-current
 * phase: L = 7.4 uH, R = 17 mOhm per phase (incl. MOSFETs).
 * Bandwidth 500 Hz: Kp = L w = 0.023 V/A, Ki = R w = 53 V/A/s, at 20 V and 10 kHz:
 *   Kp = 0.023 * 0.0488 / 0.00333 = 0.34 -> 87/256, Ki*Ts = 0.0053 * 14.65 = 0.078 -> 20/256
 * NOTE: the control ISR (PWM special event, master time base) runs at 20 kHz, not 10 kHz */
#ifndef FOC_MODE
#define FOC_MODE 1
#endif
#define FOC_KP (87)
#define FOC_KI (20)
#define FOC_VLIM (1000)     /* duty counts, 3.3 V at 20 V (was 430, the old AMP_MAX 8000). Hard ceiling 3464 = 6000/sqrt3 */
#define FOC_IQ_REF (82)     /* ADC counts: 4 A of torque current */
#define FOC_IQ_RAMP_DIV (50) /* PWM ticks per +1 count of the Iq ramp: 0 to 4 A in 0.2 s at 20 kHz */

/* Speed loop (FOC_MODE 1, SPEED_LOOP 1): runs every SPD_DIV control ticks (1 kHz; ticks are 20 kHz) and sets iq_ref.
 * Speed from the hall extrapolation step indinc (bigind per tick), capped by
 * sector width / time since the last edge so it falls when the rotor slows.
 *   rpm = indinc * 20000 * 60 / (DEG_TO_BIGIND(360) * 15 pole pairs) = indinc / 895
 * Plant from the 2026-12-10 q-axis sweep (4 A at 4 angles, friction vs speed):
 *   iq ~= 1.0 A + 0.0274 A/rpm, i.e. 1.78 rpm per count at DC.
 * Inertia from the foc-speed-1 steps (coast-down at iq = 0, and acceleration at 7.5 A):
 *   about 0.0024 A s/rpm (0.049 counts s/rpm), mechanical time constant ~0.09 s.
 * Kp = 2 counts/rpm: ~40 rad/s crossover. Ki/Kp = 1/0.09 s cancels the mechanical pole:
 *   Ki = 2 * 11 * 0.001 = 0.022 counts/rpm per 1 ms step -> 6/256.
 */
#ifndef SPEED_LOOP
#define SPEED_LOOP 1
#endif
#define SPD_DIV (20)          /* PWM ticks per speed-loop step */
#define BIGIND_PER_RPM (895)
#define SPD_KP (512)          /* Q8: 2 counts of iq per rpm of error */
#define SPD_KI (6)            /* Q8, per 1 ms step */
#define SPD_IQ_MAX (246)      /* ADC counts: 12 A (OC trip at 22 A) */
#define SPD_IQ_MIN (-41)      /* ADC counts: -2 A braking */
#define SPD_STEP_MS (2000)    /* test profile: each reference held this long, then the next */
static const int16_t spd_profile[] = {150, 250, 350, 450, 250}; /* rpm, CCW */

/* Diagnostic telemetry */
#ifndef DIAG_PARITY
#define DIAG_PARITY 0
#endif
#define OC_LIMIT (450)      /* ADC counts: 22 A on any phase */
#define OC_SAMPLES (3)   

/* Frame test build (FOC_MODE 1): set FRAME_TEST to 1. No current loop: a fixed, small voltage
 * of FRAME_TEST_V is applied along +d, +q, -d, -q of the rotor frame in turn, 1 s each, so the
 * telemetry shows which way each voltage pushes the measured id/iq. At ~0.15 V the current
 * stays near 5 A even at standstill; +q and -q turn the rotor slowly. Never ship with this set. */
#ifndef FRAME_TEST
#define FRAME_TEST 0
#endif
#if FRAME_TEST
#warning "FRAME_TEST build: fixed voltage steps, no current control"
#define FRAME_TEST_V (45)   /* duty counts: 0.15 V at 20 V */
#endif

/* Inductance test build: set L_TEST to 1. The motor is never driven: once a second, phase A
 * gets a fixed duty against B and C (both at zero) until the current reaches
 * L_TEST_LIMIT or L_TEST_TICKS have passed, then all three phases go back to zero volts.
 * The current rise on IA gives L, its level-off R. Never ship with this set. */
#ifndef L_TEST
#define L_TEST 0
#endif
#if L_TEST
#warning "L_TEST build: inductance test pulses only, the motor will not be driven"
#define L_TEST_DUTY (300)   /* of 6000: 5% of the supply across A vs B||C */
#define L_TEST_TICKS (20)   /* 1 ms at most (20 kHz ticks) */
#define L_TEST_PERIOD (10000) /* 1 s */
#define L_TEST_LIMIT (307)  /* ADC counts: 15 A */
static volatile uint8_t ltest_trip;
#endif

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
#if !FOC_MODE
static uint16_t angle;
#endif
static uint16_t amp;
static uint8_t prev_hall_pos;
static int32_t hall_delta;
static uint8_t exited_pos; /* sector left at the last forward edge */
static uint32_t sector_adv; /* field advance since the last forward edge */
static int32_t hall_speed;
#if !FOC_MODE
static int32_t angleoffset;
#endif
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
static volatile int16_t meas_id, meas_iq;
static volatile int16_t out_vd, out_vq; /* last FOC voltage command, duty counts */
static volatile uint8_t oc_fault;      /* latched: all MOSFETs held off until reset */
static volatile uint8_t adc_armed = 1; /* next PWM1 trigger may start a sample (see ADC_TRIG) */
#if FOC_MODE
static foc_pi_t pi_d = {FOC_KP, FOC_KI, 0};
static foc_pi_t pi_q = {FOC_KP, FOC_KI, 0};
static int16_t iq_ref;
#if SPEED_LOOP
static foc_pi_t pi_w = {SPD_KP, SPD_KI, 0};
static volatile int16_t spd_ref; /* rpm, for telemetry */
#endif
#endif

/* Every MOSFET off (override, data 0) and stays off: a fault with the motor turning must not
 * short it through the low sides */
static void all_off(void)
{
	IOCON1bits.OVRENH = 1;
	IOCON1bits.OVRENL = 1;
	IOCON2bits.OVRENH = 1;
	IOCON2bits.OVRENL = 1;
	IOCON3bits.OVRENH = 1;
	IOCON3bits.OVRENL = 1;
}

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
	rotind = HALL_Q + SECTOR_ANGLE * curr_hall_pos + edge_corr[curr_hall_pos] +
		 sector_width[curr_hall_pos] / 2; /* mid-sector: within half a sector */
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
	adc_armed = 1;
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
	if (cal_done && !oc_fault) {
		static uint8_t oc_n;
		int16_t ib = -(ia + ic);
		if (ia > OC_LIMIT || ia < -OC_LIMIT || ic > OC_LIMIT || ic < -OC_LIMIT || ib > OC_LIMIT || ib < -OC_LIMIT) {
			if (++oc_n >= OC_SAMPLES) {
				all_off();
				oc_fault = 1;
				LED_ORG_SetHigh();
			}
		} else
			oc_n = 0;
	}
#if DIAG_PARITY
	static int16_t prev_ia, prev_ic;
#endif
#if L_TEST
	if (ia > L_TEST_LIMIT || ia < -L_TEST_LIMIT)
		ltest_trip = 1;
#endif
	{
		int16_t d, q;
		foc_clarke_park(ia, ic, theta_q16, &d, &q);
		meas_id = d;
		meas_iq = q;
	}

	static uint8_t div;
	if (++div >= TELEM_DIV) {
		telem_sample_t t;
		div = 0;
		t.flags = telem_flags | (cal_done ? 0x80 : 0) | (oc_fault ? 0x10 : 0) | (FOC_MODE ? 0x40 : 0) |
			  ((FOC_MODE && SPEED_LOOP) ? 0x20 : 0);
		t.tick = tick16;
		t.ia = ia;
		t.ic = ic;
#if DIAG_PARITY
		t.id = prev_ia;
		t.iq = prev_ic;
#else
		t.id = meas_id;
		t.iq = meas_iq;
#endif
		t.theta_q = theta_q16;
#if FOC_MODE
#if SPEED_LOOP
#if DIAG_PARITY
		t.theta_f = (uint16_t)iq_ref;
#else
		t.theta_f = (uint16_t)spd_ref; /* speed-loop frames: reference rpm in place of vd */
#endif
#else
		t.theta_f = (uint16_t)out_vd; /* FOC frames */
#endif
		t.amp = (uint16_t)out_vq;
#else
		t.theta_f = theta_f16;
		t.amp = amp;
#endif
		TELEM_Push(&t);
	}
#if DIAG_PARITY
	prev_ia = ia;
	prev_ic = ic;
#endif
}

void __attribute__((interrupt, no_auto_psv)) _PWM1Interrupt()
{
	IFS5bits.PWM1IF = 0;

	if (!adc_armed || !AD1CON1bits.DONE)
		return; /* the second TRIG1 match of this period, or a conversion still running */
	adc_armed = 0;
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

#if !FOC_MODE
	int32_t sin_val[3];
#endif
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
	/* Extrapolate between edges: if the rotor slows,
	 * the field waits at the next edge */
	if (sector_adv < sector_width[curr_hall_pos]) {
		bigind += indinc;
		rotind += indinc;
		sector_adv += indinc;
	}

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
			if (dup_LU[prev_hall_pos] == curr_hall_pos) {
				hall_delta++; // Increment, or
				exited_pos = prev_hall_pos;
			}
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
		if (hall_delta == 1)
			hall_speed = sector_width[exited_pos] / time_delta; /* measured width of the sector just crossed */
		else
			hall_speed = (hall_delta * (int32_t)SECTOR_ANGLE) / time_delta;
		if (hall_delta > 0) {
			/* Forward (CCW): lock the field to the rotor and extrapolate between edges */
			uint32_t edge = SECTOR_ANGLE * curr_hall_pos + edge_corr[curr_hall_pos];
			indinc = hall_speed;
			bigind = HALL_FIELD_FWD + edge;
			rotind = HALL_Q + edge; /* edge = start of the sector */
			sector_adv = 0;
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



#if FOC_MODE
	if (!hall_valid || !cal_done) {
		/* zero volts, nothing remembered */
		pi_d.integ = pi_q.integ = 0;
		iq_ref = 0;
#if SPEED_LOOP
		pi_w.integ = 0;
		spd_ref = 0;
#endif
		out_vd = out_vq = 0;
		duty_c[0] = duty_c[1] = duty_c[2] = 0;
	} else {
		static uint8_t ramp_div;
		int16_t vd, vq, vq_lim, v[3], vmin;
		uint16_t th;

#if SPEED_LOOP && !FRAME_TEST
		if (++ramp_div >= SPD_DIV) {
			static uint16_t ms;
			static uint8_t step;
			int32_t s = 0;
			int16_t err;

			ramp_div = 0;
			if (++ms >= SPD_STEP_MS) {
				ms = 0;
				if (++step >= sizeof spd_profile / sizeof spd_profile[0])
					step = 0;
			}
			spd_ref = spd_profile[step];

			if (dir_ok && time_delta < STALL_TICKS) {
				int32_t cap = (int32_t)(sector_width[curr_hall_pos] / (uint32_t)time_delta);
				s = indinc < cap ? indinc : cap; /* no edge for longer than the last sector took: slowing */
			}
			/* backward or stalled reads as 0 rpm: full forward torque */
			err = spd_ref - (int16_t)(s / BIGIND_PER_RPM);
			iq_ref = foc_pi_range(&pi_w, err, SPD_IQ_MIN, SPD_IQ_MAX);
		}
#else
		if (iq_ref < FOC_IQ_REF && ++ramp_div >= FOC_IQ_RAMP_DIV) {
			ramp_div = 0;
			iq_ref++;
		}
#endif
#if FRAME_TEST
		{
			static uint16_t ft;
			uint8_t step = (uint8_t)((ft / 10000u) & 3u);
			if (++ft >= 40000u)
				ft = 0;
			vd = step == 0 ? FRAME_TEST_V : step == 2 ? -FRAME_TEST_V : 0;
			vq = step == 1 ? FRAME_TEST_V : step == 3 ? -FRAME_TEST_V : 0;
			(void)vq_lim;
		}
#else
		/* d first (id = 0), q gets what is left of the voltage circle */
		vd = foc_pi(&pi_d, 0 - meas_id, FOC_VLIM);
		vq_lim = (int16_t)foc_isqrt((uint32_t)((int32_t)FOC_VLIM * FOC_VLIM - (int32_t)vd * vd));
		vq = foc_pi(&pi_q, iq_ref - meas_iq, vq_lim);
#endif
		out_vd = vd;
		out_vq = vq;

		/* Voltage applies over the next period: aim one tick ahead */
		th = (uint16_t)(((rotind + (uint32_t)indinc) * 60UL) >> 16) + MEAS_TO_DRIVE; /* into the drive frame */
		/* Phase i at th + i*120 deg, as the open-loop table: v = vq sin - vd cos
		 * (d axis is 90 deg behind q, positive id = current lagging q) */
		vmin = INT16_MAX;
		for (i = 0; i < 3; i++) {
			uint16_t a = th + (uint16_t)(i * 21845u);
			v[i] = (int16_t)(((int32_t)vq * foc_sin(a) - (int32_t)vd * foc_cos(a)) >> 15);
			if (v[i] < vmin)
				vmin = v[i];
		}
		/* Lowest phase at 0 duty: same line voltages, full range (as the open-loop drive) */
		for (i = 0; i < 3; i++)
			duty_c[i] = (uint16_t)(v[i] - vmin);
	}
#else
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

#endif

#if L_TEST
	{
		static uint16_t t;
		uint8_t on;
		amp = 0;
		if (!cal_done)
			t = 0;
		else if (++t >= L_TEST_PERIOD)
			t = 0;
		if (t == 0)
			ltest_trip = 0;
		/* first pulse 1 s after calibration, then once a second */
		on = cal_done && t >= L_TEST_PERIOD - L_TEST_TICKS && !ltest_trip;
		duty_c[0] = on ? L_TEST_DUTY : 0;
		duty_c[1] = 0;
		duty_c[2] = 0;
		if (on)
			LED_ORG_SetHigh();
		else
			LED_ORG_SetLow();
	}
#endif
	PDC1 = duty_c[0];
	PDC2 = duty_c[1];
	PDC3 = duty_c[2];

	TRIG1 = ADC_TRIG; /* fixed; PWM_Initialize() runs after CONTROL_Initialize() and zeroes it */

	/* bigind wraps every 60 electrical turns: *60 (mod 2^32) gives one turn per 2^32 */
	theta_f16 = (uint16_t)((bigind * 60UL) >> 16);
	theta_q16 = (uint16_t)((rotind * 60UL) >> 16);
	tick16 = (uint16_t)tick;
	telem_flags = (hall_pos & 0x07) | (dir_ok ? 0x08 : 0);
}
