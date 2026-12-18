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
#define TELEM_DIV (2)   /* every 2nd ADC sample: 5 kHz frames (10 kHz drops frames) */

/* Current control (FOC). FOC_MODE 0 keeps the open-loop drive (AMP_MAX, HALL_FIELD_FWD).
 * Units: currents in ADC counts (48.8 mA), voltages in duty counts (6000 = the supply,
 * 3.33 mV at 20 V), as the amplitude of the phase voltage.
 * Gains from the 2026-12-09 pulse test, corrected for the sensor sitting on the half-current
 * phase: L = 7.4 uH, R = 17 mOhm per phase (incl. MOSFETs).
 * Bandwidth 500 Hz: Kp = L w = 0.023 V/A, Ki = R w = 53 V/A/s, at 20 V and 10 kHz:
 *   Kp = 0.023 * 0.0488 / 0.00333 = 0.34 -> 87/256, Ki*Ts = 0.0053 * 14.65 = 0.078 -> 20/256
 * NOTE: the control ISR runs at 20 kHz, not 10 kHz, so Ki per tick is halved to 10. */
#ifndef FOC_MODE
#define FOC_MODE 1
#endif
#define FOC_KP (87)
#define FOC_KI (10)
/* Voltage limit, duty counts. Widest pulse sqrt3 * 3000 = 5196 counts keeps the switching edges
 * clear of the ADC sample (ADC_TRIG). Hard ceiling 3464 = 6000/sqrt3. */
#define FOC_VLIM (3000)
#define VQ_LIM_K ((1L << 22) / (2 * FOC_VLIM)) /* 1 / 2V in Q22 */
#define FOC_IQ_REF (82)     /* ADC counts: 4 A of torque current */
#define FOC_IQ_RAMP_DIV (50) /* PWM ticks per +1 count of the Iq ramp: 0 to 4 A in 0.2 s at 20 kHz */

/* Speed loop (FOC_MODE 1, SPEED_LOOP 1): runs every SPD_DIV control ticks (1 kHz; ticks are 20 kHz) and sets iq_ref.
 * Speed: averaged over the last SPD_AVG_EDGES forward edges that fit in SPD_AVG_TICKS (at least
 * one), capped by sector width / time since the last edge so it falls when the rotor slows.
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
#define SPD_IQ_MAX (246)      /* ADC counts: 12 A (OC trip at 23.4 A) */
#define SPD_IQ_MIN (-41)      /* ADC counts: -2 A braking */
#define SPD_AVG_EDGES (6)     /* at most one electrical turn */
#define SPD_AVG_TICKS (100)   /* 5 ms */
#define SPD_RAMP (1867)       /* rpm/s at start-up (4000 rpm/s) CONTROL_SetRamp changes it */
#define SPD_MAX_RPM (1600)    /* internal rpm limit for setpoints (CCW only): 3428 real rpm */

#define MOTOR_POLE_PAIRS (7)
#define FW_POLE_PAIRS (15)
#define SPD_TIMEOUT_MS (500)  /* timeout for speed SP */

/* Diagnostic telemetry */
#ifndef DIAG_PARITY
#define DIAG_PARITY 0
#endif
#define OC_LIMIT (480)      /* ADC counts: 23.4 A on any phase (25A sats measurment)*/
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
static uint32_t edge_w[SPD_AVG_EDGES]; /* sector width (bigind) of the last forward edges ... */
static uint16_t edge_t[SPD_AVG_EDGES]; /* ... and the time each took, 1/16 tick (EDGE_T_SHIFT) */
static uint8_t edge_i, edge_n;
#define EDGE_T_SHIFT (4)

/* Rotor angle tracking between hall edges (FOC). Once HALL_PLL_EDGES forward edges have been
 * timed, rotind runs at the averaged speed and each edge only trims that speed, instead of
 * snapping the angle to the edge (the polling jitter caused d-axis current kicks). */
#ifndef HALL_PLL
#define HALL_PLL 1
#endif
#define HALL_PLL_EDGES (SPD_AVG_EDGES) /* a full electrical turn timed */
/* Share of each edge's error corrected over the next sector: 1/HALL_PLL_DIV */
#ifndef HALL_PLL_DIV
#define HALL_PLL_DIV (8)
#endif
#define HALL_PLL_MAX_ERR (SECTOR_ANGLE / 2) /* beyond this an edge is a miss */
/* Single edges can be well off, so the error used is clamped, the rate change limited, and
 * the angle only snaps to the edge after HALL_PLL_MISS misses in a row. */
#ifndef HALL_PLL_CLAMP
#define HALL_PLL_CLAMP (SECTOR_ANGLE / 6)   /* 10 deg */
#endif
#define HALL_PLL_RATE_LIM (16)              /* rate step at most 1/16 (6%) */
#define HALL_PLL_MISS (3)
/* Hall edge timestamps (FOC). Each hall line also feeds an input capture (IC1 A, IC2 B, IC3 C)
 * on FP, giving the exact time since the edge instead of assuming half a tick. Captures older
 * than HALL_IC_MAX_AGE fall back to half a tick. */
#ifndef HALL_IC
#define HALL_IC 1
#endif
#define HALL_IC_TICK (3000u)      /* FP cycles per 20 kHz tick */
#define HALL_IC_MAX_AGE (4500u)   /* 1.5 ticks */
/* Learned hall edge offsets (FOC). The edge errors repeat every mechanical turn (42 edges).
 * Each edge gets an offset learned from the PLL error and added to the edge position; the
 * mean is removed so HALL_Q keeps its meaning. Learning runs once, after HL_START_EDGES
 * tracked edges, for HL_LEARN_EDGES, then the table is frozen (continuous learning drifted). */
#ifndef HALL_LEARN
#define HALL_LEARN 1
#endif
#define HALL_MECH_EDGES (42)
#define HL_SHIFT (3)         /* learn 1/8 of the error per pass */
#define HL_START_EDGES (450) /* ~1 s at 300 rpm */
#define HL_LEARN_EDGES (16 * HALL_MECH_EDGES)
#ifndef HALL_PLL_DIV_RUN
#define HALL_PLL_DIV_RUN (4) /* HALL_PLL_DIV once the table is frozen */
#endif
#define HL_MAX ((int32_t)DEG_TO_BIGIND(8)) /* signed: compared with signed offsets */

/* Mechanical orders 1..HL_DROP_ORDERS are removed from the table when learning ends */
#ifndef HL_DROP_ORDERS
#define HL_DROP_ORDERS (2)
#endif
/* Diagnostic telemetry selectors for theta_f (first enabled wins) */
#ifndef TELEM_ISR_T
#define TELEM_ISR_T 1  /* longest control-ISR time since the last frame, FP cycles; bit 15 = overrun */
#endif
#ifndef TELEM_IC_AGE
#define TELEM_IC_AGE 0 /* capture age at the last forward edge, FP cycles (0xFFFF = fallback) */
#endif
#ifndef TELEM_PLL_E
#define TELEM_PLL_E 0  /* last PLL edge error, 0.01 deg */
#endif
#ifndef TELEM_VD
#define TELEM_VD 0     /* commanded vd */
#endif

/* Modulation. 0: lowest phase clamped at 0 duty. 1: centred SVPWM around 3000. */
#ifndef MOD_CENTERED
#define MOD_CENTERED 0
#endif

/* Harmonic compensation (FOC). Voltage disturbances at a fixed multiple of the rotor angle that
 * the current loop is too slow to reject. Each entry is hc_k times the electrical angle plus hc_m times
 * HC_M_ORDER per mechanical turn:
 *   k = +6, -6  back-EMF 5th and 7th harmonics
 *   k = -2      negative-sequence fundamental (phase imbalance), 1.5 A at 1550 rpm in hs-17
 *   k = -4      0.9 A from 900 rpm up in hs-17
 *   m = +1, -1  24 per mechanical turn (2x the 12 slots): 0.6 / 0.8 A at every speed in hs-19
 * For each entry the ADC ISR (10 kHz) demodulates the current error by e^-j.phase, integrates it
 * and publishes hc_out; the control ISR only adds hc_out e^j(phase + psi) to vd/vq, psi being the
 * current loop's modelled phase lag at that frequency (table for 6x electrical, indexed at
 * rpm * hc_f7 / 42, hc_f7 = frequency in 1/7 electrical; -psi for negative orders).
 * Active from HC_MIN_RPM. */
#ifndef HARM_COMP
#define HARM_COMP 1
#endif
#define HC_N (6)
#define HC_POLE_PAIRS (7)
#define HC_M_ORDER (24)
static const int8_t hc_k[HC_N] = {6, -6, -2, -4, 0, 0};
static const int8_t hc_m[HC_N] = {0, 0, 0, 0, 1, -1};
static const uint8_t hc_f7[HC_N] = {42, 42, 14, 28, HC_M_ORDER, HC_M_ORDER}; /* |7k + 24m| */
/* mechanical-order phase = HC_M_ORDER * (e_turn * 65536 + theta) / 7: per-turn offset + theta * 24/7 */
#define HC_M_MUL ((uint16_t)((HC_M_ORDER * 16384UL * 2 + HC_POLE_PAIRS) / (2 * HC_POLE_PAIRS))) /* 24/7 in Q14 */
#define HC_M_OFF(n) ((uint16_t)(((n) * HC_M_ORDER * 65536UL) / HC_POLE_PAIRS))
static const uint16_t hc_m_off[HC_POLE_PAIRS] = {HC_M_OFF(0), HC_M_OFF(1), HC_M_OFF(2), HC_M_OFF(3),
						 HC_M_OFF(4), HC_M_OFF(5), HC_M_OFF(6)};
#define HC_MIN_RPM (350)
#define HC_GAIN (32)       /* Q16 duty counts per current count per sample: ~30 ms to converge at 6x */
#define HC_MAX (80)        /* duty counts per component, per harmonic */
#ifndef HC_TRIM_DEG
#define HC_TRIM_DEG (0)    /* added to psi if the loop delay turns out different */
#endif
static const uint16_t hc_psi_tab[32] = { /* index rpm / 64 (at 6x); 65536 = 360 deg */
	49152, 53503, 57564, 61222, 64521, 2032, 4930, 7755, 10552, 13334, 16080, 18752,
	21305, 23704, 25932, 27985, 29876, 31620, 33237, 34744, 36159, 37494, 38764, 39976,
	41141, 42265, 43354, 44413, 45447, 46458, 47450, 48426};
static int32_t hc_a[HC_N][2];            /* [entry][real, imag], Q16 duty counts (ADC ISR only) */
static volatile int16_t hc_out[HC_N][2]; /* hc_a >> 16, read by the control ISR */
static volatile uint8_t hc_clear;        /* control ISR asks the ADC ISR to zero hc_a */
static volatile uint8_t hc_on;           /* set by the ADC ISR (harm_comp_params) */
static volatile uint16_t hc_po[HC_N];    /* output phase lead per entry: +-psi */
static volatile uint16_t theta_step16;   /* rotor angle per control tick, theta_q16 units */
static volatile uint16_t theta_m16;      /* mechanical-order phase, published with theta_q16 */
static uint8_t e_turn;                   /* electrical turn within the mechanical turn, 0..6 */
static volatile uint8_t adc_isr_busy; /* for the red LED busy marker */

static uint16_t hc_psi_at(int32_t rpm)
{
	uint16_t i, f;
	int16_t d;

	if (rpm >= 31 * 64)
		return hc_psi_tab[31];
	i = (uint16_t)(rpm >> 6);
	f = (uint16_t)(rpm & 63);
	d = (int16_t)(hc_psi_tab[i + 1] - hc_psi_tab[i]); 
	return hc_psi_tab[i] + (uint16_t)(((int32_t)d * f) >> 6);
}

/* HC_M_ORDER times the mechanical angle, from the electrical angle and turn count */
static inline uint16_t hc_mech_phase(uint16_t theta, uint8_t turn)
{
	return hc_m_off[turn] + (uint16_t)(__builtin_muluu(theta, HC_M_MUL) >> 14);
}

/* Speed-dependent part, from the ADC ISR every 10th sample */
static void harm_comp_params(void)
{
	/* rpm = indinc / 895 = theta_step16 * 65536 / (60 * 895) = theta_step16 * 1.2204 */
	int32_t rpm = (int32_t)(((uint32_t)theta_step16 * 19995u) >> 14);
	uint8_t k;

	if (!(HARM_COMP && edge_n >= HALL_PLL_EDGES && rpm >= HC_MIN_RPM)) {
		hc_on = 0;
		return;
	}
	for (k = 0; k < HC_N; k++) {
		/* rpm * f7 / 42 (65536 / 42 = 1560.4) */
		uint16_t psi = hc_psi_at((rpm * hc_f7[k] * 1560L) >> 16) + (uint16_t)((int32_t)HC_TRIM_DEG * 65536L / 360);
		hc_po[k] = (7 * hc_k[k] + HC_M_ORDER * hc_m[k]) < 0 ? (uint16_t)(0u - psi) : psi;
	}
	hc_on = 1;
}

/* ADC ISR: demodulates the current error (ed, eq) at the angles the next control tick will use,
 * integrates it and publishes hc_out. Half the entries per sample). */
static void harm_comp_demod(int16_t ed, int16_t eq, uint16_t theta, uint16_t theta_m)
{
	static uint8_t half;
	uint8_t k, n, end, on = hc_on;

	if (hc_clear) {
		for (k = 0; k < HC_N; k++)
			hc_a[k][0] = hc_a[k][1] = hc_out[k][0] = hc_out[k][1] = 0;
		hc_clear = 0;
		return;
	}
	half ^= 1;
	k = half ? 0 : HC_N / 2;
	end = k + HC_N / 2;
	for (; k < end; k++) {
		if (on) {
			uint16_t ph = (uint16_t)((int16_t)hc_k[k] * (int16_t)theta) + (uint16_t)((int16_t)hc_m[k] * (int16_t)theta_m);
			int16_t c = foc_cos(ph), sn = foc_sin(ph);
			hc_a[k][0] += (int32_t)(int16_t)((__builtin_mulss(ed, c) + __builtin_mulss(eq, sn)) >> 15) * (2 * HC_GAIN); /* e . e^-j ph */
			hc_a[k][1] += (int32_t)(int16_t)((__builtin_mulss(eq, c) - __builtin_mulss(ed, sn)) >> 15) * (2 * HC_GAIN);
		}
		for (n = 0; n < 2; n++) {
			if (!on)
				hc_a[k][n] -= hc_a[k][n] >> 6; /* fade out over ~13 ms */
			if (hc_a[k][n] > ((int32_t)HC_MAX << 16))
				hc_a[k][n] = (int32_t)HC_MAX << 16;
			else if (hc_a[k][n] < -((int32_t)HC_MAX << 16))
				hc_a[k][n] = -((int32_t)HC_MAX << 16);
			hc_out[k][n] = (int16_t)(hc_a[k][n] >> 16);
		}
	}
}

/* Control ISR: adds the compensation at electrical angle theta / mechanical phase theta_m */
static void harm_comp(uint16_t theta, uint16_t theta_m, int16_t* vd, int16_t* vq)
{
	uint8_t k;

	for (k = 0; k < HC_N; k++) {
		uint16_t po;
		int16_t c, sn, ar = hc_out[k][0], ai = hc_out[k][1];
		if (!ar && !ai)
			continue;
		po = (uint16_t)((int16_t)hc_k[k] * (int16_t)theta) + (uint16_t)((int16_t)hc_m[k] * (int16_t)theta_m) + hc_po[k];
		c = foc_cos(po);
		sn = foc_sin(po);
		*vd += (int16_t)((__builtin_mulss(ar, c) - __builtin_mulss(ai, sn)) >> 15);
		*vq += (int16_t)((__builtin_mulss(ar, sn) + __builtin_mulss(ai, c)) >> 15);
	}
}

static int32_t pll_e;    /* last PLL edge error, bigind (diagnostic) */

/* num / den on the hardware 32/16 divider (~20 cycles vs a few hundred for the library divide,
 * which made the control ISR overrun its tick). Falls back to the library divide if the
 * quotient does not fit. */
static uint32_t div_u32_u16(uint32_t num, uint16_t den)
{
	if (!den)
		return 0;
	if ((num >> 16) < den)
		return __builtin_divud(num, den); /* quotient fits 16 bits: exact */
	if ((num >> 22) < den)
		return (uint32_t)__builtin_divud(num >> 6, den) << 6; /* quotient >= 1024: <0.1% */
	return num / den;
}
#if HALL_IC && TELEM_ISR_T
static volatile uint16_t isr_max; /* longest control-ISR run since the last frame (diagnostic) */
#endif
#if HALL_LEARN
static int32_t hl_c[HALL_MECH_EDGES]; /* learned offset of each edge in the cycle, bigind */
static int32_t hl_sum;                /* sum of hl_c */
static int32_t hl_mean;               /* hl_sum / HALL_MECH_EDGES, updated only while learning */
static uint8_t hl_i;                  /* index of the edge last crossed */
static uint16_t hl_n;                 /* tracked edges seen, up to the end of learning */
static uint8_t hl_proj_done;          /* low orders removed (CONTROL_Service) */
static int32_t hl_corr(uint8_t i)
{
	return hl_c[i] - hl_mean;
}
#endif
#if HALL_IC
static uint8_t hall_raw_prev; /* last raw hall read, to see which line changed */
static uint16_t ic_age;       /* FP cycles from the edge to this tick's read; 0xFFFF unknown */
static uint16_t ic_age_edge;  /* ic_age at the last forward edge (diagnostic) */
static uint16_t edge_age_prev = 0xFFFFu; /* ic_age at the previous hall edge */

/* Newest capture per hall line. ic_drain runs every tick so the FIFOs never overflow;
 * ic_age_of returns FP cycles since the capture, 0xFFFF if none or stale. */
static uint16_t ic_last[3];
static uint8_t ic_have[3];
static void ic_drain(void)
{
	while (IC1CON1bits.ICBNE) { ic_last[0] = IC1BUF; ic_have[0] = 1; }
	while (IC2CON1bits.ICBNE) { ic_last[1] = IC2BUF; ic_have[1] = 1; }
	while (IC3CON1bits.ICBNE) { ic_last[2] = IC3BUF; ic_have[2] = 1; }
}
static uint16_t ic_age_of(uint8_t k)
{
	uint16_t now, age;
	if (!ic_have[k])
		return 0xFFFFu;
	now = (k == 0) ? IC1TMR : (k == 1) ? IC2TMR : IC3TMR;
	age = now - ic_last[k];
	ic_have[k] = 0;
	return age <= HALL_IC_MAX_AGE ? age : 0xFFFFu;
}
static void ic_init(void)
{
	/* free-running 16-bit timer on FP (ICTSEL 111), no sync (SYNCSEL 0), every edge (ICM 001) */
	IC1CON1 = 0; IC2CON1 = 0; IC3CON1 = 0;
	IC1CON2 = 0; IC2CON2 = 0; IC3CON2 = 0;
	IC1CON1bits.ICTSEL = 7; IC2CON1bits.ICTSEL = 7; IC3CON1bits.ICTSEL = 7;
	IC1CON1bits.ICM = 1; IC2CON1bits.ICM = 1; IC3CON1bits.ICM = 1;
	IEC0bits.IC1IE = 0; IEC0bits.IC2IE = 0; IEC2bits.IC3IE = 0;
	ic_drain();
	ic_have[0] = ic_have[1] = ic_have[2] = 0;
}
#endif
static uint8_t pll_miss; /* edges in a row beyond HALL_PLL_MAX_ERR */

/* Speed in bigind per tick from the newest timed edges, 0 if none */
static int32_t edge_speed(uint16_t max_ticks)
{
	uint32_t w = 0, n = 0, max_n = (uint32_t)max_ticks << EDGE_T_SHIFT;
	uint8_t k = 0, j = edge_i;

	while (k < edge_n) {
		j = j ? j - 1 : SPD_AVG_EDGES - 1;
		if (k && n + edge_t[j] > max_n)
			break;
		w += edge_w[j];
		n += edge_t[j];
		k++;
	}
	if (!n)
		return 0;
	if (n > 0xFFFFu) /* slow: below ~20 rpm */
		return (int32_t)div_u32_u16(w, (uint16_t)(n >> EDGE_T_SHIFT));
	return (int32_t)(div_u32_u16(w, (uint16_t)n) << EDGE_T_SHIFT);
}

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
static int32_t spd_ref_q8;       /* ramped reference, rpm * 256 */
#endif
#endif
#if SPEED_LOOP
static volatile int16_t spd_target; /* SP rpm, set over CAN */
static volatile int16_t spd_meas;   /* internal rpm, measured by the speed loop */
static volatile int16_t spd_ramp_q8 = SPD_RAMP * 256L / 1000; /* internal rpm * 256 per 1 ms step */
#endif
static uint8_t spd_timed_out;   /* setpoint timeout */
static uint8_t spd_armed;       /* a setpoint has arrived and the timeout is running */
static uint16_t spd_last_ms;    /* time of the last setpoint */
static uint16_t ms_now;         /* main-loop millisecond clock, from tick16 */
static volatile uint8_t isr_overrun; /* a control ISR ran past its tick */

/* CONTROL_CAP_N ADC samples of ia, ic, id, iq (counts), every cap_dec-th
 * ADC ISR (10 kHz), read out by the main loop over CAN */
#define CAP_IDLE (0)
#define CAP_RECORDING (1)
#define CAP_READY (2)
#define CAP_RING (3)            /* between captures: every sample into a ring */
#define CAP_POST (64)           /* samples kept after an overcurrent trip */
static int16_t cap_buf[CONTROL_CAP_N][4];
static volatile uint8_t cap_state = CAP_RING;
static uint16_t cap_i;          /* ADC ISR while recording */
static uint16_t cap_start;      /* index of the oldest sample once ready */
static uint8_t cap_dec = 1, cap_cnt, cap_post, cap_fault;
static int16_t cap_rpm_int;     /* internal rpm when the capture started */

#if FOC_MODE && HALL_LEARN
/* removes mechanical orders 1..HL_DROP_ORDERS from hl_c. */
static void hl_drop_low_orders(void)
{
	int32_t c[HALL_MECH_EDGES];
	uint8_t i, m;

	for (i = 0; i < HALL_MECH_EDGES; i++)
		c[i] = hl_c[i]; /* frozen */
	for (m = 1; m <= HL_DROP_ORDERS; m++) {
		int64_t a = 0, b = 0;
		for (i = 0; i < HALL_MECH_EDGES; i++) {
			uint16_t ph = (uint16_t)(((uint32_t)m * i * 65536UL) / HALL_MECH_EDGES);
			a += (int64_t)c[i] * foc_cos(ph);
			b += (int64_t)c[i] * foc_sin(ph);
		}
		/* component = (2/N) (a cos + b sin), cos/sin in Q15 */
		a = a * 2 / HALL_MECH_EDGES;
		b = b * 2 / HALL_MECH_EDGES;
		for (i = 0; i < HALL_MECH_EDGES; i++) {
			uint16_t ph = (uint16_t)(((uint32_t)m * i * 65536UL) / HALL_MECH_EDGES);
			c[i] -= (int32_t)((a * foc_cos(ph) + b * foc_sin(ph)) >> 30);
		}
	}
	for (i = 0; i < HALL_MECH_EDGES; i++) {
		__builtin_disi(0x3FFF);
		hl_c[i] = c[i];
		__builtin_disi(0);
	}
}
#endif

uint16_t CONTROL_Millis(void)
{
	static uint16_t last;
	static uint8_t rem;
	uint16_t t = tick16, d = (uint16_t)(t - last); /* 20 kHz */

	last = t;
	d += rem;
	ms_now += d / 20u;
	rem = (uint8_t)(d % 20u);
	return ms_now;
}

void CONTROL_Service(void)
{
	uint16_t now = CONTROL_Millis();

	if (spd_armed && (uint16_t)(now - spd_last_ms) > SPD_TIMEOUT_MS) {
		spd_armed = 0;
		spd_timed_out = 1;
#if SPEED_LOOP
		spd_target = 0;
#endif
	}
#if FOC_MODE && HALL_LEARN
	if (!hl_proj_done && hl_n >= HL_START_EDGES + HL_LEARN_EDGES) {
		hl_drop_low_orders();
		hl_proj_done = 1;
	}
#endif
}

void CONTROL_SetSpeed(int16_t rpm)
{
	int32_t r = ((int32_t)rpm * MOTOR_POLE_PAIRS + FW_POLE_PAIRS / 2) / FW_POLE_PAIRS;

	spd_last_ms = CONTROL_Millis();
	spd_armed = 1;
	spd_timed_out = 0;
#if SPEED_LOOP
	if (r < 0)
		r = 0;
	else if (r > SPD_MAX_RPM)
		r = SPD_MAX_RPM;
	spd_target = (int16_t)r;
#else
	(void)r;
#endif
}

uint8_t CONTROL_CaptureStart(uint8_t decimation)
{
	if (cap_state != CAP_RING && cap_state != CAP_IDLE)
		return 0; /* recording, or a capture waiting to be read out */
	cap_state = CAP_IDLE; /* the ADC ISR stops writing */
#if SPEED_LOOP
	cap_rpm_int = spd_meas;
#endif
	cap_dec = decimation ? decimation : 1;
	cap_cnt = cap_dec - 1; /* first sample at the next ADC ISR */
	cap_i = 0;
	cap_start = 0;
	cap_fault = 0;
	cap_state = CAP_RECORDING; /* last: the ADC ISR starts recording from here */
	return 1;
}

uint8_t CONTROL_CaptureReady(uint8_t* decimation, int16_t* rpm, uint16_t* trigger)
{
	if (cap_state != CAP_READY)
		return 0;
	*decimation = cap_dec;
	*rpm = (int16_t)(((int32_t)cap_rpm_int * FW_POLE_PAIRS) / MOTOR_POLE_PAIRS);
	*trigger = cap_fault ? CONTROL_CAP_N - CAP_POST : 0xFFFFu;
	return 1;
}

const int16_t* CONTROL_CaptureSample(uint16_t i)
{
	return cap_buf[(cap_start + i) & (CONTROL_CAP_N - 1)];
}

void CONTROL_CaptureDone(void)
{
	cap_dec = 1;
	cap_cnt = 0;
	cap_i = 0;
	cap_fault = 0;
	cap_state = CAP_RING; /* last */
}

void CONTROL_SetRamp(uint16_t rpm_per_s)
{
	if (rpm_per_s < CONTROL_RAMP_MIN)
		rpm_per_s = CONTROL_RAMP_MIN;
	else if (rpm_per_s > CONTROL_RAMP_MAX)
		rpm_per_s = CONTROL_RAMP_MAX;
#if SPEED_LOOP
	/* real rpm/s -> internal rpm (x 7/15) * 256 per 1 ms step */
	spd_ramp_q8 = (int16_t)(((uint32_t)rpm_per_s * MOTOR_POLE_PAIRS * 256u + FW_POLE_PAIRS * 500u) /
				(FW_POLE_PAIRS * 1000u));
#endif
}

void CONTROL_GetStatus(control_status_t* st)
{
#if FOC_MODE
	int16_t iq = iq_ref;
#else
	int16_t iq = 0;
#endif
	uint8_t f = 0;

#if SPEED_LOOP
	st->rpm = (int16_t)(((int32_t)spd_meas * FW_POLE_PAIRS) / MOTOR_POLE_PAIRS);
	st->target_rpm = (int16_t)(((int32_t)spd_target * FW_POLE_PAIRS) / MOTOR_POLE_PAIRS);
#else
	st->rpm = st->target_rpm = 0;
#endif
	/* 12 A = 246 counts: 4.878 cA per count */
	st->iq_ca = (int16_t)(((int32_t)iq * 1249) >> 8);
	if (oc_fault)
		f |= CONTROL_FLAG_OVERCURRENT;
	if (spd_timed_out)
		f |= CONTROL_FLAG_TIMEOUT;
	if (!hall_valid)
		f |= CONTROL_FLAG_NO_HALL;
	if (isr_overrun)
		f |= CONTROL_FLAG_ISR_OVERRUN;
#if FOC_MODE && HALL_LEARN
	if (!hl_proj_done)
		f |= CONTROL_FLAG_LEARNING;
#endif
	st->flags = f;
}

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
	edge_n = 0;
	pll_miss = 0;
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
#if HALL_IC
	ic_init();
	hall_raw_prev = read_hall();
#endif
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
	adc_isr_busy = 1;
	LED_RED_SetHigh(); /* red LED = a control ISR is running */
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
				if (cap_state == CAP_RING) { /* freeze ring after trip*/
					cap_post = CAP_POST;
					cap_fault = 1;
#if SPEED_LOOP
					cap_rpm_int = spd_meas;
#endif
				}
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
		if ((cap_state == CAP_RECORDING || cap_state == CAP_RING) && ++cap_cnt >= cap_dec) {
			int16_t* p = cap_buf[cap_i];
			cap_cnt = 0;
			p[0] = ia;
			p[1] = ic;
			p[2] = d;
			p[3] = q;
			if (++cap_i >= CONTROL_CAP_N) {
				cap_i = 0;
				if (cap_state == CAP_RECORDING)
					cap_state = CAP_READY;
			}
			if (cap_post && !--cap_post) {
				cap_start = cap_i; /* next to be overwritten */
				cap_state = CAP_READY;
			}
		}
	}
#if FOC_MODE
	{
		static uint8_t hp_div;
		if (++hp_div >= 10) { /* 1 kHz */
			hp_div = 0;
			harm_comp_params();
		}
		harm_comp_demod((int16_t)(0 - meas_id), (int16_t)(iq_ref - meas_iq), theta_q16 + theta_step16,
				theta_m16 + (uint16_t)(__builtin_muluu(theta_step16, HC_M_MUL) >> 14));
	}
#endif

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
#if HALL_IC && TELEM_ISR_T
		t.theta_f = isr_max;
		isr_max = 0;
#elif HALL_IC && TELEM_IC_AGE
		t.theta_f = ic_age_edge;
#elif TELEM_PLL_E
		t.theta_f = (uint16_t)(int16_t)(pll_e / 1988); /* diagnostic: PLL edge error, 0.01 deg */
#elif TELEM_VD
		t.theta_f = (uint16_t)out_vd;  /* diagnostic: commanded vd (duty counts) */
#else
		t.theta_f = (uint16_t)spd_ref; /* speed-loop frames: reference rpm in place of vd */
#endif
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
	adc_isr_busy = 0;
	LED_RED_SetLow();
}

void __attribute__((interrupt, no_auto_psv)) _PWM1Interrupt()
{
	IFS5bits.PWM1IF = 0;

	if (!adc_armed || !AD1CON1bits.DONE)
		return; /* the second TRIG1 match of this period, or a conversion still running */
	adc_armed = 0;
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
	LED_RED_SetHigh();
#if HALL_IC && TELEM_ISR_T
	uint16_t isr_t0 = IC1TMR;
#endif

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
	if (sector_adv < sector_width[curr_hall_pos] + (HALL_PLL ? SECTOR_ANGLE / 4 : 0)) {
		bigind += indinc;
		rotind += indinc;
		sector_adv += indinc;
	}

	// Read all 3 hall sensors as a value from 0 to 7
	hall_pos = (((uint8_t)HALL_A_GetValue()) << 2) | (((uint8_t)HALL_B_GetValue()) << 1) | (((uint8_t)HALL_C_GetValue()) << 0);
#if HALL_IC
	ic_drain();
	ic_age = 0xFFFFu;
	{
		uint8_t ch = hall_pos ^ hall_raw_prev;
		if (ch == 4) ic_age = ic_age_of(0);      /* A is bit 2 */
		else if (ch == 2) ic_age = ic_age_of(1); /* B */
		else if (ch == 1) ic_age = ic_age_of(2); /* C */
		hall_raw_prev = hall_pos;
	}
#endif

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
#if HALL_LEARN
		{
			int16_t k = (int16_t)hl_i + (int16_t)hall_delta;
			while (k < 0)
				k += HALL_MECH_EDGES;
			while (k >= HALL_MECH_EDGES)
				k -= HALL_MECH_EDGES;
			hl_i = (uint8_t)k;
		}
#endif
		if (hall_delta == 1)
			hall_speed = (int32_t)div_u32_u16(sector_width[exited_pos], (uint16_t)time_delta); /* measured width of the sector just crossed */
		else
			hall_speed = (hall_delta * (int32_t)SECTOR_ANGLE) / time_delta;
		if (hall_delta > 0) {
			/* Forward (CCW): lock the field to the rotor and extrapolate between edges */
			uint32_t edge = SECTOR_ANGLE * curr_hall_pos + edge_corr[curr_hall_pos];
#if HALL_LEARN
			int32_t hc_now = hl_corr(hl_i);
			edge += (uint32_t)hc_now;
#endif
			if (hall_delta == 1 && dir_ok) { /* a full sector, timed from the previous edge */
#if HALL_LEARN
				edge_w[edge_i] = sector_width[exited_pos] + hc_now -
						 hl_corr(hl_i ? hl_i - 1 : HALL_MECH_EDGES - 1);
#else
				edge_w[edge_i] = sector_width[exited_pos];
#endif
				{
					/* Sector time from the edge timestamps */
					int16_t corr = 0;
#if HALL_IC
					if (ic_age != 0xFFFFu && edge_age_prev != 0xFFFFu)
						corr = (int16_t)((__builtin_mulss((int16_t)(edge_age_prev - ic_age), 175) + 16384) >> 15); /* * 16 / 3000 */
#endif
					edge_t[edge_i] = (uint16_t)(((int16_t)time_delta << EDGE_T_SHIFT) + corr);
				}
				if (++edge_i >= SPD_AVG_EDGES)
					edge_i = 0;
				if (edge_n < SPD_AVG_EDGES)
					edge_n++;
			}
#if HALL_PLL
			if (hall_delta == 1 && dir_ok && edge_n >= HALL_PLL_EDGES) {
				/* Rotor travel since the edge: half a tick unless the capture gives the time */
				uint32_t since = (uint32_t)(indinc / 2);
#if HALL_IC
				ic_age_edge = ic_age;
				if (ic_age != 0xFFFFu)
					/* indinc * age / 3000: age as Q16 of a tick (65536 / 3000 = 22370 / 1024) */
					since = (((uint32_t)indinc >> 8) * (((uint32_t)ic_age * 22370u) >> 10)) >> 8;
#endif
				/* Angle error wrapped to +-half a turn (rotind is never reduced to one turn) */
				int16_t e16 = (int16_t)(((HALL_Q + edge + since - rotind) * 60UL) >> 16);
				int32_t e = ((int32_t)e16 * 34953L) >> 5; /* * 65536 / 60 without a divide */
				pll_e = e;
#if HALL_LEARN
				if (hl_n < HL_START_EDGES + HL_LEARN_EDGES)
					hl_n++;
				if (hl_n > HL_START_EDGES && hl_n < HL_START_EDGES + HL_LEARN_EDGES &&
				    e <= (int32_t)HALL_PLL_MAX_ERR && e >= -(int32_t)HALL_PLL_MAX_ERR) {
					/* e = edge + offset - estimate: steady +e means the offset is too large */
					int32_t c = hl_c[hl_i] - (e >> HL_SHIFT);
					if (c > HL_MAX)
						c = HL_MAX;
					else if (c < -HL_MAX)
						c = -HL_MAX;
					hl_sum += c - hl_c[hl_i];
					hl_c[hl_i] = c;
					hl_mean = (int32_t)__builtin_divsd(hl_sum >> 6, HALL_MECH_EDGES) << 6; /* hardware divide: |hl_sum| <= 42 * HL_MAX */
				}
#endif
				if ((e > (int32_t)HALL_PLL_MAX_ERR || e < -(int32_t)HALL_PLL_MAX_ERR) &&
				    ++pll_miss >= HALL_PLL_MISS) {
					/* consistently far off: lost, believe the edges */
					indinc = hall_speed;
					rotind = HALL_Q + edge;
					pll_miss = 0;
				} else {
					int32_t sp = edge_speed(0xFFFFu), dr, lim = sp >> 4; /* 1/HALL_PLL_RATE_LIM */
					if (e <= (int32_t)HALL_PLL_MAX_ERR && e >= -(int32_t)HALL_PLL_MAX_ERR)
						pll_miss = 0;
					if (e > (int32_t)HALL_PLL_CLAMP)
						e = HALL_PLL_CLAMP;
					else if (e < -(int32_t)HALL_PLL_CLAMP)
						e = -(int32_t)HALL_PLL_CLAMP;
#if HALL_LEARN
					/* hardware 32/16 divide, in units of 16 bigind so the quotient fits */
					dr = (int32_t)__builtin_divsd(e >> 4, (int16_t)((hl_n >= HL_START_EDGES + HL_LEARN_EDGES ? HALL_PLL_DIV_RUN : HALL_PLL_DIV) * time_delta)) << 4;
#else
					dr = e / (HALL_PLL_DIV * time_delta);
#endif
					if (dr > lim)
						dr = lim;
					else if (dr < -lim)
						dr = -lim;
					indinc = sp + dr;
				}
			} else
#endif
			{
				indinc = hall_speed;
				rotind = HALL_Q + edge; /* edge = start of the sector */
			}
			bigind = HALL_FIELD_FWD + edge;
			sector_adv = 0;
			dir_ok = 1;
		} else {
			/* Backward (CW): keep a static forward-torque field, which brakes the rotor
			 * and turns it around, instead of following it */
			hold_start_field();
		}
#if HALL_IC
		edge_age_prev = ic_age;
#endif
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



	{
		/* count electrical turns (mod 7) for the mechanical-order compensation */
		uint16_t th = (uint16_t)((rotind * 60UL) >> 16);
		if (th < 0x4000u && theta_q16 >= 0xC000u) {
			if (++e_turn >= HC_POLE_PAIRS)
				e_turn = 0;
		} else if (th >= 0xC000u && theta_q16 < 0x4000u)
			e_turn = e_turn ? e_turn - 1 : HC_POLE_PAIRS - 1;
		theta_q16 = th;
		theta_m16 = hc_mech_phase(th, e_turn);
	}

#if FOC_MODE
	if (!hall_valid || !cal_done) {
		/* zero volts, nothing remembered */
		pi_d.integ = pi_q.integ = 0;
		iq_ref = 0;
		hc_clear = 1;
#if SPEED_LOOP
		pi_w.integ = 0;
		spd_ref = 0;
		spd_ref_q8 = 0;
		spd_meas = 0;
#endif
		out_vd = out_vq = 0;
		duty_c[0] = duty_c[1] = duty_c[2] = 0;
	} else {
		static uint8_t ramp_div;
		int16_t vd, vq, vq_lim, v[3], vmin, vmax;
		uint16_t th;

#if SPEED_LOOP && !FRAME_TEST
		if (++ramp_div >= SPD_DIV) {
			int32_t s = 0, tgt;
			int16_t err;

			ramp_div = 0;
			/* Slew the reference toward the target at the ramp rate */
			int16_t step = spd_ramp_q8;
			tgt = (int32_t)spd_target << 8;
			if (spd_ref_q8 < tgt - step)
				spd_ref_q8 += step;
			else if (spd_ref_q8 > tgt + step)
				spd_ref_q8 -= step;
			else
				spd_ref_q8 = tgt;
			spd_ref = (int16_t)(spd_ref_q8 >> 8);

			if (dir_ok && time_delta < STALL_TICKS) {
				s = edge_speed(SPD_AVG_TICKS);
				if (!s)
					s = indinc;
				/* No edge for clearly longer than this sector should take: slowing, so bound the
				 * speed by the travel so far (compare, divide only then). */
				uint32_t lim = sector_width[curr_hall_pos] + (sector_width[curr_hall_pos] >> 2) + (uint32_t)s;
				if ((uint32_t)s * (uint32_t)time_delta > lim)
					s = (int32_t)div_u32_u16(lim, (uint16_t)time_delta);
			}
			/* backward or stalled reads as 0 rpm: full forward torque */
			spd_meas = (int16_t)(((uint32_t)s * 1171u) >> 20); /* / BIGIND_PER_RPM (895) */
			err = spd_ref - spd_meas;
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
		if (vd <= FOC_VLIM / 4 && vd >= -(FOC_VLIM / 4))
			/* sqrt(V^2 - vd^2) ~ V - vd^2 / 2V */
			vq_lim = FOC_VLIM - (int16_t)((__builtin_mulss(vd, vd) * (int32_t)VQ_LIM_K) >> 22);
		else
			vq_lim = (int16_t)foc_isqrt((uint32_t)((int32_t)FOC_VLIM * FOC_VLIM - (int32_t)vd * vd));
		vq = foc_pi(&pi_q, iq_ref - meas_iq, vq_lim);
		harm_comp(theta_q16, theta_m16, &vd, &vq);
		if (vd > FOC_VLIM)
			vd = FOC_VLIM;
		else if (vd < -FOC_VLIM)
			vd = -FOC_VLIM;
		if (vq > FOC_VLIM)
			vq = FOC_VLIM;
		else if (vq < -FOC_VLIM)
			vq = -FOC_VLIM;
#endif
		out_vd = vd;
		out_vq = vq;

		/* Voltage applies over the next period: aim one tick ahead */
		th = (uint16_t)(((rotind + (uint32_t)indinc) * 60UL) >> 16) + MEAS_TO_DRIVE; /* into the drive frame */
		/* Phase i at th + i*120 deg, as the open-loop table: v = vq sin - vd cos
		 * (d axis is 90 deg behind q, positive id = current lagging q) */
		{
			/* v(th + phi) = A cos(phi) + B sin(phi), A = vq sin - vd cos, B = vq cos + vd sin:
			 * two lookups instead of six */
			int16_t sn = foc_sin(th), c = foc_cos(th), A, B3;
			A = (int16_t)((__builtin_mulss(vq, sn) - __builtin_mulss(vd, c)) >> 15);
			B3 = (int16_t)((__builtin_mulss((int16_t)((__builtin_mulss(vq, c) + __builtin_mulss(vd, sn)) >> 15), 28378) + 16384) >> 15); /* * sqrt3/2 */
			v[0] = A;
			v[1] = (int16_t)(-(A >> 1) + B3);
			v[2] = (int16_t)(-(A >> 1) - B3);
		}
		vmin = v[0];
		vmax = v[0];
		for (i = 1; i < 3; i++) {
			if (v[i] < vmin)
				vmin = v[i];
			if (v[i] > vmax)
				vmax = v[i];
		}
#if MOD_CENTERED
		/* Centred SVPWM: all three phases switch every period around half duty */
		for (i = 0; i < 3; i++)
			duty_c[i] = (uint16_t)(v[i] - ((vmax + vmin) >> 1) + 3000);
#else
		/* Lowest phase at 0 duty: same line voltages, full range (as the open-loop drive) */
		for (i = 0; i < 3; i++)
			duty_c[i] = (uint16_t)(v[i] - vmin);
		(void)vmax;
#endif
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
	theta_step16 = (uint16_t)(((uint32_t)indinc * 60UL) >> 16);
	tick16 = (uint16_t)tick;
	telem_flags = (hall_pos & 0x07) | (dir_ok ? 0x08 : 0);
#if HALL_IC && TELEM_ISR_T
	{
		uint16_t d = IC1TMR - isr_t0;
		if (d > 0x7FFF)
			d = 0x7FFF;
		if (IFS3bits.PSEMIF) {
			d |= 0x8000;
			isr_overrun = 1;
		}
		if ((d & 0x7FFF) > (isr_max & 0x7FFF) || (d & 0x8000))
			isr_max = d | (isr_max & 0x8000);
	}
#endif
	if (!adc_isr_busy)
		LED_RED_SetLow(); /* else this preempted the ADC ISR, which clears it */
}
