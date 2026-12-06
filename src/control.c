#include <xc.h>
#include <libq.h>
#include <stdbool.h>
#include "control.h"
#include "pin_manager.h"
#include "svpwm.h"

/* Voltage amplitude (65000 FS) */
#define AMP_MAX (20000)
#define AMP_START (1500)   /* ~35 mOhm/phase motor */
#define AMP_RAMP_DIV (20)  /* ISR ticks per +1 amp */
#define STALL_TICKS (1000) /* 50 ms for stall detection */

/* Field angles (360 deg = 71582788) */
#define DEG_TO_BIGIND(d) ((uint32_t)((d) * 198841UL))
#define HALL_FIELD_FWD DEG_TO_BIGIND(320)
#define HALL_FIELD_REV DEG_TO_BIGIND(200)
#define HALL_FIELD_START DEG_TO_BIGIND(350)

volatile logdata_t logdata;

static uint8_t curr_hall_pos;
static uint8_t hall_pos;
static int32_t indinc;
static uint32_t bigind;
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

/* Hall position decoding lookups*/
static const uint8_t pos_LU[] = {2, 0, 1, 4, 3, 5};
static const int8_t dup_LU[] = {1, 2, 3, 4, 5, 0};
static const int8_t ddn_LU[] = {5, 0, 1, 2, 3, 4};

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
	over_f = 0;
	pwm_trigger = 1;

    uint8_t h = (((uint8_t)HALL_A_GetValue()) << 2) | (((uint8_t)HALL_B_GetValue()) << 1) | ((uint8_t)HALL_C_GetValue());
    if (h != 0 && h != 7) {
        curr_hall_pos = prev_hall_pos = pos_LU[h - 1];
        bigind = HALL_FIELD_START + 11930465UL * curr_hall_pos;
    } else {
        curr_hall_pos = prev_hall_pos = bigind = 0;
    }

    logdata.ready = 0;
}

void __attribute__((__interrupt__, auto_psv)) _AD1Interrupt(void)
{
    IFS0bits.AD1IF = false;

	/* CH1 AN0 IA, CH2 AN1 VREF, CH3 AN2 IC. Zero current reads ~VREF */
	LED_RED_SetLow();
	curr_2 = ADC1BUF1;
	curr_1 = ADC1BUF3;
	vref = ADC1BUF2;
}

void __attribute__((interrupt, no_auto_psv)) _PWM1Interrupt()
{
	IFS5bits.PWM1IF = false;

	if (!AD1CON1bits.DONE)
		return;
	LED_RED_SetHigh();
	AD1CON1bits.SAMP = 1;
}
void __attribute__((interrupt, no_auto_psv)) _PWM2Interrupt()
{
	IFS5bits.PWM2IF = false;

	if (!AD1CON1bits.DONE)
		return;
	LED_RED_SetHigh();
	AD1CON1bits.SAMP = 1;
}

void __attribute__((interrupt, no_auto_psv)) _PWM3Interrupt()
{
	IFS6bits.PWM3IF = false;

	// Faulty walty
	if (amp > 10) {
		amp = amp - 10;
	} else
		amp = 0;
}

void __attribute__((interrupt, no_auto_psv)) _PWMSpEventMatchInterrupt()
{
	IFS3bits.PSEMIF = false;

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

	// Read all 3 hall sensors as a value from 0 to 7
	hall_pos = (((uint8_t)HALL_A_GetValue()) << 2) | (((uint8_t)HALL_B_GetValue()) << 1) | (((uint8_t)HALL_C_GetValue()) << 0);

	/* 0 / 7 invalid, keep last position */
	if (hall_pos != 0 && hall_pos != 7) {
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
		time_delta++; // No update so we wait
	} else {
		hall_speed = (hall_delta * 11930465) / time_delta;
		indinc = hall_speed;
		if (hall_speed >= 0)
			bigind = HALL_FIELD_FWD + 11930465UL * (curr_hall_pos);
		else {
			bigind = HALL_FIELD_REV + 11930465UL * (curr_hall_pos);
		}
		hall_delta = 0; // Reset delta
		time_delta = 1; // Also reset delta
	}


	{
		static uint8_t amp_div = 0;
		if (amp < AMP_START)
			amp = AMP_START;
		if (time_delta > STALL_TICKS) {
			amp = AMP_START; /* stalled */
		} else if (amp < AMP_MAX && ++amp_div >= AMP_RAMP_DIV) {
			amp_div = 0;
			amp++;
		}
	}



	// Generating the phase and duty
	angle = (uint16_t)(bigind >> 16);
	// 2pi*#poles / #lookupsize * #of decimal points = 377
	// 2*pi*15/2^14/2^-16 = 377
	// 174 = 1/377 * 2^16

	get_table(angle + angleoffset, sin_val);

	for (i = 0; i < 3; i++) duty_c[i] = (uint16_t)(((uint32_t)((sin_val[i] * amp) + 1572864000)) >> 19);
    PDC1 = duty_c[0];
    PDC2 = duty_c[1];
    PDC3 = duty_c[2];
    PHASE1 = duty_c[0] >> 1;
    PHASE2 = duty_c[1] >> 1;
    PHASE3 = duty_c[2] >> 1;

	if (duty_c[0] > duty_c[1]) {
        TRIG1 = duty_c[0] + 500;
		PWMCON1bits.FLTIEN = 1;
		PWMCON2bits.FLTIEN = 0;
	} else {
		TRIG2 = (duty_c[0] >> 1) + (duty_c[1] >> 1) + 500;
		PWMCON1bits.FLTIEN = 0;
		PWMCON2bits.FLTIEN = 1;
	}

    if (!logdata.ready) {
        logdata.tick = tick;
        logdata.bigind = bigind;
        logdata.hall_speed = hall_speed;
        logdata.curr_1 = curr_1;
        logdata.curr_2 = curr_2;
        logdata.amp = amp;
        logdata.ready = 1;
    }
}
