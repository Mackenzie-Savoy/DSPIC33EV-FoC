/**
  Generated main.c file from MPLAB Code Configurator

  @Company
    Microchip Technology Inc.

  @File Name
    main.c

  @Summary
    This is the generated main.c using PIC24 / dsPIC33 / PIC32MM MCUs.

  @Description
    This source file provides main entry point for system initialization and application code development.
    Generation Information :
        Product Revision  :  PIC24 / dsPIC33 / PIC32MM MCUs - 1.171.1
        Device            :  dsPIC33EV32GM103 (ported from the dsPIC33EP256MC506 MCLV-2 project)
    The generated drivers are tested against the following:
        Compiler          :  XC16 v1.70
        MPLAB 	          :  MPLAB X v5.50
 */

/*
    (c) 2020 Microchip Technology Inc. and its subsidiaries. You may use this
    software and any derivatives exclusively with Microchip products.

    THIS SOFTWARE IS SUPPLIED BY MICROCHIP "AS IS". NO WARRANTIES, WHETHER
    EXPRESS, IMPLIED OR STATUTORY, APPLY TO THIS SOFTWARE, INCLUDING ANY IMPLIED
    WARRANTIES OF NON-INFRINGEMENT, MERCHANTABILITY, AND FITNESS FOR A
    PARTICULAR PURPOSE, OR ITS INTERACTION WITH MICROCHIP PRODUCTS, COMBINATION
    WITH ANY OTHER PRODUCTS, OR USE IN ANY APPLICATION.

    IN NO EVENT WILL MICROCHIP BE LIABLE FOR ANY INDIRECT, SPECIAL, PUNITIVE,
    INCIDENTAL OR CONSEQUENTIAL LOSS, DAMAGE, COST OR EXPENSE OF ANY KIND
    WHATSOEVER RELATED TO THE SOFTWARE, HOWEVER CAUSED, EVEN IF MICROCHIP HAS
    BEEN ADVISED OF THE POSSIBILITY OR THE DAMAGES ARE FORESEEABLE. TO THE
    FULLEST EXTENT ALLOWED BY LAW, MICROCHIP'S TOTAL LIABILITY ON ALL CLAIMS IN
    ANY WAY RELATED TO THIS SOFTWARE WILL NOT EXCEED THE AMOUNT OF FEES, IF ANY,
    THAT YOU HAVE PAID DIRECTLY TO MICROCHIP FOR THIS SOFTWARE.

    MICROCHIP PROVIDES THIS SOFTWARE CONDITIONALLY UPON YOUR ACCEPTANCE OF THESE
    TERMS.
 */

/**
  Section: Included Files
 */

#include <math.h>
#include <stdio.h>
#include <libq.h>


#include "mcc_generated_files/system.h"
#include "mcc_generated_files/delay.h"
#include "mcc_generated_files/pwm.h"
#include "mcc_generated_files/pin_manager.h"
#include "mcc_generated_files/uart1.h"
#include "mcc_generated_files/adc1.h"

#include "svpwm.h"
#include "focalgo.h"

char msg[256];
volatile int32_t indinc;
volatile uint32_t bigind;
volatile uint16_t angle;
volatile uint16_t amp;
volatile uint8_t prev_hall_pos;
volatile uint8_t hall_pos;
volatile uint8_t curr_hall_pos;
volatile int32_t hall_delta;
volatile int32_t hall_speed;
volatile int32_t angleoffset;
volatile uint32_t tick;
volatile int32_t time_delta;
volatile uint8_t new_data;
volatile uint16_t curr_1;
volatile uint16_t curr_2;
volatile uint16_t vref;     // INA240 zero-current reference (U12), sampled with the currents
volatile uint8_t switching;
volatile uint8_t first_conv;
volatile uint8_t adc_ran;
volatile _Q16 mag_angle[3];
volatile uint8_t start_foc;
volatile uint8_t over_f;
volatile uint8_t pwm_trigger;

/* Hall position decoding LUPs*/
static const uint8_t pos_LU[] = {2, 0, 1, 4, 3, 5};
static const int8_t dup_LU[] = {1, 2, 3, 4, 5, 0}; 
static const int8_t ddn_LU[] = {5, 0, 1, 2, 3, 4}; 

/* Voltage amplitude (65000 FS) */
#define AMP_MAX          (20000)
#define AMP_START        (1500)    /* ~35 mOhm/phase motor */
#define AMP_RAMP_DIV     (20)      /* ISR ticks per +1 amp */
#define STALL_TICKS      (1000)    /* 50 ms for stall detection */

/* Field angles (360 deg = 71582788) */
#define DEG_TO_BIGIND(d) ((uint32_t) ((d) * 198841UL))
#define HALL_FIELD_FWD   DEG_TO_BIGIND(320)  
#define HALL_FIELD_REV   DEG_TO_BIGIND(200)  
#define HALL_FIELD_START DEG_TO_BIGIND(350)  

/* TODO: DEBUG LEVELS WILL DELETE */
#define BOARD_TEST_NONE       (0)
#define BOARD_TEST_UART_HELLO (1)  
#define BOARD_TEST_HALL_GATE  (2)  
#define BOARD_TEST BOARD_TEST_NONE

#if BOARD_TEST == BOARD_TEST_HALL_GATE

#define GATE_A_H (1u << 11) /* RB11 */
#define GATE_A_L (1u << 10) /* RB10 */
#define GATE_B_H (1u << 13) /* RB13 */
#define GATE_B_L (1u << 12) /* RB12 */
#define GATE_C_H (1u << 15) /* RB15 */
#define GATE_C_L (1u << 14) /* RB14 */
#define GATE_ALL     (GATE_A_H | GATE_A_L | GATE_B_H | GATE_B_L | GATE_C_H | GATE_C_L)
#define GATE_HIGHS   (GATE_A_H | GATE_B_H | GATE_C_H)

static const uint16_t hall_gate[8] = {0, GATE_A_H, GATE_A_L, GATE_B_H, GATE_B_L, GATE_C_H, GATE_C_L, 0};

/* Test that pulses the gates at 10kHz to verify operation */
static void hall_gate_test(void) {
    INTCON2bits.GIE = 0;
    IOCON1 = 0; =
    IOCON2 = 0;
    IOCON3 = 0;
    LATB &= ~GATE_ALL;
    uint16_t cycles = 0;
    uint8_t auto_step = 1;
    while (1) {
        uint8_t h = ((uint8_t) HALL_A_GetValue() << 2) | ((uint8_t) HALL_B_GetValue() << 1) | (uint8_t) HALL_C_GetValue();
        /* ~100 us per cycle */
        if (++cycles >= 10000) {
            cycles = 0;
            if (++auto_step > 6) auto_step = 1;
        }
        if (cycles == 0 || cycles == 5000) LED_RED_Toggle();
        /* 7 = No hall connected */
        if (h == 7) h = auto_step;
        uint16_t g = hall_gate[h];
        if (g) LED_ORG_SetHigh(); else LED_ORG_SetLow();
        if (g & GATE_HIGHS) {
            uint16_t low = g >> 1;
            LATB |= low;  DELAY_microseconds(5);
            LATB &= ~low; DELAY_microseconds(5);   /* dead time */
            LATB |= g;    DELAY_microseconds(40);
            LATB &= ~g;   DELAY_microseconds(50);
        } else {
            LATB |= g;    DELAY_microseconds(40);
            LATB &= ~g;   DELAY_microseconds(60);
        }
    }
}
#endif

void send_string(char* str) {
    while (*str != 0) {
        UART1_Write((uint8_t) *(str++));
    }
    return;
}

void ADC1_CallBack(void) {
    /* CH1 AN0 IA, CH2 AN1 VREF, CH3 AN2 IC. Zero current reads ~VREF */
    LED_RED_SetLow();
    curr_2 = ADC1BUF1;
    curr_1 = ADC1BUF3;
    vref = ADC1BUF2;

}

void PWM_Generator1_CallBack(void) {
    if (!AD1CON1bits.DONE)return;
    LED_RED_SetHigh();
    AD1CON1bits.SAMP = 1;
}
void PWM_Generator2_CallBack(void) {
    if (!AD1CON1bits.DONE)return;
    LED_RED_SetHigh();
    AD1CON1bits.SAMP = 1;
}

void PWM_Generator3_CallBack(void) {
    // Faulty walty
    if (amp > 10) {
        amp = amp - 10;
    } else amp = 0;
}

void PWM_SpecialEvent_CallBack(void) { //PWM ISR
    int32_t sin_val[3];
    uint16_t duty_c[3];
    //uint8_t hall_pos;
    uint8_t i;
    static uint8_t run_foc = 0;
    
    if(run_foc == 1){
        start_foc = 1;
        run_foc = 0;
    } else run_foc++;
    adc_ran = 0;
    tick++;
    bigind += indinc;

    // Read all 3 hall sensors as a value from 0 to 7
    hall_pos = (((uint8_t) HALL_A_GetValue()) << 2) | (((uint8_t) HALL_B_GetValue()) << 1) | (((uint8_t) HALL_C_GetValue()) << 0);
    
    /* 0 / 7 invalid, keep last position */
    if (hall_pos != 0 && hall_pos != 7) {
        curr_hall_pos = pos_LU[hall_pos - 1]; // Look up the phase from LUT
        if (curr_hall_pos != prev_hall_pos) { // Check if we have moved and decide to...
            if (dup_LU[prev_hall_pos] == curr_hall_pos) hall_delta++; // Increment, or
            if (ddn_LU[prev_hall_pos] == curr_hall_pos) hall_delta--; // Decrement.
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
        new_data = 1; // Let debug loop know we have data
        hall_delta = 0; // Reset delta
        time_delta = 1; // Also reset delta
    }


    {
        static uint8_t amp_div = 0;
        if (amp < AMP_START) amp = AMP_START;
        if (time_delta > STALL_TICKS) {
            amp = AMP_START;                         /* stalled */
        } else if (amp < AMP_MAX && ++amp_div >= AMP_RAMP_DIV) {
            amp_div = 0;
            amp++;
        }
    }
    



    // Generating the phase and duty
    angle = (uint16_t) (bigind >> 16);
    // 2pi*#poles / #lookupsize * #of decimal points = 377
    // 2*pi*15/2^14/2^-16 = 377
    // 174 = 1/377 * 2^16 
    
    get_table(angle+angleoffset, sin_val);
    
    for (i = 0; i < 3; i++) {
        duty_c[i] = (uint16_t) (((uint32_t) ((sin_val[i] * amp) + 1572864000)) >> 19);
        PWM_DutyCycleSet(i + 1, duty_c[i]);
        PWM_PeriodSet(i + 1, duty_c[i] >> 1);
    }

    if(duty_c[0] > duty_c[1]){
        PWM_TriggerCompareValueSet(1, duty_c[0] + 500);
        PWMCON1bits.FLTIEN = 1;
        PWMCON2bits.FLTIEN = 0;
    }
    else{
        PWM_TriggerCompareValueSet(2, (duty_c[0]>>1)+(duty_c[1]>>1) + 500);
        PWMCON1bits.FLTIEN = 0;
        PWMCON2bits.FLTIEN = 1;
    }
}

int main(void) {
    amp = 0;
    tick = 0;
    bigind = 0;
    curr_1 = 0;
    curr_2 = 0;
    time_delta = 1;
    prev_hall_pos = 0;
    curr_hall_pos = 0;
    hall_delta = 0;
    hall_speed = 0;
    new_data = 0;
    switching = 0;
    adc_ran = 0;
    mag_angle[0] = 0;
    mag_angle[1] = 0;
    mag_angle[2] = 0;
    start_foc = 0;
    over_f = 0;
    pwm_trigger = 1;

    SYSTEM_Initialize();

#if BOARD_TEST == BOARD_TEST_UART_HELLO
    while (1) {
        send_string("Hello world\r\n");
        LED_ORG_Toggle();
        DELAY_milliseconds(100);
    }
#elif BOARD_TEST == BOARD_TEST_HALL_GATE
    hall_gate_test();
#endif
    /* sync the field to the rotor before enabling PWM */
    {
        uint8_t h = (((uint8_t) HALL_A_GetValue()) << 2) | (((uint8_t) HALL_B_GetValue()) << 1) | ((uint8_t) HALL_C_GetValue());
        if (h != 0 && h != 7) {
            curr_hall_pos = prev_hall_pos = pos_LU[h - 1];
            bigind = HALL_FIELD_START + 11930465UL * curr_hall_pos;
        }
    }
    AD1CON1bits.ADON = 1; // Turn on the A/D converter
    AD1CON1bits.SAMP = 1; // trigger a little sample <3 <3 <3
    PWM_Enable();
    LED_ORG_SetLow();
    LED_RED_SetLow();

    while (1) {
            sprintf(msg, "%04X%04X: %04X %04X%04X %04X%04X %04X %04X\r\n",
                      tick,
                      amp,
                      hall_speed,
                      bigind,
                      curr_1,
                      curr_2);
             send_string(msg);
            new_data = 0;
    }
    return 1;
}

/**
 End of File
 */

