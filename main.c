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
        Device            :  dsPIC33EV32GM103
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
#include "mcc_generated_files/system.h"
#include "mcc_generated_files/pin_manager.h"
#include "mcc_generated_files/uart1.h"

#include <stdio.h>

uint32_t tim;
char msg[256];
volatile uint16_t amp;
volatile uint16_t angle;
volatile uint16_t duty_c;
volatile uint32_t bigind;
/*
                         Main application
 */
void send_string(char* str) {
    while (*str != 0) {
        UART1_Write((uint8_t) *(str++));
    }
    return;
}
/*
void PWM_SpecialEvent_CallBack(void) { //PWM ISR
  
    
    if (amp < 25000) // MOAR VOLTAGES (In lieu of real torque controller)
        amp++; 
    bigind = amp;
    angle = (uint16_t) (bigind >> 16);
    duty_c = (uint16_t) (((uint32_t) ((20401 * amp) + 1572864000)) >> 19);
    PWM_DutyCycleSet(1, duty_c);
    PWM_PeriodSet(1, duty_c >> 1);
    PWM_TriggerCompareValueSet(1, duty_c);
} */
    
int main(void)
{
    // initialize the device
    SYSTEM_Initialize();

 
    tim = 0;
    amp = 0;
    PWM1H_SetHigh();
    PWM1L_SetLow();
    PWM2H_SetHigh();
    PWM2L_SetLow();
    PWM3H_SetHigh();
    PWM3L_SetLow();
    while (1)
    { //  if(tim >= 5242){
        sprintf(msg, "Hello Joe\r\n");  
        send_string(msg);
        LED_ORG_Toggle();
        
        PWM1H_Toggle();
        
        PWM1L_Toggle();
        
        PWM2H_Toggle();
        
        PWM2L_Toggle();
        
        PWM3H_Toggle();
        
        PWM3L_Toggle();
       
        tim = 0;
      
     

    //}
        tim++;
    }
        
    
    return 1; 
}
/**
 End of File
*/

