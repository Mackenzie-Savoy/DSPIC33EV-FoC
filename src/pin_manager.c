/**
  PIN MANAGER Generated Driver File

  @Company:
	Microchip Technology Inc.

  @File Name:
	pin_manager.c

  @Summary:
	This is the generated manager file for the PIC24 / dsPIC33 / PIC32MM MCUs device.  This manager
	configures the pins direction, initial state, analog setting.
	The peripheral pin select, PPS, configuration is also handled by this manager.

  @Description:
	This source file provides implementations for PIN MANAGER.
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
	Section: Includes
*/

#include <xc.h>
#include <stdio.h>
#include "pin_manager.h"

/**
 Section: Driver Interface Function Definitions
*/
void PIN_MANAGER_Initialize(void)
{
	/****************************************************************************
	* Setting the Output Latch SFR(s)
	***************************************************************************/
	LATA = 0x0000;
	LATB = 0x0000; // gates low
	LATC = 0x0000;

	/****************************************************************************
	* Setting the GPIO Direction SFR(s)
	***************************************************************************/
	TRISA = 0x0117;
	TRISB = 0x03CD; // RB7 HALLA, RB8 HALLC in; RB5 (TP4) out for U1TX telemetry
	TRISC = 0x0101; // RC0 C1RX, RC8 HALLB inputs; RC1 C1TX out

	/****************************************************************************
	* Setting the Weak Pull Up and Weak Pull Down SFR(s)
	***************************************************************************/
	CNPDA = 0x0000;
	CNPDB = 0x0000;
	CNPDC = 0x0000;
	CNPUA = 0x0000;
	CNPUB = 0x0180; // pull-ups on HALLA (RB7), HALLC (RB8)
	CNPUC = 0x0100; // pull-up on HALLB (RC8)

	/****************************************************************************
	* Setting the Open Drain SFR(s)
	***************************************************************************/
	ODCA = 0x0000;
	ODCB = 0x0000;
	ODCC = 0x0000;

	/****************************************************************************
	* Setting the Analog/Digital Configuration SFR(s)
	***************************************************************************/
	ANSELA = 0x0697; // RA0 = AN0 IA, RA1 = AN1 VREF
	ANSELB = 0x0201; // RB0 = AN2 IC, RB9 TEMP; RB7/RB8 digital (hall)
	ANSELC = 0x02FC; // RC8 digital (hall)

	/****************************************************************************
	* Set the PPS
	***************************************************************************/
	__builtin_write_OSCCONL(OSCCON & 0xbf); // unlock PPS

	RPOR5bits.RP49R = 0x000E;   //RC1->ECAN1:C1TX
	RPOR1bits.RP37R = 0x0001;   //RB5 (TP4)->UART1:U1TX, telemetry probe point
	RPINR26bits.C1RXR = 0x0030; //RC0->ECAN1:C1RX
	RPINR7bits.IC1R = 0x0027;   //RB7 (RP39, HALL_A)->IC1: hall edge timestamps
	RPINR7bits.IC2R = 0x0038;   //RC8 (RP56, HALL_B)->IC2
	RPINR8bits.IC3R = 0x0028;   //RB8 (RP40, HALL_C)->IC3

	__builtin_write_OSCCONL(OSCCON | 0x40); // lock PPS
}

