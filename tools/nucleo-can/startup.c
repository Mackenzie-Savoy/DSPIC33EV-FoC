/* Minimal Cortex-M0 startup for the STM32F042K6 */
#include <stdint.h>

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
int main(void);
void SysTick_Handler(void);
void USART2_IRQHandler(void);

void Reset_Handler(void)
{
	uint32_t *src = &_sidata, *dst = &_sdata;
	while (dst < &_edata)
		*dst++ = *src++;
	for (dst = &_sbss; dst < &_ebss;)
		*dst++ = 0;
	main();
	for (;;)
		;
}

static void Default_Handler(void)
{
	for (;;)
		;
}

/* Core exceptions plus the 32 device interrupts; only SysTick and USART2 (IRQ 28) are used */
__attribute__((section(".isr_vector"), used)) static void (*const vectors[16 + 32])(void) = {
	[0] = (void (*)(void))&_estack,
	[1] = Reset_Handler,
	[2] = Default_Handler,  /* NMI */
	[3] = Default_Handler,  /* HardFault */
	[11] = Default_Handler, /* SVC */
	[14] = Default_Handler, /* PendSV */
	[15] = SysTick_Handler,
	[16 + 28] = USART2_IRQHandler,
};
