/* startup.c - vetor de interrupcoes e Reset_Handler para STM32F411 */
#include <stdint.h>

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
extern int main(void);
void TIM3_IRQHandler(void);

void Reset_Handler(void);
void Default_Handler(void) { while (1) { } }

void Reset_Handler(void)
{
  /* FPU ligada (CP10/CP11 acesso total) antes de qualquer conta em float */
  *(volatile uint32_t *)0xE000ED88 |= (0xFu << 20);
  __asm volatile ("dsb\n isb");

  uint32_t *src = &_sidata, *dst = &_sdata;
  while (dst < &_edata) *dst++ = *src++;
  for (dst = &_sbss; dst < &_ebss; ) *dst++ = 0;

  main();
  while (1) { }
}

/* 16 excecoes do nucleo + 86 IRQs do F411; TIM3 = IRQ 29 */
__attribute__((section(".isr_vector"), used))
void (* const vetor[16 + 86])(void) =
{
  (void (*)(void))&_estack,
  Reset_Handler,
  Default_Handler, Default_Handler, Default_Handler, Default_Handler,
  Default_Handler, 0, 0, 0, 0,
  Default_Handler, Default_Handler, 0,
  Default_Handler, Default_Handler,
  [16 ... 16 + 85] = Default_Handler,
  [16 + 29] = TIM3_IRQHandler,
};
