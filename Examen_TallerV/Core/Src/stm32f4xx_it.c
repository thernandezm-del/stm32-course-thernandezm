/* Core/Src/stm32f4xx_it.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Manejadores de las excepciones del núcleo Cortex-M4 y del SysTick.
 * Los handlers de periféricos NO viven aquí: TIM4_IRQHandler está en
 * heartbeat.c, ADC_IRQHandler y DMA2_Stream0_IRQHandler en joystick.c,
 * EXTI15_10_IRQHandler en button.c (I2C1 no usa interrupciones), y
 * cada app.c tiene sus propios handlers de UART y DMA1. Si se repitieran aquí, el enlazador daría
 * "multiple definition".
 * Acá se usan los handlers que vienen por defecto en el startup para excepciones del nucleo, lo que se hace
 * es que vienen unas por defecto "weak" y se pueden crear unas nuevas si se usa el mismo nombre con el que
 * vienen en el statup.
 */
#include "stm32f4xx_hal.h"   /* HAL_IncTick() */

/* Interrupción no enmascarable. En el F411 la puede generar el sistema de
 * seguridad del reloj (CSS) si falla el HSE; este proyecto no lo usa.
 * Se queda en un bucle para que el depurador muestre que se llegó aquí.
 */
void NMI_Handler(void)
{
    while (1) {
    }
}

/* Falla grave: acceso a una dirección inválida, instrucción no válida, pila
 * desbordada, etc. Corre con prioridad por encima de todas las interrupciones
 * configurables, así que TIM4 (el LED de estado) ya no puede entrar.
 */
void HardFault_Handler(void)
{
    while (1) {        /* CPU atascada: el LED de PH1 deja de parpadear */
    }
}

/* Falla del administrador de memoria (MPU).
 * Ojo: MemManage, BusFault y UsageFault vienen deshabilitadas al arrancar;
 * mientras no se activen en SCB->SHCSR, estas fallas terminan en HardFault_Handler.
 */
void MemManage_Handler(void)
{
    while (1) {
    }
}

/* Falla de bus: un acceso a memoria o a un periférico que no respondió. */
void BusFault_Handler(void)
{
    while (1) {
    }
}

/* Falla de uso: instrucción indefinida, división por cero (si se activa), etc. */
void UsageFault_Handler(void)
{
    while (1) {
    }
}

/* Llamada al sistema (instrucción SVC). Sin RTOS no se usa, por eso está vacía. */
void SVC_Handler(void)
{
}

/* Monitor de depuración. No se usa; el depurador trabaja por SWD sin él. */
void DebugMon_Handler(void)
{
}

/* Cambio de contexto pendiente. Lo usaría un RTOS; aquí está vacía. */
void PendSV_Handler(void)
{
}

/* La HAL llama al handler del vector SysTick una vez por cada tick de 1 ms.
 * HAL_GetTick(), HAL_Delay() y sus esperas con timeout dependen de ese conteo.
 * Como este handler solo actualiza el tick, no debe bloquearse ni alargarse.
 * Ojo: el SysTick tiene la prioridad más baja (TICK_INT_PRIORITY = 15), así
 * que un HAL_Delay() dentro de una interrupción se quedaría esperando para siempre.
 */
void SysTick_Handler(void)
{
    HAL_IncTick();     /* suma 1 al contador de milisegundos de la HAL */
}

/*
 *Esta funciones es como dejar una base para muchas funciones que dependen de contar tiempo, lo que hace es alamacenar
 *ticks en un contador que me indicar tiempo de ejecución y con esto se pueden lograr muchas funciones como por ejemplo
 *un antirebote o timear un refresco de pantalla.
 */

/*
 * Como el micro no tiene HSE (High speed External 32kHz) entonces usa el HSI (High speed Internal 16MHz) entonces con el 
 * PLL (Phase Locked Loop) se puede multiplicar la frecuencia de reloj para que el micro trabaje a 100MHz. El HSI es un 
 * oscilador interno RC. El SysTick cuenta las cuentas del PLL, el systick tiene una prioridad baja como interrupción
 * para no interferir en el funcionamiento de otras, por esto se hacen cortas las interrupciones, para no perfer esos 
 * ticks. 
 */

