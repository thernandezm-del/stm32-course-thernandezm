/* Core/common/system.h
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Declara las funciones comunes al arranque del proyecto: el reloj del
 * sistema (HSI -> PLL -> 100 MHz), el intento de encender el LSE, la salida
 * de reloj MCO1 (PA8) y el manejador de errores.
 * El reloj da la base de tiempo a USART2, al ADC y a los temporizadores
 * TIM2 (disparo del ADC) y TIM4 (LED de estado). Si una inicialización
 * falla, los módulos llaman a Error_Handler() para detener la ejecución.
 * Ojo: el LSE es la excepción: si no arranca NO se llama a Error_Handler();
 * solo se recuerda el resultado para informarlo en el mensaje de arranque.
 */
#ifndef SYSTEM_H
#define SYSTEM_H

#include <stdbool.h>   /* bool para el estado del LSE y el resultado del MCO */
#include <stdint.h>    /* uint32_t para fuentes, divisores y frecuencias */

/* main() la llama después de HAL_Init() y antes de iniciar los periféricos,
 * para que la UART y los temporizadores se configuren con su reloj definitivo.
 * Además intenta encender el LSE y deja MCO1 mostrando PLL / 5 = 20 MHz.
 * Ojo: si se llamara después, los baudios de la UART y los preescaladores de
 * los timers quedarían mal, porque se habrían calculado con el reloj de
 * arranque (HSI de 16 MHz) y no con los 100 MHz finales.
 */
void SystemClock_Config(void);
void Error_Handler(void);   /* La llama una rutina de inicialización ante
                             * un fallo que no puede resolver. Deshabilita
                             * las interrupciones enmascarables y no retorna. */

/* El mensaje de arranque y el comando info la llaman para saber si el cristal
 * LSE (32.768 kHz) arrancó. Devuelve true si el oscilador quedó listo. */
bool system_lse_is_ready(void);

/* Configura la salida MCO1 (PA8). source es RCC_MCO1SOURCE_HSI, _LSE o
 * _PLLCLK y divider es RCC_MCODIV_1 ... RCC_MCODIV_5. Devuelve false, sin
 * tocar el hardware, si se pide el LSE y el LSE no arrancó.
 * La usan SystemClock_Config() (PLL / 5 al arrancar) y system_mco_set().
 */
bool system_mco_config(uint32_t source, uint32_t divider);

/* Fuentes del MCO1 que permite el proyecto (punto 2 del examen). */
typedef enum {
    SYSTEM_MCO_HSI = 0,   /* oscilador interno RC de 16 MHz */
    SYSTEM_MCO_LSE,       /* cristal de 32.768 kHz (X2) */
    SYSTEM_MCO_PLL,       /* salida del PLL = SYSCLK = 100 MHz */
    SYSTEM_MCO_COUNT      /* cuántas fuentes hay; no es una fuente */
} system_mco_src_t;

#define SYSTEM_MCO_DIV_MAX  5U   /* MCO1PRE permite dividir entre 1, 2, 3, 4 o 5 */

/* Los comandos mcosrc y mcodiv la llaman: cambia la fuente y el divisor
 * (1 a 5) del MCO1. Devuelve false, sin tocar nada, si el divisor no es
 * válido o si se pide el LSE y el LSE no arrancó. */
bool system_mco_set(system_mco_src_t source, uint32_t divider);

/* Leen la configuración actual directamente de RCC_CFGR (no de una copia
 * en RAM), así siempre dicen lo que de verdad tiene el hardware. */
system_mco_src_t system_mco_get_source(void);
uint32_t system_mco_get_divider(void);     /* 1 a 5 */
uint32_t system_mco_get_hz(void);          /* frecuencia que sale por PA8 */
const char *system_mco_source_name(system_mco_src_t source);   /* "HSI", "LSE" o "PLL" */

/* Frecuencia que reciben los temporizadores de APB1 (TIM2, TIM3, TIM4).
 * La usan heartbeat.c y joystick.c para calcular sus preescaladores. */
uint32_t system_apb1_timer_clock_hz(void);

#endif
