/* Core/common/joystick.h
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Interfaz del ADC1 con sus dos canales: PA4 (IN4) y PA1 (IN1). TIM2 dispara
 * las conversiones a la frecuencia configurada y el DMA copia los resultados
 * sin que intervenga la CPU.
 * Dos usos:
 *   - Joystick: el DMA deja siempre el último par de muestras; joystick_read()
 *     lo entrega ya con los ejes del montaje (X = PA4, Y = PA1).
 *   - Captura (punto 5c del examen): 512 muestras seguidas de cada canal,
 *     guardadas por pin (PA4 y PA1), para presentarlas con adcdump (5d).
 */
#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <stdbool.h>   /* bool para los resultados */
#include <stdint.h>    /* uint16_t y uint32_t para muestras y frecuencias */

#define JOY_VREF_MV         3300U    /* referencia del ADC: VREF+ = 3,3 V en la Nucleo */
#define JOY_ADC_FULL_SCALE  4095U    /* el mayor resultado de 12 bits */
#define JOY_RATE_MIN_HZ     100U     /* frecuencia de muestreo mínima que acepta rate */
#define JOY_RATE_MAX_HZ     50000U   /* máxima: los 2 canales tardan 5,44 us, el periodo es de 20 us */
#define JOY_CAPTURE_LEN     512U     /* muestras por canal en una captura */

/* La aplicación la llama una vez desde app_init(). Configura ADC1, DMA2 y
 * TIM2 y arranca el muestreo continuo a 1 kHz; desde ahí no usa la CPU. */
void joystick_init(void);

/* El comando joy, el LCD y el servo la llaman desde el bucle principal.
 * Copia en x_raw y y_raw la última muestra de cada eje (0 a 4095), ya
 * intercambiados según el montaje. Devuelve false si el muestreo no se ha iniciado. */
bool joystick_read(uint16_t *x_raw, uint16_t *y_raw);

/* Convierte un valor crudo de 12 bits a milivoltios con aritmética entera:
 * mV = crudo x 3300 / 4095. */
uint32_t joystick_to_millivolts(uint16_t raw);

/* Cambia la frecuencia de muestreo (JOY_RATE_MIN_HZ a JOY_RATE_MAX_HZ).
 * Devuelve false si está fuera de rango, si hay una captura en curso o si
 * el ADC no está iniciado. */
bool joystick_set_rate(uint32_t rate_hz);

/* Frecuencia real de muestreo en Hz: 1 MHz / (ARR + 1). Puede diferir un
 * poco de la pedida, porque ARR es entero (30 kHz pedidos -> 30 303 Hz). */
uint32_t joystick_get_rate(void);

/* Valor actual del ARR de TIM2, para que rate lo informe. */
uint32_t joystick_get_arr(void);

/* Empieza una captura de JOY_CAPTURE_LEN muestras por canal. Regresa de
 * inmediato; el fin lo avisa joystick_capture_poll(). Devuelve false si ya
 * hay una en curso o si el ADC no está iniciado. */
bool joystick_capture_start(void);

/* app_loop() la llama en cada vuelta. Cuando la interrupción avisa que la
 * captura terminó, separa los canales en los dos arreglos, vuelve al modo
 * continuo y devuelve true (una sola vez por captura). */
bool joystick_capture_poll(void);

bool joystick_capture_busy(void);        /* true mientras se está capturando */
bool joystick_capture_available(void);   /* true si ya hay una captura completa */
uint32_t joystick_capture_rate(void);    /* frecuencia real con la que se hizo la captura */

/* Copia la muestra index (0 a 511) de cada canal de la última captura.
 * Devuelve false si index está fuera de rango o no hay captura. */
bool joystick_capture_get(uint16_t index, uint16_t *pa4_raw, uint16_t *pa1_raw);

#endif
