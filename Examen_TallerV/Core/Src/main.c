/* Core/Src/main.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Punto de entrada del programa. Inicializa la HAL, el reloj y el heartbeat,
 * y delega la preparación y el trabajo continuo a la aplicación seleccionada
 * por CMake mediante app_init() y app_loop().
 * Este archivo es igual para todas las etapas y no se mueve de lugar: el CMake
 * que regenera la extensión lo tiene listado aquí. Para cambiar de etapa se
 * cambia APP, no main.c.
 *
 * Qué hace el sistema (Examen Taller V, NUCLEO-F411RE a 100 MHz): terminal
 * serie con 14 comandos (help los muestra), joystick leído por el ADC, reloj
 * DS1307 y LCD 20x4 por I2C, servo SG90 por PWM, captura de 512 muestras del
 * ADC y salida de reloj MCO1. El LED de PH1 parpadea a 2 Hz mientras la CPU
 * funciona: si se detiene, el programa está atascado.
 *
 * Conexiones (pin del micro / pin del header Arduino de la Nucleo):
 *   LED de estado           PH1             LED del shield, salida (TIM4)
 *   Terminal                PA2 / PA3       USART2 TX/RX por el ST-LINK (USB), 115200 8N1
 *   MCO1                    PA8 (D7)        salida de reloj, al osciloscopio
 *   Joystick VRx (eje Y)    PA4 (A2)        ADC1_IN4; A0 (PA0) se dañó
 *   Joystick VRy (eje X)    PA1 (A1)        ADC1_IN1
 *   Joystick SW             PA10 (D2)       EXTI10 con pull-up interno
 *   Joystick VCC / GND      3V3 / GND
 *   I2C1 SCL / SDA          PB8 (D15) / PB9 (D14)   bus compartido por el RTC y el LCD
 *   RTC DS1307 (0x68)       VCC a 5V, GND, SDA, SCL; SQ con pull-up de 10 kOhm a 3,3 V
 *   LCD 20x4 PCF8574 (0x21) VCC a 5V, GND, SDA, SCL
 *   Servo SG90              señal en PA6 (D12, TIM3_CH1); rojo a 5 V externos,
 *                           marrón a GND común con la Nucleo
 *   Generador de señales    PA4 (A2) o PA1 (A1), con 1 kOhm en serie y siempre
 *                           entre 0 y 3,3 V
 *   Cristal LSE             PC14 / PC15     no usar como GPIO
 *
 * Recursos internos: TIM2 dispara el ADC (TRGO), TIM3 genera el PWM del servo
 * y TIM4 el latido del LED. DMA1 streams 5 y 6 para la UART, DMA2 stream 0
 * para el ADC. Reloj: HSI 16 MHz -> PLL -> 100 MHz (ver system.c).
 */
#include "stm32f4xx_hal.h"   /* HAL_Init() */
#include "system.h"          /* SystemClock_Config() */
#include "heartbeat.h"       /* heartbeat_init() */
#include "app.h"             /* app_init() y app_loop() de la etapa elegida */

/* La ejecuta el microcontrolador al arrancar. Tras inicializar el sistema,
 * llama una vez a app_init() y luego atiende app_loop() continuamente.
 * Ojo: el orden importa. HAL_Init() arranca el SysTick; el reloj se
 * configura antes del latido y de la aplicación porque ellos calculan sus
 * preescaladores y baudios con la frecuencia que haya en ese momento.
 */
int main(void)
{
    HAL_Init();             /* SysTick de 1 ms, agrupación de prioridades del NVIC y caché de flash */
    SystemClock_Config();   /* HSI -> PLL -> 100 MHz, LSE y MCO1 (ver system.c) */
    heartbeat_init(250U);   /* cambia el LED de PH1 cada 250 ms = parpadeo de 2 Hz */
    app_init();             /* la aporta la etapa seleccionada */

    while (1) {
        app_loop();         /* la aporta la etapa seleccionada; nunca se sale de este bucle */
    }
}
