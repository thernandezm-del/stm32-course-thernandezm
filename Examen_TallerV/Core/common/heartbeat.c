/* Core/common/heartbeat.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Configura TIM4 para cambiar el LED de estado (PH1, el LED del shield) al
 * terminar cada intervalo y mostrar que la CPU sigue atendiendo el programa.
 * Provee inicio, ajuste y consulta del intervalo declarado en heartbeat.h,
 * además del handler de TIM4 y el callback de la HAL que conmuta el LED.
 * Ojo: PH1 normalmente es OSC_OUT (la salida hacia el cristal HSE). La placa
 * no tiene cristal HSE y el proyecto no lo usa, así que PH1 queda libre como
 * GPIO común (por eso se enciende el reloj de GPIOH).
 * Ojo: TIM4_IRQHandler y HAL_TIM_PeriodElapsedCallback viven aquí y en ningún
 * otro archivo; si quedaran también en otro .c el enlazador daría
 * "multiple definition".
 */
#include "stm32f4xx_hal.h"   /* HAL de TIM, GPIO, RCC y NVIC */
#include "heartbeat.h"       /* prototipos públicos y límites del intervalo */
#include "system.h"          /* Error_Handler() y system_apb1_timer_clock_hz() */

#define HB_TIM       TIM4          /* timer del LED de estado (16 bits, en APB1) */
#define HB_TICK_HZ   10000U        /* el contador avanza a 10 kHz: 1 tick = 0,1 ms */
#define HB_LED_PORT  GPIOH         /* puerto del LED del shield */
#define HB_LED_PIN   GPIO_PIN_1    /* PH1*/

static TIM_HandleTypeDef htim_hb;  /* static: solo este archivo puede tocarlo */
static volatile uint32_t hb_period_ms;   /* intervalo actual en ms, lo consulta el comando info */

/* main() la llama una vez tras configurar el reloj. Prepara GPIOH y TIM4,
 * habilita su interrupción y arranca el latido con el intervalo recibido.
 * Ojo: aquí no se valida el rango; con toggle_ms = 0 la resta del periodo
 * daría un ARR enorme. main() pasa 250 ms.
 */
void heartbeat_init(uint32_t toggle_ms)
{
    GPIO_InitTypeDef gpio = {0};   /* configuración del pin, todo en cero */

    /* 1. Relojes: GPIOH para el LED y TIM4 para el temporizador.
     * Van primero porque los registros de un periférico con el reloj
     * apagado ignoran las escrituras. */
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

    /* 2. Configura el pin del LED */
    gpio.Pin   = HB_LED_PIN;              /* PH1 */
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;     /* salida push-pull: el pin pone 0 V o 3,3 V */
    gpio.Pull  = GPIO_NOPULL;             /* una salida no necesita resistencia interna */
    gpio.Speed = GPIO_SPEED_FREQ_LOW;     /* un LED cambia lento, bordes suaves = menos ruido */
    HAL_GPIO_Init(HB_LED_PORT, &gpio);

    /* 3. Registros del timer */
    hb_period_ms = toggle_ms;             /* se guarda para que info pueda consultarlo */
    htim_hb.Instance               = HB_TIM;
    /* PSC: 100 MHz / 10 kHz - 1 = 9999; el -1 es porque el timer divide entre PSC + 1 */
    htim_hb.Init.Prescaler         = (system_apb1_timer_clock_hz() / HB_TICK_HZ) - 1U;
    htim_hb.Init.CounterMode       = TIM_COUNTERMODE_UP;     /* cuenta de 0 hasta el periodo */
    /* ARR: 10 ticks por ms; 250 ms -> 2500 ticks -> se carga 2499 (cuenta de 0 a 2499).
     * Ojo: TIM4 es de 16 bits, el ARR máximo es 65535 = 6,5 s; HEARTBEAT_MAX_MS (5 s) cabe. */
    htim_hb.Init.Period            = (toggle_ms * (HB_TICK_HZ / 1000U)) - 1U;
    htim_hb.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1; /* solo afecta a los filtros, no a la cuenta */
    /* Precarga del ARR: un periodo nuevo se aplica al terminar el actual, así
     * el contador nunca queda por encima del nuevo límite al cambiarlo. */
    htim_hb.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&htim_hb) != HAL_OK) {   /* escribe PSC y ARR en TIM4 */
        Error_Handler(); 
    }

    /* 4. Interrupción: primero el NVIC, luego se arranca el timer con su interrupción de actualización */
    /* Prioridad 3: en el NVIC un número menor es más urgente, así USART2 (2)
     * puede interrumpir al latido. El segundo argumento (subprioridad) no
     * tiene efecto, porque HAL_Init() deja todos los bits para la prioridad. */
    HAL_NVIC_SetPriority(TIM4_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);        /* el NVIC acepta las peticiones de TIM4 */
    if (HAL_TIM_Base_Start_IT(&htim_hb) != HAL_OK) {   /* activa UIE y pone a contar el timer */
        Error_Handler();
    }
}

/* Cambia el intervalo del latido. Acepta solo valores del rango definido en
 * heartbeat.h y actualiza el registro de recarga de TIM4; devuelve false si
 * el valor no es válido. Ningún comando la usa (el examen pide 250 ms fijos):
 * queda lista por si se quisiera cambiar el latido.
 * Ojo: por la precarga del ARR el cambio se nota al terminar el intervalo en curso.
 */
bool heartbeat_set_period(uint32_t toggle_ms)
{
    if ((toggle_ms < HEARTBEAT_MIN_MS) || (toggle_ms > HEARTBEAT_MAX_MS)) {
        return false;                  /* se rechaza: el latido debe seguir siendo visible */
    }
    hb_period_ms = toggle_ms;          /* se actualiza el valor que informa info */
    __HAL_TIM_SET_AUTORELOAD(&htim_hb, (toggle_ms * (HB_TICK_HZ / 1000U)) - 1U);   /* nuevo ARR */
    return true;
}

/* El comando info la llama desde el bucle principal para informar el periodo. */
uint32_t heartbeat_get_period(void)
{
    return hb_period_ms;
}

/* Handler de TIM4: el vector de interrupciones entra aquí en contexto de
 * interrupción. La HAL revisa y atiende la causa antes de ejecutar el callback.
 * Ojo: el nombre debe ser exactamente el de la tabla de vectores del startup
 * (startup_stm32f411xx.S); si se escribe mal, compila igual, pero la
 * interrupción cae en Default_Handler, un bucle infinito.
 */
void TIM4_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim_hb);      /* limpia la bandera UIF y llama al callback */
}

/* La HAL la llama desde el handler, en contexto de interrupción, al vencer
 * el periodo. Debe ser breve y no bloquear; solo conmuta el LED.
 * Ojo: este callback es uno solo para todos los timers del programa, por eso
 * se revisa la instancia. TIM2 (disparo del ADC) no usa interrupciones, así
 * que no llega aquí.
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    /*El callback es uno solo para todos los timers en HAL se debe saber cual timer llamó a la interrupción*/
    if (htim->Instance == HB_TIM) {    /* solo responde al timer del latido */
        HAL_GPIO_TogglePin(HB_LED_PORT, HB_LED_PIN);   /* invierte el estado de PH1 */
    }
}
