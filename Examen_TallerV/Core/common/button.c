/* Core/common/button.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Pulsador SW del joystick en PA10 con interrupción EXTI10 y antirrebote por
 * software (el montaje no tiene filtro RC).
 * Rebote: un contacto mecánico no cierra limpio; durante unos milisegundos
 * abre y cierra varias veces, y cada cierre es un flanco de bajada. Al soltar
 * pasa lo mismo, así que también aparecen flancos de bajada al soltar.
 * Solución: la interrupción solo anota la hora del último flanco. El bucle
 * espera a que pasen BUTTON_SETTLE_MS sin flancos nuevos (cada rebote
 * reinicia la cuenta) y entonces lee el pin una vez:
 *   - si está en 0, el botón quedó presionado: es una pulsación válida;
 *   - si está en 1, eran los rebotes de soltarlo: se descarta.
 * Así cuenta exactamente una pulsación por cada vez que se presiona.
 * Ojo: EXTI15_10_IRQHandler y HAL_GPIO_EXTI_Callback viven aquí; el callback
 * es uno solo para todos los pines EXTI del programa, por eso revisa el pin.
 */
#include "stm32f4xx_hal.h"   /* HAL de GPIO, RCC, NVIC y HAL_GetTick() */
#include "button.h"          /* prototipos públicos */

#define BUTTON_PORT       GPIOA
#define BUTTON_PIN        GPIO_PIN_10   /* PA10 = D2 del Arduino; usa la línea EXTI10 */
#define BUTTON_SETTLE_MS  30U           /* tiempo sin flancos para dar el rebote por terminado */

/* Las escribe la interrupción y las lee el bucle: por eso son volatile. */
static volatile bool button_edge_pending = false;   /* hubo un flanco que aún no se evaluó */
static volatile uint32_t button_edge_tick = 0U;     /* HAL_GetTick() del último flanco */

/* app_init() la llama una vez.
 * GPIO_MODE_IT_FALLING hace dos cosas: deja el pin como entrada y configura
 * la línea EXTI10 por flanco de bajada. Por dentro, la HAL enciende el reloj
 * de SYSCFG y escribe SYSCFG_EXTICR3 para conectar la línea 10 al puerto A
 * (la línea 10 puede venir de PA10, PB10, PC10...; solo una a la vez), y
 * luego pone en 1 el bit 10 de EXTI_FTSR (bajada) y de EXTI_IMR (no enmascarada).
 */
void button_init(void)
{
    GPIO_InitTypeDef gpio = {0};   /* configuración del pin, todo en cero */

    __HAL_RCC_GPIOA_CLK_ENABLE();

    gpio.Pin  = BUTTON_PIN;
    gpio.Mode = GPIO_MODE_IT_FALLING;   /* entrada con interrupción por flanco de bajada */
    gpio.Pull = GPIO_PULLUP;            /* suelto = 1; el botón conecta el pin a GND */
    HAL_GPIO_Init(BUTTON_PORT, &gpio);

    /* Las líneas EXTI 10 a 15 comparten un solo vector: EXTI15_10_IRQn.
     * Prioridad 3: menos urgente que USART2 (2). */
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* La revisión y el borrado de la bandera van con las interrupciones
 * apagadas: si un rebote llegara justo entre "ya pasaron 30 ms" y "borro la
 * bandera", se perdería el aviso de ese flanco nuevo.
 */
bool button_was_pressed(void)
{
    bool settled = false;   /* true si hubo flancos y ya pasaron 30 ms desde el último */

    __disable_irq();
    if (button_edge_pending && ((HAL_GetTick() - button_edge_tick) >= BUTTON_SETTLE_MS)) {
        button_edge_pending = false;
        settled = true;
    }
    __enable_irq();

    if (!settled) {
        return false;       /* sin flancos, o todavía rebotando */
    }
    /* El pin ya está estable: en 0 se presionó; en 1 eran rebotes al soltar */
    return HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == GPIO_PIN_RESET;
}

/* ---- Lado de la interrupción --------------------------------------------- */

/* Handler compartido por las líneas EXTI 10 a 15. La HAL revisa cuál pin
 * causó la interrupción, borra su bandera en EXTI_PR y llama al callback.
 * Ojo: si la bandera no se borrara, la interrupción se repetiría sin fin.
 */
void EXTI15_10_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(BUTTON_PIN);
}

/* La HAL la llama en contexto de interrupción. Debe ser breve: solo anota
 * la hora del flanco y avisa; la decisión la toma button_was_pressed().
 * Reemplaza la implementación débil de la HAL.
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == BUTTON_PIN) {
        button_edge_tick = HAL_GetTick();   /* cada rebote mueve esta hora hacia adelante */
        button_edge_pending = true;
    }
}
