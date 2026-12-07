/* Core/app_2_rtc_lcd/app.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Etapa 2 del examen: todo lo de la etapa 1 (app_1_base) más el bus I2C1,
 * el RTC DS1307, el LCD 20x4 y el botón del joystick. El botón alterna el
 * LCD entre la vista del joystick y la del reloj; los comandos settime,
 * setdate, hourfmt y sqw configuran el RTC (están en commands.c).
 * Lo que se agregó frente a la etapa 1 está en app_init(), en el paso 4 de
 * app_loop() y en el mensaje de arranque; la parte de UART no cambió.
 * Base heredada de la etapa 1: USART2 y DMA reciben bytes en dos
 * bloques alternos (ping-pong, reciclado de la Tercera Tarea); el bucle
 * principal ensambla líneas, ejecuta comandos y prepara respuestas; otro DMA
 * las transmite sin bloquear el procesamiento. También arranca el joystick.
 * Expone app_init() y app_loop(), además de los handlers y callbacks de UART
 * y DMA que la HAL invoca al atender interrupciones.
 * Recepción: DMA1 stream 5 (USART2_RX). Transmisión: DMA1 stream 6 (USART2_TX).
 * Regla de los bloques: mientras ready es false el bloque es del lado DMA
 * (solo el DMA escribe en él); mientras ready es true es de app_loop()
 * (solo el bucle lo lee). Así el DMA nunca pisa datos que no se han procesado.
 * Ojo: el micro NO hace eco de lo que se escribe; si se quiere ver lo que se
 * teclea, hay que activar el eco local en la terminal.
 * Ojo: el Cortex-M4 del F411 no tiene caché para la SRAM, así que lo que
 * escribe el DMA lo ve la CPU de inmediato, sin limpiar ni invalidar caché.
 */
#include <stdbool.h>          /* bool */
#include <stdio.h>            /* snprintf() */
#include <string.h>           /* strlen() y memcpy() */
#include "stm32f4xx_hal.h"    /* HAL de UART, DMA, GPIO, RCC y NVIC */
#include "app.h"              /* prototipos de app_init() y app_loop() */
#include "system.h"           /* Error_Handler() y system_lse_is_ready() */
#include "cmd_parser.h"       /* cmd_parse() y cmd_t */
#include "commands.h"         /* commands_execute() */
#include "joystick.h"         /* joystick_init() */
#include "i2c_bus.h"          /* i2c_bus_init() */
#include "ds1307.h"           /* ds1307_init() y ds1307_was_halted() */
#include "lcd.h"              /* lcd_init() y lcd_get_address() */
#include "button.h"           /* button_init() y button_was_pressed() */
#include "display.h"          /* display_next_screen() y display_update() */

#define RX_BLOCK_SIZE  32U       /* pequeño a propósito: las ráfagas largas se parten en dos bloques */
#define TX_BUF_SIZE    3072U     /* texto pendiente de enviar; a 115200 se vacía en unos 270 ms */
#define LINE_MAX_LEN   64U       /* línea de comando más larga, sin contar el '\0' */
#define REPLY_SIZE     2048U     /* respuesta más larga de un comando (help, con 14 comandos, ocupa unas 1250) */

/* Un bloque de recepción: los datos y el aviso de que están listos.
 * data no es volatile: lo escribe el DMA y el bucle solo lo lee después de
 * ver ready en true. size y ready sí, porque los escribe el callback. */
typedef struct {
    uint8_t data[RX_BLOCK_SIZE];         /* el DMA escribe aquí los bytes recibidos */
    volatile uint16_t size;              /* bytes recibidos; válido cuando ready es true */
    volatile bool ready;                 /* true: el bloque le pertenece a app_loop() */
} rx_block_t;

static bool rtc_ok = false;                       /* el DS1307 respondió al arrancar */
static rx_block_t rx_block[2];                    /* los dos bloques: A (0) y B (1) */
static volatile uint8_t rx_dma_index = 0U;        /* el bloque que el DMA está llenando ahora */
static volatile bool rx_paused = false;           /* los dos bloques estaban ocupados: no hay recepción */
static volatile uint32_t rx_pause_count = 0U;     /* cuántas pausas hubo, para avisarlas */

static UART_HandleTypeDef huart2;
static DMA_HandleTypeDef hdma_usart2_rx;          /* static: la HAL guarda un puntero a él */
static volatile uint32_t rx_error_count = 0U;     /* errores contados por el callback de error */
static volatile uint32_t rx_last_error = 0U;      /* código del último error (HAL_UART_ERROR_...) */
static DMA_HandleTypeDef hdma_usart2_tx;          /* static: la HAL guarda un puntero a él */
static uint8_t tx_fill[TX_BUF_SIZE];              /* app_loop() va agregando texto aquí */
static uint16_t tx_fill_len = 0U;                 /* bytes que hay en tx_fill esperando salir */
/* El DMA lee de aquí mientras envía. Es static porque el DMA lo sigue
 * leyendo después de que uart2_flush() retorna; un arreglo local estaría
 * en la pila y otras funciones lo pisarían. */
static uint8_t tx_dma_buf[TX_BUF_SIZE];
static volatile bool tx_busy = false;             /* true mientras el DMA está enviando */
static char line[LINE_MAX_LEN + 1U];              /* la línea que se está escribiendo; +1 para el '\0' */
static uint16_t line_len = 0U;                    /* caracteres guardados en line */
static bool line_too_long = false;                /* true si se pasó de LINE_MAX_LEN antes del Enter */

static void uart2_init(void);
static void uart2_start_rx(void);
static void uart2_send_text(const char *text);
static void uart2_send_bytes(const uint8_t *data, uint16_t length);
static void uart2_flush(void);
static void app_send_banner(void);
static void line_add_byte(uint8_t new_byte);
static void line_execute(void);

/* main() la llama una vez después de configurar el reloj y el heartbeat.
 * Inicializa USART2, el joystick, el bus I2C con el RTC y el LCD, y el botón;
 * prepara el mensaje de arranque y arma la recepción DMA.
 * Ojo: si el RTC o el LCD no responden, no se llama a Error_Handler(): el
 * resto del sistema sigue funcionando y el mensaje de arranque lo informa.
 * Ojo: el mensaje de arranque no sale aquí; queda en tx_fill y lo envía el
 * primer uart2_flush() de app_loop().
 */
void app_init(void)
{
    uart2_init();                                 /* HAL_UART_Init() llama a HAL_UART_MspInit() */
    joystick_init();                              /* ADC1 + DMA2 + TIM2: muestreo a 1 kHz */
    i2c_bus_init();                               /* I2C1 en PB8/PB9 a 100 kHz, antes de sus dos dispositivos */
    rtc_ok = ds1307_init();                       /* revisa el DS1307 y arranca su oscilador */
    (void)lcd_init();                             /* el resultado se consulta con lcd_get_address() */
    button_init();                                /* PA10 con EXTI10 */
    app_send_banner();                            /* nombre, SYSCLK, LSE y la ayuda */
    uart2_start_rx();                             /* el DMA empieza a llenar el bloque A */
}

/* main() la llama repetidamente fuera de una interrupción. Procesa bloques
 * listos, reporta errores y pausas, y lanza la transmisión pendiente.
 * Nunca espera a la UART: cada vuelta solo copia datos y regresa.
 */
void app_loop(void)
{
    static uint8_t read_index = 0U;          /* el siguiente bloque que toca leer (A, B, A...) */
    static uint32_t reported_errors = 0U;    /* cuántos errores ya se informaron */
    static uint32_t reported_pauses = 0U;    /* cuántas pausas ya se informaron */
    char msg[64];                            /* texto del aviso de error */
    uint16_t i;                              /* índice para recorrer el bloque */
    bool restart_aux;                        /* copia de rx_paused tomada en la sección crítica */

    /* 1. Procesa el bloque que toca.
     * ready indica que el callback entregó este bloque al bucle principal. */
    if (rx_block[read_index].ready) {
        /* Cada byte pasa a la línea en orden; un comando partido en dos
         * bloques (A y luego B) llega completo al parser igual. Esto es lo
         * que permite que la terminal mande carácter por carácter: cada tecla
         * puede llegar en su propio bloque y la línea se va acumulando. */
        for (i = 0U; i < rx_block[read_index].size; i++) {
            line_add_byte(rx_block[read_index].data[i]);
        }

        /* Evita que el callback marque este bloque listo entre liberar ready
         * y leer rx_paused; al salir, ambas variables quedan coherentes.
         * Sin esta protección: el bucle lee rx_paused = false, justo entonces
         * el otro bloque termina, el callback ve los dos ocupados y pone la
         * pausa, y el bucle la borra al escribir false: la recepción quedaría
         * detenida para siempre sin que nadie la rearme. */
        __disable_irq();
        rx_block[read_index].ready = false;   /* el bloque vuelve a ser del lado DMA */
        restart_aux = rx_paused;
        rx_paused = false;
        __enable_irq();

        if (restart_aux) {
            rx_dma_index = read_index;            /* la recepción esperaba por este bloque */
            uart2_start_rx();
        }
        read_index = (uint8_t)(1U - read_index);  /* los bloques se usan por turnos: A, B, A... */
    }

    /* 2. Los contadores volatile comunican al bucle principal los errores y
     * pausas que registraron los callbacks en contexto de interrupción. */
    if (rx_error_count != reported_errors) {
        reported_errors = rx_error_count;
        (void)snprintf(msg, sizeof msg, "ERR: UART 0x%02lX, recepcion reiniciada\r\n",
                       (unsigned long)rx_last_error);
        uart2_send_text(msg);
    }
    if (rx_pause_count != reported_pauses) {
        reported_pauses = rx_pause_count;
        /* Durante la pausa se perdieron bytes, pero los dos bloques llenos
         * quedaron intactos: los datos llegan completos o faltan, nunca mezclados. */
        uart2_send_text("ERR: recepcion pausada, se perdieron datos\r\n");
    }

    /* 3. Empieza a enviar el texto que está esperando */
    uart2_flush();

    /* 4. Botón y LCD. La interrupción del botón solo dejó una bandera; aquí
     * se decide si fue una pulsación real (antirrebote) y se cambia la vista.
     * display_update() regresa enseguida salvo cada 100 ms, cuando redibuja.
     * Ojo: el I2C es bloqueante; una fila del LCD tarda unos 8 ms. Mientras
     * tanto la recepción no se pierde, porque la hace el DMA en segundo plano. */
    if (button_was_pressed()) {
        display_next_screen();
    }
    display_update();
}

/* ---- Lado de la interrupción --------------------------------------------- */

/* Handler de USART2: corre en contexto de interrupción y delega en la HAL
 * la atención de eventos IDLE y errores. Debe mantenerse breve.
 * Ojo: también atiende el fin de la transmisión (TC de la USART), que es el
 * que dispara HAL_UART_TxCpltCallback().
 */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

/* Handler del stream 5 de DMA1, asignado a USART2_RX. En contexto de
 * interrupción, delega a la HAL el fin de bloque y los errores del DMA.
 */
void DMA1_Stream5_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

/* Handler del stream 6 de DMA1, asignado a USART2_TX. En contexto de
 * interrupción, delega a la HAL el avance y fin de la transmisión.
 * Ojo: cuando el DMA termina, el último byte todavía está saliendo por el
 * cable; la HAL activa entonces la interrupción TC de la USART y el callback
 * de TX llega después por USART2_IRQHandler. Por eso hacen falta los dos handlers.
 */
void DMA1_Stream6_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart2_tx);
}

/* La HAL la llama desde HAL_UART_Init() para preparar el hardware asociado.
 * Esta implementación reemplaza la débil de la HAL y configura reloj, pines,
 * streams DMA y sus interrupciones en el NVIC.
 */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio = {0};   /* configuración de los pines, todo en cero */

    if (huart->Instance != USART2) {
        return;                    /* solo se prepara USART2 */
    }

    /* 1. Relojes: USART2, sus pines (GPIOA) y el controlador de DMA (DMA1) */
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* 2. Pines: PA2 = TX, PA3 = RX, los dos se entregan a USART2 mediante AF7.
     * Van al ST-LINK, que los convierte en el puerto serie virtual por USB. */
    gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode      = GPIO_MODE_AF_PP;        /* función alterna: el periférico maneja los pines */
    gpio.Pull      = GPIO_PULLUP;            /* una línea UART en reposo está en alto */
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;   /* bordes rápidos para que los bits salgan limpios */
    gpio.Alternate = GPIO_AF7_USART2;        /* AF7 en PA2/PA3 = USART2_TX/USART2_RX */
    HAL_GPIO_Init(GPIOA, &gpio);

    /* 3. DMA de RX: según la tabla de peticiones del DMA1 (RM0383), USART2_RX
     * está en el stream 5 con el canal 4. */
    hdma_usart2_rx.Instance                 = DMA1_Stream5;
    hdma_usart2_rx.Init.Channel             = DMA_CHANNEL_4;
    hdma_usart2_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;   /* del registro DR de la USART a la RAM */
    hdma_usart2_rx.Init.PeriphInc           = DMA_PINC_DISABLE;   /* siempre el mismo registro de datos */
    hdma_usart2_rx.Init.MemInc              = DMA_MINC_ENABLE;    /* la siguiente posición del búfer */
    hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;   /* 1 byte por transferencia... */
    hdma_usart2_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;   /* ...en los dos lados */
    hdma_usart2_rx.Init.Mode                = DMA_NORMAL;         /* se detiene al llenarse; se rearma en el callback */
    hdma_usart2_rx.Init.Priority            = DMA_PRIORITY_HIGH;  /* RX no puede esperar: overrun */
    hdma_usart2_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;   /* modo directo */
    if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(huart, hdmarx, hdma_usart2_rx);   /* el handle de la UART ya conoce su DMA de RX */

    /* 3b. DMA de TX: USART2_TX está en el stream 6 con el canal 4 */
    hdma_usart2_tx.Instance                 = DMA1_Stream6;
    hdma_usart2_tx.Init.Channel             = DMA_CHANNEL_4;
    hdma_usart2_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;   /* de la RAM al registro DR de la USART */
    hdma_usart2_tx.Init.PeriphInc           = DMA_PINC_DISABLE;   /* siempre el mismo registro de datos */
    hdma_usart2_tx.Init.MemInc              = DMA_MINC_ENABLE;    /* la siguiente posición del búfer */
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_usart2_tx.Init.Mode                = DMA_NORMAL;         /* envía una vez y se detiene */
    hdma_usart2_tx.Init.Priority            = DMA_PRIORITY_LOW;   /* TX sí puede esperar: nada se pierde */
    hdma_usart2_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(huart, hdmatx, hdma_usart2_tx);   /* el handle de la UART ya conoce su DMA de TX */

    /* 4. NVIC: los dos streams y USART2 (IDLE, errores, fin de TX), prioridad 2 */
    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

/* La HAL la llama en contexto de interrupción cuando IDLE indica una pausa
 * de un carácter (unos 87 us a 115200 baudios) o cuando el DMA completa un
 * bloque. Debe ser breve: registra tamaño y ready, y rearma la recepción en
 * el otro bloque si está libre; app_loop() procesa los bytes después.
 * Reemplaza la implementación débil de la HAL.
 * Si los dos bloques están ocupados no sobrescribe nada: marca la pausa y
 * deja que app_loop() rearme cuando libere un bloque.
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    uint8_t filled_index;   /* el bloque que acaba de cerrarse */
    uint8_t other_index;    /* el otro bloque */

    if ((huart->Instance == USART2) &&
        (HAL_UARTEx_GetRxEventType(huart) != HAL_UART_RXEVENT_HT)) {   /* HT se ignora (además está apagada) */
        filled_index = rx_dma_index;
        other_index = (uint8_t)(1U - filled_index);

        rx_block[filled_index].size = Size;       /* primero el tamaño... */
        rx_block[filled_index].ready = true;      /* ...y después el aviso: desde ahora es de app_loop() */
        if (!rx_block[other_index].ready) {
            rx_dma_index = other_index;           /* el otro bloque está libre: se usa */
            uart2_start_rx();
        } else {
            rx_paused = true;                     /* los dos ocupados: app_loop() rearma después */
            rx_pause_count++;
        }
    }
}

/* La HAL la llama en contexto de interrupción al terminar el DMA de TX.
 * Debe ser breve: baja tx_busy para que uart2_flush() pueda enviar el
 * siguiente bloque. Reemplaza la implementación débil de la HAL.
 * Ojo: si el nombre se escribe mal (por ejemplo HAL_UART_TxCompleteCallback),
 * compila, pero la HAL llama a su versión vacía, tx_busy queda en true para
 * siempre y no vuelve a salir texto, aunque los comandos sí se ejecuten.
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        tx_busy = false;                          /* tx_dma_buf ya se puede reutilizar */
    }
}

/* La HAL la llama en contexto de interrupción ante un error de UART o DMA.
 * Debe ser breve: guarda el error para que app_loop() lo reporte y rearma la
 * recepción si no está pausada. Reemplaza la implementación débil de la HAL.
 * Ojo: los bytes que el bloque actual tenía antes del error se descartan,
 * porque el DMA se rearma sobre ese bloque desde la posición 0.
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        rx_last_error = HAL_UART_GetError(huart);   /* código de error (pueden ser varios sumados) */
        rx_error_count++;                           /* app_loop() verá el cambio y lo informará */
        /* gState READY quiere decir que no hay transmisión en curso: si el
         * error fue del DMA de TX, la HAL ya la abortó y hay que liberar tx_busy. */
        if (huart->gState == HAL_UART_STATE_READY) {
            tx_busy = false;                      /* un error de transmisión también termina aquí */
        }
        if (!rx_paused) {
            uart2_start_rx();                     /* todo error detiene la recepción */
        }
        /* si está pausada, el rearme lo hará app_loop() al liberar un bloque */
    }
}

/* ---- Funciones privadas -------------------------------------------------- */

/* app_init() la llama para fijar USART2 a 115200, 8N1, sin control de flujo.
 * HAL_UART_Init() invoca HAL_UART_MspInit() para preparar el hardware asociado
 * y calcula el divisor de baudios con el PCLK1 real (50 MHz).
 * Recordar que uart no funciona con interrupción sino polling, no hay que llamar su habilitar su acceso al nvic
 */
static void uart2_init(void)
{
    huart2.Instance          = USART2;
    huart2.Init.BaudRate     = 115200U;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;   /* 8 bits de datos */
    huart2.Init.StopBits     = UART_STOPBITS_1;      /* 1 bit de parada */
    huart2.Init.Parity       = UART_PARITY_NONE;     /* sin paridad */
    huart2.Init.Mode         = UART_MODE_TX_RX;      /* habilita transmisor y receptor */
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;  /* sin RTS/CTS */
    huart2.Init.OverSampling = UART_OVERSAMPLING_16; /* 16 muestras por bit */
    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }
}

/* La llaman app_init(), los callbacks y app_loop() para rearmar la recepción.
 * IDLE cierra el bloque tras una pausa; TC lo cierra si se llena. La HAL activa
 * HT por defecto, pero se deshabilita porque procesar media transferencia
 * duplicaría fragmentos en este esquema de bloques completos.
 * El DMA siempre escribe en el bloque rx_dma_index. Al rearmar, la HAL limpia
 * la bandera de overrun que hayan dejado los bytes perdidos durante una pausa.
 */
static void uart2_start_rx(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_block[rx_dma_index].data,
                                     RX_BLOCK_SIZE) == HAL_OK) {
        __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);   /* hay que apagarla en cada arranque */
    }
}

/* Las funciones de la aplicación la llaman para añadir una respuesta sin
 * esperar a la UART. Conserva el texto completo o lo descarta si no cabe.
 * Ojo: si no cabe, el texto se pierde sin aviso (nunca se envía a medias).
 */
static void uart2_send_bytes(const uint8_t *data, uint16_t length)
{
    if (length > (TX_BUF_SIZE - tx_fill_len)) {
        return;                                   /* no hay espacio libre suficiente en tx_fill */
    }
    memcpy(&tx_fill[tx_fill_len], data, length);  /* se agrega al final de lo que ya estaba */
    tx_fill_len = (uint16_t)(tx_fill_len + length);
}

/* Las funciones de la aplicación la llaman para añadir texto al búfer de TX.
 * No transmite ni espera: solo copia la cadena (sin el '\0') a tx_fill.
 */
static void uart2_send_text(const char *text)
{
    uart2_send_bytes((const uint8_t *)text, (uint16_t)strlen(text));
}

/* app_loop() la llama en cada vuelta. tx_fill recibe texto nuevo mientras
 * tx_dma_buf permanece intacto durante la transferencia DMA; tx_busy impide
 * reutilizar ese búfer hasta que el callback de TX confirme que terminó.
 * Así nunca se pisa una transmisión en curso.
 * Si el DMA escribiera directamente sobre tx_fill, el bucle cambiaría bytes
 * que todavía no han salido y el texto llegaría mezclado o cortado.
 */
static void uart2_flush(void)
{
    if ((!tx_busy) && (tx_fill_len > 0U)) {      /* DMA libre y hay algo que enviar */
        memcpy(tx_dma_buf, tx_fill, tx_fill_len); /* se pasa todo lo pendiente al búfer del DMA */
        /* tx_busy se pone antes de arrancar: si se pusiera después, el callback
         * podría llegar primero, bajarlo, y luego quedaría en true para siempre. */
        tx_busy = true;
        if (HAL_UART_Transmit_DMA(&huart2, tx_dma_buf, tx_fill_len) == HAL_OK) {
            tx_fill_len = 0U;                    /* tx_fill queda libre para texto nuevo */
        } else {
            tx_busy = false;                     /* no arrancó: se intenta en la siguiente vuelta */
        }
    }
}

/* app_init() la llama una vez para dejar en cola el mensaje de arranque:
 * nombre del proyecto, SYSCLK en MHz, estado del LSE, del RTC y del LCD, y
 * cómo pedir ayuda.
 * SYSCLK se lee de los registros del RCC (HAL_RCC_GetSysClockFreq()), no
 * se escribe a mano, así que confirma la configuración real del reloj.
 */
static void app_send_banner(void)
{
    char msg[256];        /* el mensaje completo ocupa unos 200 caracteres */
    char lcd_text[16];    /* "0x27", "0x3F" o "NO RESPONDE" */
    const char *rtc_text; /* estado del DS1307 */

    if (lcd_get_address() != 0U) {
        (void)snprintf(lcd_text, sizeof lcd_text, "0x%02X", (unsigned)lcd_get_address());
    } else {
        (void)snprintf(lcd_text, sizeof lcd_text, "NO RESPONDE");
    }
    if (!rtc_ok) {
        rtc_text = "NO RESPONDE";
    } else if (ds1307_was_halted()) {
        /* el oscilador estaba detenido (sin pila o recién conectado): la hora no sirve */
        rtc_text = "OK (estaba detenido: ajuste fecha y hora)";
    } else {
        rtc_text = "OK";
    }

    (void)snprintf(msg, sizeof msg,
                   "\r\n=== Examen_TallerV - NUCLEO-F411RE ===\r\n"
                   "SYSCLK: %lu MHz\r\n"
                   "LSE: %s\r\n"
                   "RTC DS1307: %s\r\n"
                   "LCD: %s\r\n"
                   "Boton del joystick: cambia la vista del LCD\r\n"
                   "Escriba help para ver los comandos\r\n",
                   (unsigned long)(HAL_RCC_GetSysClockFreq() / 1000000U),
                   system_lse_is_ready() ? "OK" : "FALLA",
                   rtc_text, lcd_text);
    uart2_send_text(msg);
}

/* app_loop() la llama por cada byte del bloque recibido. Añade el carácter
 * a la línea; al recibir CR o LF ejecuta la línea completa.
 * Acepta los tres finales de línea: \r, \n y \r\n. Con \r\n solo se ejecuta
 * una vez, porque el \n que sigue a un \r se ignora.
 * Ojo: a diferencia de la Tercera Tarea, aquí no hay eco de cada tecla.
 */
static void line_add_byte(uint8_t new_byte)
{
    static uint8_t previous_byte = 0U;       /* static: recuerda el byte anterior entre llamadas */

    if ((new_byte == '\n') && (previous_byte == '\r')) {
        previous_byte = new_byte;
        return;                              /* segunda mitad de "\r\n": ya se atendió con el \r */
    }
    previous_byte = new_byte;

    if ((new_byte == '\r') || (new_byte == '\n')) {    /* fin de línea */
        line_execute();
    } else if (line_len < LINE_MAX_LEN) {
        line[line_len] = (char)new_byte;     /* guarda el carácter */
        line_len++;
    } else {
        line_too_long = true;                /* sigue leyendo hasta el Enter, pero la línea se rechaza */
    }
}

/* line_add_byte() la llama al detectar Enter. Termina la cadena, la analiza
 * y ejecuta el comando desde el bucle principal; luego deja listo el espacio
 * para la siguiente línea. No corre dentro de una interrupción.
 * Una línea vacía (o solo con espacios) no produce respuesta.
 */
static void line_execute(void)
{
    cmd_t cmd;                    /* resultado del parser; sus punteros apuntan dentro de line */
    static char reply[REPLY_SIZE];   /* static: 384 bytes no conviene ponerlos en la pila */

    if (line_too_long) {
        uart2_send_text("ERR: linea demasiado larga (maximo 64 caracteres)\r\n");
    } else {
        line[line_len] = '\0';                  /* el contrato de las cadenas de C: terminan en '\0' */
        if (cmd_parse(line, &cmd)) {            /* false para una línea vacía */
            commands_execute(&cmd, reply, sizeof reply);
            uart2_send_text(reply);
            uart2_send_text("\r\n");
        }
    }
    line_len = 0U;            /* la siguiente línea empieza desde el principio */
    line_too_long = false;
}
