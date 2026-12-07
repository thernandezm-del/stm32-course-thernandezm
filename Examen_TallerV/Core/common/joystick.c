/* Core/common/joystick.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Lectura de los dos ejes del joystick con ADC1, disparado por hardware y
 * copiado por DMA, sin que la CPU intervenga en cada muestra.
 * Cadena completa:
 *   TIM2 (1 kHz al arrancar; rate la cambia) --TRGO--> ADC1 convierte IN4 (PA4) y luego IN1 (PA1)
 *   --> DMA2 Stream0 copia cada resultado en joy_samples[0] y [1] y vuelve a empezar.
 * Sigue el patrón de la guía de ADC (proyecto hal_adc_dma): clocks -> pin ->
 * DMA -> __HAL_LINKDMA -> HAL_ADC_Init -> ConfigChannel -> NVIC, todo a mano
 * y sin HAL_ADC_MspInit(). Los cambios frente a la guía: dos canales en modo
 * scan, DMA circular y TIM2 en lugar de TIM3.
 * Etapa 3: la frecuencia de muestreo se cambia con el ARR de TIM2 (rate) y
 * hay un segundo modo, la captura (capture, punto 5c del examen):
 *   - Modo continuo (joystick): DMA circular de 2 datos en joy_samples.
 *   - Captura: el mismo DMA circular, pero sobre capture_buf de 1024 datos
 *     (512 parejas). Al llenarse, la interrupción solo apaga TIM2; sin
 *     disparos el ADC deja de convertir y el búfer no se sobrescribe. Luego
 *     el bucle separa los canales en adc_ch4 y adc_ch1 y vuelve al continuo.
 * Ojo: con un solo ADC en modo scan los resultados llegan intercalados
 * (PA4, PA1, PA4, PA1...), por eso hace falta el búfer de 1024 y la separación.
 * Ojo: los handlers DMA2_Stream0_IRQHandler y ADC_IRQHandler viven aquí (como
 * en la Tercera Tarea, junto a sus handles static) y no en stm32f4xx_it.c,
 * igual que HAL_ADC_ConvCpltCallback.
 */
#include "stm32f4xx_hal.h"   /* HAL de ADC, DMA, TIM, GPIO, RCC y NVIC */
#include "joystick.h"        /* prototipos públicos y constantes de conversión */
#include "system.h"          /* Error_Handler() y system_apb1_timer_clock_hz() */

#define JOY_DEFAULT_RATE_HZ  1000U  /* frecuencia de muestreo al arrancar */
#define JOY_TIM_TICK_HZ  1000000U   /* TIM2 cuenta a 1 MHz: 1 tick = 1 us */
#define JOY_CHANNELS     2U         /* rank 1 = PA4 (eje X) y rank 2 = PA1 (eje Y) */
#define JOY_PORT         GPIOA      /* los dos ejes están en el puerto A */
#define JOY_PIN_IN4      GPIO_PIN_4 /* PA4 = ADC1_IN4 (A2 del Arduino; A0 se dañó) */
#define JOY_PIN_IN1      GPIO_PIN_1 /* PA1 = ADC1_IN1 (A1 del Arduino) */
/* Ejes del montaje: VRx (PA4) da el eje X (izquierda y derecha) y VRy (PA1)
 * el eje Y (arriba y abajo). Son posiciones en joy_samples:
 * [0] = rank 1 = PA4 y [1] = rank 2 = PA1. Si el joystick se monta girado
 * 90 grados, basta con intercambiar estos dos valores. */
#define JOY_INDEX_X      0U
#define JOY_INDEX_Y      1U
/* Si un eje sale al revés (derecha se ve como izquierda), poner su define en
 * 1: la lectura se refleja como 4095 - valor. */
#define JOY_INVERT_X     0U
#define JOY_INVERT_Y     1U   /* con el montaje nuevo, arriba llegaba como abajo */
#define JOY_CAPTURE_BUF_LEN  (JOY_CAPTURE_LEN * JOY_CHANNELS)   /* 1024 datos intercalados */

static ADC_HandleTypeDef hadc1;          /* static: solo este archivo lo usa */
static DMA_HandleTypeDef hdma_adc1;      /* static, pero vive todo el programa: la HAL guarda un puntero a él */
static TIM_HandleTypeDef htim_trig;      /* TIM2: reloj de muestreo */
/* El DMA escribe aquí sin parar: [0] = X, [1] = Y. volatile obliga a leer la
 * memoria en cada acceso, porque el valor cambia sin que la CPU lo escriba. */
static volatile uint16_t joy_samples[JOY_CHANNELS];
static bool joy_started = false;         /* true cuando el muestreo quedó corriendo */

/* Captura (5c). uint16_t es el tipo adecuado: un dato de 12 bits (0 a 4095)
 * no cabe en uint8_t, y uint32_t o float gastarían el doble de RAM sin
 * ganar nada. Cada arreglo ocupa 512 x 2 = 1 KB. */
static uint16_t capture_buf[JOY_CAPTURE_BUF_LEN];   /* lo llena el DMA: PA4, PA1, PA4, PA1... */
static uint16_t adc_ch4[JOY_CAPTURE_LEN];           /* señal de PA4 (IN4), separada */
static uint16_t adc_ch1[JOY_CAPTURE_LEN];           /* señal de PA1 (IN1), separada */
static volatile bool capture_running = false;       /* el DMA está llenando capture_buf */
static volatile bool capture_full = false;          /* la interrupción avisa que se llenó */
static bool capture_valid = false;                  /* adc_ch4 y adc_ch1 tienen una captura completa */
static uint32_t capture_rate_hz = 0U;               /* frecuencia con la que se hizo */

static void joystick_adc_init(void);
static void joystick_tim2_init(void);
static void joystick_start_dma(uint16_t *buffer, uint32_t length, bool capture);

/* app_init() la llama una vez. Primero se arma el ADC con su DMA (queda
 * esperando el disparo) y al final se arranca TIM2: así el primer TRGO ya
 * encuentra al ADC listo y ninguna muestra cae en el vacío.
 */
void joystick_init(void)
{
    joystick_adc_init();
    joystick_tim2_init();

    /* Modo continuo: el DMA da vueltas sobre los 2 datos de joy_samples */
    joystick_start_dma((uint16_t *)joy_samples, JOY_CHANNELS, false);
    /* Arranca el contador de TIM2 sin interrupción: el timer solo genera el TRGO */
    if (HAL_TIM_Base_Start(&htim_trig) != HAL_OK) {
        Error_Handler();
    }
    joy_started = true;
}

/* La llaman el comando joy, la vista del joystick en el LCD y el modo joy
 * del servo, siempre desde el bucle principal. Lee el último par de muestras.
 * Ojo: el DMA podría escribir un canal justo entre las dos lecturas, así que
 * X e Y podrían venir de barridos consecutivos (1 ms aparte a 1 kHz). Para un
 * joystick no importa.
 */
bool joystick_read(uint16_t *x_raw, uint16_t *y_raw)
{
    if (!joy_started) {
        return false;                  /* nadie llamó a joystick_init() */
    }
    *x_raw = joy_samples[JOY_INDEX_X];   /* PA4 (VRx): izquierda y derecha */
    *y_raw = joy_samples[JOY_INDEX_Y];   /* PA1 (VRy): arriba y abajo */
    if (JOY_INVERT_X != 0U) {
        *x_raw = (uint16_t)(JOY_ADC_FULL_SCALE - *x_raw);
    }
    if (JOY_INVERT_Y != 0U) {
        *y_raw = (uint16_t)(JOY_ADC_FULL_SCALE - *y_raw);
    }
    return true;
}

/* rate <hz>: TIM2 cuenta a 1 MHz, así que el periodo en ticks es
 * 1 000 000 / hz y ARR = periodo - 1. Ejemplos: 1 kHz -> 999; 20 kHz -> 49;
 * 50 kHz -> 19. Lo único que cambia es el periodo de TIM2: el ADC sigue
 * esperando el TRGO (EXTEN/EXTSEL no se tocan).
 * Por la precarga del ARR, el valor nuevo se aplica al terminar el periodo en curso.
 */
bool joystick_set_rate(uint32_t rate_hz)
{
    if ((!joy_started) || capture_running ||
        (rate_hz < JOY_RATE_MIN_HZ) || (rate_hz > JOY_RATE_MAX_HZ)) {
        return false;
    }
    __HAL_TIM_SET_AUTORELOAD(&htim_trig, (JOY_TIM_TICK_HZ / rate_hz) - 1U);
    return true;
}

/* Se calcula con el ARR que quedó, no con lo que se pidió: es la verdadera. */
uint32_t joystick_get_rate(void)
{
    return JOY_TIM_TICK_HZ / (__HAL_TIM_GET_AUTORELOAD(&htim_trig) + 1U);
}

/* El comando rate la llama para informar el ARR que quedó en TIM2. */
uint32_t joystick_get_arr(void)
{
    return __HAL_TIM_GET_AUTORELOAD(&htim_trig);
}

/* Pasa del modo continuo a la captura. Primero se apaga TIM2 para que no
 * llegue un disparo a medio cambio; luego se reinicia el DMA sobre
 * capture_buf, se pone el contador en 0 y se vuelve a encender TIM2.
 */
bool joystick_capture_start(void)
{
    if ((!joy_started) || capture_running) {
        return false;
    }
    __HAL_TIM_DISABLE(&htim_trig);           /* CEN = 0: sin disparos */
    (void)HAL_ADC_Stop_DMA(&hadc1);          /* detiene el modo continuo */
    capture_full = false;
    capture_valid = false;                   /* los arreglos se van a reemplazar */
    capture_rate_hz = joystick_get_rate();
    capture_running = true;
    joystick_start_dma(capture_buf, JOY_CAPTURE_BUF_LEN, true);
    __HAL_TIM_SET_COUNTER(&htim_trig, 0U);   /* el primer disparo llega un periodo completo después */
    __HAL_TIM_ENABLE(&htim_trig);
    return true;
}

/* Se ejecuta en el bucle, no en la interrupción: la separación recorre 512
 * parejas y no debe hacerse dentro de un callback.
 * Separar: en capture_buf las posiciones pares (0, 2, 4...) son PA4 y las
 * impares (1, 3, 5...) son PA1, por el orden de los ranks.
 */
bool joystick_capture_poll(void)
{
    uint32_t i;                              /* número de pareja */

    if (!capture_full) {
        return false;                        /* no hay captura terminada */
    }
    (void)HAL_ADC_Stop_DMA(&hadc1);          /* TIM2 ya está apagado: el ADC está quieto */
    for (i = 0U; i < JOY_CAPTURE_LEN; i++) {
        adc_ch4[i] = capture_buf[(2U * i)];        /* rank 1 = PA4 */
        adc_ch1[i] = capture_buf[(2U * i) + 1U];   /* rank 2 = PA1 */
    }
    capture_full = false;
    capture_running = false;
    capture_valid = true;

    /* De vuelta al modo continuo del joystick */
    joystick_start_dma((uint16_t *)joy_samples, JOY_CHANNELS, false);
    __HAL_TIM_SET_COUNTER(&htim_trig, 0U);
    __HAL_TIM_ENABLE(&htim_trig);
    return true;
}

/* capture y adcdump la consultan: true mientras el DMA llena la captura. */
bool joystick_capture_busy(void)
{
    return capture_running;
}

/* adcdump la consulta: true si hay una captura completa para volcar. */
bool joystick_capture_available(void)
{
    return capture_valid;
}

/* adcdump la usa en su encabezado: la frecuencia con la que se tomó la
 * captura, que puede ser distinta de la actual si después se usó rate.
 */
uint32_t joystick_capture_rate(void)
{
    return capture_rate_hz;
}

/* commands_dump_next_line() la llama por cada línea de adcdump. Copia la
 * muestra index de cada canal en las variables a las que apuntan pa4_raw y
 * pa1_raw: recibe punteros porque devuelve dos valores a la vez.
 * Devuelve false si no hay captura o si index pasa de las 512 muestras.
 */
bool joystick_capture_get(uint16_t index, uint16_t *pa4_raw, uint16_t *pa1_raw)
{
    if ((!capture_valid) || (index >= JOY_CAPTURE_LEN)) {
        return false;
    }
    *pa4_raw = adc_ch4[index];
    *pa1_raw = adc_ch1[index];
    return true;
}

/* mV = crudo x 3300 / 4095. Se multiplica primero para no perder precisión
 * en la división entera; el mayor producto (4095 x 3300 = 13 513 500) cabe
 * de sobra en uint32_t. Ejemplo: 2048 -> 1650 mV.
 */
uint32_t joystick_to_millivolts(uint16_t raw)
{
    return ((uint32_t)raw * JOY_VREF_MV) / JOY_ADC_FULL_SCALE;
}

/* ---- Lado de la interrupción --------------------------------------------- */

/* Handler del stream 0 de DMA2 (ADC1). Con DMA circular llega al terminar
 * cada barrido (y a la mitad); la HAL limpia las banderas y, si hubiera un
 * error de transferencia, lo registra. No hay callback propio: el bucle
 * principal simplemente lee joy_samples cuando lo necesita.
 */
void DMA2_Stream0_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_adc1);
}

/* Handler de ADC1: atiende el overrun (OVR), el error que aparece si un
 * resultado nuevo llega antes de que el DMA se lleve el anterior.
 */
void ADC_IRQHandler(void)
{
    HAL_ADC_IRQHandler(&hadc1);
}

/* La HAL la llama desde el handler del DMA cuando se completa el búfer.
 * Solo llega durante una captura: en modo continuo la interrupción TC está
 * apagada. Debe ser breve: apaga TIM2 (un bit de un registro) para que no
 * haya más conversiones que sobrescriban capture_buf, y avisa al bucle.
 * Ojo: no basta con avisar. El DMA es circular; a 50 kHz la siguiente
 * pareja llegaría en 20 us y pisaría capture_buf[0] antes de que el bucle
 * alcance a reaccionar (puede estar 8 ms ocupado con el LCD).
 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if ((hadc->Instance == ADC1) && capture_running) {
        __HAL_TIM_DISABLE(&htim_trig);
        capture_full = true;
    }
}

/* ---- Funciones privadas -------------------------------------------------- */

/* joystick_init() la llama para preparar ADC1 y su DMA, en el orden de la guía.
 * Reloj del ADC: PCLK2 / 4 = 100 MHz / 4 = 25 MHz (el máximo permitido es 36 MHz;
 * /2 daría 50 MHz y se pasaría).
 * Tiempo de muestreo: 56 ciclos = 56 / 25 MHz = 2,24 us. Durante ese tiempo
 * el condensador interno del ADC (unos pocos pF) se carga a través de la
 * fuente. El joystick es un potenciómetro de 10 kOhm: en el punto medio se
 * comporta como una fuente de unos 2,5 kOhm, alta para el ADC. Con 3 o 15 ciclos
 * (0,12 o 0,6 us) el condensador podría no alcanzar a cargarse hasta el valor
 * real y la lectura saldría baja. 56 ciclos da margen y sigue siendo rápido.
 * Conversión de un canal: (56 + 12) ciclos / 25 MHz = 2,72 us; los dos
 * canales tardan 5,44 us. A la frecuencia máxima de rate (50 kHz) el periodo
 * entre disparos es de 20 us, así que siempre sobra tiempo.
 */
static void joystick_adc_init(void)
{
    GPIO_InitTypeDef gpio = {0};             /* configuración de los pines, todo en cero */
    ADC_ChannelConfTypeDef channel = {0};    /* configuración de un canal, todo en cero */

    /* 1. Relojes: ADC1 (APB2), GPIOA (sus pines) y DMA2 (el único DMA que atiende al ADC1) */
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* 2. PA4 y PA1 en modo analógico: desconecta la entrada digital del pin,
     * que consumiría corriente y metería ruido con voltajes intermedios. */
    gpio.Pin  = JOY_PIN_IN4 | JOY_PIN_IN1;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;                 /* una resistencia interna alteraría el voltaje medido */
    HAL_GPIO_Init(JOY_PORT, &gpio);

    /* 3. DMA2 Stream0, canal 0: según la tabla de peticiones del DMA (RM0383),
     * ADC1 está conectado a DMA2 en el stream 0 (o el 4) con el canal 0. */
    hdma_adc1.Instance                 = DMA2_Stream0;
    hdma_adc1.Init.Channel             = DMA_CHANNEL_0;
    hdma_adc1.Init.Direction           = DMA_PERIPH_TO_MEMORY;    /* del registro DR del ADC a la RAM */
    hdma_adc1.Init.PeriphInc           = DMA_PINC_DISABLE;        /* siempre el mismo registro DR */
    hdma_adc1.Init.MemInc              = DMA_MINC_ENABLE;         /* X en [0], Y en [1] */
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD; /* el resultado de 12 bits cabe en 16 */
    hdma_adc1.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD; /* el arreglo es de uint16_t */
    /* Circular: al copiar los 2 datos, el DMA vuelve solo a [0] y sigue. Así
     * el arreglo siempre tiene el último par sin que nadie rearme nada. */
    hdma_adc1.Init.Mode                = DMA_CIRCULAR;
    hdma_adc1.Init.Priority            = DMA_PRIORITY_HIGH;       /* un dato del ADC no puede esperar: overrun */
    hdma_adc1.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;    /* modo directo */
    if (HAL_DMA_Init(&hdma_adc1) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);   /* hadc1 ya sabe qué stream usar */

    /* 4. ADC1: lo que es común a toda la secuencia */
    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;   /* 100 MHz / 4 = 25 MHz */
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;         /* resultados de 0 a 4095 */
    hadc1.Init.ScanConvMode          = ENABLE;     /* scan: un disparo convierte toda la secuencia (IN4 y luego IN1) */
    hadc1.Init.ContinuousConvMode    = DISABLE;    /* sin continuo: cada secuencia la inicia un TRGO */
    hadc1.Init.DiscontinuousConvMode = DISABLE;    /* la secuencia completa con un solo disparo */
    /* Disparo externo, en ADC_CR2:
     *   EXTEN  = 01 -> se convierte con el flanco de subida del disparo.
     *   EXTSEL = 0110 -> la fuente del disparo es el TRGO de TIM2.
     * Con esto el ADC no espera un SWSTART del programa: lo marca el hardware. */
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.ExternalTrigConv      = ADC_EXTERNALTRIGCONV_T2_TRGO;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;   /* el dato ocupa los bits 0 a 11 */
    hadc1.Init.NbrOfConversion       = JOY_CHANNELS;          /* la secuencia tiene 2 conversiones */
    /* DDS = 1: el ADC sigue pidiendo DMA después de la última transferencia.
     * Es obligatorio con DMA circular; con DISABLE el ADC dejaría de pedir
     * datos al primer barrido y el arreglo se congelaría. */
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SEQ_CONV;      /* EOC al final de la secuencia, no por canal */
    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        Error_Handler();
    }

    /* 5. Canales: el rank es la posición en la secuencia */
    channel.Channel      = ADC_CHANNEL_4;            /* IN4 = PA4 = VRx */
    channel.Rank         = 1U;                       /* primero: queda en joy_samples[0] */
    channel.SamplingTime = ADC_SAMPLETIME_56CYCLES;  /* justificado arriba */
    if (HAL_ADC_ConfigChannel(&hadc1, &channel) != HAL_OK) {
        Error_Handler();
    }
    channel.Channel      = ADC_CHANNEL_1;            /* IN1 = PA1 = VRy */
    channel.Rank         = 2U;                       /* segundo: queda en joy_samples[1] */
    if (HAL_ADC_ConfigChannel(&hadc1, &channel) != HAL_OK) {
        Error_Handler();
    }

    /* 6. NVIC: fin de transferencia del DMA y errores del ADC (overrun).
     * Prioridad 3, menos urgente que USART2 (2): perder una muestra del
     * joystick no importa, perder un byte de la terminal sí. */
    HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
    HAL_NVIC_SetPriority(ADC_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(ADC_IRQn);
}

/* Arranca el DMA del ADC sobre buffer y deja encendidas solo las
 * interrupciones del DMA que hacen falta.
 * HAL_ADC_Start_DMA() enciende el ADC (ADON), activa el DMA y, como el
 * disparo es externo, NO inicia una conversión: espera el TRGO de TIM2.
 * El cast (uint32_t *) es porque la HAL declara así el búfer para todas las
 * configuraciones; el DMA escribe medias palabras porque así se configuró
 * MemDataAlignment, sin mirar el tipo de C.
 * La HAL enciende siempre las interrupciones TC (fin) y HT (mitad):
 *   - HT nunca se usa: se apaga.
 *   - TC solo se usa en la captura. En modo continuo llegaría al final de
 *     cada pareja: a 50 kHz serían 50 000 interrupciones por segundo (100 000
 *     con HT) que no hacen nada útil y le quitan tiempo a la CPU.
 */
static void joystick_start_dma(uint16_t *buffer, uint32_t length, bool capture)
{
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)buffer, length) != HAL_OK) {
        Error_Handler();
    }
    __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_HT);
    if (!capture) {
        __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_TC);
    }
}

/* joystick_init() la llama para preparar TIM2 como reloj de muestreo.
 *   PSC = 100 MHz / 1 MHz - 1 = 99   -> el contador avanza cada 1 us
 *   ARR = 1 MHz / 1 kHz - 1  = 999   -> se desborda cada 1000 us = 1 ms
 *   (rate cambia luego el ARR; el PSC queda fijo)
 * En cada desborde (evento de update) TIM2 saca un pulso TRGO hacia el ADC.
 * No se usa la interrupción de TIM2: el disparo ocurre todo en hardware.
 */
static void joystick_tim2_init(void)
{
    TIM_MasterConfigTypeDef master = {0};   /* qué señal sale por TRGO, todo en cero */

    __HAL_RCC_TIM2_CLK_ENABLE();            /* TIM2 está en APB1: recibe 100 MHz */

    htim_trig.Instance               = TIM2;
    htim_trig.Init.Prescaler         = (system_apb1_timer_clock_hz() / JOY_TIM_TICK_HZ) - 1U;   /* 99 */
    htim_trig.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim_trig.Init.Period            = (JOY_TIM_TICK_HZ / JOY_DEFAULT_RATE_HZ) - 1U;            /* 999 */
    htim_trig.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    /* Con precarga, un ARR nuevo (al cambiar la frecuencia con rate) se aplica
     * al terminar el periodo en curso: el contador nunca queda por encima del
     * nuevo límite, lo que haría que diera la vuelta completa (43 s en 32 bits). */
    htim_trig.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&htim_trig) != HAL_OK) {
        Error_Handler();
    }

    /* TRGO = update: MMS = 010 en TIM2_CR2. Sin esta línea TIM2 contaría,
     * pero nunca avisaría al ADC y joy_samples se quedaría en 0. */
    master.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;   /* TIM2 no se sincroniza con otro timer */
    if (HAL_TIMEx_MasterConfigSynchronization(&htim_trig, &master) != HAL_OK) {
        Error_Handler();
    }
}
