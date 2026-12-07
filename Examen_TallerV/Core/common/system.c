/* Core/common/system.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Configura el reloj que alimenta a USART2, al ADC, a TIM2 y a TIM4; intenta
 * encender el cristal LSE y activa la salida de reloj MCO1 en PA8.
 * Implementa las funciones declaradas en system.h: main() llama al
 * configurador durante el arranque y los módulos usan el manejador
 * de errores si una inicialización falla.
 */
#include "stm32f4xx_hal.h"   /* tipos y funciones de la HAL (RCC, PWR y FLASH) */
#include "system.h"          /* prototipos públicos de este módulo */

static volatile bool lse_ready = false;   /* resultado del intento de encender el LSE */

static void system_lse_start(void);

/* Árbol de reloj de la NUCLEO-F411RE: HSI de 16 MHz -> PLL -> SYSCLK y
 * HCLK de 100 MHz (el máximo del F411). APB1 queda en 50 MHz, que es su
 * límite y es el bus donde están USART2, TIM2, TIM3 y TIM4. APB2 queda en
 * 100 MHz y es el bus del ADC1.
 * Ojo: como APB1 tiene divisor /2, los temporizadores de APB1 reciben el
 * doble de PCLK1, es decir 100 MHz. Los módulos no suponen estos números:
 * calculan sus temporizadores y baudios a partir de las frecuencias reales
 * de los buses (HAL_RCC_GetPCLK1Freq()).
 */
/* main() la llama una vez, tras HAL_Init() y antes de iniciar los periféricos.
 * Si falla la configuración del oscilador o el cambio del reloj de los buses,
 * delega la parada en Error_Handler(). El LSE y el MCO1 se configuran al final.
 */
void SystemClock_Config(void)
{
    /* Estructura para configurar los osciladores y el PLL, recibe los parámetros de
     * configuración que recibe la función y los pasa a la HAL para que haga el 
     * trabajo de hardware. 
     */
    RCC_OscInitTypeDef osc = {0};   
    RCC_ClkInitTypeDef clk = {0};   

    /* 1. Regulador en escala 1: es obligatorio para trabajar por encima de 84 MHz 
     * para permitir que haya más voltaje y los transistores cambien más rápido de estado
     * debido a sus capacitancias.
     */

    __HAL_RCC_PWR_CLK_ENABLE(); /* reloj del bloque periférico PWR, sin él no se pueden escribir sus registros
                                 * de configuración.
                                 */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);   /* Se configura la escala de voltaje 
                                                                      * más alta para lo ya mencionado de los
                                                                      * transistores y sus capacitancias.
                                                                      * Esta corresponde a la escala "1"
                                                                      */
    /*Se modifica el PWR (power control register "5") que está en el reference manual, los bits de VOS
    y se cambia al modo 1 de más voltaje */

    /* 2. PLL desde el HSI: 16 MHz / 16 * 200 / 2 = 100 MHz
     * Ojo: el HSI es un oscilador RC interno, menos preciso que un cristal
     * (alrededor de 1 %), pero alcanza de sobra para la UART a 115200.
     * La placa no tiene cristal HSE, por eso todo sale del HSI. */
    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;      /* solo se configura el HSI-ON (no se usa HSE-OFF) */
    osc.HSIState            = RCC_HSI_ON;                  /* el HSI sigue encendido: alimenta al PLL */
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;  /* ajuste de fábrica del HSI */
    osc.PLL.PLLState        = RCC_PLL_ON;                  /* enciende el PLL */
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSI;           /* el PLL toma los 16 MHz del HSI */
    /*Se configura el PLL, se configura el valor que queremos, con estos números se maneja, se divide o multiplica
     * de acuerdo a la frecuencia que se quiera, MNP, Q configura la de USB que debe ser de 48 MHz.
     */
    osc.PLL.PLLM            = 16U;     /* 16 MHz / 16 = 1 MHz a la entrada del VCO (debe estar entre 1 y 2 MHz) */
    osc.PLL.PLLN            = 200U;    /* 1 MHz * 200 = 200 MHz en el VCO (rango permitido: 100 a 432 MHz) */
    osc.PLL.PLLP            = RCC_PLLP_DIV2;   /* 200 MHz / 2 = 100 MHz para SYSCLK */
    osc.PLL.PLLQ            = 5U;      /* salida para USB/SDIO (200 / 5 = 40 MHz); en este proyecto no se usa */
    /*Se verifica si el PLL se configuró correctamente; si no, cae al HANDLER del error*/
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();               /* el PLL no enganchó: no tiene sentido seguir */
    }

    /* 3. Los Buses: AHB /1 = 100 MHz, APB1 /2 = 50 MHz, APB2 /1 = 100 MHz; 3 estados de espera en la flash */
    clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;   /* se configuran los cuatro relojes */
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;   /* SYSCLK deja el HSI y pasa a la salida del PLL */
    /*Acá en base al reloj configurado se escogen los diferentes divisores para cada bus (cada uno tiene su propia frecuencia)*/
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;           /* HCLK = 100 MHz: CPU, SysTick, DMA y GPIO */
    clk.APB1CLKDivider = RCC_HCLK_DIV2;             /* PCLK1 = 50 MHz: el máximo permitido para APB1 */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;             /* PCLK2 = 100 MHz: de aquí sale el reloj del ADC */
    /* Ojo: a 100 MHz la flash no alcanza a entregar una instrucción por ciclo;
     * con 3,3 V necesita 3 estados de espera (FLASH_LATENCY_3). La HAL sube la
     * latencia antes de aumentar la frecuencia, y al final reconfigura el
     * SysTick para que siga dando un tick cada 1 ms con el reloj nuevo. */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3) != HAL_OK) {
        Error_Handler();               /* el cambio de reloj falló: no se puede seguir */
    }

    /* 4. LSE: se intenta después del PLL, en una llamada aparte, para que un
     * fallo del cristal no afecte al reloj principal. */
    system_lse_start();

    /* 5. MCO1 en PA8 mostrando el PLL: 100 MHz / 5 = 20 MHz.
     * Se divide para que la señal salga limpia por el pin y el osciloscopio la
     * mida sin problema: 100 MHz directos quedarían muy redondeados por la
     * capacitancia del pin y de la punta. Con el PLL como fuente la función
     * nunca devuelve false, así que el resultado se ignora a propósito. */
    (void)system_mco_config(RCC_MCO1SOURCE_PLLCLK, RCC_MCODIV_5);
}

/* El mensaje de arranque y el comando info la llaman para informar el LSE. */
bool system_lse_is_ready(void)
{
    return lse_ready;
}

/* SystemClock_Config() la llama con PLL / 5 al arrancar, y los comandos
 * mcosrc y mcodiv la usan a través de system_mco_set(). HAL_RCC_MCOConfig() hace todo el trabajo de hardware:
 * enciende el reloj de GPIOA, pone PA8 en función alterna AF0 (MCO1) a muy
 * alta velocidad y escribe los campos MCO1 (fuente) y MCO1PRE (divisor) del
 * registro RCC_CFGR.
 * Ojo: si se pidiera el LSE sin que hubiera arrancado, PA8 quedaría quieto y
 * el usuario creería que el pin falla; por eso se rechaza antes.
 */
bool system_mco_config(uint32_t source, uint32_t divider)
{
    if ((source == RCC_MCO1SOURCE_LSE) && !lse_ready) {
        return false;                  /* no hay señal de LSE que mostrar */
    }
    HAL_RCC_MCOConfig(RCC_MCO1, source, divider);
    return true;
}

/* Valor del campo MCO1PRE (bits 26:24 de RCC_CFGR) para cada divisor,
 * en el orden 1, 2, 3, 4, 5. Según el manual de referencia: 0xx = sin
 * dividir, 100 = /2, 101 = /3, 110 = /4, 111 = /5. La HAL ya trae esos
 * valores con nombre (RCC_MCODIV_x). */
static const uint32_t mco_div_bits[SYSTEM_MCO_DIV_MAX] = {
    RCC_MCODIV_1, RCC_MCODIV_2, RCC_MCODIV_3, RCC_MCODIV_4, RCC_MCODIV_5
};
/* Valor del campo MCO1 (bits 22:21) para cada fuente, en el orden de
 * system_mco_src_t: 00 = HSI, 01 = LSE, 11 = PLL (10 sería HSE, que no hay). */
static const uint32_t mco_src_bits[SYSTEM_MCO_COUNT] = {
    RCC_MCO1SOURCE_HSI, RCC_MCO1SOURCE_LSE, RCC_MCO1SOURCE_PLLCLK
};
static const char *const mco_src_names[SYSTEM_MCO_COUNT] = { "HSI", "LSE", "PLL" };

/* Traduce los valores del proyecto (enum y 1 a 5) a los bits de la HAL y
 * reutiliza system_mco_config(), que es la que revisa el LSE. */
bool system_mco_set(system_mco_src_t source, uint32_t divider)
{
    if ((source >= SYSTEM_MCO_COUNT) || (divider < 1U) || (divider > SYSTEM_MCO_DIV_MAX)) {
        return false;
    }
    return system_mco_config(mco_src_bits[source], mco_div_bits[divider - 1U]);
}

/* Busca en la tabla qué fuente corresponde a los bits MCO1 de RCC_CFGR. */
system_mco_src_t system_mco_get_source(void)
{
    uint32_t bits = RCC->CFGR & RCC_CFGR_MCO1;   /* solo los bits 22:21 */
    uint32_t i;

    for (i = 0U; i < (uint32_t)SYSTEM_MCO_COUNT; i++) {
        if (bits == mco_src_bits[i]) {
            return (system_mco_src_t)i;
        }
    }
    return SYSTEM_MCO_HSI;   /* 10 (HSE) no se configura nunca en este proyecto */
}

/* Igual, con los bits MCO1PRE. Ojo: 000 a 011 significan todos "sin dividir";
 * la HAL usa 000, que es lo que escribe este proyecto. */
uint32_t system_mco_get_divider(void)
{
    uint32_t bits = RCC->CFGR & RCC_CFGR_MCO1PRE;   /* solo los bits 26:24 */
    uint32_t i;

    for (i = 0U; i < SYSTEM_MCO_DIV_MAX; i++) {
        if (bits == mco_div_bits[i]) {
            return i + 1U;
        }
    }
    return 1U;               /* 001 a 011 también son "sin dividir" */
}

/* Frecuencia de la fuente dividida entre el divisor. Para el PLL se usa
 * HAL_RCC_GetSysClockFreq(), que la calcula con los registros del PLL. */
uint32_t system_mco_get_hz(void)
{
    uint32_t source_hz;

    switch (system_mco_get_source()) {
    case SYSTEM_MCO_LSE:
        source_hz = LSE_VALUE;                   /* 32 768 Hz */
        break;
    case SYSTEM_MCO_PLL:
        source_hz = HAL_RCC_GetSysClockFreq();   /* 100 MHz: SYSCLK sale del PLL */
        break;
    case SYSTEM_MCO_HSI:
    default:
        source_hz = HSI_VALUE;                   /* 16 MHz */
        break;
    }
    return source_hz / system_mco_get_divider();
}

/* info, mcosrc, mcodiv y la vista del reloj la usan para mostrar la fuente del
 * MCO1 como texto (HSI, LSE o PLL). Devuelve "?" si el valor no es válido.
 */
const char *system_mco_source_name(system_mco_src_t source)
{
    if (source >= SYSTEM_MCO_COUNT) {
        return "?";
    }
    return mco_src_names[source];
}

/* Se configuran los relojes de los APB según el PLL del micro. Los timers de
 * APB1 reciben PCLK1 si el divisor de APB1 es 1, o 2 x PCLK1 si el divisor es
 * mayor (regla fija del STM32F4). Con este reloj: 2 x 50 MHz = 100 MHz.
 */
uint32_t system_apb1_timer_clock_hz(void)
{
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();   /* frecuencia real de APB1 */
    if ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) {
        return pclk1;          /* APB1 sin dividir: el timer recibe lo mismo que el bus */
    }
    return 2U * pclk1;         /* APB1 dividido: el timer recibe el doble */
}

/* Se llama desde inicializaciones cuando la HAL devuelve un error.
 * Deshabilita las interrupciones enmascarables y se queda aquí para que
 * el depurador permita localizar en la pila quién detectó el fallo.
 * Ojo: al apagar las interrupciones también se detienen TIM4 (el LED de
 * estado) y el SysTick, así que el LED de PH1 se congela (encendido o
 * apagado): esa es la señal visible de "CPU atascada".
 */
void Error_Handler(void)
{
    __disable_irq();     /* PRIMASK = 1: ninguna interrupción enmascarable vuelve a entrar */
    while (1) {
        /* se queda aquí para siempre; el depurador muestra dónde terminó el programa */
    }
}

/* SystemClock_Config() la llama una vez para encender el cristal LSE de
 * 32.768 kHz (X2, en PC14/PC15). Guarda el resultado en lse_ready.
 * Ojo: el LSE vive en el dominio de respaldo (backup domain), que tras un
 * reset queda protegido contra escritura. HAL_PWR_EnableBkUpAccess() pone en 1
 * el bit DBP de PWR_CR para poder escribir el bit LSEON de RCC_BDCR.
 * Si el cristal no oscila, la HAL espera LSE_STARTUP_TIMEOUT (5000 ms, en
 * stm32f4xx_hal_conf.h) y devuelve HAL_TIMEOUT: el arranque se demora pero NO
 * se bloquea, porque aquí no se llama a Error_Handler().
 */
static void system_lse_start(void)
{
    RCC_OscInitTypeDef osc = {0};   /* todo en cero: PLL.PLLState = RCC_PLL_NONE, el PLL no se toca */

    HAL_PWR_EnableBkUpAccess();     /* DBP = 1: se puede escribir en RCC_BDCR se baja la protección precisamente para esto */
    osc.OscillatorType = RCC_OSCILLATORTYPE_LSE;   /* esta llamada solo configura el LSE */
    osc.LSEState       = RCC_LSE_ON;               /* LSEON = 1: arranca el oscilador del cristal */
    lse_ready = (HAL_RCC_OscConfig(&osc) == HAL_OK);   /* HAL_OK solo si LSERDY se puso en 1 a tiempo */
}
