/* Core/common/i2c_bus.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Configura I2C1 como maestro a 100 kHz en PB8 (SCL) y PB9 (SDA) y ofrece
 * funciones cortas de lectura y escritura para los módulos del DS1307 y del
 * LCD. Es el único archivo que toca el handle de I2C1: los demás módulos solo
 * pasan la dirección del dispositivo y sus datos.
 * Ojo: la HAL espera la dirección corrida un bit a la izquierda (0x68 -> 0xD0),
 * porque el bit 0 del primer byte indica si es escritura (0) o lectura (1).
 * Aquí se hace ese corrimiento, así que los demás módulos usan la dirección
 * de 7 bits tal como aparece en la hoja de datos.
 * Ojo: HAL_I2C_MspInit vive aquí; si se repitiera en otro .c el enlazador
 * daría "multiple definition".
 */
#include "stm32f4xx_hal.h"   /* HAL de I2C, GPIO y RCC */
#include "i2c_bus.h"         /* prototipos públicos */
#include "system.h"          /* Error_Handler() */

#define I2C_BUS_SPEED_HZ      100000U      /* modo estándar: lo soportan el DS1307 y el PCF8574 */
/* Tiempo límite de una transferencia completa. La HAL lo cuenta desde el
 * inicio de la llamada, no por byte: una fila del LCD son 80 bytes, unos
 * 7,5 ms a 100 kHz (9 bits por byte contando el ACK), así que 50 ms da margen. */
#define I2C_BUS_TIMEOUT_MS    50U
#define I2C_BUS_READY_TRIALS  3U           /* intentos de i2c_bus_is_ready() antes de rendirse */
#define I2C_BUS_PORT          GPIOB        /* los dos pines del bus están en el puerto B */
#define I2C_BUS_PIN_SCL       GPIO_PIN_8   /* PB8 = I2C1_SCL (D15 del Arduino) */
#define I2C_BUS_PIN_SDA       GPIO_PIN_9   /* PB9 = I2C1_SDA (D14 del Arduino) */
#define I2C_BUS_RECOVER_PULSES  9U         /* un byte más el ACK: suficiente para liberar a un esclavo */

static I2C_HandleTypeDef hi2c1;            /* static: la HAL guarda un puntero a él */

static void i2c_bus_recover(void);

/* app_init() la llama una vez. Los valores de los registros los calcula
 * HAL_I2C_Init() con el PCLK1 real (50 MHz):
 *   CR2.FREQ = 50 -> el periférico sabe que su reloj es de 50 MHz.
 *   CCR = PCLK1 / (2 x 100 kHz) = 250 -> SCL pasa 250 ciclos (5 us) en
 *         alto y 250 en bajo: un periodo de 10 us = 100 kHz.
 *   TRISE = FREQ + 1 = 51 -> el tiempo de subida máximo del modo estándar
 *         (1000 ns) medido en ciclos de PCLK1, más uno.
 */
void i2c_bus_init(void)
{
    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = I2C_BUS_SPEED_HZ;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;          /* solo cuenta en modo rápido (400 kHz); aquí no se usa */
    hi2c1.Init.OwnAddress1     = 0U;                       /* el micro es maestro: su dirección propia no se usa */
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;  /* el DS1307 y el PCF8574 usan direcciones de 7 bits */
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0U;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;  /* no responde a la dirección 0 (llamada general) */
    /* Clock stretching permitido: un esclavo lento puede sostener SCL en bajo
     * para pedir tiempo, y el maestro lo espera. */
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {              /* llama a HAL_I2C_MspInit() y escribe CR2, CCR y TRISE */
        Error_Handler();
    }
}

/* HAL_I2C_IsDeviceReady() envía START + dirección y espera el ACK; repite
 * hasta I2C_BUS_READY_TRIALS veces. No escribe ningún dato en el dispositivo.
 */
bool i2c_bus_is_ready(uint8_t address)
{
    return HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(address << 1), I2C_BUS_READY_TRIALS,
                                 I2C_BUS_TIMEOUT_MS) == HAL_OK;
}

/* START, dirección + escritura, los length bytes y STOP. */
bool i2c_bus_write(uint8_t address, uint8_t *data, uint16_t length)
{
    return HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)(address << 1), data, length,
                                   I2C_BUS_TIMEOUT_MS) == HAL_OK;
}

/* START, dirección + escritura, número de registro, los datos y STOP.
 * El dispositivo guarda el primer dato en reg y avanza solo al siguiente. */
bool i2c_bus_write_reg(uint8_t address, uint8_t reg, uint8_t *data, uint16_t length)
{
    return HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(address << 1), reg, I2C_MEMADD_SIZE_8BIT,
                             data, length, I2C_BUS_TIMEOUT_MS) == HAL_OK;
}

/* START, dirección + escritura, número de registro; START repetido,
 * dirección + lectura, length datos (ACK a todos menos al último) y STOP. */
bool i2c_bus_read_reg(uint8_t address, uint8_t reg, uint8_t *data, uint16_t length)
{
    return HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(address << 1), reg, I2C_MEMADD_SIZE_8BIT,
                            data, length, I2C_BUS_TIMEOUT_MS) == HAL_OK;
}

/* La HAL la llama desde HAL_I2C_Init() para preparar el hardware asociado.
 * Reemplaza la implementación débil de la HAL.
 */
void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
    GPIO_InitTypeDef gpio = {0};   /* configuración de los pines, todo en cero */

    if (hi2c->Instance != I2C1) {
        return;                    /* solo se prepara I2C1 */
    }

    /* 1. Reloj del puerto B y, si hace falta, liberar el bus (ver i2c_bus_recover) */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    i2c_bus_recover();

    /* 2. Pines: PB8 = SCL, PB9 = SDA, entregados a I2C1 mediante AF4.
     * Open-drain es obligatorio en I2C: cada dispositivo solo puede llevar la
     * línea a 0 V o soltarla; el 1 lo ponen las resistencias de pull-up. Así,
     * si dos dispositivos escriben a la vez, nadie hace cortocircuito: gana el 0. */
    gpio.Pin       = I2C_BUS_PIN_SCL | I2C_BUS_PIN_SDA;
    gpio.Mode      = GPIO_MODE_AF_OD;        /* función alterna, salida open-drain */
    /* Los módulos ya traen pull-ups de unos 4,7 kOhm; la interna (unos 40 kOhm)
     * queda en paralelo y casi no cambia nada, pero mantiene el bus en alto
     * si se desconectan los módulos. */
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF4_I2C1;          /* AF4 en PB8/PB9 = I2C1_SCL/I2C1_SDA */
    HAL_GPIO_Init(I2C_BUS_PORT, &gpio);

    /* 3. Reloj de I2C1 (está en APB1, 50 MHz) */
    __HAL_RCC_I2C1_CLK_ENABLE();
}

/* ---- Funciones privadas -------------------------------------------------- */

/* HAL_I2C_MspInit() la llama antes de entregar los pines a I2C1.
 * Problema que resuelve: si se presiona reset justo mientras el DS1307 está
 * enviando un byte con un 0, el esclavo se queda sosteniendo SDA en bajo y
 * esperando pulsos de reloj que ya nadie le da. El micro arranca, ve el bus
 * ocupado y ninguna transferencia funciona hasta desconectar la alimentación.
 * Solución: se manejan los pines como GPIO y, mientras SDA siga en bajo, se
 * dan hasta 9 pulsos en SCL para que el esclavo termine su byte y suelte SDA.
 * Si el bus ya estaba libre (lo normal), no se da ningún pulso.
 */
static void i2c_bus_recover(void)
{
    GPIO_InitTypeDef gpio = {0};   /* configuración de los pines, todo en cero */
    uint32_t i;                    /* número de pulso */

    gpio.Pin   = I2C_BUS_PIN_SCL | I2C_BUS_PIN_SDA;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;   /* open-drain también aquí: nunca se fuerza un 1 */
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(I2C_BUS_PORT, I2C_BUS_PIN_SCL | I2C_BUS_PIN_SDA, GPIO_PIN_SET);   /* las dos sueltas */
    HAL_GPIO_Init(I2C_BUS_PORT, &gpio);

    /* En open-drain, leer el pin da el nivel real de la línea, aunque el micro
     * la tenga suelta: si sale 0, otro dispositivo la está sosteniendo. */
    for (i = 0U; (i < I2C_BUS_RECOVER_PULSES) &&
                 (HAL_GPIO_ReadPin(I2C_BUS_PORT, I2C_BUS_PIN_SDA) == GPIO_PIN_RESET); i++) {
        HAL_GPIO_WritePin(I2C_BUS_PORT, I2C_BUS_PIN_SCL, GPIO_PIN_RESET);
        HAL_Delay(1U);                  /* 1 ms por medio ciclo: muy lento, pero el esclavo no tiene mínimo */
        HAL_GPIO_WritePin(I2C_BUS_PORT, I2C_BUS_PIN_SCL, GPIO_PIN_SET);
        HAL_Delay(1U);
    }
}
