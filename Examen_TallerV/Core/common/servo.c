/* Core/common/servo.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Configura TIM3, canal 1, para generar en PA6 (D12) el PWM de 50 Hz que
 * mueve el servo SG90, y guarda el modo (manual o joy) y el ángulo.
 * Sigue el patrón de pwm.c de la Tercera Tarea (mismo timer, mismo pin):
 * clocks -> pin -> base de tiempo -> canal -> arranque. Cambian el periodo
 * (20 ms en vez de 1 ms) y que el ciclo se fija en microsegundos, no en %.
 * Este módulo es el único dueño de TIM3 y de PA6: commands.c y el bucle solo
 * piden ángulos.
 * Ojo: el servo debe alimentarse con 5 V de una fuente externa (con GND común
 * con la Nucleo). Al arrancar o si se traba consume 500 a 700 mA, que pueden
 * reiniciar la placa si salen del USB.
 */
#include "stm32f4xx_hal.h"   /* HAL de TIM, GPIO y RCC */
#include "servo.h"           /* prototipos y tipos públicos */
#include "system.h"          /* Error_Handler() y system_apb1_timer_clock_hz() */

#define SERVO_TICK_HZ       1000000U   /* el contador avanza a 1 MHz: 1 tick = 1 us */
#define SERVO_PERIOD_US     20000U     /* 20 ms = 50 Hz, el periodo que espera un servo */
/* Pulsos para 0 y 180 grados. Son los valores típicos del SG90; si el servo
 * zumba o choca en un extremo, se acercan (por ejemplo 600 y 2400 us). */
#define SERVO_MIN_PULSE_US  500U
#define SERVO_MAX_PULSE_US  2500U
#define SERVO_START_ANGLE   90U        /* al arrancar queda al centro */

static TIM_HandleTypeDef htim_servo;               /* static: solo este archivo lo usa */
static bool servo_started = false;                 /* true cuando servo_init() terminó */
static servo_mode_t servo_mode = SERVO_MODE_MANUAL;
static uint8_t servo_manual_angle = SERVO_START_ANGLE;   /* último ángulo del comando servo */
static uint8_t servo_angle = SERVO_START_ANGLE;          /* ángulo aplicado ahora */

static void servo_apply(uint8_t angle);

/* app_init() la llama una vez.
 *   PSC = 100 MHz / 1 MHz - 1 = 99    -> 1 tick = 1 us
 *   ARR = 20000 - 1 = 19999           -> periodo de 20 ms = 50 Hz
 *   CCR1 = ancho del pulso en us      -> 1500 = 1,5 ms en alto = 90 grados
 * Con 1 us por tick, CCR1 es directamente el ancho del pulso: fácil de leer
 * y de comprobar con el osciloscopio. TIM3 es de 16 bits y 19999 cabe.
 */
void servo_init(void)
{
    GPIO_InitTypeDef gpio = {0};       /* configuración del pin, todo en cero */
    TIM_OC_InitTypeDef channel = {0};  /* configuración del canal de salida, todo en cero */

    /* 1. Relojes: GPIOA para el pin y TIM3 para el temporizador */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    /* 2. Pin: PA6 se entrega al canal 1 de TIM3 mediante la función alterna AF2 */
    gpio.Pin       = GPIO_PIN_6;
    gpio.Mode      = GPIO_MODE_AF_PP;       /* función alterna push-pull: el timer maneja el pin */
    gpio.Pull      = GPIO_NOPULL;           /* el timer siempre pone un nivel definido */
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;   /* 50 Hz es muy lento, bordes suaves = menos ruido */
    gpio.Alternate = GPIO_AF2_TIM3;         /* AF2 en PA6 = TIM3_CH1 */
    HAL_GPIO_Init(GPIOA, &gpio);

    /* 3. Base de tiempo */
    htim_servo.Instance               = TIM3;
    htim_servo.Init.Prescaler         = (system_apb1_timer_clock_hz() / SERVO_TICK_HZ) - 1U;   /* 99 */
    htim_servo.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim_servo.Init.Period            = SERVO_PERIOD_US - 1U;                                  /* 19999 */
    htim_servo.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim_servo.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim_servo) != HAL_OK) {
        Error_Handler();
    }

    /* 4. Canal 1 en PWM modo 1: la salida está en alto mientras CNT < CCR1.
     * Ojo: esta función activa la precarga de CCR1; un ángulo nuevo se aplica
     * al empezar el siguiente periodo y nunca corta un pulso a la mitad (un
     * pulso cortado haría que el servo diera un tirón). */
    channel.OCMode     = TIM_OCMODE_PWM1;
    channel.Pulse      = SERVO_MIN_PULSE_US +
                         ((SERVO_START_ANGLE * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / SERVO_MAX_ANGLE);
    channel.OCPolarity = TIM_OCPOLARITY_HIGH;   /* el servo espera pulsos en alto */
    channel.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim_servo, &channel, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    /* 5. Arranque: sin interrupción, el timer maneja el pin solo */
    if (HAL_TIM_PWM_Start(&htim_servo, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    servo_started = true;
}

/* El comando servo la llama. Guarda el ángulo, pasa a modo manual y mueve el
 * servo; devuelve false si el servo no se inició o el ángulo pasa de 180.
 */
bool servo_set_angle(uint8_t angle)
{
    if ((!servo_started) || (angle > SERVO_MAX_ANGLE)) {
        return false;                  /* sin iniciar (etapas anteriores) o ángulo imposible */
    }
    servo_manual_angle = angle;
    servo_mode = SERVO_MODE_MANUAL;    /* pedir un ángulo fijo implica modo manual */
    servo_apply(angle);
    return true;
}

/* servo_follow_joystick() (app.c) la llama cada 20 ms con el ángulo ya
 * filtrado. Solo mueve el servo en modo joy: así el joystick nunca pisa el
 * ángulo fijo del modo manual.
 */
void servo_follow(uint8_t angle)
{
    if (servo_started && (servo_mode == SERVO_MODE_JOY) && (angle <= SERVO_MAX_ANGLE)) {
        servo_apply(angle);
    }
}

/* El comando servomode la llama. Al volver a manual, el servo regresa al
 * último ángulo pedido con el comando servo.
 */
void servo_set_mode(servo_mode_t mode)
{
    servo_mode = mode;
    if (servo_started && (mode == SERVO_MODE_MANUAL)) {
        servo_apply(servo_manual_angle);   /* vuelve al ángulo fijo */
    }
}

/* La vista del servo y app_loop() la consultan para saber si está en modo joy. */
servo_mode_t servo_get_mode(void)
{
    return servo_mode;
}

/* La vista del servo, el comando servo y app.c la consultan: el ángulo actual en grados. */
uint8_t servo_get_angle(void)
{
    return servo_angle;
}

/* El comando servo y la vista del servo la llaman para mostrar el ancho del
 * pulso. Lee el CCR de TIM3: como 1 tick = 1 us, el valor ya está en us.
 * Devuelve 0 si el servo no se inició.
 */
uint32_t servo_get_pulse_us(void)
{
    if (!servo_started) {
        return 0U;
    }
    return __HAL_TIM_GET_COMPARE(&htim_servo, TIM_CHANNEL_1);   /* 1 tick = 1 us */
}

/* ---- Funciones privadas -------------------------------------------------- */

/* Ángulo -> pulso con una regla de tres entera:
 *   pulso = 500 + ángulo x (2500 - 500) / 180
 * Ejemplos: 0 -> 500 us, 90 -> 1500 us, 180 -> 2500 us. Se multiplica antes
 * de dividir para no perder precisión (180 x 2000 = 360 000 cabe en uint32_t).
 */
static void servo_apply(uint8_t angle)
{
    uint32_t pulse_us = SERVO_MIN_PULSE_US +
                        (((uint32_t)angle * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / SERVO_MAX_ANGLE);

    __HAL_TIM_SET_COMPARE(&htim_servo, TIM_CHANNEL_1, pulse_us);   /* escribe CCR1 */
    servo_angle = angle;
}
