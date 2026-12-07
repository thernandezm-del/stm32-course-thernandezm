/* Core/common/servo.h
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Interfaz del servo SG90 en PA6 (TIM3_CH1, PWM de 50 Hz).
 * Un servo de modelismo no lee el ciclo útil en porcentaje: lee el ancho del
 * pulso en alto, que se repite cada 20 ms. 500 us lo lleva a 0 grados, 1500 us
 * a 90 y 2500 us a 180; en medio, la relación es lineal.
 * Dos modos:
 *   - Manual: queda en el ángulo que se pidió con el comando servo.
 *   - Joy: el bucle principal le pasa el eje X del joystick con servo_follow().
 */
#ifndef SERVO_H
#define SERVO_H

#include <stdbool.h>   /* bool para los resultados */
#include <stdint.h>    /* uint8_t y uint32_t para ángulo y pulso */

#define SERVO_MAX_ANGLE  180U   /* grados */

typedef enum {
    SERVO_MODE_MANUAL = 0,   /* ángulo fijo, el del comando servo */
    SERVO_MODE_JOY           /* sigue al eje X del joystick */
} servo_mode_t;

/* app_init() la llama una vez. Configura PA6 y TIM3 y deja el servo en 90
 * grados (al centro), en modo manual. */
void servo_init(void);

/* Comando servo: guarda el ángulo, pasa a modo manual y mueve el servo.
 * Devuelve false si el ángulo pasa de 180 o el servo no está iniciado. */
bool servo_set_angle(uint8_t angle);

/* El bucle principal la llama en modo joy con el ángulo calculado desde el
 * joystick. En modo manual no hace nada. */
void servo_follow(uint8_t angle);

/* Comando servomode: cambia de modo. Al volver a manual, el servo regresa
 * al último ángulo pedido con el comando servo. */
void servo_set_mode(servo_mode_t mode);

servo_mode_t servo_get_mode(void);
uint8_t servo_get_angle(void);       /* ángulo que tiene ahora (en cualquier modo) */
uint32_t servo_get_pulse_us(void);   /* ancho del pulso actual en us (= CCR1) */

#endif
