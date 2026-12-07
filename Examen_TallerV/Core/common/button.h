/* Core/common/button.h
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Interfaz del pulsador del joystick (SW) en PA10. Al presionarlo el pin va
 * a 0 V (el pull-up interno lo mantiene en 3,3 V cuando está suelto), y ese
 * flanco de bajada dispara la interrupción EXTI10.
 * El antirrebote es por software: la interrupción solo anota la hora del
 * último flanco, y el bucle principal decide si fue una pulsación real.
 */
#ifndef BUTTON_H
#define BUTTON_H

#include <stdbool.h>   /* bool para el resultado de button_was_pressed() */

/* app_init() la llama una vez. Configura PA10 como entrada con pull-up y
 * activa la interrupción por flanco de bajada. */
void button_init(void);

/* app_loop() la llama en cada vuelta. Devuelve true una sola vez por cada
 * pulsación real, cuando los rebotes ya terminaron. */
bool button_was_pressed(void);

#endif
