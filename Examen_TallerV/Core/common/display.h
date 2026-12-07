/* Core/common/display.h
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Interfaz de las pantallas del LCD: decide qué se muestra y arma el texto
 * de cada fila; lcd.c se encarga de enviarlo.
 * Pantallas de esta etapa:
 *   - Joystick: valores crudos, una barra por eje que crece desde el centro
 *     hacia el lado del movimiento y la dirección en palabras.
 *   - Reloj: día de la semana, fecha y hora del DS1307, y su configuración.
 * El botón del joystick pasa de una a la otra.
 */
#ifndef DISPLAY_H
#define DISPLAY_H

/* app_loop() la llama cuando el botón confirma una pulsación: pasa a la
 * siguiente pantalla y pide redibujar en la próxima llamada a display_update(). */
void display_next_screen(void);

/* app_loop() la llama en cada vuelta. Cada DISPLAY_REFRESH_MS (o enseguida
 * después de cambiar de pantalla) lee el joystick o el RTC y actualiza el LCD.
 * El resto de las vueltas regresa de inmediato. */
void display_update(void);

#endif
