/* Core/common/heartbeat.h
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Interfaz del latido visual (LED de estado): heartbeat.c configura TIM4 para
 * cambiar el estado del LED del shield, en PH1, periódicamente. main() inicia
 * el latido y el comando info consulta su intervalo.
 * El intervalo es el tiempo entre dos cambios del LED, así que un parpadeo
 * completo (encendido + apagado) dura el doble: 250 ms dan 2 Hz.
 * Regla del latido: si el LED de PH1 deja de parpadear, la CPU está atascada; si sigue
 * parpadeando pero la terminal no responde, el problema está en la UART.
 */
#ifndef HEARTBEAT_H
#define HEARTBEAT_H

#include <stdbool.h>   /* bool para el resultado de heartbeat_set_period() */
#include <stdint.h>    /* uint32_t para los intervalos en ms */

#define HEARTBEAT_MIN_MS    50U /* Intervalo mínimo: más rápido el parpadeo ya no se distingue bien */
#define HEARTBEAT_MAX_MS  5000U /* Intervalo máximo: más lento parecería que la CPU se colgó */

/* main() la llama una vez para iniciar el latido con el intervalo predeterminado. */
void     heartbeat_init(uint32_t toggle_ms);
/* Cambia el intervalo; devuelve false si el valor está fuera del rango
 * permitido. Ningún comando la usa (el examen pide 250 ms fijos); se conserva
 * de la Tercera Tarea por si se necesita. */
bool     heartbeat_set_period(uint32_t toggle_ms);
/* El comando info la llama para consultar el intervalo actual y
 * ponerlo en su respuesta.
 */
uint32_t heartbeat_get_period(void);

#endif
