/* Core/common/commands.h
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Interfaz entre la orden analizada por cmd_parser.c y las acciones del
 * proyecto. Declara commands_execute() para ejecutar un comando y preparar
 * su respuesta en texto, que app.c envía por USART2.
 */
#ifndef COMMANDS_H
#define COMMANDS_H

#include <stddef.h>        /* size_t para el tamaño del búfer de respuesta */
#include "cmd_parser.h"    /* cmd_t, el resultado de cmd_parse() */

/* app.c la llama desde el bucle principal con el resultado de cmd_parse().
 * Busca el comando en la tabla, revisa el número de argumentos, ejecuta la
 * acción y escribe una respuesta terminada en '\0' en reply, sin el fin de
 * línea final ("\r\n" lo agrega app.c). Las respuestas de varias líneas
 * (help) separan sus líneas con "\r\n". size indica el espacio disponible;
 * si la respuesta no cabe, se recorta sin desbordar.
 */
void commands_execute(const cmd_t *cmd, char *reply, size_t size);

/* adcdump imprime 512 líneas, mucho más de lo que cabe en el búfer de TX.
 * Por eso el comando solo deja preparado el volcado, y app.c pide las
 * líneas de una en una con esta función cuando hay espacio para enviarlas.
 * Escribe la siguiente línea (con "\r\n") en line y devuelve true; devuelve
 * false cuando ya no quedan líneas (o no se pidió ningún volcado).
 * Ojo: solo la llama la aplicación de la etapa 3; en las anteriores adcdump
 * imprime el encabezado y nada más. */
bool commands_dump_next_line(char *line, size_t size);

#endif
