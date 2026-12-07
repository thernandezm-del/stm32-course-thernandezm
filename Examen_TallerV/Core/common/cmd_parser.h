/* Core/common/cmd_parser.h
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Interfaz del analizador que recibe una línea ya ensamblada desde app.c
 * y la separa en el nombre del comando y sus argumentos. Declara cmd_t, el
 * límite de argumentos y cmd_parse() para que commands.c pueda buscar el
 * comando en su tabla y ejecutarlo. Por ejemplo, "settime 18 45 00" la separa
 * en settime, "18", "45" y "00".
 * Ojo: a diferencia de la Tercera Tarea, aquí ya no hay enum de comandos: el
 * parser solo separa palabras y no sabe qué comandos existen. La única lista
 * de comandos es la tabla de commands.c, así que un comando nuevo es una fila
 * nueva en esa tabla.
 */
#ifndef CMD_PARSER_H
#define CMD_PARSER_H

#include <stdbool.h>   /* bool para el resultado de cmd_parse() */
#include <stdint.h>    /* uint8_t para el número de argumentos */

#define CMD_MAX_ARGS  8U   /* argumentos máximos después del nombre (settime y setdate usan 3) */

/* Resultado del análisis: name y argv apuntan a palabras dentro de line.
 * La línea debe seguir válida mientras se use este resultado.
 */
typedef struct {
    const char *name;                  /* la primera palabra: el nombre del comando */
    uint8_t     argc;                  /* cuántos argumentos vinieron después del nombre */
    const char *argv[CMD_MAX_ARGS];    /* los argumentos, cada uno terminado en '\0' */
    bool        too_many_args;         /* true si la línea traía más de CMD_MAX_ARGS argumentos */
} cmd_t;

/* app.c la llama desde el bucle principal con la línea recibida. Separa las
 * palabras modificando line, guarda sus posiciones en cmd y devuelve false
 * si la línea está vacía. cmd y line deben ser válidos para la llamada.
 */
bool cmd_parse(char *line, cmd_t *cmd);

#endif
