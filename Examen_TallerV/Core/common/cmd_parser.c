/* Core/common/cmd_parser.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Analiza la línea que app.c ensambló con los bytes recibidos por UART.
 * No accede al hardware ni conoce los comandos: separa las palabras y las
 * entrega agrupadas en cmd_t (la estructura del .h) para que commands.c las
 * busque en su tabla.
 * Ojo: no copia texto, solo guarda punteros dentro de la misma línea, así
 * que el arreglo line de app.c no se puede reutilizar hasta ejecutar el comando.
 */
#include "cmd_parser.h"    /* cmd_t y CMD_MAX_ARGS */

static bool is_separator(char c);

/* app.c la llama desde el bucle principal al completar una línea. Modifica
 * line al convertir sus separadores en terminadores de cadena y guarda
 * punteros a esas palabras dentro de cmd. Ambos datos deben seguir válidos
 * mientras commands.c use el resultado. Devuelve false para una línea vacía.
 * Ejemplo: "servo   90" queda como "servo\0\0\090" con
 * name = "servo", argc = 1 y argv[0] = "90".
 */
bool cmd_parse(char *line, cmd_t *cmd)
{
    const char *words[CMD_MAX_ARGS + 1U];   /* el nombre + hasta CMD_MAX_ARGS argumentos */
    uint8_t word_count = 0U;                 /* palabras encontradas hasta ahora */
    char *cursor = line;                     /* recorre la línea carácter por carácter */
    uint8_t i;                               /* índice para copiar los argumentos */

    cmd->too_many_args = false;              /* se parte de que la línea es válida */

    /* 1. Divide la línea en palabras: cada separador se vuelve '\0' */
    while (*cursor != '\0') {
        if (is_separator(*cursor)) {
            *cursor = '\0';                  /* el separador termina la palabra anterior */
            cursor++;
        } else if (word_count == (CMD_MAX_ARGS + 1U)) {
            cmd->too_many_args = true;       /* empieza una palabra que ya no cabe en words[] */
            break;                           /* el resto de la línea no se revisa */
        } else {
            words[word_count] = cursor;      /* aquí empieza una palabra nueva */
            word_count++;
            while ((*cursor != '\0') && !is_separator(*cursor)) {
                cursor++;                    /* avanza hasta el final de la palabra */
            }
        }
    }
    if (word_count == 0U) {
        return false;                        /* línea vacía o solo con espacios */
    }

    /* 2. La primera palabra es el nombre; las restantes son los argumentos */
    cmd->name = words[0];
    cmd->argc = (uint8_t)(word_count - 1U);  /* todas menos el nombre */
    for (i = 0U; i < cmd->argc; i++) {
        cmd->argv[i] = words[i + 1U];        /* argv[0] es la segunda palabra de la línea */
    }
    return true;
}

/* La usa cmd_parse() para tratar espacios y tabuladores como límites entre
 * argumentos, y reconocer también los finales de línea (\r y \n) si llegan
 * dentro de la cadena. Devuelve true si c separa dos palabras.
 */
static bool is_separator(char c)
{
    return (c == ' ') || (c == '\t') || (c == '\r') || (c == '\n');
}
