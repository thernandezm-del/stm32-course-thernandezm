/* Core/common/commands.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Ejecuta los comandos que llegan por la terminal y prepara sus respuestas.
 * app.c consume esas respuestas y las envía por USART2; este módulo no recibe
 * ni transmite bytes. Expone commands_execute() y mantiene privadas la tabla
 * de comandos y la función de cada uno.
 * Este módulo decide qué significa cada orden (validar y responder), pero no
 * toca registros: para el hardware llama a joystick.c, heartbeat.c, system.c
 * ds1307.c y servo.c.
 * Ojo: para agregar un comando en etapas futuras basta con escribir su
 * función y agregar una fila en cmd_table: help, la búsqueda y la revisión
 * de argumentos salen solas de la tabla.
 */
#include <stdio.h>            /* snprintf() */
#include <string.h>           /* strcmp() */
#include "stm32f4xx_hal.h"    /* HAL_GetTick() y HAL_RCC_GetSysClockFreq() */
#include "commands.h"         /* prototipo público y cmd_t */
#include "joystick.h"         /* joystick_read() y joystick_to_millivolts() */
#include "heartbeat.h"        /* heartbeat_get_period() */
#include "system.h"           /* system_lse_is_ready() */
#include "ds1307.h"           /* ajustes del RTC: hora, fecha, formato y SQW */
#include "servo.h"            /* servo_set_angle() y servo_set_mode() */

/* Firma común de todas las funciones de comando: reciben la orden ya
 * separada y escriben su respuesta en reply, sin pasarse de size bytes. */
typedef void (*cmd_handler_t)(const cmd_t *cmd, char *reply, size_t size);

/* Una fila de la tabla de comandos: todo lo que el sistema sabe de un comando. */
typedef struct {
    const char   *name;         /* la palabra que escribe el usuario */
    const char   *usage;        /* cómo se escribe, con sus argumentos; lo muestran help y los errores */
    const char   *description;  /* qué hace, para un usuario que no conoce el sistema */
    uint8_t       min_args;     /* argumentos mínimos después del nombre */
    uint8_t       max_args;     /* argumentos máximos (no puede pasar de CMD_MAX_ARGS) */
    cmd_handler_t handler;      /* puntero a la función que ejecuta el comando */
} cmd_entry_t;

static void cmd_help(const cmd_t *cmd, char *reply, size_t size);
static void cmd_joy(const cmd_t *cmd, char *reply, size_t size);
static void cmd_info(const cmd_t *cmd, char *reply, size_t size);
static void cmd_mcosrc(const cmd_t *cmd, char *reply, size_t size);
static void cmd_mcodiv(const cmd_t *cmd, char *reply, size_t size);
static void mco_reply(char *reply, size_t size);
static void cmd_settime(const cmd_t *cmd, char *reply, size_t size);
static void cmd_setdate(const cmd_t *cmd, char *reply, size_t size);
static void cmd_hourfmt(const cmd_t *cmd, char *reply, size_t size);
static void cmd_sqw(const cmd_t *cmd, char *reply, size_t size);
static void cmd_rate(const cmd_t *cmd, char *reply, size_t size);
static void cmd_capture(const cmd_t *cmd, char *reply, size_t size);
static void cmd_adcdump(const cmd_t *cmd, char *reply, size_t size);
static void cmd_servo(const cmd_t *cmd, char *reply, size_t size);
static void cmd_servomode(const cmd_t *cmd, char *reply, size_t size);
static bool parse_u32(const char *text, uint32_t min, uint32_t max, uint32_t *value);

/* Estado del volcado de adcdump: la siguiente muestra que falta imprimir.
 * dump_index = JOY_CAPTURE_LEN significa "no hay volcado en curso". */
static uint16_t dump_index = JOY_CAPTURE_LEN;
static bool parse_number(const char *text, uint8_t min, uint8_t max, uint8_t *value);

/* La tabla de comandos. Es const, así que queda en flash y no ocupa RAM.
 * Ojo: la comparación distingue mayúsculas: "HELP" no se reconoce como help.
 * El nombre de una función sin paréntesis (cmd_help) es su dirección: eso es
 * lo que se guarda en handler, y commands_execute() la llama a través de él.
 */
static const cmd_entry_t cmd_table[] = {
    /* nombre     uso                    descripción                                                min max  función */
    { "help",    "help",                "Lista todos los comandos con su uso y descripcion",       0U, 0U, cmd_help },
    { "joy",     "joy",                 "Lee una vez los ejes X e Y del joystick (crudo y mV)",    0U, 0U, cmd_joy  },
    { "info",    "info",                "Estado del sistema: SYSCLK, LSE, LED y tiempo encendido", 0U, 0U, cmd_info },
    { "mcosrc",  "mcosrc hsi|lse|pll",  "Senal que sale por el MCO1 (PA8), con el divisor actual",  1U, 1U, cmd_mcosrc },
    { "mcodiv",  "mcodiv 1|2|3|4|5",    "Divisor del MCO1 (PA8), con la senal actual",              1U, 1U, cmd_mcodiv },
    { "settime", "settime hh mm ss",    "Ajusta la hora del RTC, siempre en 24 h (hh de 0 a 23)",  3U, 3U, cmd_settime },
    { "setdate", "setdate dd mm aa",    "Ajusta la fecha del RTC (aa de 00 a 99 = 2000 a 2099)",   3U, 3U, cmd_setdate },
    { "hourfmt", "hourfmt 12|24",       "Muestra la hora del RTC en formato 12 h (AM/PM) o 24 h",  1U, 1U, cmd_hourfmt },
    { "sqw",     "sqw off|1|4k|8k|32k", "Onda cuadrada en el pin SQW del DS1307 (Hz), o apagada",  1U, 1U, cmd_sqw },
    { "rate",    "rate <hz>",           "Frecuencia de muestreo del ADC, de 100 a 50000 Hz",       1U, 1U, cmd_rate },
    { "capture", "capture",             "Captura 512 muestras de PA4 y PA1 a la frecuencia actual", 0U, 0U, cmd_capture },
    { "adcdump", "adcdump",             "Imprime la ultima captura como CSV (i,PA4,PA1)",          0U, 0U, cmd_adcdump },
    { "servo",   "servo <0-180>",       "Mueve el servo a ese angulo en grados (modo manual)",     1U, 1U, cmd_servo },
    { "servomode", "servomode manual|joy", "manual: angulo fijo; joy: el eje X del joystick lo mueve", 1U, 1U, cmd_servomode },
};

/* Número de filas de la tabla, calculado al compilar: tamaño total / tamaño de una fila */
#define CMD_TABLE_LEN  (sizeof cmd_table / sizeof cmd_table[0])

/* app.c la llama desde el bucle principal después de cmd_parse(). Busca el
 * nombre en la tabla, revisa que la cantidad de argumentos esté entre
 * min_args y max_args, y llama a la función de esa fila. Se ejecuta fuera de
 * una interrupción.
 * Ojo: snprintf() nunca escribe más de size bytes y siempre deja el '\0';
 * si el texto no cabe, se recorta. El (void) indica que su resultado se
 * ignora a propósito.
 */
void commands_execute(const cmd_t *cmd, char *reply, size_t size)
{
    const cmd_entry_t *entry = NULL;   /* la fila encontrada; NULL si el nombre no existe */
    size_t i;                          /* índice para recorrer la tabla */

    /* 1. Busca el nombre en la tabla */
    for (i = 0U; i < CMD_TABLE_LEN; i++) {
        if (strcmp(cmd->name, cmd_table[i].name) == 0) {   /* strcmp devuelve 0 si son iguales */
            entry = &cmd_table[i];
            break;                     /* ya se encontró, no hace falta seguir */
        }
    }
    if (entry == NULL) {
        (void)snprintf(reply, size, "ERR: comando desconocido. Escriba help");
        return;
    }

    /* 2. Revisa la cantidad de argumentos antes de ejecutar nada */
    if (cmd->too_many_args || (cmd->argc < entry->min_args) || (cmd->argc > entry->max_args)) {
        (void)snprintf(reply, size, "ERR: argumentos invalidos. Uso: %s", entry->usage);
        return;
    }

    /* 3. Llama a la función de la fila a través del puntero */
    entry->handler(cmd, reply, size);
}

/* help: recorre la tabla y escribe una línea por comando, con su uso
 * alineado a la izquierda y su descripción. Como sale de la tabla, un
 * comando nuevo aparece aquí sin tocar esta función.
 */
static void cmd_help(const cmd_t *cmd, char *reply, size_t size)
{
    size_t used;   /* caracteres que ya están en reply */
    size_t i;      /* índice para recorrer la tabla */
    int written;   /* lo que devolvió cada snprintf() */

    (void)cmd;     /* help no usa argumentos; el cast evita el aviso de parámetro sin usar */

    written = snprintf(reply, size, "Comandos (en minusculas, argumentos separados por espacios):");
    if ((written < 0) || ((size_t)written >= size)) {
        return;                        /* ni el título cupo: se deja recortado */
    }
    used = (size_t)written;

    for (i = 0U; i < CMD_TABLE_LEN; i++) {
        /* %-20s rellena el uso con espacios hasta 20 caracteres (el más largo,
         * el de servomode, tiene justo 20): las descripciones quedan en columna */
        written = snprintf(&reply[used], size - used, "\r\n  %-20s %s",
                           cmd_table[i].usage, cmd_table[i].description);
        /* Se detiene ante un error o si el texto ya no cabe en reply
         * (snprintf devuelve lo que habría escrito, aunque lo haya recortado). */
        if ((written < 0) || ((size_t)written >= (size - used))) {
            break;
        }
        used += (size_t)written;       /* la siguiente línea va justo después de esta */
    }
}

/* joy: una lectura de los dos ejes, con el formato exacto
 * "X: 2048 (1650 mV) | Y: 2051 (1653 mV)". El ADC ya muestreó en segundo
 * plano; aquí solo se lee el último par que dejó el DMA.
 */
static void cmd_joy(const cmd_t *cmd, char *reply, size_t size)
{
    uint16_t x_raw;   /* último valor crudo del eje X (0 a 4095) */
    uint16_t y_raw;   /* último valor crudo del eje Y (0 a 4095) */

    (void)cmd;        /* joy no usa argumentos */

    if (!joystick_read(&x_raw, &y_raw)) {
        (void)snprintf(reply, size, "ERR: el ADC no esta iniciado");
        return;
    }
    /* Se convierte a unsigned para que coincida con %u y %lu */
    (void)snprintf(reply, size, "X: %u (%lu mV) | Y: %u (%lu mV)",
                   (unsigned)x_raw, (unsigned long)joystick_to_millivolts(x_raw),
                   (unsigned)y_raw, (unsigned long)joystick_to_millivolts(y_raw));
}

/* info: estado general del sistema en una línea. La fecha y la hora no se
 * imprimen aquí a propósito: se ven en la vista de reloj del LCD.
 * HAL_RCC_GetSysClockFreq() calcula SYSCLK leyendo los registros del RCC y
 * del PLL, así que confirma que el reloj de verdad quedó en 100 MHz.
 * Ojo: el tiempo encendido vuelve a 0 después de unos 49,7 días (2^32 ms).
 */
static void cmd_info(const cmd_t *cmd, char *reply, size_t size)
{
    (void)cmd;        /* info no usa argumentos */

    (void)snprintf(reply, size, "SYSCLK: %lu MHz | LSE: %s | MCO1: %s/%lu = %lu Hz | LED: %lu ms | ADC: %lu Hz | Encendido: %lu ms",
                   (unsigned long)(HAL_RCC_GetSysClockFreq() / 1000000U),
                   system_lse_is_ready() ? "OK" : "FALLA",
                   system_mco_source_name(system_mco_get_source()),
                   (unsigned long)system_mco_get_divider(),
                   (unsigned long)system_mco_get_hz(),
                   (unsigned long)heartbeat_get_period(),
                   (unsigned long)joystick_get_rate(),
                   (unsigned long)HAL_GetTick());
}

/* ---- Comandos del MCO1 (puntos 2b y 3b) ---------------------------------
 * Cada comando cambia una sola cosa y conserva la otra: mcosrc cambia la
 * señal y deja el divisor; mcodiv cambia el divisor y deja la señal. La
 * respuesta lee RCC_CFGR, así confirma lo que de verdad quedó en el hardware.
 */

/* mcosrc hsi|lse|pll. Si el LSE no arrancó, responde con error y no toca
 * el MCO1 (system_mco_set() lo revisa). */
static void cmd_mcosrc(const cmd_t *cmd, char *reply, size_t size)
{
    system_mco_src_t source;   /* fuente pedida */

    if (strcmp(cmd->argv[0], "hsi") == 0) {
        source = SYSTEM_MCO_HSI;
    } else if (strcmp(cmd->argv[0], "lse") == 0) {
        source = SYSTEM_MCO_LSE;
    } else if (strcmp(cmd->argv[0], "pll") == 0) {
        source = SYSTEM_MCO_PLL;
    } else {
        (void)snprintf(reply, size, "ERR: argumentos invalidos. Uso: mcosrc hsi|lse|pll");
        return;
    }
    if (!system_mco_set(source, system_mco_get_divider())) {
        (void)snprintf(reply, size, "ERR: el LSE no arranco, no se puede mostrar en el MCO1");
        return;
    }
    mco_reply(reply, size);
}

/* mcodiv 1|2|3|4|5 */
static void cmd_mcodiv(const cmd_t *cmd, char *reply, size_t size)
{
    uint32_t divider;          /* divisor pedido */

    if ((!parse_u32(cmd->argv[0], 1U, SYSTEM_MCO_DIV_MAX, &divider)) ||
        (!system_mco_set(system_mco_get_source(), divider))) {
        (void)snprintf(reply, size, "ERR: argumentos invalidos. Uso: mcodiv 1|2|3|4|5");
        return;
    }
    mco_reply(reply, size);
}

/* Respuesta común de los dos comandos: "OK: MCO1 = PLL / 5 = 20000000 Hz".
 * Ojo: con PLL / 1 salen 100 MHz por PA8, el límite del pin; muchos
 * osciloscopios no los muestran bien, por eso se avisa. */
static void mco_reply(char *reply, size_t size)
{
    uint32_t hz = system_mco_get_hz();   /* frecuencia en PA8 */

    (void)snprintf(reply, size, "OK: MCO1 (PA8) = %s / %lu = %lu Hz%s",
                   system_mco_source_name(system_mco_get_source()),
                   (unsigned long)system_mco_get_divider(), (unsigned long)hz,
                   (hz > 50000000U) ? " (ojo: muy alta para el pin y el osciloscopio)" : "");
}

/* ---- Comandos del RTC (DS1307) -------------------------------------------
 * Responden solo "OK: ..." o "ERR: ...": por decisión del proyecto la fecha
 * y la hora no se imprimen en la terminal, se ven en el LCD.
 */

/* settime hh mm ss: siempre se escribe en 24 h, aunque el chip esté en 12 h;
 * ds1307_set_time() la convierte al formato del chip. Así el usuario no
 * tiene que escribir AM o PM. */
static void cmd_settime(const cmd_t *cmd, char *reply, size_t size)
{
    uint8_t hours;     /* 0 a 23 */
    uint8_t minutes;   /* 0 a 59 */
    uint8_t seconds;   /* 0 a 59 */

    if ((!parse_number(cmd->argv[0], 0U, 23U, &hours)) ||
        (!parse_number(cmd->argv[1], 0U, 59U, &minutes)) ||
        (!parse_number(cmd->argv[2], 0U, 59U, &seconds))) {
        (void)snprintf(reply, size, "ERR: hora invalida. Uso: settime hh mm ss (hh 0-23, mm y ss 0-59)");
        return;
    }
    if (!ds1307_set_time(hours, minutes, seconds)) {
        (void)snprintf(reply, size, "ERR: el RTC no responde");
        return;
    }
    (void)snprintf(reply, size, "OK: hora guardada en el RTC");
}

/* setdate dd mm aa: primero valida cada número por separado y después que
 * la fecha exista (31/04 o 29/02/25 se rechazan). */
static void cmd_setdate(const cmd_t *cmd, char *reply, size_t size)
{
    uint8_t day;       /* 1 a 31 */
    uint8_t month;     /* 1 a 12 */
    uint8_t year;      /* 0 a 99 */

    if ((!parse_number(cmd->argv[0], 1U, 31U, &day)) ||
        (!parse_number(cmd->argv[1], 1U, 12U, &month)) ||
        (!parse_number(cmd->argv[2], 0U, 99U, &year)) ||
        (!ds1307_date_is_valid(day, month, year))) {
        (void)snprintf(reply, size, "ERR: fecha invalida. Uso: setdate dd mm aa (ej. setdate 02 12 26)");
        return;
    }
    if (!ds1307_set_date(day, month, year)) {
        (void)snprintf(reply, size, "ERR: el RTC no responde");
        return;
    }
    (void)snprintf(reply, size, "OK: fecha guardada en el RTC");
}

/* hourfmt 12|24: cambia el bit 6 del registro de horas del DS1307. */
static void cmd_hourfmt(const cmd_t *cmd, char *reply, size_t size)
{
    bool use_12h;      /* true = 12 h */

    if (strcmp(cmd->argv[0], "12") == 0) {
        use_12h = true;
    } else if (strcmp(cmd->argv[0], "24") == 0) {
        use_12h = false;
    } else {
        (void)snprintf(reply, size, "ERR: argumentos invalidos. Uso: hourfmt 12|24");
        return;
    }
    if (!ds1307_set_hour_format(use_12h)) {
        (void)snprintf(reply, size, "ERR: el RTC no responde");
        return;
    }
    (void)snprintf(reply, size, "OK: formato de %s h", cmd->argv[0]);
}

/* sqw off|1|4k|8k|32k: busca la palabra en una tabla pequeña que la asocia
 * con el modo del DS1307, igual que la tabla de comandos. */
static void cmd_sqw(const cmd_t *cmd, char *reply, size_t size)
{
    static const struct {
        const char  *word;      /* lo que escribe el usuario */
        ds1307_sqw_t mode;      /* el modo correspondiente */
    } sqw_options[] = {
        { "off", DS1307_SQW_OFF   },
        { "1",   DS1307_SQW_1HZ   },
        { "4k",  DS1307_SQW_4KHZ  },
        { "8k",  DS1307_SQW_8KHZ  },
        { "32k", DS1307_SQW_32KHZ },
    };
    size_t i;                   /* índice para recorrer las opciones */

    for (i = 0U; i < (sizeof sqw_options / sizeof sqw_options[0]); i++) {
        if (strcmp(cmd->argv[0], sqw_options[i].word) == 0) {
            if (!ds1307_set_sqw(sqw_options[i].mode)) {
                (void)snprintf(reply, size, "ERR: el RTC no responde");
                return;
            }
            (void)snprintf(reply, size, "OK: SQW = %s", ds1307_sqw_name(sqw_options[i].mode));
            return;
        }
    }
    (void)snprintf(reply, size, "ERR: argumentos invalidos. Uso: sqw off|1|4k|8k|32k");
}

/* ---- Comandos del ADC (puntos 5b, 5c y 5d) y del servo (3e) -------------- */

/* rate <hz>: cambia el ARR de TIM2 y responde la frecuencia real con el ARR,
 * porque 1 MHz / hz no siempre es entero (30000 Hz -> ARR 32 -> 30303 Hz). */
static void cmd_rate(const cmd_t *cmd, char *reply, size_t size)
{
    uint32_t rate_hz;   /* frecuencia pedida */

    if (!parse_u32(cmd->argv[0], JOY_RATE_MIN_HZ, JOY_RATE_MAX_HZ, &rate_hz)) {
        (void)snprintf(reply, size, "ERR: argumentos invalidos. Uso: rate <hz> (%lu a %lu)",
                       (unsigned long)JOY_RATE_MIN_HZ, (unsigned long)JOY_RATE_MAX_HZ);
        return;
    }
    if (!joystick_set_rate(rate_hz)) {
        (void)snprintf(reply, size, "ERR: no se puede cambiar durante una captura");
        return;
    }
    (void)snprintf(reply, size, "OK: muestreo a %lu Hz (TIM2: PSC = 99, ARR = %lu)",
                   (unsigned long)joystick_get_rate(), (unsigned long)joystick_get_arr());
}

/* capture: solo la arranca y responde enseguida. El aviso de fin lo da app.c
 * cuando joystick_capture_poll() devuelve true. No se permite durante un
 * adcdump, porque cambiaría los datos a mitad del volcado. */
static void cmd_capture(const cmd_t *cmd, char *reply, size_t size)
{
    (void)cmd;

    if (dump_index < JOY_CAPTURE_LEN) {
        (void)snprintf(reply, size, "ERR: espere a que termine adcdump");
        return;
    }
    if (!joystick_capture_start()) {
        (void)snprintf(reply, size, "ERR: ya hay una captura en curso");
        return;
    }
    /* 512 muestras / frecuencia = duración; se informa en ms */
    (void)snprintf(reply, size, "OK: capturando %u muestras por canal a %lu Hz (%lu ms)...",
                   (unsigned)JOY_CAPTURE_LEN, (unsigned long)joystick_get_rate(),
                   (unsigned long)((JOY_CAPTURE_LEN * 1000U) / joystick_get_rate()));
}

/* adcdump: responde el encabezado y deja dump_index en 0; las 512 líneas las
 * pide app.c con commands_dump_next_line(). El encabezado dice la frecuencia
 * y el tiempo entre muestras (dt), que hacen falta para graficar: la muestra
 * i ocurrió en t = i x dt. */
static void cmd_adcdump(const cmd_t *cmd, char *reply, size_t size)
{
    (void)cmd;

    if (joystick_capture_busy()) {
        (void)snprintf(reply, size, "ERR: captura en curso, espere el aviso");
        return;
    }
    if (!joystick_capture_available()) {
        (void)snprintf(reply, size, "ERR: no hay captura. Escriba capture primero");
        return;
    }
    dump_index = 0U;
    (void)snprintf(reply, size, "# %u muestras por canal a %lu Hz (dt = %lu us)\r\ni,PA4,PA1",
                   (unsigned)JOY_CAPTURE_LEN, (unsigned long)joystick_capture_rate(),
                   (unsigned long)(1000000U / joystick_capture_rate()));
}

/* app_loop() la llama varias veces por vuelta mientras dura adcdump.
 * Escribe en line la siguiente pareja "i,PA4,PA1" y devuelve true; devuelve
 * false cuando ya salieron las 512 líneas (o no hay captura) y el volcado termina.
 */
bool commands_dump_next_line(char *line, size_t size)
{
    uint16_t pa4;   /* muestra de PA4 */
    uint16_t pa1;   /* muestra de PA1 */

    if ((dump_index >= JOY_CAPTURE_LEN) || (!joystick_capture_get(dump_index, &pa4, &pa1))) {
        dump_index = JOY_CAPTURE_LEN;   /* terminado (o no había nada que volcar) */
        return false;
    }
    (void)snprintf(line, size, "%u,%u,%u\r\n", (unsigned)dump_index, (unsigned)pa4, (unsigned)pa1);
    dump_index++;
    return true;
}

/* servo <0-180>: fija el ángulo y pasa a modo manual. */
static void cmd_servo(const cmd_t *cmd, char *reply, size_t size)
{
    uint32_t angle;   /* grados */

    if (!parse_u32(cmd->argv[0], 0U, SERVO_MAX_ANGLE, &angle)) {
        (void)snprintf(reply, size, "ERR: argumentos invalidos. Uso: servo <0-180>");
        return;
    }
    if (!servo_set_angle((uint8_t)angle)) {
        (void)snprintf(reply, size, "ERR: el servo no esta iniciado");
        return;
    }
    (void)snprintf(reply, size, "OK: servo a %lu grados, pulso de %lu us (modo manual)",
                   (unsigned long)angle, (unsigned long)servo_get_pulse_us());
}

/* servomode manual|joy */
static void cmd_servomode(const cmd_t *cmd, char *reply, size_t size)
{
    if (strcmp(cmd->argv[0], "manual") == 0) {
        servo_set_mode(SERVO_MODE_MANUAL);
        (void)snprintf(reply, size, "OK: modo manual (angulo fijo: %u grados)", (unsigned)servo_get_angle());
    } else if (strcmp(cmd->argv[0], "joy") == 0) {
        servo_set_mode(SERVO_MODE_JOY);
        (void)snprintf(reply, size, "OK: modo joy, mueva el joystick a izquierda y derecha");
    } else {
        (void)snprintf(reply, size, "ERR: argumentos invalidos. Uso: servomode manual|joy");
    }
}

/* Igual que parse_number(), pero para números de hasta 5 dígitos (rate
 * llega a 50000). Con 5 dígitos el mayor valor es 99999: cabe en uint32_t
 * sin riesgo de desbordar.
 */
static bool parse_u32(const char *text, uint32_t min, uint32_t max, uint32_t *value)
{
    uint32_t result = 0U;   /* número acumulado */
    uint32_t i;             /* posición del carácter */

    for (i = 0U; text[i] != '\0'; i++) {
        if ((i >= 5U) || (text[i] < '0') || (text[i] > '9')) {
            return false;
        }
        result = (result * 10U) + (uint32_t)(text[i] - '0');
    }
    if ((i == 0U) || (result < min) || (result > max)) {
        return false;
    }
    *value = result;
    return true;
}

/* Convierte un texto de 1 o 2 dígitos a número y revisa que esté entre min
 * y max. Devuelve false si trae algo que no sea un dígito, si es más largo o
 * si queda fuera del rango. Se escribe a mano en vez de usar atoi(), porque
 * atoi("1a") devuelve 1 sin avisar del error.
 */
static bool parse_number(const char *text, uint8_t min, uint8_t max, uint8_t *value)
{
    uint8_t result = 0U;   /* número acumulado */
    uint8_t i;             /* posición del carácter */

    for (i = 0U; text[i] != '\0'; i++) {
        if ((i >= 2U) || (text[i] < '0') || (text[i] > '9')) {
            return false;  /* más de 2 caracteres o un carácter que no es dígito */
        }
        result = (uint8_t)((result * 10U) + (uint8_t)(text[i] - '0'));   /* "45": 0*10+4 = 4, 4*10+5 = 45 */
    }
    if ((i == 0U) || (result < min) || (result > max)) {
        return false;      /* texto vacío o fuera de rango */
    }
    *value = result;
    return true;
}
