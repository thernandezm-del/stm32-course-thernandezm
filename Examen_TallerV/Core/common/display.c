/* Core/common/display.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Pantallas del LCD 20x4. Cada actualización arma las 4 filas como texto y
 * se las pasa a lcd_write_row(), que solo envía las que cambiaron.
 * Corre siempre desde el bucle principal: el LCD y el RTC usan I2C
 * bloqueante, que no debe llamarse desde una interrupción.
 * Vista joystick (ejemplo con X a la izquierda e Y un poco a la derecha):
 *   X:0510 Y:2600 1kHz    <- crudos y frecuencia de muestreo
 *   X######|              <- la barra crece desde el centro (columna 10)
 *   Y         |##         <- hacia el lado del movimiento
 *   Dir: IZQ
 * Vista reloj:
 *   Miercoles  MCO:PLL/5
 *       02/12/2026
 *       06:45:10 PM
 *   Formato:12h SQW:1Hz
 * Vista servo:
 *   SERVO  Modo: JOY
 *   Angulo: 135 grados
 *   ###############       <- barra de 0 a 180 grados (100 pasos)
 *   Pulso: 2000 us 50Hz
 * Ojo: para agregar una pantalla se agrega un valor al enum y un case en
 * display_update().
 */
#include <stdio.h>            /* snprintf() */
#include "stm32f4xx_hal.h"    /* HAL_GetTick() */
#include "display.h"          /* prototipos públicos */
#include "lcd.h"              /* lcd_write_row() y los códigos de las barras */
#include "joystick.h"         /* joystick_read() */
#include "ds1307.h"           /* ds1307_read() y la configuración de SQW */
#include "servo.h"            /* ángulo, modo y pulso del servo */
#include "system.h"           /* fuente y divisor del MCO1 */

#define DISPLAY_REFRESH_MS  100U    /* 10 actualizaciones por segundo: el movimiento se ve fluido */
/* Más grande que los 20 caracteres de la fila: así snprintf() nunca tiene
 * que recortar (el compilador lo vigila), y lcd_write_row() usa solo los 20 primeros. */
#define DISPLAY_ROW_SIZE    32U

/* Barras: la columna 0 tiene la letra del eje, la 10 el centro y quedan 9
 * celdas a cada lado. Cada celda tiene 5 columnas de píxeles, así que la
 * barra avanza en 9 x 5 = 45 pasos por lado. */
#define BAR_CENTER_COL      10U
#define BAR_CELLS           9U
#define BAR_PIXELS_PER_CELL 5U
#define BAR_STEPS           (BAR_CELLS * BAR_PIXELS_PER_CELL)
#define JOY_CENTER          2048U   /* cero fijo en la mitad de la escala, sin calibrar */
/* Zona muerta: el joystick en reposo no da exactamente 2048 y la lectura
 * tiembla unas cuentas. Dentro de ±100 cuentas (unos 80 mV) se toma como centro. */
#define JOY_DEAD_ZONE       100U

/* Palabras de cada dirección. Si en el montaje un eje sale invertido, basta
 * con intercambiar las dos palabras de ese eje. */
#define DIR_X_POSITIVE  "DER"
#define DIR_X_NEGATIVE  "IZQ"
#define DIR_Y_POSITIVE  "ARRIBA"
#define DIR_Y_NEGATIVE  "ABAJO"

typedef enum {
    DISPLAY_SCREEN_JOYSTICK = 0,
    DISPLAY_SCREEN_CLOCK,
    DISPLAY_SCREEN_SERVO,
    DISPLAY_SCREEN_COUNT    /* cuántas pantallas hay; no es una pantalla */
} display_screen_t;

static display_screen_t display_screen = DISPLAY_SCREEN_JOYSTICK;   /* arranca en el joystick */
static bool display_redraw_now = true;     /* true: dibujar ya, sin esperar los 100 ms */

/* Nombres sin tildes: la ROM del HD44780 no trae vocales acentuadas.
 * La posición 0 no se usa porque el DS1307 cuenta los días de 1 a 7. */
static const char *const weekday_names[8] = {
    "---", "Domingo", "Lunes", "Martes", "Miercoles", "Jueves", "Viernes", "Sabado"
};

static void display_draw_joystick(char rows[LCD_ROWS][DISPLAY_ROW_SIZE]);
static void display_draw_clock(char rows[LCD_ROWS][DISPLAY_ROW_SIZE]);
static void display_draw_servo(char rows[LCD_ROWS][DISPLAY_ROW_SIZE]);
static void display_build_bar(char *row, char axis, uint16_t raw);
static int8_t display_axis_side(uint16_t raw);

/* Avanza a la siguiente pantalla y vuelve a la primera después de la última. */
void display_next_screen(void)
{
    display_screen = (display_screen_t)(((uint32_t)display_screen + 1U) % (uint32_t)DISPLAY_SCREEN_COUNT);
    display_redraw_now = true;
}

/* last_refresh es static: recuerda cuándo se dibujó la última vez entre
 * llamadas. La resta (ahora - antes) funciona bien aunque HAL_GetTick() dé
 * la vuelta a 0, porque la aritmética sin signo es módulo 2^32.
 */
void display_update(void)
{
    static uint32_t last_refresh = 0U;                 /* HAL_GetTick() de la última vez */
    char rows[LCD_ROWS][DISPLAY_ROW_SIZE];             /* el texto de las 4 filas */
    uint8_t r;                                         /* fila */

    if ((!display_redraw_now) && ((HAL_GetTick() - last_refresh) < DISPLAY_REFRESH_MS)) {
        return;                                        /* todavía no toca */
    }
    last_refresh = HAL_GetTick();
    display_redraw_now = false;

    switch (display_screen) {
    case DISPLAY_SCREEN_CLOCK:
        display_draw_clock(rows);
        break;
    case DISPLAY_SCREEN_SERVO:
        display_draw_servo(rows);
        break;
    case DISPLAY_SCREEN_JOYSTICK:
    default:
        display_draw_joystick(rows);
        break;
    }
    for (r = 0U; r < LCD_ROWS; r++) {
        lcd_write_row(r, rows[r]);                     /* solo envía las filas que cambiaron */
    }
}

/* ---- Funciones privadas -------------------------------------------------- */

/* Vista joystick: valores crudos, barra de X, barra de Y y dirección. */
static void display_draw_joystick(char rows[LCD_ROWS][DISPLAY_ROW_SIZE])
{
    uint16_t x_raw = JOY_CENTER;   /* si el ADC no estuviera listo, las barras quedan en el centro */
    uint16_t y_raw = JOY_CENTER;
    int8_t x_side;                 /* -1, 0 o +1 */
    int8_t y_side;
    const char *vertical;          /* palabra del eje Y, o "" si está al centro */
    const char *horizontal;        /* palabra del eje X, o "" si está al centro */
    uint32_t rate = joystick_get_rate();   /* frecuencia de muestreo real */

    (void)joystick_read(&x_raw, &y_raw);   /* el (void): si falla, se dejan los valores del centro */

    /* La frecuencia en kHz si llega a 1 kHz, para que quepa: "20kHz", "500Hz" */
    if (rate >= 1000U) {
        (void)snprintf(rows[0], DISPLAY_ROW_SIZE, "X:%04u Y:%04u %lukHz",
                       (unsigned)x_raw, (unsigned)y_raw, (unsigned long)(rate / 1000U));
    } else {
        (void)snprintf(rows[0], DISPLAY_ROW_SIZE, "X:%04u Y:%04u %luHz",
                       (unsigned)x_raw, (unsigned)y_raw, (unsigned long)rate);
    }
    display_build_bar(rows[1], 'X', x_raw);
    display_build_bar(rows[2], 'Y', y_raw);

    x_side = display_axis_side(x_raw);
    y_side = display_axis_side(y_raw);
    horizontal = (x_side > 0) ? DIR_X_POSITIVE : ((x_side < 0) ? DIR_X_NEGATIVE : "");
    vertical   = (y_side > 0) ? DIR_Y_POSITIVE : ((y_side < 0) ? DIR_Y_NEGATIVE : "");
    if ((x_side == 0) && (y_side == 0)) {
        (void)snprintf(rows[3], DISPLAY_ROW_SIZE, "Dir: CENTRO");
    } else {
        /* Diagonal: "ARRIBA-DER". Un solo eje: solo su palabra. */
        (void)snprintf(rows[3], DISPLAY_ROW_SIZE, "Dir: %s%s%s", vertical,
                       ((x_side != 0) && (y_side != 0)) ? "-" : "", horizontal);
    }
}

/* Vista reloj. Si el DS1307 no responde, lo dice en vez de mostrar basura. */
static void display_draw_clock(char rows[LCD_ROWS][DISPLAY_ROW_SIZE])
{
    ds1307_datetime_t now;     /* fecha y hora leídas del chip */
    const char *day_name;      /* nombre del día de la semana */

    if (!ds1307_read(&now)) {
        (void)snprintf(rows[0], DISPLAY_ROW_SIZE, "RTC: NO RESPONDE");
        (void)snprintf(rows[1], DISPLAY_ROW_SIZE, "Revise el DS1307,");
        (void)snprintf(rows[2], DISPLAY_ROW_SIZE, "sus 5 V y el bus I2C");
        rows[3][0] = '\0';
        return;
    }

    day_name = ((now.weekday >= 1U) && (now.weekday <= 7U)) ? weekday_names[now.weekday] : weekday_names[0];
    /* El día a la izquierda (hasta 9 letras, "Miercoles") y la configuración
     * del MCO1 a la derecha: "Miercoles  MCO:PLL/5" ocupa justo 20 columnas. */
    (void)snprintf(rows[0], DISPLAY_ROW_SIZE, "%-11sMCO:%s/%lu", day_name,
                   system_mco_source_name(system_mco_get_source()),
                   (unsigned long)system_mco_get_divider());
    (void)snprintf(rows[1], DISPLAY_ROW_SIZE, "    %02u/%02u/20%02u",
                   (unsigned)now.day, (unsigned)now.month, (unsigned)now.year);
    if (now.is_12h) {
        (void)snprintf(rows[2], DISPLAY_ROW_SIZE, "    %02u:%02u:%02u %s",
                       (unsigned)now.hours, (unsigned)now.minutes, (unsigned)now.seconds,
                       now.is_pm ? "PM" : "AM");
    } else {
        (void)snprintf(rows[2], DISPLAY_ROW_SIZE, "    %02u:%02u:%02u",
                       (unsigned)now.hours, (unsigned)now.minutes, (unsigned)now.seconds);
    }
    (void)snprintf(rows[3], DISPLAY_ROW_SIZE, "Formato:%s SQW:%s",
                   now.is_12h ? "12h" : "24h", ds1307_sqw_name(ds1307_get_sqw()));
}

/* Vista servo. La barra va de la columna 0 a la 19: 20 celdas x 5 píxeles =
 * 100 pasos para 180 grados (un paso cada 1,8 grados).
 */
static void display_draw_servo(char rows[LCD_ROWS][DISPLAY_ROW_SIZE])
{
    uint8_t angle = servo_get_angle();   /* ángulo aplicado ahora */
    uint32_t steps;                      /* 0 a 100 */
    uint32_t full;                       /* celdas llenas */
    uint32_t partial;                    /* columnas de la celda parcial (0 a 4) */
    uint32_t i;                          /* columna */

    (void)snprintf(rows[0], DISPLAY_ROW_SIZE, "SERVO  Modo: %s",
                   (servo_get_mode() == SERVO_MODE_JOY) ? "JOY" : "MANUAL");
    (void)snprintf(rows[1], DISPLAY_ROW_SIZE, "Angulo: %u grados", (unsigned)angle);

    steps   = ((uint32_t)angle * (LCD_COLS * BAR_PIXELS_PER_CELL)) / SERVO_MAX_ANGLE;
    full    = steps / BAR_PIXELS_PER_CELL;
    partial = steps % BAR_PIXELS_PER_CELL;
    for (i = 0U; i < LCD_COLS; i++) {
        if (i < full) {
            rows[2][i] = (char)LCD_CHAR_FULL;
        } else if ((i == full) && (partial > 0U)) {
            rows[2][i] = (char)(LCD_CHAR_RIGHT_1 + partial - 1U);
        } else {
            rows[2][i] = ' ';
        }
    }
    rows[2][LCD_COLS] = '\0';

    (void)snprintf(rows[3], DISPLAY_ROW_SIZE, "Pulso: %lu us 50Hz", (unsigned long)servo_get_pulse_us());
}

/* Arma la fila de la barra de un eje.
 * 1. Distancia al centro: |raw - 2048|. El lado positivo llega hasta 4095
 *    (2047 cuentas) y el negativo hasta 0 (2048 cuentas).
 * 2. Pasos: lo que pasa de la zona muerta se escala a 1..45 con una regla de
 *    tres entera: pasos = (distancia - zona) x 45 / (máximo - zona),
 *    redondeando hacia arriba (sumando divisor - 1 antes de dividir). Así,
 *    apenas se sale de la zona muerta aparece al menos un píxel, igual que
 *    la palabra de la dirección.
 * 3. pasos / 5 son celdas llenas y pasos % 5 los píxeles de la celda parcial
 *    del extremo. Ejemplo: 23 pasos = 4 celdas llenas + una de 3 columnas.
 * Hacia la derecha se usan los parciales que crecen desde la izquierda, y
 * hacia la izquierda los que crecen desde la derecha: así la barra siempre
 * queda pegada al centro.
 */
static void display_build_bar(char *row, char axis, uint16_t raw)
{
    uint32_t distance;   /* cuentas desde el centro */
    uint32_t span;       /* cuentas desde el centro hasta el extremo de ese lado */
    uint32_t steps;      /* 0 a 45 */
    uint32_t full;       /* celdas llenas */
    uint32_t partial;    /* columnas de la celda parcial (0 a 4) */
    uint32_t i;          /* celda */
    bool positive = (raw >= JOY_CENTER);

    row[0] = axis;
    for (i = 1U; i < LCD_COLS; i++) {
        row[i] = ' ';
    }
    row[BAR_CENTER_COL] = '|';
    row[LCD_COLS] = '\0';

    distance = positive ? ((uint32_t)raw - JOY_CENTER) : (JOY_CENTER - (uint32_t)raw);
    span     = positive ? (JOY_ADC_FULL_SCALE - JOY_CENTER) : JOY_CENTER;
    if (distance <= JOY_DEAD_ZONE) {
        return;                                    /* en reposo: solo el centro */
    }
    steps = (((distance - JOY_DEAD_ZONE) * BAR_STEPS) + (span - JOY_DEAD_ZONE - 1U)) / (span - JOY_DEAD_ZONE);
    if (steps > BAR_STEPS) {
        steps = BAR_STEPS;                         /* por seguridad; no debería pasar */
    }
    full    = steps / BAR_PIXELS_PER_CELL;
    partial = steps % BAR_PIXELS_PER_CELL;

    for (i = 0U; i < full; i++) {
        if (positive) {
            row[BAR_CENTER_COL + 1U + i] = (char)LCD_CHAR_FULL;   /* columnas 11, 12, ... */
        } else {
            row[BAR_CENTER_COL - 1U - i] = (char)LCD_CHAR_FULL;   /* columnas 9, 8, ... */
        }
    }
    if (partial > 0U) {                            /* con full = 9, partial siempre es 0: no se sale */
        if (positive) {
            row[BAR_CENTER_COL + 1U + full] = (char)(LCD_CHAR_RIGHT_1 + partial - 1U);
        } else {
            row[BAR_CENTER_COL - 1U - full] = (char)(LCD_CHAR_LEFT_1 + partial - 1U);
        }
    }
}

/* -1 si el eje está a la izquierda (o abajo) del centro, +1 si está a la
 * derecha (o arriba) y 0 dentro de la zona muerta. Usa la misma zona muerta
 * que las barras, así la palabra y la barra siempre coinciden. */
static int8_t display_axis_side(uint16_t raw)
{
    if (raw > (JOY_CENTER + JOY_DEAD_ZONE)) {
        return 1;
    }
    if (raw < (JOY_CENTER - JOY_DEAD_ZONE)) {
        return -1;
    }
    return 0;
}
