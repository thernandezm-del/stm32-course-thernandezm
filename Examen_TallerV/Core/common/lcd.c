/* Core/common/lcd.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Manejo del LCD 20x4 (HD44780) por medio del expansor I2C PCF8574.
 * El PCF8574 tiene 8 salidas (P0 a P7): cada byte que recibe por I2C aparece
 * tal cual en esas salidas. En estos adaptadores están cableadas así:
 *   P0 = RS (0: comando, 1: dato)   P1 = RW (siempre 0: solo se escribe)
 *   P2 = E  (enable: el LCD lee en el flanco de bajada)
 *   P3 = luz de fondo               P4 a P7 = D4 a D7 del LCD
 * Solo hay 4 líneas de datos, así que el LCD trabaja en modo de 4 bits: cada
 * byte se envía en dos mitades (nibbles), primero la alta y después la baja.
 * Cada nibble necesita un pulso en E: un byte del PCF8574 con E = 1 y otro
 * igual con E = 0. Por eso un carácter cuesta 4 bytes de I2C.
 * Ojo: no se puede leer el bit de ocupado del LCD (RW está fijo en 0). No
 * hace falta: cada byte de I2C tarda unos 90 us a 100 kHz, más que los 37 us
 * que tarda el LCD en ejecutar una instrucción. Solo "borrar pantalla" tarda
 * más (1,52 ms) y después de ella se espera con HAL_Delay().
 */
#include <string.h>          /* memcmp(), memcpy() y memset() */
#include "stm32f4xx_hal.h"   /* HAL_Delay() */
#include "lcd.h"             /* prototipos y constantes públicas */
#include "i2c_bus.h"         /* i2c_bus_is_ready() e i2c_bus_write() */

/* Direcciones posibles del adaptador. Los 4 bits altos los fija el chip:
 * 0100 en el PCF8574 (0x20) y 0111 en el PCF8574A (0x38). Los 3 bits bajos
 * los ponen los puentes A2 A1 A0 de la placa; sin soldar quedan en 1 (por
 * sus pull-ups), por eso lo más común es 0x27 o 0x3F. Se prueban las 16. */
#define LCD_ADDRESS_PCF8574   0x20U
#define LCD_ADDRESS_PCF8574A  0x38U
#define LCD_ADDRESS_OPTIONS   8U      /* A2 A1 A0: 8 combinaciones por chip */

#define LCD_BIT_RS        0x01U   /* P0 */
#define LCD_BIT_EN        0x04U   /* P2 */
#define LCD_BIT_BACKLIGHT 0x08U   /* P3: siempre encendida */

/* Instrucciones del HD44780 (tabla de instrucciones de su hoja de datos) */
#define LCD_CMD_CLEAR        0x01U   /* borra la pantalla y vuelve el cursor al inicio */
#define LCD_CMD_ENTRY_MODE   0x06U   /* después de cada carácter el cursor avanza a la derecha */
#define LCD_CMD_DISPLAY_OFF  0x08U
#define LCD_CMD_DISPLAY_ON   0x0CU   /* pantalla encendida, sin cursor ni parpadeo */
#define LCD_CMD_FUNCTION_SET 0x28U   /* 4 bits, "2 líneas" (el 20x4 se maneja así), letra de 5x8 */
#define LCD_CMD_SET_CGRAM    0x40U   /* + dirección: escribir en la memoria de caracteres propios */
#define LCD_CMD_SET_DDRAM    0x80U   /* + dirección: mover el cursor */

#define LCD_CUSTOM_CHARS  8U         /* la CGRAM tiene lugar para 8 caracteres de 5x8 */
#define LCD_CHAR_HEIGHT   8U         /* filas de píxeles por carácter */

static uint8_t lcd_address = 0U;                 /* 0 = no hay LCD */
/* Lo que muestra cada fila en este momento. Permite saltarse las filas que
 * no cambiaron: reescribir las 4 filas costaría unos 30 ms de bus. */
static char lcd_shadow[LCD_ROWS][LCD_COLS];

/* Dirección de la primera celda de cada fila en la DDRAM. No son seguidas
 * porque el 20x4 es por dentro un LCD de 2 líneas de 40 caracteres: la fila
 * 2 es la continuación de la fila 0 (0x00 + 20 = 0x14) y la 3 de la 1. */
static const uint8_t lcd_row_address[LCD_ROWS] = { 0x00U, 0x40U, 0x14U, 0x54U };

/* Caracteres propios: cada fila de píxeles es un byte cuyos 5 bits bajos son
 * las 5 columnas (bit 4 = columna izquierda). Se repite en las 8 filas.
 * 0x10 = 1 columna desde la izquierda ... 0x1E = 4 columnas;
 * 0x01 = 1 columna desde la derecha ... 0x0F = 4 columnas. */
static const uint8_t lcd_bar_patterns[LCD_CUSTOM_CHARS] = {
    0x10U, 0x18U, 0x1CU, 0x1EU,   /* posiciones 0 a 3: barra que crece hacia la derecha */
    0x01U, 0x03U, 0x07U, 0x0FU    /* posiciones 4 a 7: barra que crece hacia la izquierda */
};

static bool lcd_send_nibble(uint8_t nibble);
static bool lcd_send_byte(uint8_t value, uint8_t mode);
static bool lcd_load_custom_chars(void);

/* app_init() la llama una vez. Primero busca el adaptador, empezando por
 * las direcciones de fábrica (0x27 y 0x3F, con los puentes sin soldar).
 * Sigue la "inicialización por instrucciones"
 * de la hoja de datos del HD44780: después de un reset del micro el LCD puede
 * haber quedado en modo de 8 bits o a mitad de un byte en modo de 4 bits.
 * Enviar 0x3 tres veces lo deja seguro en 8 bits, y el 0x2 lo pasa a 4 bits.
 */
bool lcd_init(void)
{
    bool ok = true;   /* se vuelve false con la primera transferencia que falle */
    uint8_t i;        /* combinación de A2 A1 A0, de 7 hacia 0 */

    lcd_address = 0U;
    for (i = 0U; (i < LCD_ADDRESS_OPTIONS) && (lcd_address == 0U); i++) {
        /* (7 - i): primero 7 = puentes sin soldar, que es lo más común */
        if (i2c_bus_is_ready((uint8_t)(LCD_ADDRESS_PCF8574 + (7U - i)))) {
            lcd_address = (uint8_t)(LCD_ADDRESS_PCF8574 + (7U - i));
        } else if (i2c_bus_is_ready((uint8_t)(LCD_ADDRESS_PCF8574A + (7U - i)))) {
            lcd_address = (uint8_t)(LCD_ADDRESS_PCF8574A + (7U - i));
        }
    }
    if (lcd_address == 0U) {
        return false;                         /* ningún adaptador respondió */
    }

    HAL_Delay(50U);                           /* el LCD necesita más de 40 ms desde que recibe 5 V */
    ok = ok && lcd_send_nibble(0x30U);
    HAL_Delay(5U);                            /* la hoja de datos pide más de 4,1 ms */
    ok = ok && lcd_send_nibble(0x30U);
    HAL_Delay(1U);                            /* más de 100 us */
    ok = ok && lcd_send_nibble(0x30U);
    HAL_Delay(1U);
    ok = ok && lcd_send_nibble(0x20U);        /* desde aquí, modo de 4 bits */
    HAL_Delay(1U);

    ok = ok && lcd_send_byte(LCD_CMD_FUNCTION_SET, 0U);
    ok = ok && lcd_send_byte(LCD_CMD_DISPLAY_OFF, 0U);
    ok = ok && lcd_send_byte(LCD_CMD_CLEAR, 0U);
    HAL_Delay(2U);                            /* borrar tarda 1,52 ms */
    ok = ok && lcd_send_byte(LCD_CMD_ENTRY_MODE, 0U);
    ok = ok && lcd_load_custom_chars();
    ok = ok && lcd_send_byte(LCD_CMD_DISPLAY_ON, 0U);

    if (!ok) {
        lcd_address = 0U;                     /* respondió a la dirección pero falló después */
        return false;
    }
    memset(lcd_shadow, ' ', sizeof lcd_shadow);   /* tras borrar, la pantalla son espacios */
    return true;
}

/* El mensaje de arranque la consulta: la dirección I2C en la que respondió el
 * LCD, o 0 si lcd_init() no lo encontró.
 */
uint8_t lcd_get_address(void)
{
    return lcd_address;
}

/* Arma la fila completa (rellena con espacios) y la compara con lcd_shadow.
 * Si cambió, mueve el cursor al inicio de la fila y envía los 20 caracteres
 * en una sola transferencia de 80 bytes (4 por carácter).
 */
void lcd_write_row(uint8_t row, const char *text)
{
    char padded[LCD_COLS];                     /* la fila tal como debe quedar */
    uint8_t frame[LCD_COLS * 4U];              /* los 80 bytes que recibe el PCF8574 */
    uint8_t high;                              /* nibble alto + control */
    uint8_t low;                               /* nibble bajo + control */
    uint32_t i;                                /* columna */
    bool text_ended = false;                   /* true desde que se encontró el '\0' */

    if ((lcd_address == 0U) || (row >= LCD_ROWS)) {
        return;                                /* no hay LCD o la fila no existe */
    }
    for (i = 0U; i < LCD_COLS; i++) {
        if (text[i] == '\0') {
            text_ended = true;                 /* no se lee más allá del final de la cadena */
        }
        padded[i] = text_ended ? ' ' : text[i];
    }
    if (memcmp(padded, lcd_shadow[row], LCD_COLS) == 0) {
        return;                                /* la fila ya muestra eso */
    }

    if (!lcd_send_byte((uint8_t)(LCD_CMD_SET_DDRAM | lcd_row_address[row]), 0U)) {
        return;                                /* falló: lcd_shadow no cambia y se reintenta luego */
    }
    for (i = 0U; i < LCD_COLS; i++) {
        high = (uint8_t)(((uint8_t)padded[i] & 0xF0U) | LCD_BIT_RS | LCD_BIT_BACKLIGHT);
        low  = (uint8_t)((((uint8_t)padded[i] << 4) & 0xF0U) | LCD_BIT_RS | LCD_BIT_BACKLIGHT);
        frame[(i * 4U) + 0U] = (uint8_t)(high | LCD_BIT_EN);   /* E = 1 con el nibble alto */
        frame[(i * 4U) + 1U] = high;                            /* E = 0: el LCD lo lee aquí */
        frame[(i * 4U) + 2U] = (uint8_t)(low | LCD_BIT_EN);
        frame[(i * 4U) + 3U] = low;
    }
    if (i2c_bus_write(lcd_address, frame, (uint16_t)sizeof frame)) {
        memcpy(lcd_shadow[row], padded, LCD_COLS);   /* solo se recuerda si llegó */
    }
}

/* ---- Funciones privadas -------------------------------------------------- */

/* Envía solo un nibble (los 4 bits altos de nibble), como comando. Se usa en
 * la inicialización, cuando el LCD todavía espera datos de 8 bits y lee solo
 * D4 a D7 (D0 a D3 no están conectados). */
static bool lcd_send_nibble(uint8_t nibble)
{
    uint8_t frame[2];   /* E = 1 y luego E = 0 */

    frame[0] = (uint8_t)((nibble & 0xF0U) | LCD_BIT_BACKLIGHT | LCD_BIT_EN);
    frame[1] = (uint8_t)((nibble & 0xF0U) | LCD_BIT_BACKLIGHT);
    return i2c_bus_write(lcd_address, frame, 2U);
}

/* Envía un byte completo en dos nibbles. mode = 0 para un comando o
 * LCD_BIT_RS para un dato (un carácter o un byte de la CGRAM). */
static bool lcd_send_byte(uint8_t value, uint8_t mode)
{
    uint8_t frame[4];   /* nibble alto con E = 1 y 0, y luego el bajo */
    uint8_t high = (uint8_t)((value & 0xF0U) | mode | LCD_BIT_BACKLIGHT);
    uint8_t low  = (uint8_t)(((value << 4) & 0xF0U) | mode | LCD_BIT_BACKLIGHT);

    frame[0] = (uint8_t)(high | LCD_BIT_EN);
    frame[1] = high;
    frame[2] = (uint8_t)(low | LCD_BIT_EN);
    frame[3] = low;
    return i2c_bus_write(lcd_address, frame, 4U);
}

/* Escribe los 8 caracteres de las barras en la CGRAM. Tras el comando
 * SET_CGRAM con la dirección 0, cada dato va a la siguiente fila de píxeles:
 * 8 bytes por carácter, 64 en total, y el LCD avanza la dirección solo.
 */
static bool lcd_load_custom_chars(void)
{
    uint32_t c;         /* carácter (0 a 7) */
    uint32_t r;         /* fila de píxeles (0 a 7) */
    bool ok;            /* resultado acumulado */

    ok = lcd_send_byte(LCD_CMD_SET_CGRAM, 0U);
    for (c = 0U; (c < LCD_CUSTOM_CHARS) && ok; c++) {
        for (r = 0U; (r < LCD_CHAR_HEIGHT) && ok; r++) {
            ok = lcd_send_byte(lcd_bar_patterns[c], LCD_BIT_RS);
        }
    }
    return ok;
}
