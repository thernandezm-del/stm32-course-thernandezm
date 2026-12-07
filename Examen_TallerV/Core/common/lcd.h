/* Core/common/lcd.h
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Interfaz del LCD de caracteres 20x4 (controlador HD44780) conectado por
 * I2C a través del adaptador PCF8574 (normalmente 0x27 o 0x3F; se busca en
 * 0x20 a 0x27 y 0x38 a 0x3F, según el chip y sus puentes A2 A1 A0).
 * display.c arma el texto de cada fila y lcd.c lo envía; solo se reescribe
 * una fila si cambió.
 * También deja cargados 8 caracteres propios para dibujar barras con
 * bloques parciales (1 a 4 columnas de píxeles de las 5 que tiene cada celda).
 */
#ifndef LCD_H
#define LCD_H

#include <stdbool.h>   /* bool para el resultado de lcd_init() */
#include <stdint.h>    /* uint8_t para filas y direcciones */

#define LCD_COLS  20U   /* caracteres por fila */
#define LCD_ROWS  4U    /* filas */

/* Códigos de los caracteres de las barras, para usarlos dentro de un texto.
 * Los 8 caracteres propios viven en las posiciones 0 a 7 de la CGRAM, pero
 * el HD44780 también los muestra con los códigos 8 a 15. Se usan esos porque
 * el código 0 es el '\0' que termina las cadenas de C y cortaría el texto.
 *   LCD_CHAR_RIGHT_1 + (n - 1): n columnas llenas desde la izquierda (n = 1 a 4).
 *   LCD_CHAR_LEFT_1  + (n - 1): n columnas llenas desde la derecha (n = 1 a 4).
 * La celda llena es el carácter 0xFF de la ROM del HD44780 (todos los píxeles). */
#define LCD_CHAR_RIGHT_1  0x08U
#define LCD_CHAR_LEFT_1   0x0CU
#define LCD_CHAR_FULL     0xFFU

/* app_init() la llama una vez, después de i2c_bus_init(). Busca el adaptador
 * en sus 16 direcciones posibles, inicializa el HD44780 en modo de 4 bits, carga los
 * caracteres propios y deja la pantalla en blanco. Devuelve false si no hay
 * LCD; en ese caso las demás funciones no hacen nada. Tarda unos 60 ms. */
bool lcd_init(void);

/* Dirección en la que respondió el LCD (por ejemplo 0x27), o 0 si no hay LCD.
 * La usa el mensaje de arranque. */
uint8_t lcd_get_address(void);

/* Escribe text en la fila row (0 a 3). Si el texto es más corto que la fila
 * se rellena con espacios; si es más largo se corta en LCD_COLS. Si la fila
 * ya muestra exactamente ese texto no envía nada, para no gastar tiempo de bus. */
void lcd_write_row(uint8_t row, const char *text);

#endif
