/* Core/common/i2c_bus.h
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Interfaz del bus I2C1 (PB8 = SCL, PB9 = SDA, 100 kHz), compartido por el
 * RTC DS1307 (dirección 0x68) y el LCD con adaptador PCF8574 (0x21 en este
 * montaje; lcd.c lo busca entre 0x20-0x27 y 0x38-0x3F).
 * Cada función recibe la dirección de 7 bits del dispositivo con el que se
 * quiere hablar. En I2C todos los dispositivos escuchan la dirección que el
 * maestro envía después del START, pero solo responde (ACK) el que la tiene;
 * los demás ignoran el resto de la transferencia. Por eso varios dispositivos
 * comparten los mismos dos cables sin pines de selección (a diferencia de SPI).
 * Ojo: las transferencias son bloqueantes, con un tiempo límite. Son de pocos
 * bytes y se hacen desde el bucle principal, nunca desde una interrupción.
 */
#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stdbool.h>   /* bool para el resultado de cada transferencia */
#include <stdint.h>    /* uint8_t y uint16_t para direcciones y datos */

/* app_init() la llama una vez, antes de iniciar el DS1307 y el LCD.
 * Configura PB8/PB9 e I2C1 en modo maestro a 100 kHz. */
void i2c_bus_init(void);

/* Pregunta si hay un dispositivo con esa dirección: envía solo la dirección
 * y mira si alguien responde con ACK. Devuelve true si respondió. */
bool i2c_bus_is_ready(uint8_t address);

/* Envía length bytes seguidos al dispositivo (el LCD los usa así).
 * Devuelve false si el dispositivo no respondió o se agotó el tiempo. */
bool i2c_bus_write(uint8_t address, uint8_t *data, uint16_t length);

/* Escribe length bytes a partir del registro reg del dispositivo (el DS1307
 * los usa así): START, dirección, reg, datos, STOP. Devuelve false si falla. */
bool i2c_bus_write_reg(uint8_t address, uint8_t reg, uint8_t *data, uint16_t length);

/* Lee length bytes a partir del registro reg: primero escribe reg y luego,
 * con un START repetido, lee los datos. Devuelve false si falla. */
bool i2c_bus_read_reg(uint8_t address, uint8_t reg, uint8_t *data, uint16_t length);

#endif
