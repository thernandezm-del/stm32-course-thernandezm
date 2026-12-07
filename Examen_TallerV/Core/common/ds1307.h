/* Core/common/ds1307.h
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Interfaz del reloj de tiempo real DS1307 (módulo externo por I2C,
 * dirección 0x68). El DS1307 cuenta segundos, minutos, horas, día de la
 * semana, fecha, mes y año con su propio cristal de 32.768 kHz y una pila
 * de respaldo, así que sigue contando aunque el micro se apague.
 * Los comandos settime, setdate, hourfmt y sqw y la vista de reloj del LCD
 * usan estas funciones; ninguna imprime nada.
 * Ojo: el DS1307 se alimenta con 5 V. Con 3,3 V en VCC entra en modo de
 * respaldo y deja de responder por I2C.
 */
#ifndef DS1307_H
#define DS1307_H

#include <stdbool.h>   /* bool para los resultados */
#include <stdint.h>    /* uint8_t para los campos de fecha y hora */

/* Modos del pin SQW/OUT. Las frecuencias las fija el chip: salen de dividir
 * su cristal de 32.768 Hz entre 32768, 8, 4 o 1. */
typedef enum {
    DS1307_SQW_OFF = 0,   /* sin onda: el pin queda en 0 */
    DS1307_SQW_1HZ,       /* 1 Hz */
    DS1307_SQW_4KHZ,      /* 4.096 kHz */
    DS1307_SQW_8KHZ,      /* 8.192 kHz */
    DS1307_SQW_32KHZ,     /* 32.768 kHz */
    DS1307_SQW_COUNT      /* cuántos modos hay; no es un modo */
} ds1307_sqw_t;

/* Fecha y hora ya convertidas a binario (no BCD). */
typedef struct {
    uint8_t seconds;   /* 0 a 59 */
    uint8_t minutes;   /* 0 a 59 */
    uint8_t hours;     /* 0 a 23 en formato 24 h; 1 a 12 en formato 12 h */
    bool    is_12h;    /* true si el chip está en formato 12 h */
    bool    is_pm;     /* solo vale en formato 12 h: true = PM */
    uint8_t weekday;   /* 1 = domingo ... 7 = sábado */
    uint8_t day;       /* 1 a 31 */
    uint8_t month;     /* 1 a 12 */
    uint8_t year;      /* 0 a 99, es decir 2000 a 2099 */
} ds1307_datetime_t;

/* app_init() la llama una vez, después de i2c_bus_init(). Revisa que el chip
 * responda, arranca su oscilador si estaba detenido y lee la configuración
 * de SQW. Devuelve false si el chip no responde (el programa sigue igual). */
bool ds1307_init(void);

/* true si en ds1307_init() el oscilador estaba detenido (bit CH en 1): la
 * hora guardada no es válida y conviene ajustarla. Lo usa el mensaje de arranque. */
bool ds1307_was_halted(void);

/* Lee la fecha y la hora completas en una sola transferencia. Devuelve false
 * si el chip no responde. */
bool ds1307_read(ds1307_datetime_t *now);

/* Ajusta la hora. hours siempre llega en 24 h (0 a 23); se guarda en el
 * formato que tenga el chip. Los rangos ya vienen validados por el comando.
 * Devuelve false si el chip no responde. */
bool ds1307_set_time(uint8_t hours, uint8_t minutes, uint8_t seconds);

/* Ajusta la fecha (year de 0 a 99) y calcula el día de la semana. La fecha
 * debe venir validada con ds1307_date_is_valid(). Devuelve false si el chip
 * no responde. */
bool ds1307_set_date(uint8_t day, uint8_t month, uint8_t year);

/* true si la fecha existe: revisa el día contra los días del mes, con
 * febrero de 29 días en los años bisiestos. */
bool ds1307_date_is_valid(uint8_t day, uint8_t month, uint8_t year);

/* Cambia el formato a 12 h (use_12h = true) o a 24 h, convirtiendo la hora
 * guardada para que siga siendo la misma. Devuelve false si el chip no responde. */
bool ds1307_set_hour_format(bool use_12h);

/* Configura el pin SQW/OUT. Devuelve false si el chip no responde. */
bool ds1307_set_sqw(ds1307_sqw_t mode);

/* Último modo de SQW configurado (o leído al iniciar). */
ds1307_sqw_t ds1307_get_sqw(void);

/* Texto corto del modo, para el LCD: "OFF", "1Hz", "4kHz", "8kHz" o "32kHz". */
const char *ds1307_sqw_name(ds1307_sqw_t mode);

#endif
