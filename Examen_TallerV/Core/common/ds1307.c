/* Core/common/ds1307.c
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Manejo del RTC DS1307 por I2C: lectura y ajuste de fecha y hora, formato
 * 12/24 h y salida de onda cuadrada (SQW). Solo habla con el chip a través
 * de i2c_bus.c; no sabe nada de la terminal ni del LCD.
 * Mapa de registros del DS1307 (todos en BCD):
 *   0x00 segundos  (bit 7 = CH: 1 detiene el oscilador)
 *   0x01 minutos
 *   0x02 horas     (bit 6 = 1: formato 12 h; en 12 h el bit 5 es PM)
 *   0x03 día de la semana (1 a 7)
 *   0x04 fecha (día del mes), 0x05 mes, 0x06 año (00 a 99)
 *   0x07 control   (bit 7 = OUT, bit 4 = SQWE, bits 1:0 = RS1:RS0)
 * BCD: cada dígito decimal ocupa 4 bits. 45 segundos se guardan como 0x45
 * (0100 0101), no como 45 = 0x2D. Por eso hay que convertir al leer y al escribir.
 */
#include "ds1307.h"          /* prototipos y tipos públicos */
#include "i2c_bus.h"         /* i2c_bus_is_ready(), i2c_bus_read_reg() e i2c_bus_write_reg() */

#define DS1307_ADDRESS      0x68U   /* dirección de 7 bits, fija en el chip */
#define DS1307_REG_SECONDS  0x00U
#define DS1307_REG_HOURS    0x02U
#define DS1307_REG_WEEKDAY  0x03U
#define DS1307_REG_CONTROL  0x07U
#define DS1307_TIME_REGS    7U      /* de 0x00 (segundos) a 0x06 (año) */

#define DS1307_BIT_CH       0x80U   /* segundos, bit 7: Clock Halt */
#define DS1307_BIT_12H      0x40U   /* horas, bit 6: formato 12 h */
#define DS1307_BIT_PM       0x20U   /* horas, bit 5 (solo en 12 h): PM */
#define DS1307_MASK_HOUR12  0x1FU   /* horas en 12 h: bits 4:0 (decenas en el bit 4) */
#define DS1307_MASK_HOUR24  0x3FU   /* horas en 24 h: bits 5:0 (decenas en los bits 5:4) */
#define DS1307_BIT_SQWE     0x10U   /* control, bit 4: habilita la onda cuadrada */
#define DS1307_MASK_RS      0x03U   /* control, bits 1:0: frecuencia */

/* Valor del registro de control para cada modo, en el orden de ds1307_sqw_t.
 * OFF = 0x00: SQWE = 0 y OUT = 0, el pin queda en 0. Los demás: SQWE = 1 y
 * RS1:RS0 = 00 (1 Hz), 01 (4.096 kHz), 10 (8.192 kHz) o 11 (32.768 kHz). */
static const uint8_t sqw_control_value[DS1307_SQW_COUNT] = { 0x00U, 0x10U, 0x11U, 0x12U, 0x13U };
static const char *const sqw_names[DS1307_SQW_COUNT] = { "OFF", "1Hz", "4kHz", "8kHz", "32kHz" };

static ds1307_sqw_t ds_sqw = DS1307_SQW_OFF;   /* último modo de SQW conocido */
static bool ds_was_halted = false;             /* el oscilador estaba detenido al arrancar */

static uint8_t bcd_to_bin(uint8_t bcd);
static uint8_t bin_to_bcd(uint8_t bin);
static uint8_t ds1307_hour_to_24(uint8_t hour_reg);
static uint8_t ds1307_hour_from_24(uint8_t hours24, bool use_12h);
static uint8_t ds1307_weekday(uint8_t day, uint8_t month, uint8_t year);

/* app_init() la llama una vez. Si el chip nunca había tenido pila (o se le
 * acabó), arranca con CH = 1: el oscilador está detenido y la hora no avanza.
 * Escribir los segundos con CH = 0 lo pone a contar, conservando los segundos.
 */
bool ds1307_init(void)
{
    uint8_t seconds_reg;   /* registro 0x00 tal como está en el chip */
    uint8_t control;       /* registro 0x07 tal como está en el chip */
    uint8_t i;             /* índice para buscar el modo de SQW */

    if (!i2c_bus_is_ready(DS1307_ADDRESS)) {
        return false;                          /* nadie respondió en 0x68 */
    }
    if (!i2c_bus_read_reg(DS1307_ADDRESS, DS1307_REG_SECONDS, &seconds_reg, 1U)) {
        return false;
    }
    ds_was_halted = ((seconds_reg & DS1307_BIT_CH) != 0U);
    if (ds_was_halted) {
        seconds_reg &= (uint8_t)~DS1307_BIT_CH;   /* CH = 0: el oscilador arranca */
        if (!i2c_bus_write_reg(DS1307_ADDRESS, DS1307_REG_SECONDS, &seconds_reg, 1U)) {
            return false;
        }
    }

    /* El modo de SQW se conserva con la pila; se lee para mostrarlo bien en
     * el LCD. Un valor que no esté en la tabla (por ejemplo OUT = 1) se
     * muestra como OFF, porque en ese caso tampoco hay onda cuadrada. */
    if (i2c_bus_read_reg(DS1307_ADDRESS, DS1307_REG_CONTROL, &control, 1U)) {
        ds_sqw = DS1307_SQW_OFF;
        for (i = 0U; i < (uint8_t)DS1307_SQW_COUNT; i++) {
            if (control == sqw_control_value[i]) {
                ds_sqw = (ds1307_sqw_t)i;
            }
        }
    }
    return true;
}

/* El mensaje de arranque la consulta: true si el oscilador del DS1307 estaba
 * detenido (bit CH = 1) y ds1307_init() tuvo que arrancarlo. En ese caso la
 * hora guardada no sirve y hay que ajustarla con setdate y settime.
 */
bool ds1307_was_halted(void)
{
    return ds_was_halted;
}

/* Lee los 7 registros de tiempo en una sola transferencia. Ojo: hacerlo en
 * una sola es importante. El DS1307 copia la hora a un búfer al recibir el
 * START y la entrega desde ahí; si se leyeran por separado, a las 10:59:59
 * podrían salir los minutos antes del cambio y la hora después: 11:59. */
bool ds1307_read(ds1307_datetime_t *now)
{
    uint8_t regs[DS1307_TIME_REGS];   /* copia cruda de los registros 0x00 a 0x06 */

    if (!i2c_bus_read_reg(DS1307_ADDRESS, DS1307_REG_SECONDS, regs, DS1307_TIME_REGS)) {
        return false;
    }
    now->seconds = bcd_to_bin(regs[0] & (uint8_t)~DS1307_BIT_CH);   /* sin el bit CH */
    now->minutes = bcd_to_bin(regs[1]);
    now->is_12h  = ((regs[2] & DS1307_BIT_12H) != 0U);
    if (now->is_12h) {
        now->hours = bcd_to_bin(regs[2] & DS1307_MASK_HOUR12);      /* 1 a 12 */
        now->is_pm = ((regs[2] & DS1307_BIT_PM) != 0U);
    } else {
        now->hours = bcd_to_bin(regs[2] & DS1307_MASK_HOUR24);      /* 0 a 23 */
        now->is_pm = false;
    }
    now->weekday = regs[3];                    /* 1 a 7: no hace falta convertir, cabe en un dígito */
    now->day     = bcd_to_bin(regs[4]);
    now->month   = bcd_to_bin(regs[5]);
    now->year    = bcd_to_bin(regs[6]);
    return true;
}

/* Primero lee el registro de horas solo para saber en qué formato está el
 * chip; después escribe segundos, minutos y horas juntos (0x00 a 0x02).
 * Los segundos van con CH = 0, así que esto también arranca el oscilador.
 */
bool ds1307_set_time(uint8_t hours, uint8_t minutes, uint8_t seconds)
{
    uint8_t hour_reg;                     /* registro de horas actual */
    uint8_t regs[3];                      /* segundos, minutos y horas en BCD */

    if (!i2c_bus_read_reg(DS1307_ADDRESS, DS1307_REG_HOURS, &hour_reg, 1U)) {
        return false;
    }
    regs[0] = bin_to_bcd(seconds);        /* bit 7 (CH) en 0: el reloj cuenta */
    regs[1] = bin_to_bcd(minutes);
    regs[2] = ds1307_hour_from_24(hours, (hour_reg & DS1307_BIT_12H) != 0U);
    return i2c_bus_write_reg(DS1307_ADDRESS, DS1307_REG_SECONDS, regs, 3U);
}

/* Escribe día de la semana, fecha, mes y año juntos (0x03 a 0x06). El chip
 * no calcula el día de la semana: solo lo incrementa a medianoche; por eso
 * se calcula aquí al ajustar la fecha.
 */
bool ds1307_set_date(uint8_t day, uint8_t month, uint8_t year)
{
    uint8_t regs[4];                      /* día de la semana, fecha, mes y año en BCD */

    regs[0] = ds1307_weekday(day, month, year);
    regs[1] = bin_to_bcd(day);
    regs[2] = bin_to_bcd(month);
    regs[3] = bin_to_bcd(year);
    return i2c_bus_write_reg(DS1307_ADDRESS, DS1307_REG_WEEKDAY, regs, 4U);
}

/* Del 2000 al 2099 todo año divisible entre 4 es bisiesto (el 2000 también
 * lo es, por ser divisible entre 400), así que basta con year % 4.
 */
bool ds1307_date_is_valid(uint8_t day, uint8_t month, uint8_t year)
{
    static const uint8_t days_in_month[12] = { 31U, 28U, 31U, 30U, 31U, 30U,
                                               31U, 31U, 30U, 31U, 30U, 31U };
    uint8_t max_day;                      /* último día de ese mes */

    if ((month < 1U) || (month > 12U) || (year > 99U)) {
        return false;
    }
    max_day = days_in_month[month - 1U];
    if ((month == 2U) && ((year % 4U) == 0U)) {
        max_day = 29U;                    /* febrero de un año bisiesto */
    }
    return (day >= 1U) && (day <= max_day);
}

/* Lee la hora, la pasa a 24 h y la vuelve a escribir en el formato pedido.
 * Ejemplo: 18 h en 24 h (0x18) pasa a 12 h como 6 PM = 0x40 | 0x20 | 0x06 = 0x66.
 * Ojo: si justo entre la lectura y la escritura cambia la hora (a los
 * hh:59:59), se perdería ese cambio. Es una ventana de menos de 1 ms.
 */
bool ds1307_set_hour_format(bool use_12h)
{
    uint8_t hour_reg;                     /* registro de horas actual */

    if (!i2c_bus_read_reg(DS1307_ADDRESS, DS1307_REG_HOURS, &hour_reg, 1U)) {
        return false;
    }
    hour_reg = ds1307_hour_from_24(ds1307_hour_to_24(hour_reg), use_12h);
    return i2c_bus_write_reg(DS1307_ADDRESS, DS1307_REG_HOURS, &hour_reg, 1U);
}

/* Un solo byte en el registro de control (0x07). */
bool ds1307_set_sqw(ds1307_sqw_t mode)
{
    uint8_t control;                      /* valor que se escribe en 0x07 */

    if (mode >= DS1307_SQW_COUNT) {
        return false;                     /* modo inexistente */
    }
    control = sqw_control_value[mode];
    if (!i2c_bus_write_reg(DS1307_ADDRESS, DS1307_REG_CONTROL, &control, 1U)) {
        return false;
    }
    ds_sqw = mode;                        /* solo se recuerda si el chip lo aceptó */
    return true;
}

/* La vista del reloj la consulta: la última frecuencia SQW que el DS1307 aceptó. */
ds1307_sqw_t ds1307_get_sqw(void)
{
    return ds_sqw;
}

/* El comando sqw y la vista del reloj la usan para mostrar la frecuencia SQW
 * como texto corto. Devuelve "?" si el valor no está en la tabla.
 */
const char *ds1307_sqw_name(ds1307_sqw_t mode)
{
    if (mode >= DS1307_SQW_COUNT) {
        return "?";
    }
    return sqw_names[mode];
}

/* ---- Funciones privadas -------------------------------------------------- */

/* 0x45 -> 4 x 10 + 5 = 45: el nibble alto son las decenas y el bajo las unidades. */
static uint8_t bcd_to_bin(uint8_t bcd)
{
    return (uint8_t)(((bcd >> 4) * 10U) + (bcd & 0x0FU));
}

/* 45 -> (4 << 4) | 5 = 0x45. */
static uint8_t bin_to_bcd(uint8_t bin)
{
    return (uint8_t)(((bin / 10U) << 4) | (bin % 10U));
}

/* Convierte el registro de horas, esté en el formato que esté, a 0..23.
 * En 12 h: 12 AM es medianoche (0 h) y 12 PM es mediodía (12 h); por eso
 * se usa hour % 12 y luego se suma 12 si es PM. */
static uint8_t ds1307_hour_to_24(uint8_t hour_reg)
{
    uint8_t hour12;                       /* 1 a 12 */

    if ((hour_reg & DS1307_BIT_12H) == 0U) {
        return bcd_to_bin(hour_reg & DS1307_MASK_HOUR24);   /* ya estaba en 24 h */
    }
    hour12 = bcd_to_bin(hour_reg & DS1307_MASK_HOUR12);
    return (uint8_t)((hour12 % 12U) + (((hour_reg & DS1307_BIT_PM) != 0U) ? 12U : 0U));
}

/* Arma el registro de horas a partir de una hora 0..23. En 12 h: 0 h -> 12 AM,
 * 13 h -> 1 PM, 12 h -> 12 PM. */
static uint8_t ds1307_hour_from_24(uint8_t hours24, bool use_12h)
{
    uint8_t hour12;                       /* 1 a 12 */

    if (!use_12h) {
        return bin_to_bcd(hours24);       /* bit 6 en 0: formato 24 h */
    }
    hour12 = (uint8_t)(hours24 % 12U);
    if (hour12 == 0U) {
        hour12 = 12U;                     /* medianoche y mediodía se escriben 12 */
    }
    return (uint8_t)(DS1307_BIT_12H | ((hours24 >= 12U) ? DS1307_BIT_PM : 0U) | bin_to_bcd(hour12));
}

/* Día de la semana con el método de Sakamoto: devuelve 1 = domingo ... 7 = sábado.
 * La idea: contar los días desde una fecha de referencia, sumando 365 por
 * año (365 % 7 = 1, por eso suma y), un día extra por cada bisiesto
 * (y/4 - y/100 + y/400) y un ajuste por mes (la tabla). Enero y febrero se
 * cuentan como meses del año anterior para que el 29 de febrero quede al
 * final del "año" y no descuadre los meses siguientes.
 */
static uint8_t ds1307_weekday(uint8_t day, uint8_t month, uint8_t year)
{
    static const uint8_t month_offset[12] = { 0U, 3U, 2U, 5U, 0U, 3U, 5U, 1U, 4U, 6U, 2U, 4U };
    uint32_t y = 2000U + year;            /* año completo */

    if (month < 3U) {
        y--;                              /* enero y febrero cuentan con el año anterior */
    }
    return (uint8_t)(((y + (y / 4U) - (y / 100U) + (y / 400U) + month_offset[month - 1U] + day) % 7U) + 1U);
}
