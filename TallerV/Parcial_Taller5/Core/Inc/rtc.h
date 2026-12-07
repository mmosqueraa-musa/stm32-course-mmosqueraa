/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * rtc.h: el reloj de tiempo real DS1307 (modulo Tiny RTC) por I2C2 a 100 kHz (punto 4).
 *
 * Un .h es la "lista de lo que ofrece" un modulo: aqui estan las funciones para leer y
 * poner la hora y la fecha. El codigo esta en rtc.c. Las usan main.c (para arrancarlo),
 * commands.c (comandos "hora" y "fecha") y display.c (pantalla reloj).
 */

/* GUARDA DE INCLUSION
 * Evita que el compilador lea este archivo dos veces si varios archivos lo incluyen. */
#ifndef RTC_H             /* guarda de inclusion: solo leo este archivo una vez */
#define RTC_H

/* LIBRERIAS */
#include <stdbool.h>      /* el tipo bool */
#include <stdint.h>       /* el tipo uint8_t */

/* TIPOS */

/* Fecha y hora en numeros normales (no BCD). El struct junta todo en un solo paquete,
   asi rtc_get() lo entrega todo de una vez y quien lo use lo lee por partes:
   now.hours, now.day, etc. */
typedef struct {
    uint8_t hours, minutes, seconds;   /* hora de 0 a 23, minutos y segundos de 0 a 59 */
    uint8_t day, month, year;      /* year: 0..99 = 2000..2099 */
    uint8_t weekday;               /* 1 = lunes ... 7 = domingo */
} rtc_datetime_t;

/* FUNCIONES QUE OFREZCO */

/* Revisa el DS1307 y, si estaba detenido, lo arranca en 01/01/26 00:00:00.
   La llama main() al arrancar, despues de i2c_bus_init(). */
void rtc_init(void);

/* true si el DS1307 contesto en la ultima operacion */
bool rtc_is_ok(void);

/* Ponen la hora o la fecha. Devuelven false si los numeros no son validos. */
bool rtc_set_time(uint8_t hours, uint8_t minutes, uint8_t seconds);
bool rtc_set_date(uint8_t day, uint8_t month, uint8_t year);

/* "lunes", "martes"... */
const char *rtc_weekday_name(uint8_t weekday);

/* Lee la hora y la fecha actuales. false si el DS1307 no contesto. */
bool rtc_get(rtc_datetime_t *now);

#endif                    /* fin de la guarda */
