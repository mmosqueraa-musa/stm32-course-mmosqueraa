/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * mpu6050.h: el acelerometro MPU-6050 (modulo GY-521) por I2C1 (PB8/PB7), INT en PC2,
 * leido a 1 kHz (punto 6).
 *
 * Un .h es la "lista de lo que ofrece" un modulo: aqui estan los tres arreglos de 512
 * datos y las funciones del acelerometro. El codigo esta en mpu6050.c.
 * Lo usan main.c (para arrancarlo y saber cuando termina una captura), commands.c
 * (comandos "acel"), display.c y ball.c (pantalla acel y la bolita) e i2c_bus.c (para
 * avisarle cuando llegan sus datos).
 */

/* GUARDA DE INCLUSION
 * Evita que el compilador lea este archivo dos veces si varios archivos lo incluyen. */
#ifndef MPU6050_H         /* guarda de inclusion: solo leo este archivo una vez */
#define MPU6050_H

/* LIBRERIAS */
#include <stdbool.h>      /* el tipo bool */
#include <stdint.h>       /* int16_t, uint8_t y uint32_t */

/* CONSTANTES
 * Estan en el .h porque commands.c, display.c y ball.c tambien las usan. */
#define ACC_SAMPLES       512U     /* datos por eje que pide el examen */
#define ACC_LSB_PER_G   16384      /* con rango +-2 g: 16 384 cuentas = 1 g */

/* LOS ARREGLOS DEL EXAMEN
 * Los tres arreglos de 512 datos, uno por eje.
   int16_t: el MPU-6050 entrega cada eje como un numero de 16 bits con signo
   (-32 768 a 32 767), asi que int16_t es justo lo que se necesita: ni se pierde
   informacion ni se gasta memoria de mas (3 x 512 x 2 bytes = 3 KB).
   extern: existen en mpu6050.c; aqui aviso que existen para que commands.c los lea. */
extern int16_t acc_x[ACC_SAMPLES];   /* eje X */
extern int16_t acc_y[ACC_SAMPLES];   /* eje Y */
extern int16_t acc_z[ACC_SAMPLES];   /* eje Z */

/* FUNCIONES QUE OFREZCO */

/* Configura el MPU-6050 a 1 kHz y arranca la lectura con su interrupcion.
   Devuelve false si el sensor no responde (el resto del programa sigue). */
bool mpu_init(void);
bool mpu_is_ok(void);              /* true si el sensor contesto al arrancar */

/* Lo que respondio el registro WHO_AM_I (0x68 en un MPU-6050 original) */
uint8_t mpu_who_am_i(void);

/* Empieza a llenar los arreglos (512 muestras = 0,5 s). false si ya estaba capturando. */
bool mpu_capture_start(void);
bool mpu_capture_running(void);    /* true mientras esta llenando los arreglos */

/* true una sola vez cuando se llenaron los 512 datos. La usa get_next_event() (main.c). */
bool mpu_capture_take_done(void);

/* Cuanto tardo la ultima captura, del primer al ultimo dato, en ms (deberia ser ~511) */
uint32_t mpu_capture_time_ms(void);

/* El ultimo dato leido (aunque no este capturando). Para "acel ahora" y la pantalla. */
void mpu_get_latest(int16_t *x, int16_t *y, int16_t *z);

/* Cuantas muestras faltaron dentro de una captura (bus ocupado o error). Debe ser 0. */
uint32_t mpu_get_missed(void);

/* Las llama i2c_bus.c: la lectura por DMA termino bien / fallo */
void mpu_rx_done(void);
void mpu_i2c_error(void);

#endif                    /* fin de la guarda */
