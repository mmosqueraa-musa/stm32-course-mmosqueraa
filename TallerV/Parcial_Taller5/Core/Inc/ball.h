/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * ball.h: la bolita que rueda dentro del cuadrado de la OLED segun la inclinacion (punto 8).
 *
 * Un .h es la "lista de lo que ofrece" un modulo: aqui estan las funciones de la bolita.
 * El codigo esta en ball.c. Solo las usa display.c: le pasa la inclinacion, ball.c calcula
 * a donde se movio, y display.c la dibuja ahi.
 */

/* GUARDA DE INCLUSION
 * Evita que el compilador lea este archivo dos veces si varios archivos lo incluyen. */
#ifndef BALL_H            /* guarda de inclusion: solo leo este archivo una vez */
#define BALL_H

/* LIBRERIAS */
#include <stdint.h>       /* int32_t y uint8_t */

/* CONSTANTES */
#define BALL_BOX_SIZE   64U    /* el cuadrado: 64 x 64 pixeles, centrado en la pantalla (display.c) */
#define BALL_RADIUS      3U    /* la bolita mide 7 pixeles de ancho */

/* FUNCIONES QUE OFREZCO */

/* Pone la bolita en el centro, quieta, y toma la inclinacion de ahora como "plano".
   x_mg, y_mg: la lectura actual del acelerometro en mili-g. */
void ball_reset(int32_t x_mg, int32_t y_mg);

/* Avanza la bolita un paso (40 ms) con la inclinacion actual, en mili-g */
void ball_step(int32_t x_mg, int32_t y_mg);

/* Donde esta el centro de la bolita, en pixeles dentro del cuadrado */
uint8_t ball_x(void);
uint8_t ball_y(void);

#endif                    /* fin de la guarda */
