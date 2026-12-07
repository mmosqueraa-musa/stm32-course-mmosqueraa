/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * display.h: lo que se ve en la OLED (punto 8). Cuatro pantallas:
 *   DISPLAY_CLOCK  dia, fecha y hora del RTC
 *   DISPLAY_BALL   la bolita que rueda con la inclinacion (acelerometro)
 *   DISPLAY_SERVO  angulo, pulso y barrido del servo
 *   DISPLAY_ACC    los tres ejes del acelerometro en g (los datos del sensor en numeros)
 *
 * Un .h es la "lista de lo que ofrece" un modulo: aqui estan las funciones para escoger y
 * refrescar la pantalla. El codigo esta en display.c. Las usan commands.c (comando
 * "pantalla") y main.c (para refrescarla cada cierto tiempo).
 */

/* GUARDA DE INCLUSION
 * Evita que el compilador lea este archivo dos veces si varios archivos lo incluyen. */
#ifndef DISPLAY_H         /* guarda de inclusion: solo leo este archivo una vez */
#define DISPLAY_H

/* LIBRERIAS */
#include <stdint.h>       /* el tipo uint8_t */

/* TIPOS
 * Un nombre para cada pantalla: DISPLAY_CLOCK vale 0, DISPLAY_BALL 1, y asi. */
typedef enum {
    DISPLAY_CLOCK,        /* 0: reloj */
    DISPLAY_BALL,         /* 1: bolita */
    DISPLAY_SERVO,        /* 2: servo */
    DISPLAY_ACC           /* 3: acelerometro en numeros */
} display_screen_t;

/* FUNCIONES QUE OFREZCO */

/* Cambia de pantalla. Al entrar a la bolita, la inclinacion de ese momento queda como "plano". */
void display_set_screen(display_screen_t new_screen);
display_screen_t display_get_screen(void);   /* cual pantalla se esta mostrando */

/* Cada cuantos tics de 20 ms se redibuja: 2 (40 ms) la bolita, 10 (200 ms) las demas */
uint8_t display_frame_ticks(void);

/* Dibuja la pantalla con los datos actuales y la manda. La llama STATE_OLED (main.c). */
void display_update(void);

#endif                    /* fin de la guarda */
