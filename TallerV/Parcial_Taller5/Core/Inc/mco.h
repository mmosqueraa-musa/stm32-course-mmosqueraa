/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * mco.h: el pin MCO1 (PA8, D7) que saca una senal de reloj interna (punto 2).
 *
 * Un .h es la "lista de lo que ofrece" un modulo: aqui estan los nombres de las funciones
 * del MCO para que main.c y commands.c las puedan usar. El codigo esta en mco.c.
 * Con estas funciones escojo que reloj sale por PA8 y entre cuanto se divide, para
 * medirlo con el osciloscopio.
 */

/* GUARDA DE INCLUSION
 * Evita que el compilador lea este archivo dos veces si varios archivos lo incluyen. */
#ifndef MCO_H             /* guarda de inclusion: solo leo este archivo una vez */
#define MCO_H

/* LIBRERIAS */
#include <stdbool.h>      /* el tipo bool (true / false) */
#include <stdint.h>       /* el tipo uint32_t */

/* TIPOS
 * Las tres senales que pide el examen. El enum les pone nombre: MCO_SRC_HSI vale 0,
 * MCO_SRC_LSE vale 1 y MCO_SRC_PLL vale 2. */
typedef enum {
    MCO_SRC_HSI,    /* reloj interno de 16 MHz */
    MCO_SRC_LSE,    /* cristal de 32.768 kHz de la Nucleo (X2) */
    MCO_SRC_PLL     /* salida del PLL: 100 MHz */
} mco_src_t;

/* FUNCIONES QUE OFREZCO */

/* Prende el cristal LSE y activa MCO1 con PLL / 5 (20 MHz). La llama main() al arrancar. */
void mco_init(void);

/* true si el cristal LSE arranco (si no, "mco fuente lse" no tiene senal) */
bool mco_lse_ok(void);

/* Cambia la senal. La usa el comando "mco fuente <hsi|lse|pll>". */
void mco_set_source(mco_src_t src);

/* Cambia el preescaler (1 a 5). Devuelve false si esta fuera de rango.
   La usa el comando "mco div <1..5>". */
bool mco_set_div(uint32_t div);

/* Estas tres las usan los comandos "estado" y "mco" para mostrar como esta el MCO */
mco_src_t   mco_get_source(void);           /* que senal esta saliendo */
uint32_t    mco_get_div(void);              /* el preescaler actual (1 a 5) */
const char *mco_source_name(mco_src_t src); /* el nombre de la senal en texto: "HSI", "LSE" o "PLL" */

/* Frecuencia que deberia medirse en PA8, en Hz (senal / preescaler). */
uint32_t mco_expected_hz(void);

#endif                    /* fin de la guarda */
