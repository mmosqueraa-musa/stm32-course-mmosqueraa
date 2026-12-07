/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * oled.h: la pantalla OLED de 0.96" (128 x 64, chip SSD1306) por I2C1 (punto 8).
 *
 * Un .h es la "lista de lo que ofrece" un modulo: aqui estan las funciones para dibujar
 * en la pantalla. El codigo esta en oled.c. Las usa sobre todo display.c, que decide que
 * se dibuja en cada pantalla.
 * Ojo: las funciones de dibujar (oled_print, oled_pixel...) solo cambian la imagen en la
 * memoria del micro. La pantalla de verdad solo cambia cuando se llama a oled_send().
 */

/* GUARDA DE INCLUSION
 * Evita que el compilador lea este archivo dos veces si varios archivos lo incluyen. */
#ifndef OLED_H            /* guarda de inclusion: solo leo este archivo una vez */
#define OLED_H

/* LIBRERIAS */
#include <stdbool.h>      /* el tipo bool */
#include <stdint.h>       /* el tipo uint8_t */

/* CONSTANTES */
#define OLED_WIDTH     128U     /* pixeles de ancho */
#define OLED_HEIGHT     64U     /* pixeles de alto */
#define OLED_LINES       8U     /* 8 renglones de 8 pixeles */
#define OLED_COLUMNS    21U     /* 21 letras de 6 pixeles por renglon */

/* FUNCIONES QUE OFREZCO */

/* Enciende la pantalla (el I2C1 ya lo preparo i2c_bus_init). false si no responde. */
bool oled_init(void);
bool oled_is_ok(void);          /* true si la pantalla contesto al arrancar */

/* true mientras el DMA esta mandando la imagen: en ese momento no se puede dibujar */
bool oled_is_busy(void);

/* Borra la imagen en memoria (no la pantalla todavia) */
void oled_clear(void);

/* Escribe texto en un renglon (0 a 7) y una columna (0 a 20) de la imagen en memoria */
void oled_print(uint8_t line, uint8_t column, const char *text);

/* Enciende un pixel (x de 0 a 127, y de 0 a 63; y crece hacia abajo) */
void oled_pixel(uint8_t x, uint8_t y);

/* Dibuja el contorno de un rectangulo con esquina de arriba a la izquierda en (x, y) */
void oled_rect(uint8_t x, uint8_t y, uint8_t width, uint8_t height);

/* Texto al doble de tamano (letras de 12 x 16 pixeles): ocupa los renglones line y line+1.
   x va en pixeles para poder centrarlo. */
void oled_print_big(uint8_t line, uint8_t x, const char *text);

/* Manda la imagen completa a la pantalla con el DMA. false si estaba ocupada. */
bool oled_send(void);

/* Las llama i2c_bus.c: la imagen termino de salir / el I2C1 tuvo un error */
void oled_tx_done(void);
void oled_i2c_error(void);

#endif                    /* fin de la guarda */
