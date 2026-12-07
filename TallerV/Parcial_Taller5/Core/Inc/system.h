/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * system.h: el reloj de la placa (100 MHz) y lo que hago cuando algo falla.
 *
 * Un .h es la "lista de lo que ofrece" un modulo: aqui solo pongo los nombres de las
 * funciones para que otros archivos las puedan llamar. El codigo de cada una esta en system.c.
 */

/* GUARDA DE INCLUSION
 * Si dos archivos incluyen system.h, el compilador lo leeria dos veces y se quejaria
 * de que las funciones estan repetidas. Con este #ifndef solo lo lee la primera vez. */
#ifndef SYSTEM_H          /* si todavia no defini SYSTEM_H, entro (la primera vez) */
#define SYSTEM_H          /* lo defino: la proxima vez el #ifndef se salta todo el archivo */

/* LIBRERIAS */
#include <stdint.h>       /* los tipos de tamano fijo: uint32_t (entero sin signo de 32 bits) */

/* FUNCIONES QUE OFREZCO */

/* Pone el micro a 100 MHz con el PLL. La llama main() al arrancar. */
void SystemClock_Config(void);

/* Dice a que velocidad le llega el reloj a los timers del bus APB1 (TIM2, TIM3, TIM4).
   Con el reloj de este parcial son 100 MHz. La usan heartbeat.c, servo.c y main.c para
   calcular el preescaler de sus timers sin escribir el numero a mano. */
uint32_t system_apb1_timer_clock_hz(void);

/* Para el programa cuando algo falla (por ejemplo, si la HAL no pudo prender un timer).
   Apaga las interrupciones, asi el LED deja de parpadear y se nota el error. Nunca sale. */
void Error_Handler(void);

#endif                    /* fin de la guarda de inclusion */
