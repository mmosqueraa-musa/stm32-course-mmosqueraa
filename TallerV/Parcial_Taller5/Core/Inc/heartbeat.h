/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * heartbeat.h: el LED de estado (PH1, en la protoboard) que parpadea cada 250 ms con el TIM2 (punto 1).
 *
 * Un .h es la "lista de lo que ofrece" un modulo. Aqui solo esta el nombre de la funcion
 * para que main.c la pueda llamar; el codigo de verdad esta en heartbeat.c.
 * Este modulo ofrece una sola cosa: arrancar el LED. Despues de eso el LED trabaja solo
 * con el timer, y nadie mas lo tiene que tocar.
 */

/* GUARDA DE INCLUSION
 * Evita que el compilador lea este archivo dos veces si varios archivos lo incluyen. */
#ifndef HEARTBEAT_H       /* guarda de inclusion: solo leo este archivo una vez */
#define HEARTBEAT_H

#include <stdint.h>       /* para el tipo uint32_t */

/* FUNCIONES QUE OFREZCO */

/* Prepara el pin del LED y el TIM2, y arranca el parpadeo. La llama main() al arrancar.
   toggle_ms: cada cuantos milisegundos cambia el LED (main() le pasa 250, asi que el LED
   queda 250 ms prendido y 250 ms apagado). */
void heartbeat_init(uint32_t toggle_ms);

#endif                    /* fin de la guarda */
