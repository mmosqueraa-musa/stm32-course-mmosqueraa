/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * commands.h: lo que hace cada comando de la UART (punto 3).
 */
#ifndef COMMANDS_H        /* guarda de inclusion: solo leo este archivo una vez */
#define COMMANDS_H

/* LIBRERIAS */
#include <stdbool.h>      /* el tipo bool */
#include "cmd_parser.h"   /* el tipo cmd_t: el comando ya separado en palabras */

/* FUNCIONES QUE OFREZCO */

/* Ejecuta un comando ya separado y manda la respuesta por la UART.
   La llama line_execute() (uart.c). */
void commands_execute(const cmd_t *cmd);

/* Avisa por la UART que termino la captura de 512 datos. La llama STATE_ACC_DONE. */
void commands_capture_done(void);

/* true mientras "acel mostrar" tiene datos pendientes por mandar */
bool commands_dump_pending(void);

/* Manda el siguiente pedazo de datos de "acel mostrar", lo que quepa en la UART.
   La llama STATE_ACC_DUMP (main.c). */
void commands_dump_step(void);

#endif                    /* fin de la guarda */
