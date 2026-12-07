/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * uart.h: la UART2 (PA2/PA3, 115200 8N1) que recibe y manda con DMA (punto 3).
 *
 * Un .h es la "lista de lo que ofrece" un modulo: aqui estan los nombres de las funciones
 * de la UART para que otros archivos las puedan usar. El codigo esta en uart.c.
 * "115200 8N1" quiere decir: 115200 bits por segundo, 8 bits por letra, sin paridad (N)
 * y 1 bit de parada. CoolTerm tiene que estar configurado igual.
 * Casi todos los archivos usan uart_send_text() para responder en CoolTerm.
 */

/* GUARDA DE INCLUSION
 * Evita que el compilador lea este archivo dos veces si varios archivos lo incluyen. */
#ifndef UART_H            /* guarda de inclusion: solo leo este archivo una vez */
#define UART_H

/* LIBRERIAS */
#include <stdbool.h>      /* el tipo bool */
#include <stdint.h>       /* el tipo uint16_t */

/* FUNCIONES QUE OFREZCO */

/* Prepara la UART2 con sus dos DMA y empieza a recibir. La llama main() al arrancar. */
void uart_init(void);

/* true si el DMA ya lleno una caja con letras y esta esperando que la lea.
   La usa get_next_event() en main.c para levantar EV_UART_RX. */
bool uart_rx_pending(void);

/* Lee las letras de la caja que esta lista, hace el eco y, con el Enter, ejecuta el
   comando. La llama STATE_UART_RX en main.c. */
void uart_process_rx(void);

/* Agrega texto a lo que va a salir por la UART. No espera a que salga: lo deja en la fila
   y sigue. El que lo manda de verdad es uart_flush(). Si no cabe, no lo agrega. */
void uart_send_text(const char *text);

/* Cuantas letras mas caben en el texto que espera para salir. La usa "acel mostrar"
   para mandar los 512 datos por partes, sin pasarse del espacio que hay. */
uint16_t uart_tx_free(void);

/* Si el DMA de mandar esta libre y hay texto esperando, lo pone a mandar.
   La llama main() en cada vuelta del while(1). */
void uart_flush(void);

#endif                    /* fin de la guarda */
