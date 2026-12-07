/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * servo.h: el servo MG995 en PB1 con PWM del TIM3, canal 4 (punto 7). PWM fijo a 50 Hz.
 *
 * Un .h es la "lista de lo que ofrece" un modulo: aqui estan los nombres de las funciones
 * del servo para que main.c, commands.c y display.c las puedan usar. El codigo esta en servo.c.
 *
 * La frecuencia queda fija en 50 Hz, como recomienda la hoja tecnica del MG995, y no hay
 * funcion para cambiarla. Desde CoolTerm solo se cambia el ancho del pulso (o el angulo),
 * que es lo que mueve el servo.
 */

/* GUARDA DE INCLUSION
 * Evita que el compilador lea este archivo dos veces si varios archivos lo incluyen. */
#ifndef SERVO_H           /* guarda de inclusion: solo leo este archivo una vez */
#define SERVO_H

/* LIBRERIAS */
#include <stdbool.h>      /* el tipo bool */
#include <stdint.h>       /* el tipo uint32_t */

/* CONSTANTES
 * Estan en el .h (y no en servo.c) porque commands.c y display.c tambien las usan:
 * commands.c para decir el rango en los mensajes y display.c para dibujar la barra. */
#define SERVO_MIN_US      500U    /* pulso de 0 grados */
#define SERVO_CENTER_US  1500U    /* pulso de 90 grados (centro) */
#define SERVO_MAX_US     2500U    /* pulso de 180 grados */
#define SERVO_PWM_HZ       50U    /* frecuencia del PWM, fija: la hoja tecnica del MG995 pide
                                     un pulso cada 20 ms; a otra frecuencia falla */

/* FUNCIONES QUE OFREZCO */

/* Prepara PB1 y el TIM3 y deja el servo en el centro. La llama main() al arrancar. */
void servo_init(void);

/* Mueve el servo a un angulo de 0 a 180. Apaga el barrido. false si esta fuera de rango. */
bool servo_set_angle(uint32_t degrees);

/* Pone el ancho de pulso directo (500 a 2500 us). Apaga el barrido. Sirve para calibrar. */
bool servo_set_pulse_us(uint32_t pulse_us);

/* Prende o apaga el barrido (el servo va y viene solo entre 0 y 180 grados) */
void servo_sweep_enable(bool on);
bool servo_sweep_is_on(void);      /* true si el barrido esta prendido */

/* Un paso del barrido. La llama STATE_SERVO_SWEEP (main.c) cada 20 ms. */
void servo_sweep_step(void);

/* Para mostrar como esta el servo (comando "servo" y pantalla servo) */
uint32_t servo_get_pulse_us(void); /* el pulso actual en us */
uint32_t servo_get_angle(void);    /* el angulo actual en grados */

#endif                    /* fin de la guarda */
