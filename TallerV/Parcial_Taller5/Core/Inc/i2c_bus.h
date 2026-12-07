/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * i2c_bus.h: los dos buses I2C del parcial.
 *
 *   I2C1 (PB8 SCL, PB7 SDA)  400 kHz, 3.3 V   MPU-6050 (0x68) y OLED (0x3C), con DMA
 *   I2C2 (PB10 SCL, PB9 SDA) 100 kHz, 5 V     DS1307 (0x68), sin DMA
 *
 * Un .h es la "lista de lo que ofrece" un modulo. Aqui estan los dos buses y las funciones
 * para usarlos: pedir y devolver el turno del I2C1, destrabar los buses y preguntar quien
 * contesta. El codigo esta en i2c_bus.c.
 * Los usan mpu6050.c, oled.c y rtc.c (para hablar con sus modulos), commands.c (para
 * "i2c buscar") y main.c (para arrancar los buses y revisarlos en cada vuelta).
 */

/* GUARDA DE INCLUSION
 * Evita que el compilador lea este archivo dos veces si varios archivos lo incluyen. */
#ifndef I2C_BUS_H         /* guarda de inclusion: solo leo este archivo una vez */
#define I2C_BUS_H

/* LIBRERIAS */
#include <stdbool.h>          /* el tipo bool */
#include <stdint.h>           /* uint8_t y uint32_t */
#include "stm32f4xx_hal.h"    /* I2C_HandleTypeDef y HAL_StatusTypeDef */

/* HANDLES COMPARTIDOS
 * extern: las variables existen en i2c_bus.c; aqui solo aviso que existen para que
 * mpu6050.c, oled.c, rtc.c y commands.c las puedan usar. */
extern I2C_HandleTypeDef hi2c1;      /* MPU-6050 + OLED */
extern I2C_HandleTypeDef hi2c2;      /* DS1307 */

/* TIPOS */

/* Quien esta usando el I2C1 en este momento. Es el "turno": solo uno a la vez puede
   hablar por el bus. El enum le pone un nombre a cada posible dueno. */
typedef enum {
    I2C1_FREE,      /* nadie: el bus esta libre */
    I2C1_MPU,       /* el acelerometro esta leyendo */
    I2C1_OLED,      /* la pantalla esta recibiendo su imagen */
    I2C1_SCAN,      /* el comando "i2c buscar" */
    I2C1_FIX        /* i2c_bus_service() destrabando el bus */
} i2c1_owner_t;

/* FUNCIONES QUE OFREZCO */

/* Pines, relojes, DMA e interrupciones de los dos buses. La llama main() al arrancar. */
void i2c_bus_init(void);

/*
 * Destraba el I2C2 (DS1307): libera las lineas a mano y reinicia el periferico.
 * La llama rtc.c cuando una lectura o escritura falla, antes de intentar otra vez.
 */
void i2c2_recover(void);

/* true si el I2C1 tiene la bandera BUSY (bus ocupado o trabado). Sirve en interrupciones. */
bool i2c1_line_busy(void);

/* Avisa que el I2C1 fallo. i2c_bus_service() lo destraba en el while(1). */
void i2c1_mark_failed(void);

/*
 * La llama main() en cada vuelta del while(1). Si el I2C1 fallo, o si alguien tiene el
 * turno hace demasiado (una transferencia que nunca termino), destraba el bus.
 */
void i2c_bus_service(void);

/* Cuantas veces se ha destrabado el I2C1 desde que arranco (lo muestra "info") */
uint32_t i2c1_recover_count(void);

/* Pide el turno del I2C1. false si otro lo tiene. Se puede llamar desde una interrupcion. */
bool i2c1_take(i2c1_owner_t who);

/* Igual, pero insiste hasta timeout_ms (solo desde el while(1), nunca en una interrupcion) */
bool i2c1_take_wait(i2c1_owner_t who, uint32_t timeout_ms);

/* Devuelve el turno del I2C1 */
void i2c1_release(void);

/*
 * Pregunta si alguien contesta en la direccion 'addr7' (7 bits) de 'bus' (&hi2c1 o &hi2c2).
 * HAL_OK = contesto, HAL_ERROR = nadie, HAL_BUSY = el bus esta trabado.
 * Solo desde el while(1) (la usa el comando "i2c buscar").
 */
HAL_StatusTypeDef i2c_bus_probe(I2C_HandleTypeDef *bus, uint8_t addr7);

#endif                    /* fin de la guarda */
