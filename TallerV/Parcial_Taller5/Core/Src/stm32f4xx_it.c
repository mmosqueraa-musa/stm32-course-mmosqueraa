/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * stm32f4xx_it.c: la interrupcion del SysTick.
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * El SysTick es un contador que trae el propio procesador (no es uno de los timers TIM).
 * La HAL lo pone a dar un aviso cada 1 ms, y en cada aviso suma 1 a su cuenta de
 * milisegundos. Con esa cuenta funcionan:
 *   - HAL_GetTick(): cuantos ms lleva prendida la placa (lo uso para medir tiempos);
 *   - HAL_Delay(): esperar cierta cantidad de ms;
 *   - los tiempos maximos de espera (timeouts) de la HAL, para no quedarse trabada.
 * Sin esta funcion, HAL_Delay() se quedaria esperando para siempre.
 *
 * Las demas interrupciones no estan aqui: puse cada una en el archivo de su periferico,
 * para que todo lo de un modulo quede junto:
 *   TIM2 -> heartbeat.c    TIM4 -> main.c         USART2, DMA1 Stream5/6 -> uart.c
 *   EXTI2 -> mpu6050.c       I2C1, DMA1 Stream0/7 -> i2c_bus.c (el I2C2 no usa interrupciones)
 */

/* LIBRERIAS */
#include "stm32f4xx_hal.h"   /* la HAL: HAL_IncTick() */

/* INTERRUPCION DEL SYSTICK
 * La llama el procesador solo, cada 1 ms. Solo le aviso a la HAL que paso 1 ms mas. */
void SysTick_Handler(void)   /* el micro la llama sola cada 1 ms; el nombre tiene que ser exactamente este */
{
    HAL_IncTick();           /* le sumo 1 al contador de milisegundos de la HAL */
}
