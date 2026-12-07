/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * system.c: el reloj de la placa a 100 MHz (punto 2 del examen) y Error_Handler().
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * El reloj es como el corazon del micro: cada pulso del reloj el micro hace un pasito de
 * trabajo. Cuando el micro se prende, arranca lento, a 16 MHz (16 millones de pulsos por
 * segundo). El examen pide que trabaje a 100 MHz, que es lo maximo que aguanta el
 * STM32F411. Este archivo hace ese cambio.
 *
 * COMO SALEN LOS 100 MHz
 * El micro trae adentro un reloj de 16 MHz que se llama HSI. Para subirlo a 100 MHz uso
 * el PLL, que es un "multiplicador de reloj". El PLL trabaja en tres pasos: primero
 * divide (M), luego multiplica (N) y al final vuelve a dividir (P):
 *
 *   HSI 16 MHz -> /M (8) -> 2 MHz -> xN (100) -> 200 MHz (VCO) -> /P (2) -> 100 MHz = SYSCLK
 *
 *   - M = 8:   el PLL necesita recibir entre 1 y 2 MHz. 16 / 8 = 2 MHz. Escogi 2 MHz
 *              (el valor mas alto) porque asi el reloj sale mas parejo, con menos temblor.
 *   - N = 100: 2 x 100 = 200 MHz. Esa parte del PLL (el VCO) tiene que quedar entre
 *              100 y 432 MHz, y 200 MHz esta dentro.
 *   - P = 2:   200 / 2 = 100 MHz. Este es el reloj final del micro (SYSCLK).
 *   - Q = 4:   es una salida aparte, para el USB, que no uso. Solo tiene que quedar con
 *              un valor permitido (entre 2 y 15).
 *
 * COMO SE REPARTE EL RELOJ
 * El micro tiene varios "buses", que son como carreteras que llevan el reloj a cada parte.
 * Cada bus tiene su propio limite de velocidad:
 *   AHB  (CPU, memoria, DMA)                    /1 -> 100 MHz
 *   APB1 (UART2, I2C1, I2C2, TIM2, TIM3, TIM4)  /2 ->  50 MHz (su maximo es 50 MHz)
 *   APB2 (los demas)                            /1 -> 100 MHz
 * Hay una regla del micro: si el bus APB1 esta dividido, sus timers reciben el doble.
 * Por eso los timers TIM2 y TIM3 reciben 2 x 50 = 100 MHz.
 *
 * POR QUE USO EL HSI Y NO EL HSE
 * El HSE seria un cristal externo, mas exacto que el HSI. Pero la Nucleo no trae ese
 * cristal montado (el lugar X3 esta vacio), y ademas en la protoboard del curso el pin
 * PH1, que es una pata del HSE, esta conectado al LED de estado. El HSI ya viene dentro
 * del micro, no necesita nada por fuera y tiene un error de alrededor del 1 %, que
 * alcanza de sobra para la UART, los timers y el I2C.
 *
 * DOS COSAS QUE HAY QUE HACER PARA PODER IR A 100 MHz
 *   - El regulador de voltaje interno tiene que estar en "Scale 1", el modo de mas potencia.
 *   - La memoria Flash (donde esta guardado el programa) es mas lenta que el micro a
 *     100 MHz. Por eso hay que decirle al micro que espere 3 ciclos cada vez que lee de
 *     ella (latencia 3). Lo saque de la tabla de la Flash del manual de referencia, para
 *     un voltaje de 2.7 V a 3.6 V.
 *
 * QUIEN LLAMA A QUIEN
 * SystemClock_Config()         <- main(), al arrancar
 * system_apb1_timer_clock_hz() <- heartbeat.c, servo.c y main.c (para calcular el preescaler)
 * Error_Handler()              <- cualquier archivo cuando la HAL da un error
 */

/* LIBRERIAS */
#include "stm32f4xx_hal.h"   /* la HAL de ST: las estructuras RCC_..., HAL_RCC_OscConfig(), etc. */
#include "system.h"          /* mis propios prototipos: asi el compilador revisa que coincidan */

/* 1. RELOJ A 100 MHz
 * QUE HACE: sube el reloj del micro de 16 MHz a 100 MHz.
 * CUANDO SE LLAMA: una sola vez, desde main(), justo despues de HAL_Init(). Tiene que
 *   ser lo primero, porque todo lo demas (timers, UART, I2C) calcula sus tiempos con
 *   este reloj.
 * LOS PASOS:
 *   1. Pongo el regulador de voltaje en Scale 1, para que el micro aguante 100 MHz.
 *   2. Prendo el HSI y el PLL con los numeros M, N y P de arriba.
 *   3. Le digo al micro que use el PLL como reloj y como repartirlo a cada bus.
 *      Aqui mismo pongo los 3 ciclos de espera de la Flash.
 * La HAL hace el trabajo pesado: yo lleno dos estructuras con lo que quiero y se las paso.
 * Si la HAL no logra poner el reloj, voy a Error_Handler() y el programa se detiene.
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};   /* aqui lleno como quiero los osciladores (HSI y PLL). {0} la empieza en ceros */
    RCC_ClkInitTypeDef clk = {0};   /* aqui lleno de donde sale el reloj y como se divide para cada bus */

    /* 1. El regulador en Scale 1: es el modo que permite llegar a 100 MHz */
    __HAL_RCC_PWR_CLK_ENABLE();                                     /* le doy reloj al bloque de energia (PWR) para poder configurarlo */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);  /* pongo el regulador en Scale 1 (el de mas velocidad) */

    /* 2. Prendo el HSI y el PLL con los numeros de arriba */
    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;       /* le aviso a la HAL que voy a configurar el reloj interno HSI */
    osc.HSIState            = RCC_HSI_ON;                   /* lo prendo (ya viene prendido desde el arranque, pero lo dejo claro) */
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;   /* uso el ajuste fino que trae de fabrica */
    osc.PLL.PLLState        = RCC_PLL_ON;                   /* prendo el PLL (el multiplicador) */
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSI;   /* el PLL parte del HSI de 16 MHz */
    osc.PLL.PLLM            = 8U;                  /* divide: 16 MHz / 8 = 2 MHz */
    osc.PLL.PLLN            = 100U;                /* multiplica: 2 MHz x 100 = 200 MHz */
    osc.PLL.PLLP            = RCC_PLLP_DIV2;       /* divide: 200 MHz / 2 = 100 MHz */
    osc.PLL.PLLQ            = 4U;                  /* salida del USB: no la uso, solo le doy un valor valido */
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {       /* le paso todo a la HAL; si no logra prender el PLL... */
        Error_Handler();                           /* ...me detengo */
    }

    /* 3. El micro pasa a usar el PLL y reparto el reloj a los buses */
    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |   /* le digo a la HAL que voy a cambiar */
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;    /* los cuatro relojes: SYSCLK, AHB, APB1 y APB2 */
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;  /* el micro ahora usa el PLL: SYSCLK = 100 MHz */
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;          /* bus AHB sin dividir: HCLK  = 100 MHz */
    clk.APB1CLKDivider = RCC_HCLK_DIV2;            /* bus APB1 entre 2:   PCLK1 =  50 MHz (su maximo) */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;            /* bus APB2 sin dividir: PCLK2 = 100 MHz */
    /* FLASH_LATENCY_3: el micro espera 3 ciclos cada vez que lee la Flash, porque a
       100 MHz la Flash no alcanza a responder en un solo ciclo */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3) != HAL_OK) {   /* aplico el cambio; si falla... */
        Error_Handler();                                          /* ...me detengo */
    }
    /* HAL_RCC_ClockConfig() tambien vuelve a ajustar el SysTick (el contador de 1 ms
       que usan HAL_GetTick() y HAL_Delay()), para que siga contando milisegundos
       de verdad con el reloj nuevo. */
}

/* 2. RELOJ DE LOS TIMERS
 * QUE HACE: devuelve cuantos Hz le llegan a los timers del bus APB1 (TIM2, TIM3, TIM4).
 * QUIEN LA LLAMA: heartbeat.c, servo.c y main.c, para calcular el preescaler de sus
 *   timers. Asi no escribo "100 000 000" a mano en cada archivo: si algun dia cambio
 *   el reloj, los timers se ajustan solos.
 * COMO LO HACE: le pregunto a la HAL cuanto vale el bus APB1 (PCLK1 = 50 MHz). Luego
 *   aplico la regla del micro: si el bus no esta dividido, los timers reciben lo mismo;
 *   si esta dividido (como aqui, entre 2), los timers reciben el doble.
 */
uint32_t system_apb1_timer_clock_hz(void)
{
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();                   /* le pregunto a la HAL cuanto vale PCLK1: 50 MHz */
    if ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) { /* leo en el registro CFGR si APB1 esta sin dividir */
        return pclk1;                                          /* sin dividir: los timers reciben lo mismo */
    }
    return 2U * pclk1;             /* dividido: los timers reciben el doble, 2 x 50 MHz = 100 MHz */
}

/* 3. CUANDO ALGO FALLA
 * QUE HACE: detiene el programa para siempre.
 * QUIEN LA LLAMA: cualquier archivo, cuando la HAL no pudo preparar algo (el reloj, un
 *   timer, la UART...). Si algo tan basico fallo, es mejor parar que seguir funcionando mal.
 * COMO LO HACE: apago todas las interrupciones y me quedo en un ciclo infinito.
 *   Al apagar las interrupciones, el LED de estado deja de parpadear (porque lo cambia
 *   la interrupcion del TIM2). Asi, con solo mirar la placa, se nota que algo fallo.
 *   Con el depurador tambien puedo ver que el programa quedo parado aqui.
 */
void Error_Handler(void)
{
    __disable_irq();   /* apago todas las interrupciones: ya nada interrumpe al micro, ni el LED */
    while (1) {        /* me quedo aqui para siempre */
        /* con el depurador puedo ver que el programa llego aqui */
    }
}
