/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * heartbeat.c: el LED de estado (PH1, el LED de la protoboard) cambia cada 250 ms con el
 * timer TIM2 (punto 1).
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * Es el "latido" de la placa. Mientras el LED parpadea, se que el micro esta vivo y que
 * el programa no se quedo trabado. Si un dia el LED se queda quieto, algo fallo.
 *
 * POR QUE EL LED ESTA EN PH1
 * En la protoboard del curso (Breadboard_NucleoSTM_v3) el LED esta conectado a PH1.
 * Normalmente PH1 es una de las dos patas donde se conecta un cristal externo (el HSE).
 * Yo no uso ese cristal: el micro trabaja con su reloj interno (el HSI). Como el cristal
 * nunca se prende, PH1 queda libre y lo puedo usar como un pin normal para el LED.
 * Si algun dia se prendiera el HSE, el LED dejaria de funcionar.
 *
 * POR QUE LO MANEJA UN TIMER Y NO EL PROGRAMA PRINCIPAL
 * El examen pide que el LED lo controle un timer "de forma independiente". Un timer es un
 * contador que esta dentro del micro y que cuenta solo, sin que el programa lo ayude.
 * Cuando llega al final de la cuenta, le avisa al micro con una interrupcion: el micro
 * deja por un momento lo que estaba haciendo, corre una funcion corta y vuelve.
 * En esa funcion corta cambio el LED. Asi, aunque el while(1) de main.c este ocupado
 * (por ejemplo mandando 512 datos por la UART), el LED sigue parpadeando a tiempo.
 *
 * POR QUE EL TIM2
 * Cada trabajo con tiempo tiene su propio timer, para que no se estorben: el TIM2 es del
 * LED, el TIM3 del servo y el TIM4 del tic de la maquina de estados. Si el LED usara el
 * mismo timer que otra cosa, al cambiar esa otra cosa (por ejemplo el periodo del servo)
 * tambien cambiaria el parpadeo. El TIM2 esta libre: no uso ninguno de sus pines, solo
 * su interrupcion. Ademas esta en el bus APB1 como los otros dos, asi que las cuentas
 * del preescaler son las mismas (le llegan 100 MHz).
 *
 * LAS CUENTAS DEL TIM2
 * Al TIM2 le llegan 100 MHz, o sea 100 millones de pulsos por segundo. Es demasiado
 * rapido, asi que primero lo divido con el preescaler (PSC):
 *   PSC = 100 000 000 / 10 000 - 1 = 9999
 *         -> ahora el timer suma 1 cada 0,1 ms (10 000 veces por segundo)
 * Despues le digo hasta donde contar con el ARR:
 *   ARR = 250 ms x 10 cuentas por ms - 1 = 2499
 *         -> cuenta de 0 a 2499 (2500 cuentas) = 250 ms, avisa y vuelve a empezar
 * Se resta 1 porque el timer empieza a contar desde 0.
 *
 * QUIEN LLAMA A QUIEN
 * heartbeat_init()  <- main(), al arrancar
 * TIM2_IRQHandler() <- el propio micro, cada 250 ms: cambia el LED
 */

/* LIBRERIAS
 * Los archivos que necesito para poder usar las funciones de otros. */
#include "stm32f4xx_hal.h"         /* la HAL de ST: funciones listas para pines, timers e interrupciones */
#include "heartbeat.h"             /* mi propio archivo .h, donde esta el prototipo de heartbeat_init() */
#include "system.h"                /* Error_Handler() y system_apb1_timer_clock_hz() (cuantos Hz le llegan al timer) */

/* CONSTANTES
 * Les pongo nombre a los numeros para que el codigo se lea mejor. Si algun dia quiero
 * cambiar el pin o el timer, lo cambio solo aqui y no tengo que buscarlo por todo el archivo. */
#define HB_TIM       TIM2          /* el timer que uso para el LED */
#define HB_TICK_HZ   10000U        /* quiero que el timer sume 1 cada 0,1 ms (10 000 veces por segundo) */
#define HB_LED_PORT  GPIOH         /* el puerto H, donde esta el LED */
#define HB_LED_PIN   GPIO_PIN_1    /* el pin 1 de ese puerto: PH1, el LED de estado de la protoboard */

/* VARIABLES
 * El "handle" es una estructura (un paquete de datos) donde la HAL guarda la configuracion
 * del timer. Cada vez que le pido algo a la HAL sobre el TIM2, le paso este handle.
 * Es "static" para que solo este archivo lo pueda tocar. */
static TIM_HandleTypeDef htim_hb;  /* aqui la HAL guarda todo lo del TIM2 */

/* 1. ARRANQUE DEL LED
 * QUE HACE: deja el LED y el timer listos y pone el timer a contar.
 * CUANDO SE LLAMA: una sola vez, desde main(), despues de poner el reloj a 100 MHz.
 *   Tiene que ser despues, porque las cuentas del timer usan esos 100 MHz.
 * QUE RECIBE: toggle_ms, cada cuantos milisegundos cambia el LED (main le pasa 250).
 * LOS PASOS:
 *   1. Le doy energia (reloj) al puerto H y al TIM2. En el STM32 todo viene apagado para
 *      ahorrar energia; si no le doy reloj a una parte, esa parte no funciona.
 *   2. Configuro PH1 como salida, para poder prender y apagar el LED.
 *   3. Le digo al timer que tan rapido contar (PSC) y hasta donde (ARR).
 *   4. Activo la interrupcion del timer y lo pongo a contar.
 */
void heartbeat_init(uint32_t toggle_ms)
{
    GPIO_InitTypeDef gpio = {0};   /* aqui voy llenando como quiero el pin. {0} la empieza toda en ceros */

    /* 1. Le doy reloj al puerto H y al TIM2 (sin reloj no funcionan) */
    __HAL_RCC_GPIOH_CLK_ENABLE();   /* prendo el reloj del puerto H: sin el, PH1 no responde */
    __HAL_RCC_TIM2_CLK_ENABLE();    /* prendo el reloj del TIM2: sin el, el timer no cuenta */

    /* 2. PH1 como salida normal ("push-pull": el pin mismo pone 0 V o 3.3 V) */
    gpio.Pin   = HB_LED_PIN;               /* el pin que voy a configurar: el 1 */
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;      /* salida push-pull: el pin saca 0 V (apagado) o 3.3 V (prendido) */
    gpio.Pull  = GPIO_NOPULL;              /* no le pongo resistencia interna ni hacia 3.3 V ni hacia 0 V */
    gpio.Speed = GPIO_SPEED_FREQ_LOW;      /* velocidad baja: el LED cambia solo 4 veces por segundo */
    HAL_GPIO_Init(HB_LED_PORT, &gpio);     /* la HAL escribe esta configuracion en los registros del puerto H */

    /* 3. El timer: suma 1 cada 0,1 ms y avisa cada toggle_ms */
    htim_hb.Instance               = HB_TIM;                                             /* este handle es del TIM2 */
    htim_hb.Init.Prescaler         = (system_apb1_timer_clock_hz() / HB_TICK_HZ) - 1U;   /* 100 000 000 / 10 000 - 1 = 9999 */
    htim_hb.Init.CounterMode       = TIM_COUNTERMODE_UP;                                 /* cuenta hacia arriba: 0, 1, 2, ... */
    htim_hb.Init.Period            = (toggle_ms * (HB_TICK_HZ / 1000U)) - 1U;            /* ARR = 250 x 10 - 1 = 2499 */
    htim_hb.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;                             /* no divido mas el reloj (esto solo afecta filtros de entrada) */
    htim_hb.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;                      /* si cambio el ARR, el cambio espera a que termine la cuenta actual */
    if (HAL_TIM_Base_Init(&htim_hb) != HAL_OK) {   /* la HAL escribe todo en los registros del TIM2; si algo sale mal... */
        Error_Handler();                           /* ...me detengo, porque sin timer no hay LED */
    }

    /* 4. Activo la interrupcion y arranco el timer.
          La prioridad dice que interrupcion se atiende primero si llegan dos al tiempo.
          Le doy 3, la menos urgente de las que uso: si el LED cambia unos microsegundos
          tarde nadie lo nota, pero un dato perdido de la UART o del sensor si se nota.
          El NVIC es la parte del micro que decide que interrupciones se atienden. */
    HAL_NVIC_SetPriority(TIM2_IRQn, 3, 0);              /* prioridad 3, subprioridad 0 */
    HAL_NVIC_EnableIRQ(TIM2_IRQn);                      /* le digo al NVIC que si atienda las interrupciones del TIM2 */
    if (HAL_TIM_Base_Start_IT(&htim_hb) != HAL_OK) {    /* el timer empieza a contar y avisa cada vez que llega al ARR */
        Error_Handler();                                /* si no arranca, me detengo */
    }
}

/* 2. INTERRUPCION DEL TIM2
 * QUE HACE: cambia el LED (si estaba prendido lo apaga, si estaba apagado lo prende).
 * QUIEN LA LLAMA: nadie en mi codigo. La llama el propio micro, solita, cada vez que el
 *   TIM2 llega a 2499 (cada 250 ms). El nombre TIM2_IRQHandler no lo invento yo: es el
 *   nombre que el micro busca para la interrupcion del TIM2.
 * COMO LO HACE:
 *   1. Reviso la bandera de "termine de contar" (update) para asegurarme de que fue eso.
 *   2. Bajo la bandera. Si no la bajo, el micro cree que hay otro aviso y vuelve a entrar
 *      aqui una y otra vez sin parar.
 *   3. Cambio el LED.
 * Como el LED cambia cada 250 ms, queda 250 ms prendido y 250 ms apagado: un parpadeo
 * completo dura 500 ms.
 * No uso HAL_TIM_IRQHandler() (la funcion general de la HAL) porque esa revisa todas las
 * banderas posibles del timer. Yo solo necesito una, asi que la reviso directo y la
 * interrupcion queda mas corta.
 */
void TIM2_IRQHandler(void)
{
    if (__HAL_TIM_GET_FLAG(&htim_hb, TIM_FLAG_UPDATE) != RESET) {   /* reviso que de verdad fue el fin de la cuenta */
        __HAL_TIM_CLEAR_FLAG(&htim_hb, TIM_FLAG_UPDATE);   /* bajo la bandera para que pueda llegar el siguiente aviso */
        HAL_GPIO_TogglePin(HB_LED_PORT, HB_LED_PIN);       /* cambio el LED: prendido <-> apagado */
    }
}
