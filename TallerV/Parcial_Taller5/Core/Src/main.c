/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * main.c: arranque y maquina de estados (FSM) del parcial.
 *
 * QUE HACE ESTE ARCHIVO
 * main.c no maneja ningun periferico directamente: de eso se encarga cada modulo
 * (system.c, servo.c, uart.c...). Aqui solo hago dos cosas:
 *   1. Arrancar cada modulo, en orden, cuando se prende la placa.
 *   2. Repetir para siempre la maquina de estados, que decide que tarea hacer segun
 *      los avisos (banderas) que dejan las interrupciones.
 *
 * PLACA: NUCLEO-F411RE a 100 MHz (PLL desde el HSI)
 *
 * PINES (mapa v2: ver README.md y el diagrama de montaje)
 *   PH1         LED de estado de la protoboard, TIM2, 250 ms     heartbeat.c
 *   PA2         UART2 TX  \  USART2 + DMA1 Stream6 / Stream5     uart.c
 *   PA3         UART2 RX  /  (van al ST-LINK por el USB)
 *   PA8         MCO1: HSI, LSE o PLL con preescaler 1..5          mco.c
 *   PC14/PC15   cristal LSE de 32.768 kHz (solo para MCO1)        mco.c
 *   PB1         servo MG995, TIM3_CH4 PWM 50 Hz                   servo.c
 *   PB8         I2C1 SCL  \  400 kHz, 3.3 V: MPU-6050 + OLED      i2c_bus.c
 *   PB7         I2C1 SDA  /  DMA1 Stream0 (RX) y Stream7 (TX)
 *   PC2         INT del MPU-6050, EXTI2, 1 kHz                    mpu6050.c
 *   PB10        I2C2 SCL  \  100 kHz, 5 V: DS1307 (sin DMA)       i2c_bus.c, rtc.c
 *   PB9         I2C2 SDA  /  (PB9 y PB10 son FT: aguantan 5 V)
 * La protoboard Breadboard_NucleoSTM_v3 no saca PA2, PA3, PA13, PA14, PA15, PB3, PB4,
 * PC14 ni PC15 (UART del ST-LINK, depurador y cristal LSE): ninguno se usa como cable.
 *   TIM4        tic de 20 ms para la FSM (sin pin)                main.c
 *
 * PRIORIDADES DE LAS INTERRUPCIONES (numero menor = mas urgente)
 *   0  SysTick                      HAL_GetTick(): los timeouts de la HAL deben correr siempre,
 *                                   tambien dentro de EXTI2 (ver stm32f4xx_hal_conf.h)
 *   1  EXTI2, I2C1, DMA1 Stream0/7  el bus del acelerometro: no se puede perder ninguna muestra
 *   2  USART2, DMA1 Stream5/6       la UART
 *   3  TIM2, TIM4                   LED y tic de la FSM
 *
 * FSM
 * QUE ES UNA MAQUINA DE ESTADOS (FSM)
 * Es una forma de organizar el programa en "estados". Un estado es lo que el programa
 * esta haciendo en un momento: esperar, atender la UART, mover el servo, dibujar...
 * En cada momento el programa esta en UN solo estado, y pasa de uno a otro cuando ocurre
 * un "evento" (algo que paso: llego una letra, pasaron 20 ms, termino la captura...).
 * Es como una persona en una recepcion: espera sentada (IDLE), suena el telefono
 * (evento), contesta (estado), cuelga y vuelve a sentarse a esperar.
 *
 * COMO FUNCIONA LA MIA
 * Mismo patron del Taller Servo Maquina de Estados:
 *   1. Las interrupciones no hacen el trabajo: solo levantan banderas ("paso esto").
 *      Asi las interrupciones son cortas y nunca se quedan esperando.
 *   2. get_next_event() revisa las banderas y escoge UN evento.
 *   3. El switch del while(1) mira en que estado estoy y hace lo que toca.
 * STATE_IDLE es el centro: es el unico estado que lee eventos. Cada evento lo lleva a un
 * estado que hace UNA tarea corta y vuelve a IDLE. Asi el while(1) nunca se bloquea:
 * ninguna tarea se queda esperando, y todas se van turnando muy rapido.
 *
 *   Estado actual      Evento          Estado siguiente     Accion
 *   -----------------  --------------  -------------------  -------------------------------
 *   STATE_IDLE         EV_UART_RX      STATE_UART_RX        uart_process_rx(): eco y comando
 *   STATE_IDLE         EV_ACC_DONE     STATE_ACC_DONE       avisa que hay 512 datos
 *   STATE_IDLE         EV_SERVO_TICK   STATE_SERVO_SWEEP    servo_sweep_step()
 *   STATE_IDLE         EV_ACC_DUMP     STATE_ACC_DUMP       manda otro pedazo de "acel mostrar"
 *   STATE_IDLE         EV_OLED_TICK    STATE_OLED           display_update() (200 o 40 ms)
 *   (todos los demas)  -               STATE_IDLE
 *   estado invalido    -               STATE_ERROR -> STATE_IDLE
 *
 * Lo que NO pasa por la FSM, a proposito (porque no puede esperar su turno):
 *   - El LED de estado: lo cambia la interrupcion del TIM2. Asi es independiente, como
 *     pide el examen, y sigue parpadeando aunque el while(1) este ocupado.
 *   - Las muestras de 1 kHz del MPU-6050: las guarda el callback del DMA. Si pasaran por
 *     el while(1), se perderian mientras se manda la pantalla o los 512 datos.
 */

/* LIBRERIAS
 * Incluyo el .h de cada modulo para poder llamar sus funciones desde main.c.
 * El .h solo trae los nombres de las funciones; el codigo esta en su .c. */
#include <stdbool.h>          /* el tipo bool y los valores true y false */
#include "stm32f4xx_hal.h"    /* la HAL de ST: HAL_Init(), los timers y el NVIC */
#include "system.h"           /* SystemClock_Config(), Error_Handler() y el reloj de los timers */
#include "heartbeat.h"        /* heartbeat_init(): el LED de estado */
#include "mco.h"              /* mco_init() y mco_lse_ok(): el pin MCO1 */
#include "uart.h"             /* uart_init(), uart_send_text(), uart_flush()...: la USART2 con DMA */
#include "i2c_bus.h"          /* i2c_bus_init() e i2c_bus_service(): los dos buses I2C */
#include "rtc.h"              /* rtc_init() y rtc_is_ok(): el DS1307 */
#include "servo.h"            /* servo_init() y el barrido del servo */
#include "mpu6050.h"          /* mpu_init() y la captura del acelerometro */
#include "oled.h"             /* oled_init() y oled_is_ok(): la pantalla */
#include "display.h"          /* display_update(): lo que se dibuja en la pantalla */
#include "commands.h"         /* el aviso de captura lista y el envio de "acel mostrar" */

/* CONSTANTES
 * El TIM4 da un "tic" cada 20 ms. Con ese tic se mide el tiempo de la FSM: el barrido del
 * servo da un paso por tic, y la pantalla se redibuja cada cierta cantidad de tics.
 *
 * POR QUE EL TIM4 Y POR QUE 20 ms
 * El TIM2 ya es del LED y el TIM3 del servo, asi que el tic de la FSM usa otro timer
 * para no mezclarlos. Tres pines del TIM4 (PB7, PB8 y PB9) estan ocupados por el I2C, pero
 * eso no importa: aqui no saco ninguna senal por un pin, solo uso su interrupcion.
 * Escogi 20 ms porque es el mismo periodo del servo (50 Hz): el barrido no puede cambiar
 * el pulso mas rapido de lo que el servo lo recibe, asi que avanzo un pulso por tic.
 * Ademas 20 ms divide justo los tiempos de la pantalla: 200 ms = 10 tics y 40 ms = 2 tics. */
#define TICK_MS          20U     /* cada cuanto avisa el TIM4, en ms. Tambien es el paso del barrido del servo */

/* ESTADOS DE LA FSM
 * El enum le pone nombre a cada numero: STATE_IDLE vale 0, STATE_UART_RX vale 1, y asi.
 * Cada estado es UNA tarea del programa (el QUE hago). */
typedef enum {
    STATE_IDLE,          /* 0: reposo, espero un evento */
    STATE_UART_RX,       /* 1: llegaron letras por la UART: eco y, con Enter, el comando */
    STATE_ACC_DONE,      /* 2: se llenaron los 512 datos del acelerometro */
    STATE_ACC_DUMP,      /* 3: mando otro pedazo de los datos de "acel mostrar" */
    STATE_SERVO_SWEEP,   /* 4: un paso del barrido del servo */
    STATE_OLED,          /* 5: redibujo la pantalla */
    STATE_ERROR,         /* 6: estado invalido, me recupero volviendo a IDLE */
    NUM_STATES           /* 7: no es un estado, es cuantos estados hay. Lo uso para detectar un estado danado */
} State_t;

/* EVENTOS DE LA FSM
 * Un evento es el aviso de que algo paso. get_next_event() escoge uno y STATE_IDLE
 * decide a que estado ir con el (el CUANDO). */
typedef enum {
    EV_NONE,             /* no paso nada: me quedo en IDLE */
    EV_UART_RX,          /* llegaron letras por la UART */
    EV_ACC_DONE,         /* el MPU termino de llenar los 512 datos */
    EV_SERVO_TICK,       /* pasaron 20 ms y el barrido esta prendido */
    EV_ACC_DUMP,         /* faltan datos de "acel mostrar" y hay espacio en la UART */
    EV_OLED_TICK         /* ya toca redibujar la pantalla */
} Event_t;

/* VARIABLES
 * Son static: solo se pueden usar dentro de main.c. */
static State_t current_state = STATE_IDLE;   /* el estado en que esta la FSM. Arranca en reposo */
static uint8_t state_entry_flag = 1U;        /* 1 = acabo de entrar a un estado: su accion corre una sola vez */

static TIM_HandleTypeDef htim_tick;          /* handle del TIM4: aqui la HAL guarda su configuracion */
/* Estas dos banderas las escribe la interrupcion del TIM4 y las lee el while(1). Las puse
   volatile para que el compilador siempre las lea de memoria y no use una copia vieja */
static volatile uint8_t servo_tick_flag = 0U;   /* 1 = pasaron 20 ms: puede tocar un paso del barrido */
static volatile uint8_t oled_tick_flag = 0U;    /* 1 = toca redibujar la pantalla */

/* PROTOTIPOS
 * Le aviso al compilador que estas funciones existen. Estan escritas mas abajo, despues
 * de main(), y son static porque solo las uso en este archivo. */
static Event_t get_next_event(void);   /* convierte las banderas en un evento */
static void tick_init(void);           /* configura el TIM4 de 20 ms */
static void print_banner(void);        /* manda el saludo inicial por la UART */

/*
 * main(): aqui empieza el programa cuando se prende o se reinicia la placa.
 * Tiene dos partes:
 *   1. ARRANQUE: llamo a la funcion _init() de cada modulo, una sola vez, en orden.
 *      Cada una deja lista su parte del hardware.
 *   2. CICLO INFINITO: entro al while(1), que se repite para siempre. En cada vuelta
 *      atiendo dos cosas del hardware (UART e I2C) y corro la maquina de estados.
 * En un micro, main() nunca termina: no hay a donde volver. Por eso el while(1).
 */
int main(void)
{
    Event_t current_event = EV_NONE;   /* aqui guardo el evento que me devuelve get_next_event() */

    /* 1. ARRANQUE
     * El orden importa: primero el reloj, porque los demas modulos calculan sus tiempos
     * con los 100 MHz; y de ultimo el TIM4, para que los avisos lleguen cuando todo
     * ya esta listo. */
    HAL_Init();                  /* prendo la HAL: arranca el SysTick de 1 ms (HAL_GetTick) */
    SystemClock_Config();        /* subo el reloj a 100 MHz con el PLL (system.c). Va antes que todo lo que calcula tiempos */
    heartbeat_init(250U);        /* el LED cambia cada 250 ms con el TIM2. Va de primero: si parpadea, el programa arranco */
    mco_init();                  /* MCO1 en PA8 activo desde el arranque: PLL / 5 = 20 MHz. Si no hay cristal LSE
                                    tarda ~5 s en darse cuenta */
    uart_init();                 /* USART2 a 115200 con DMA (uart.c) */
    i2c_bus_init();              /* I2C1 (MPU + OLED) e I2C2 (DS1307) */
    rtc_init();                  /* DS1307: si el reloj estaba detenido, lo pongo a contar */
    servo_init();                /* PWM de 50 Hz en PB1 y el servo al centro (90 grados) */
    (void)mpu_init();            /* configuro el MPU-6050. El (void) dice que ignoro a proposito si fallo: si un
                                    modulo no responde, el resto sigue funcionando */
    (void)oled_init();           /* prendo la OLED. Igual que el MPU: si falla, sigo */
    tick_init();                 /* de ultimo el TIM4: desde aqui empiezan los avisos de 20 ms */
    print_banner();              /* mando el saludo con el estado de cada modulo */

    /* 2. CICLO INFINITO
     * Nunca salgo de aqui. En cada vuelta primero atiendo el hardware y despues corro
     * la maquina de estados. Ninguna parte espera ni se bloquea. */
    while (1) {
        /* Atencion del hardware. No son estados porque no deciden nada, solo atienden. */
        uart_flush();            /* si hay texto esperando y el DMA de la UART esta libre, lo mando */
        i2c_bus_service();       /* si una transferencia del I2C1 fallo, destrabo el bus aqui (nunca dentro de
                                    una interrupcion) */

        /* Proteccion (safeguard): si current_state quedo con un valor que no existe, por
           ejemplo por memoria danada, lo mando a STATE_ERROR para que la FSM se recupere */
        if (current_state >= NUM_STATES) {   /* el valor es mayor que el ultimo estado valido? */
            current_state = STATE_ERROR;     /* voy al estado de error */
            state_entry_flag = 1U;           /* y marco que acabo de entrar a un estado */
        }

        /* MAQUINA DE ESTADOS
         * El switch mira en que estado estoy y hace lo de ese estado. Todos los estados,
         * menos IDLE, hacen su tarea UNA vez y vuelven a IDLE. */
        switch (current_state) {

        /* IDLE: reposo. Es el unico estado que pide eventos y decide a donde ir.
           Le pregunto a get_next_event() si paso algo, y segun el evento escojo el
           estado siguiente. Cada vez que cambio de estado pongo state_entry_flag = 1,
           para que el estado nuevo sepa que acaba de entrar y haga su tarea.
           Si no paso nada (EV_NONE), ningun if se cumple y me quedo en IDLE. */
        case STATE_IDLE:
            if (state_entry_flag) {                   /* acabo de entrar a IDLE? */
                state_entry_flag = 0U;                /* bajo la bandera: IDLE no tiene accion de entrada */
            }
            current_event = get_next_event();         /* solo IDLE lee eventos: pregunto si paso algo */
            if (current_event == EV_UART_RX) {        /* llegaron letras por la UART */
                current_state = STATE_UART_RX;        /* voy a procesarlas */
                state_entry_flag = 1U;                /* marco que entro a un estado nuevo */
            } else if (current_event == EV_ACC_DONE) {     /* termino la captura de 512 datos */
                current_state = STATE_ACC_DONE;            /* voy a avisar por la UART */
                state_entry_flag = 1U;
            } else if (current_event == EV_SERVO_TICK) {   /* paso un tic de 20 ms con el barrido prendido */
                current_state = STATE_SERVO_SWEEP;         /* voy a mover el servo un paso */
                state_entry_flag = 1U;
            } else if (current_event == EV_ACC_DUMP) {     /* faltan datos de "acel mostrar" por mandar */
                current_state = STATE_ACC_DUMP;            /* voy a mandar otro pedazo */
                state_entry_flag = 1U;
            } else if (current_event == EV_OLED_TICK) {    /* toca redibujar la pantalla */
                current_state = STATE_OLED;                /* voy a dibujar */
                state_entry_flag = 1U;
            }
            break;                                    /* salgo del switch: sigue otra vuelta del while */

        /* UART_RX: proceso lo que llego por la UART.
           Todos los estados de tarea tienen la misma forma:
             - si acabo de entrar (state_entry_flag = 1), hago la tarea UNA vez;
             - bajo la bandera y vuelvo a IDLE.
           La bandera de entrada asegura que la tarea no se repita por error. */
        case STATE_UART_RX:
            if (state_entry_flag) {                   /* solo la primera vez que entro al estado */
                uart_process_rx();                    /* hago el eco y, si llego Enter, ejecuto el comando */
                state_entry_flag = 0U;                /* ya hice la accion, no la repito */
            }
            current_state = STATE_IDLE;               /* vuelvo a IDLE sin ninguna condicion */
            state_entry_flag = 1U;                    /* y marco que entro a IDLE */
            break;

        /* ACC_DONE: el MPU lleno los 3 arreglos de 512 datos. Aviso en CoolTerm que la
           captura termino, cuanto se demoro y a que frecuencia salio */
        case STATE_ACC_DONE:
            if (state_entry_flag) {
                commands_capture_done();              /* aviso por la UART que termino y cuanto tardo */
                state_entry_flag = 0U;
            }
            current_state = STATE_IDLE;               /* vuelvo a IDLE */
            state_entry_flag = 1U;
            break;

        /* SERVO_SWEEP: un paso del barrido del servo. Solo llego aqui si el barrido esta
           prendido y pasaron 20 ms. Cada paso mueve el servo un poquito (20 us de pulso) */
        case STATE_SERVO_SWEEP:
            if (state_entry_flag) {
                servo_sweep_step();                   /* sumo o resto 20 us al pulso; en un tope cambio de direccion */
                state_entry_flag = 0U;
            }
            current_state = STATE_IDLE;
            state_entry_flag = 1U;
            break;

        /* ACC_DUMP: mando los datos de "acel mostrar" por pedazos. Son ~13 KB y no caben
           de una vez en la UART: mando un pedazo, vuelvo a IDLE y la FSM sigue con lo demas */
        case STATE_ACC_DUMP:
            if (state_entry_flag) {
                commands_dump_step();                 /* mando los renglones que quepan en la UART */
                state_entry_flag = 0U;
            }
            current_state = STATE_IDLE;
            state_entry_flag = 1U;
            break;

        /* OLED: redibujo la pantalla que este escogida (reloj, bolita, servo o acel).
           display_update() dibuja en memoria y le pasa la imagen al DMA; no espera a que salga */
        case STATE_OLED:
            if (state_entry_flag) {
                display_update();                     /* dibujo en memoria y arranco el DMA del I2C1 para mandarla */
                state_entry_flag = 0U;
            }
            current_state = STATE_IDLE;
            state_entry_flag = 1U;
            break;

        /* ERROR y default: si el estado no es ninguno de los de arriba, me recupero
           volviendo a IDLE. Asi la FSM nunca se queda perdida */
        case STATE_ERROR:
        default:
            current_state = STATE_IDLE;               /* recuperacion segura */
            state_entry_flag = 1U;
            break;
        }
    }
}

/*
 * get_next_event(): reviso las banderas y devuelvo UN solo evento.
 * Puede pasar que haya varias cosas pendientes al mismo tiempo (por ejemplo, llegaron
 * letras y tambien toca redibujar). Como la FSM atiende una cosa a la vez, aqui escojo
 * cual va primero.
 * El orden de los if es la prioridad: lo que reviso primero gana. Primero lo que escribe
 * la persona (UART), despues la captura lista, el servo, los datos y por ultimo la
 * pantalla, que es lo menos urgente. Lo que no se escoja no se pierde: su bandera sigue
 * arriba y se atiende en la siguiente vuelta (que llega en microsegundos).
 * Si no paso nada, devuelvo EV_NONE.
 * Para "acel mostrar" pido que quepan al menos 64 letras en la UART: si no, no vale la
 * pena entrar, porque no alcanzaria a mandar ni un renglon. */
static Event_t get_next_event(void)
{
    if (uart_rx_pending()) {                  /* hay letras de la UART esperando? */
        return EV_UART_RX;
    }
    if (mpu_capture_take_done()) {            /* termino la captura? (al leerla se baja sola: se atiende una vez) */
        return EV_ACC_DONE;
    }
    if (servo_tick_flag == 1U) {              /* paso un tic de 20 ms? */
        servo_tick_flag = 0U;                 /* bajo la bandera: ya la atendi */
        if (servo_sweep_is_on()) {            /* solo hay paso de barrido si el barrido esta prendido */
            return EV_SERVO_TICK;
        }
    }
    if (commands_dump_pending() && (uart_tx_free() >= 64U)) {   /* faltan datos de "acel mostrar" y caben
                                                                   al menos 64 letras en la UART? */
        return EV_ACC_DUMP;
    }
    if (oled_tick_flag == 1U) {               /* toca redibujar la pantalla? */
        oled_tick_flag = 0U;                  /* bajo la bandera */
        return EV_OLED_TICK;
    }
    return EV_NONE;                           /* no paso nada */
}

/*
 * tick_init(): configuro el TIM4 para que interrumpa cada 20 ms. Es el "reloj" de la FSM:
 * con el se cuenta cuando toca un paso del servo y cuando toca redibujar la pantalla.
 * Funciona igual que el TIM2 del LED, con otros numeros. Al TIM4 le llegan 100 MHz:
 *   PSC = 100 MHz / 10 kHz - 1 = 9999  -> el contador sube cada 0,1 ms
 *   ARR = 20 ms x 10 - 1 = 199         -> cuenta de 0 a 199 (200 pasos = 20 ms) y vuelve a 0
 * Se resta 1 porque el contador empieza en 0.
 * Cada vez que vuelve a 0 se levanta la bandera UIF y entra TIM4_IRQHandler().
 * Lo arranco de ultimo en main() para que no lleguen avisos antes de que todo este listo.
 */
static void tick_init(void)
{
    __HAL_RCC_TIM4_CLK_ENABLE();                                           /* le doy reloj al TIM4: sin esto no funciona */
    htim_tick.Instance               = TIM4;                               /* este handle es del TIM4 */
    htim_tick.Init.Prescaler         = (system_apb1_timer_clock_hz() / 10000U) - 1U;   /* PSC = 9999: cuenta cada 0,1 ms */
    htim_tick.Init.CounterMode       = TIM_COUNTERMODE_UP;                 /* cuenta hacia arriba: 0, 1, 2... */
    htim_tick.Init.Period            = (TICK_MS * 10U) - 1U;               /* ARR = 199: vuelve a 0 cada 20 ms */
    htim_tick.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;             /* no divido mas el reloj */
    htim_tick.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;      /* ARPE: un ARR nuevo entra en el siguiente periodo */
    if (HAL_TIM_Base_Init(&htim_tick) != HAL_OK) {                         /* escribo la configuracion en los registros */
        Error_Handler();                                                   /* si falla, el programa se detiene en Error_Handler() */
    }
    HAL_NVIC_SetPriority(TIM4_IRQn, 3, 0);                 /* prioridad 3: la menos urgente, igual que el LED */
    HAL_NVIC_EnableIRQ(TIM4_IRQn);                         /* habilito la interrupcion del TIM4 en el NVIC */
    if (HAL_TIM_Base_Start_IT(&htim_tick) != HAL_OK) {     /* arranco el timer con la interrupcion de update */
        Error_Handler();
    }
}

/*
 * TIM4_IRQHandler(): la interrupcion del TIM4, cada 20 ms. La llama el micro solo.
 * Solo levanto banderas y salgo rapido; el trabajo lo hace la FSM en el while(1).
 * Asi la interrupcion dura casi nada y no atrasa a las demas.
 *   - servo_tick_flag: la levanto en cada tic (cada 20 ms), para el barrido del servo.
 *   - oled_tick_flag: la pantalla no se redibuja en cada tic. Cuento tics con oled_count
 *     y levanto su bandera cada display_frame_ticks() tics (10 tics = 200 ms en el reloj,
 *     el servo y el acel; 2 tics = 40 ms en la bolita).
 * oled_count es static para que recuerde su valor de una interrupcion a la siguiente;
 * si no lo fuera, volveria a 0 cada vez y nunca llegaria a 10.
 */
void TIM4_IRQHandler(void)
{
    static uint8_t oled_count = 0U;    /* static: guarda su valor de una interrupcion a la siguiente */

    if (__HAL_TIM_GET_FLAG(&htim_tick, TIM_FLAG_UPDATE) != RESET) {   /* la interrupcion fue por update (el
                                                                          contador volvio a 0)? */
        __HAL_TIM_CLEAR_FLAG(&htim_tick, TIM_FLAG_UPDATE);   /* bajo UIF; si no, la interrupcion entraria sin parar.
                                                                Escribe SR = ~UIF: no toca las demas banderas
                                                                (no es un "leer-modificar-escribir") */
        servo_tick_flag = 1U;                                /* aviso: pasaron 20 ms */
        oled_count++;                                        /* cuento un tic mas para la pantalla */
        if (oled_count >= display_frame_ticks()) {           /* ya pasaron los tics de la pantalla actual? */
            oled_count = 0U;                                 /* empiezo a contar otra vez */
            oled_tick_flag = 1U;                             /* aviso: toca redibujar */
        }
    }
}

/*
 * print_banner(): el saludo al arrancar. Muestra el estado de cada parte para ver de
 * una vez si algo no conecto, y si algo fallo dice que pines revisar.
 * Cada linea usa el operador ? : , que es un "si... si no..." corto:
 *   condicion ? texto_si_es_verdad : texto_si_es_falso
 * Por ejemplo: rtc_is_ok() ? "DS1307: ok" : "DS1307: NO responde".
 * El texto no sale de inmediato: queda en la fila de la UART y lo manda uart_flush() en
 * la primera vuelta del while(1).
 */
static void print_banner(void)
{
    uart_send_text("\r\n=== Parcial Taller V - NUCLEO-F411RE a 100 MHz ===\r\n");                /* titulo */
    uart_send_text(mco_lse_ok() ? "LSE: cristal ok\r\n" : "LSE: el cristal NO arranco\r\n");    /* arranco el cristal de 32 kHz? */
    uart_send_text(rtc_is_ok() ? "DS1307: ok\r\n" : "DS1307: NO responde (PB10/PB9, 5 V, pila)\r\n");   /* contesto el RTC? */
    uart_send_text(mpu_is_ok() ? "MPU-6050: ok\r\n" : "MPU-6050: NO responde (PB8/PB7/PC2)\r\n");      /* contesto el MPU? */
    uart_send_text(oled_is_ok() ? "OLED: ok\r\n" : "OLED: NO responde (PB8/PB7)\r\n");                  /* contesto la OLED? */
    uart_send_text("Escriba help para ver los comandos\r\n> ");                                         /* y el prompt "> " */
}
