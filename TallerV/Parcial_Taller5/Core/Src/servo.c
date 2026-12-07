/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * servo.c: el servo MG995 con PWM del TIM3, canal 4, en PB1 (punto 7).
 * Es el mismo TIM3 del PWM de la Tarea 3; cambian el canal, el periodo y el ancho del pulso.
 * PB1 (TIM3_CH4, AF2 en la Table 9 del datasheet) queda al final de la tira de arriba de
 * la protoboard, lejos de los cables I2C: el servo es lo unico que llega con jumpers.
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * Mueve el servo. Desde CoolTerm le puedo decir a que angulo ir ("servo angulo 90"),
 * que ancho de pulso usar ("servo pulso 1500") o que vaya y venga solo ("servo barrido si").
 *
 * COMO SE MUEVE UN SERVO
 * El servo no entiende numeros: entiende pulsos. Hay que mandarle un pulso cada 20 ms
 * (50 veces por segundo, 50 Hz). Lo que le dice a que angulo ir es cuanto tiempo dura
 * ese pulso en alto (el "ancho del pulso"):
 *
 *     500 us ->   0 grados     1500 us -> 90 grados (centro)     2500 us -> 180 grados
 *
 *   para pasar de pulso a angulo:  angulo = (pulso - 500) x 180 / 2000
 *   para pasar de angulo a pulso:  pulso  = 500 + angulo x 2000 / 180
 *
 * POR QUE LA FRECUENCIA ES FIJA Y EL ANCHO DE PULSO NO
 * La hoja tecnica del MG995 recomienda trabajar a 50 Hz (un pulso cada 20 ms). Si se
 * cambia la frecuencia el servo funciona mal (lo probamos: a 100 Hz no se movia bien).
 * Por eso la frecuencia queda fija en 50 Hz y NO hay comando para cambiarla.
 * Lo que si se cambia desde CoolTerm es el ancho del pulso, porque eso es lo que mueve
 * el servo: con "servo pulso 500" a "servo pulso 2500" o con "servo angulo 0" a "180".
 *
 * POR QUE EL TIM3
 * El servo necesita una senal PWM por un pin, asi que necesito un timer que tenga un
 * canal en el pin escogido. En PB1 el canal PWM es TIM3_CH4 (AF2, Table 9 del
 * datasheet). El TIM2 ya es del LED y el TIM4 del tic de la maquina de estados, asi que
 * cada uno tiene su propio timer y no se estorban.
 *
 * COMO HAGO LOS PULSOS CON EL TIM3 (PWM)
 * PWM quiere decir que el timer prende y apaga el pin solo, siempre al mismo ritmo, y
 * yo solo le digo cuanto tiempo de cada periodo debe estar prendido.
 * Al TIM3 le llegan 100 MHz. Lo ajusto asi:
 *   PSC  = 100 MHz / 1 MHz - 1 = 99    -> el timer suma 1 cada 1 us (microsegundo)
 *   ARR  = 1 000 000 / 50 - 1 = 19 999 -> cuenta de 0 a 19 999: 20 000 us = 20 ms (50 Hz)
 *   CCR4 = ancho del pulso en us       -> de 500 a 2500
 * Como cada cuenta vale 1 us, el numero que pongo en CCR4 es directamente el ancho
 * del pulso en microsegundos. Por ejemplo, CCR4 = 1500 da un pulso de 1500 us (90 grados).
 * En "modo PWM 1" el pin esta en alto mientras la cuenta va por debajo de CCR4 y en bajo
 * el resto del periodo.
 *
 * EL CAMBIO DE PULSO ESPERA AL SIGUIENTE PERIODO
 * HAL_TIM_PWM_ConfigChannel() activa la "precarga" del CCR4 (bit OC4PE). Eso quiere decir
 * que cuando escribo un pulso nuevo, el timer no lo usa de inmediato: espera a que
 * termine el periodo de 20 ms que va. Asi el servo nunca recibe un pulso cortado a la
 * mitad, que lo haria temblar.
 *
 * CONEXION: senal (naranja) -> resistencia de 330 ohm -> PB1 (tira de arriba, pin 24), rojo -> +5 V de una fuente externa, cafe -> GND de
 * la fuente y GND de la Nucleo (tierra comun). El MG995 pide mas de 1 A al arrancar.
 * La Nucleo no puede dar tanta corriente, por eso el servo tiene su propia fuente.
 * Las tierras se unen para que el micro y el servo midan los voltios desde el mismo cero.
 *
 * QUIEN LLAMA A QUIEN
 * servo_init()                              <- main(), al arrancar
 * servo_set_angle() / servo_set_pulse_us()  <- los comandos "servo angulo" y "servo pulso"
 * servo_sweep_enable()                      <- el comando "servo barrido si|no"
 * servo_sweep_step()                        <- STATE_SERVO_SWEEP (main.c), cada 20 ms
 */

/* LIBRERIAS */
#include "stm32f4xx_hal.h"             /* la HAL: funciones para pines y timers */
#include "servo.h"                     /* mis propios prototipos y constantes (500, 1500, 2500 us y 50 Hz) */
#include "system.h"                    /* Error_Handler() y system_apb1_timer_clock_hz() */

/* CONSTANTES */
#define SERVO_TICK_HZ     1000000U     /* quiero que el timer sume 1 cada 1 us (un millon de veces por segundo) */
#define SERVO_SWEEP_STEP_US    20U     /* cuanto avanza el barrido en cada paso: 20 us cada 20 ms -> de 0 a 180 en 2 s */

/* VARIABLES
 * Guardo como esta el servo ahora mismo. Son static: solo las toca este archivo. */
static TIM_HandleTypeDef htim_servo;               /* aqui la HAL guarda la configuracion del TIM3 */
static uint32_t servo_pulse_us = SERVO_CENTER_US;  /* el pulso que tiene el servo ahora. Arranca en el centro (1500 us) */
static bool     servo_sweep_on = false;            /* true = el barrido esta prendido */
static int32_t  servo_sweep_dir = 1;   /* hacia donde va el barrido: +1 sube hacia 2500, -1 baja hacia 500 */

/* PROTOTIPOS */
static void servo_write(uint32_t pulse_us);        /* escribe el pulso en el timer (esta al final del archivo) */

/* 1. ARRANQUE
 * QUE HACE: deja el TIM3 sacando pulsos de 1500 us cada 20 ms por PB1. Al terminar,
 *   el servo se va al centro (90 grados).
 * CUANDO SE LLAMA: una vez, desde main(), despues de poner el reloj a 100 MHz
 *   (las cuentas del timer usan esos 100 MHz).
 * LOS PASOS:
 *   1. Le doy reloj al puerto B y al TIM3 (sin reloj no funcionan).
 *   2. Conecto PB1 al timer, para que sea el timer el que mueve el pin y no el programa.
 *   3. Configuro la base del timer: que sume cada 1 us y que reinicie cada 20 ms.
 *   4. Configuro el canal 4 en modo PWM con el pulso del centro (1500 us).
 *   5. Pongo a andar el PWM. Desde ahi el timer saca los pulsos solo, sin usar el CPU.
 */
void servo_init(void)
{
    GPIO_InitTypeDef gpio = {0};          /* aqui lleno como quiero el pin, empezando en ceros */
    TIM_OC_InitTypeDef channel = {0};     /* aqui lleno como quiero el canal PWM, empezando en ceros */

    /* 1. Reloj para el puerto B y el TIM3 */
    __HAL_RCC_GPIOB_CLK_ENABLE();         /* prendo el reloj del puerto B (donde esta PB1) */
    __HAL_RCC_TIM3_CLK_ENABLE();          /* prendo el reloj del TIM3 */

    /* 2. PB1 en la funcion alterna AF2 = TIM3_CH4: el pin lo maneja el timer */
    gpio.Pin       = GPIO_PIN_1;              /* el pin 1 del puerto B */
    gpio.Mode      = GPIO_MODE_AF_PP;         /* funcion alterna push-pull: el pin lo mueve el timer, no el programa */
    gpio.Pull      = GPIO_NOPULL;             /* sin resistencias internas */
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;     /* 50 Hz es muy lento: no necesita velocidad */
    gpio.Alternate = GPIO_AF2_TIM3;           /* en este pin, la funcion alterna 2 es el TIM3 */
    HAL_GPIO_Init(GPIOB, &gpio);              /* la HAL escribe esta configuracion en el puerto B */

    /* 3. Base del timer: suma cada 1 us, reinicia cada 20 ms (50 Hz) */
    htim_servo.Instance               = TIM3;                                                  /* este handle es del TIM3 */
    htim_servo.Init.Prescaler         = (system_apb1_timer_clock_hz() / SERVO_TICK_HZ) - 1U;  /* 100 000 000 / 1 000 000 - 1 = 99 */
    htim_servo.Init.CounterMode       = TIM_COUNTERMODE_UP;                                    /* cuenta hacia arriba: 0, 1, 2, ... */
    htim_servo.Init.Period            = (SERVO_TICK_HZ / SERVO_PWM_HZ) - 1U;                  /* ARR = 1 000 000 / 50 - 1 = 19 999 */
    htim_servo.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;                                /* sin division extra */
    htim_servo.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;    /* si cambiara el ARR, esperaria a que termine el periodo */
    if (HAL_TIM_PWM_Init(&htim_servo) != HAL_OK) {    /* la HAL escribe la base del timer, en modo PWM */
        Error_Handler();                              /* si falla, me detengo */
    }

    /* 4. Canal 4 en PWM modo 1, arrancando en el centro (1500 us) */
    channel.OCMode     = TIM_OCMODE_PWM1;      /* PWM 1: el pin esta en alto mientras la cuenta va por debajo de CCR4 */
    channel.Pulse      = SERVO_CENTER_US;      /* CCR4 = 1500: pulso de 1500 us, 90 grados */
    channel.OCPolarity = TIM_OCPOLARITY_HIGH;  /* el pulso es en alto (3.3 V), que es lo que espera el servo */
    channel.OCFastMode = TIM_OCFAST_DISABLE;   /* modo rapido apagado (no lo necesito) */
    if (HAL_TIM_PWM_ConfigChannel(&htim_servo, &channel, TIM_CHANNEL_4) != HAL_OK) {   /* la HAL escribe el canal 4 */
        Error_Handler();                       /* si falla, me detengo */
    }

    /* 5. Arranco el PWM: desde aqui PB1 saca la senal sola */
    if (HAL_TIM_PWM_Start(&htim_servo, TIM_CHANNEL_4) != HAL_OK) {   /* pongo a andar el timer con la salida del canal 4 */
        Error_Handler();                       /* si no arranca, me detengo */
    }
    servo_pulse_us = SERVO_CENTER_US;          /* anoto que quedo en el centro */
}

/* 2. MOVER EL SERVO
 * Las dos formas de mover el servo desde CoolTerm. Las dos:
 *   - revisan primero que el numero este en el rango permitido; si no, devuelven false
 *     y commands.c me muestra como se usa el comando
 *   - apagan el barrido, porque si yo muevo el servo a mano no quiero que el barrido
 *     me lo cambie en el siguiente paso
 *   - al final llaman a servo_write(), que es la que de verdad cambia el pulso
 */

/* "servo angulo N": recibo grados (0 a 180), los convierto a pulso y lo escribo.
 * Ejemplo: 90 grados -> 500 + 90 x 2000 / 180 = 500 + 1000 = 1500 us. */
bool servo_set_angle(uint32_t degrees)
{
    if (degrees > 180U) {                  /* el servo solo llega hasta 180 grados */
        return false;                      /* no hago nada y aviso que el numero no sirve */
    }
    servo_sweep_on = false;                /* si muevo a mano, apago el barrido */
    servo_write(SERVO_MIN_US + (degrees * (SERVO_MAX_US - SERVO_MIN_US)) / 180U);   /* pulso = 500 + grados x 2000 / 180 */
    return true;                           /* aviso que si se movio */
}

/* "servo pulso N": recibo el ancho del pulso en microsegundos (500 a 2500) y lo escribo
 * tal cual. Este es el comando para cambiar el ancho de pulso desde CoolTerm. Sirve
 * para calibrar: puedo probar de a poquitos y ver donde queda el servo exactamente. */
bool servo_set_pulse_us(uint32_t pulse_us)
{
    if ((pulse_us < SERVO_MIN_US) || (pulse_us > SERVO_MAX_US)) {   /* solo acepto de 500 a 2500 us */
        return false;                      /* fuera de rango: no hago nada y aviso */
    }
    servo_sweep_on = false;                /* si muevo a mano, apago el barrido */
    servo_write(pulse_us);                 /* escribo el pulso tal cual */
    return true;                           /* aviso que si se movio */
}

/* 3. EL BARRIDO
 * El barrido hace que el servo vaya solo de 0 a 180 grados y de vuelta, sin parar.
 * Esta dividido en dos partes:
 *   - servo_sweep_enable() solo anota si el barrido esta prendido o apagado
 *   - servo_sweep_step() da un pasito; main.c la llama cada 20 ms
 * Asi el servo se mueve de a poquitos y el programa nunca se queda esperando. */

/* "servo barrido si|no": solo anoto la orden; el movimiento lo hace servo_sweep_step() */
void servo_sweep_enable(bool on)
{
    servo_sweep_on = on;                   /* true = prendido, false = apagado */
}

/* Dice si el barrido esta prendido (lo usan main.c, el comando "servo" y la pantalla servo) */
bool servo_sweep_is_on(void)
{
    return servo_sweep_on;                 /* devuelvo lo que tengo anotado */
}

/* Un paso del barrido. La llama STATE_SERVO_SWEEP (main.c) cada 20 ms.
 * COMO FUNCIONA:
 *   - Le sumo 20 us al pulso actual (si voy subiendo) o le resto 20 us (si voy bajando).
 *   - Si me paso de 2500 us, me quedo en 2500 y doy la vuelta: ahora bajo.
 *   - Si bajo de 500 us, me quedo en 500 y doy la vuelta: ahora subo.
 * De 500 a 2500 hay 2000 us. En pasos de 20 us son 100 pasos, y 100 pasos de 20 ms
 * son 2 segundos: el servo tarda 2 s en ir de 0 a 180 grados.
 * Uso "next" con signo (int32_t) porque al restar podria quedar negativo por un momento,
 * y un numero sin signo no puede guardar negativos. */
void servo_sweep_step(void)
{
    int32_t next;                          /* el pulso siguiente. Con signo, porque puede bajar */

    if (!servo_sweep_on) {                 /* si el barrido esta apagado, no hago nada */
        return;
    }
    next = (int32_t)servo_pulse_us + (servo_sweep_dir * (int32_t)SERVO_SWEEP_STEP_US);   /* pulso actual +20 o -20 us */
    if (next >= (int32_t)SERVO_MAX_US) {   /* llegue o me pase de 2500 */
        next = (int32_t)SERVO_MAX_US;      /* me quedo en el tope de arriba */
        servo_sweep_dir = -1;                /* llego arriba: ahora baja */
    } else if (next <= (int32_t)SERVO_MIN_US) {   /* llegue o baje de 500 */
        next = (int32_t)SERVO_MIN_US;      /* me quedo en el tope de abajo */
        servo_sweep_dir = 1;                 /* llego abajo: ahora sube */
    }
    servo_write((uint32_t)next);           /* escribo el pulso nuevo */
}

/* 4. CONSULTAS
 * No cambian nada: solo devuelven como esta el servo. Las usan el comando "servo"
 * y la pantalla servo del OLED para mostrar el angulo y el pulso. */

uint32_t servo_get_pulse_us(void)
{
    return servo_pulse_us;                 /* el pulso actual en us */
}

/* Convierto el pulso a grados con la formula de arriba. Ejemplo: 1500 us -> 90 grados */
uint32_t servo_get_angle(void)
{
    return ((servo_pulse_us - SERVO_MIN_US) * 180U) / (SERVO_MAX_US - SERVO_MIN_US);   /* angulo = (pulso - 500) x 180 / 2000 */
}

/* 5. FUNCIONES INTERNAS */

/* Cambia el ancho del pulso: escribo el valor en CCR4.
 * Esta es la unica funcion que toca el timer despues del arranque; todas las demas
 * pasan por aqui. Hace dos cosas:
 *   1. Anoto el pulso nuevo, para saber siempre donde esta el servo.
 *   2. Lo escribo en CCR4. El timer lo empieza a usar cuando termina el periodo de
 *      20 ms que va (por la precarga), y de ahi en adelante saca ese pulso solo. */
static void servo_write(uint32_t pulse_us)
{
    servo_pulse_us = pulse_us;                                    /* lo anoto */
    __HAL_TIM_SET_COMPARE(&htim_servo, TIM_CHANNEL_4, pulse_us);  /* CCR4 = pulso: el timer hace el resto solo */
}
