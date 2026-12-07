/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * mco.c: el pin MCO1 (PA8, D7) saca una de las senales de reloj del micro para poder
 * medirla con el osciloscopio (punto 2a y 2b).
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * Los relojes del micro estan por dentro y no se pueden ver. El MCO1 ("Microcontroller
 * Clock Output") es una salida especial que copia uno de esos relojes en el pin PA8.
 * Asi lo puedo medir con el osciloscopio y comprobar que de verdad tiene la frecuencia
 * que dije. Desde la terminal (CoolTerm) puedo escoger:
 *   - que reloj sale: HSI (16 MHz), LSE (32.768 kHz) o PLL (100 MHz)
 *   - entre cuanto se divide antes de salir: 1, 2, 3, 4 o 5
 *
 * DONDE SE CONFIGURA EN EL MICRO
 * En el registro RCC_CFGR hay dos grupos de bits para esto:
 *   MCO1    (bits 22:21): que senal sale.        00 = HSI, 01 = LSE, 10 = HSE, 11 = PLL
 *   MCO1PRE (bits 26:24): entre cuanto se divide. 0xx = /1, 100 = /2, 101 = /3, 110 = /4, 111 = /5
 * Yo no escribo esos bits a mano: la funcion HAL_RCC_MCOConfig() de la HAL lo hace por
 * mi. Ademas pone PA8 en su "funcion alterna" (AF0), que quiere decir que el pin deja de
 * ser un pin normal y pasa a estar conectado al MCO.
 *
 * CUIDADO CON EL PLL
 * 100 MHz es demasiado rapido para un pin: la senal sale deformada, redondeada, y el
 * osciloscopio no la muestra bien. Por eso la divido: con /5 sale a 20 MHz y con /4 a
 * 25 MHz, que si se ven bien. Por eso el programa arranca con PLL / 5.
 *
 * EL LSE (el cristal de 32.768 kHz)
 * La Nucleo trae un cristal pequeno de 32.768 kHz (X2, en los pines PC14 y PC15). El RTC
 * de este parcial es el DS1307 externo y no usa ese cristal, pero el examen pide ver el
 * LSE en el MCO1, asi que lo prendo aqui.
 * El interruptor que lo prende (bit LSEON) esta en una zona protegida del micro, la zona
 * de "backup". Esa zona viene bloqueada para que nadie la cambie por error. Antes de
 * prender el LSE tengo que desbloquearla con HAL_PWR_EnableBkUpAccess().
 * Si el cristal no arranca en 5 segundos, la HAL se rinde y lo anoto; el comando
 * "mco fuente lse" avisa entonces que no hay senal.
 *
 * UN AVISO DEL MANUAL
 * El manual (RM0383, registro RCC_CFGR) dice que cambiar el MCO con el micro andando
 * "puede generar glitches", o sea uno o dos pulsos raros en el pin justo en el cambio.
 * Recomienda cambiarlo solo al arrancar. Pero el examen pide cambiarlo con comandos, asi
 * que lo acepto: lo unico que pasa es que el primer pulso despues del cambio puede salir
 * feo en PA8. El reloj del micro no se afecta, solo la copia que sale por el pin.
 *
 * QUIEN LLAMA A QUIEN
 * mco_init()                       <- main(), al arrancar
 * mco_set_source() / mco_set_div() <- los comandos "mco fuente" y "mco div" (commands.c)
 */

/* LIBRERIAS */
#include "stm32f4xx_hal.h"   /* la HAL: HAL_RCC_MCOConfig(), HAL_RCC_OscConfig(), HSI_VALUE... */
#include "mco.h"             /* mis propios prototipos y el tipo mco_src_t */

/* VARIABLES
 * Aqui guardo como esta el MCO ahora mismo, para poder mostrarlo con "estado" y para
 * poder cambiar solo una cosa (la senal o el divisor) sin perder la otra.
 * Son static: solo las puede tocar este archivo. */
static mco_src_t mco_src = MCO_SRC_PLL;   /* la senal que sale por PA8. Arranca con el PLL */
static uint32_t  mco_div = 5U;            /* el divisor. Arranca en 5: 100 MHz / 5 = 20 MHz */
static bool      lse_ok = false;          /* true si el cristal LSE arranco bien */

/* PROTOTIPOS
 * Dos funciones de uso interno. Las escribo al final del archivo, pero las anuncio aqui
 * para poder usarlas desde arriba. */
static void mco_apply(void);   /* escribe la senal y el divisor en el micro */
static void lse_start(void);   /* prende el cristal LSE */

/* 1. ARRANQUE
 * QUE HACE: prende el cristal LSE y deja saliendo por PA8 el PLL dividido entre 5 (20 MHz).
 * CUANDO SE LLAMA: una vez, desde main(), al arrancar.
 * OJO: si la placa no tuviera el cristal, esta funcion se demora unos 5 segundos,
 *   que es lo que la HAL espera antes de rendirse.
 */
void mco_init(void)
{
    lse_start();                 /* prendo el cristal LSE (si no hay cristal tarda ~5 s en darse cuenta) */
    mco_src = MCO_SRC_PLL;       /* empiezo con el PLL... */
    mco_div = 5U;                /* ...dividido entre 5: 20 MHz, que el osciloscopio ve bien */
    mco_apply();                 /* lo escribo en el micro: desde aqui PA8 ya tiene senal */
}

/* 2. CAMBIOS DESDE LOS COMANDOS
 * Estas dos funciones las llama commands.c cuando escribo un comando en CoolTerm.
 * Las dos hacen lo mismo: guardan el valor nuevo y luego llaman a mco_apply(), que
 * escribe en el micro la senal y el divisor juntos. */

/* "mco fuente hsi|lse|pll": cambio la senal que sale y dejo el divisor como estaba */
void mco_set_source(mco_src_t src)
{
    mco_src = src;               /* guardo la senal nueva */
    mco_apply();                 /* y la aplico */
}

/* "mco div 1..5": cambio el divisor.
 * Primero reviso que el numero este entre 1 y 5, porque el MCO1 no sabe dividir por
 * otros numeros. Si no sirve, no cambio nada y devuelvo false; commands.c ve ese false
 * y me muestra un mensaje de como se usa el comando. */
bool mco_set_div(uint32_t div)
{
    if ((div < 1U) || (div > 5U)) {   /* el MCO1 solo divide entre 1, 2, 3, 4 o 5 */
        return false;                 /* fuera de rango: no cambio nada y aviso */
    }
    mco_div = div;               /* guardo el divisor nuevo */
    mco_apply();                 /* lo aplico */
    return true;                 /* aviso que si se pudo */
}

/* 3. CONSULTAS
 * Estas funciones no cambian nada: solo devuelven lo que tengo guardado. Las usan los
 * comandos "estado" y "mco" para mostrarme en la terminal como esta el MCO.
 * Las necesito porque las variables son static y otros archivos no las pueden leer directo. */
bool mco_lse_ok(void)
{
    return lse_ok;               /* true si el cristal arranco */
}

mco_src_t mco_get_source(void)
{
    return mco_src;              /* la senal que esta saliendo ahora */
}

uint32_t mco_get_div(void)
{
    return mco_div;              /* el divisor actual */
}

/* Convierte la senal en texto para poder imprimirla ("HSI", "LSE" o "PLL") */
const char *mco_source_name(mco_src_t src)
{
    switch (src) {
    case MCO_SRC_HSI: return "HSI";   /* 0 -> "HSI" */
    case MCO_SRC_LSE: return "LSE";   /* 1 -> "LSE" */
    case MCO_SRC_PLL: return "PLL";   /* 2 -> "PLL" */
    default:          return "?";     /* un valor raro: no deberia pasar nunca */
    }
}

/* Calcula lo que deberia marcar el osciloscopio en PA8.
 * Es la frecuencia de la senal escogida dividida entre el divisor. Por ejemplo, con el
 * PLL entre 5: 100 000 000 / 5 = 20 000 000 Hz. El comando "mco" lo imprime, y asi
 * comparo lo que dice el programa con lo que mide el osciloscopio. */
uint32_t mco_expected_hz(void)
{
    uint32_t src_hz;             /* la frecuencia de la senal antes de dividirla */

    switch (mco_src) {
    case MCO_SRC_HSI: src_hz = HSI_VALUE;                    break;   /* 16 000 000 */
    case MCO_SRC_LSE: src_hz = LSE_VALUE;                    break;   /* 32 768 */
    case MCO_SRC_PLL: src_hz = HAL_RCC_GetSysClockFreq();    break;   /* 100 000 000 */
    default:          src_hz = 0U;                           break;   /* no deberia pasar */
    }
    return src_hz / mco_div;     /* la divido entre el divisor: eso es lo que sale por el pin */
}

/* 4. FUNCIONES INTERNAS */

/* Prende el cristal LSE.
 * PASOS:
 *   1. Le doy reloj al bloque de energia (PWR), porque el desbloqueo se hace ahi.
 *   2. Desbloqueo la zona de backup, donde esta el interruptor del LSE.
 *   3. Le pido a la HAL que prenda el LSE, sin tocar el PLL que ya esta andando.
 *   4. La HAL espera hasta 5 s a que el cristal empiece a oscilar. Guardo si lo logro. */
static void lse_start(void)
{
    RCC_OscInitTypeDef osc = {0};   /* la configuracion del oscilador, empezando en ceros */

    __HAL_RCC_PWR_CLK_ENABLE();                     /* le doy reloj al bloque de energia (PWR) */
    HAL_PWR_EnableBkUpAccess();                     /* desbloqueo la zona de backup (bit DBP) para poder prender el LSE */
    osc.OscillatorType = RCC_OSCILLATORTYPE_LSE;    /* voy a configurar solo el LSE */
    osc.LSEState       = RCC_LSE_ON;                /* lo prendo */
    osc.PLL.PLLState   = RCC_PLL_NONE;       /* "no toques el PLL": sigue como lo dejo system.c */
    lse_ok = (HAL_RCC_OscConfig(&osc) == HAL_OK);   /* la HAL espera hasta 5 s a que oscile; guardo si lo logro */
}

/* Escribe en el micro la senal y el divisor que tengo guardados.
 * Yo guardo la senal con mis nombres (MCO_SRC_...) y el divisor como un numero de 1 a 5.
 * La HAL usa otros nombres, asi que primero traduzco:
 *   - la senal, con un switch
 *   - el divisor, con una tabla: el divisor 1 esta en la posicion 0, el 2 en la 1, etc.
 * Despues llamo a HAL_RCC_MCOConfig(), que escribe RCC_CFGR y conecta PA8 al MCO. */
static void mco_apply(void)
{
    static const uint32_t div_table[5] = {                                /* tabla: posicion 0 = /1 ... posicion 4 = /5 */
        RCC_MCODIV_1, RCC_MCODIV_2, RCC_MCODIV_3, RCC_MCODIV_4, RCC_MCODIV_5
    };
    uint32_t hal_src;            /* aqui pongo la senal con el nombre que entiende la HAL */

    switch (mco_src) {
    case MCO_SRC_HSI: hal_src = RCC_MCO1SOURCE_HSI;    break;   /* bits MCO1 = 00 */
    case MCO_SRC_LSE: hal_src = RCC_MCO1SOURCE_LSE;    break;   /* bits MCO1 = 01 */
    default:          hal_src = RCC_MCO1SOURCE_PLLCLK; break;   /* bits MCO1 = 11 */
    }
    HAL_RCC_MCOConfig(RCC_MCO1, hal_src, div_table[mco_div - 1U]);   /* escribo RCC_CFGR y pongo PA8 en AF0. Resto 1 porque la tabla empieza en 0 */
}
