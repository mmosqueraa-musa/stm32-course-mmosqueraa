/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * rtc.c: el reloj de tiempo real DS1307 (modulo Tiny RTC) por I2C2 (punto 4).
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * Le pregunta la hora y la fecha al DS1307 y se las cambia cuando escribo "hora" o
 * "fecha" en CoolTerm. Tambien lo usa la pantalla reloj de la OLED.
 * Un RTC ("reloj de tiempo real") es un chip que solo sirve para llevar la hora, como un
 * reloj de pulsera. El micro no cuenta la hora: se la pregunta al DS1307 cuando la necesita.
 *
 * CONEXION (I2C2, los pines los prepara i2c_bus.c)
 *   DS1307   Nucleo
 *   GND  -> GND        (directo a un pin GND de la Nucleo, no por el riel)
 *   VCC  -> +5V        (J2, pin 2). El DS1307 pide de 4.5 a 5.5 V
 *   SDA  -> PB9        (tira de arriba, pin 9, AF9 = I2C2_SDA)
 *   SCL  -> PB10       (tira de arriba, pin 17, AF4 = I2C2_SCL)
 *   DS                 sin conectar (es para un DS18B20 opcional; pines del modulo: DS SCL SDA VCC GND)
 * El modulo trae las pull-up a su VCC (5 V). PB9 y PB10 son FT (aguantan 5 V) y van
 * sin pull-up interna. El I2C2 va a 100 kHz, lo maximo del DS1307.
 *
 * COMO CUENTA EL TIEMPO
 * El DS1307 tiene su propio cristal de 32.768 kHz y su pila (CR2032): sigue contando
 * aunque la Nucleo este apagada o desconectada. El micro solo le lee o le escribe la hora
 * por I2C. Por eso, si desconecto la placa y la vuelvo a conectar, la hora sigue bien.
 * (32.768 Hz es 2 elevado a 15: dividiendo entre 2 quince veces sale exactamente 1 pulso
 * por segundo, por eso casi todos los relojes usan ese cristal.)
 *
 * LOS REGISTROS (hoja de datos del DS1307, todos en BCD)
 * Un registro es una casilla de memoria dentro del DS1307. Cada casilla tiene un numero
 * (su direccion) y guarda una parte de la hora o la fecha:
 *   0x00 segundos   bit 7 = CH ("clock halt"): 1 = el reloj esta detenido
 *   0x01 minutos
 *   0x02 horas      bit 6 = 0 -> formato de 24 horas
 *   0x03 dia de la semana (1 a 7; aqui 1 = lunes)
 *   0x04 dia del mes   0x05 mes   0x06 ano (00 a 99)
 *   0x07 control    (salida SQW apagada: 0x00)
 *
 * QUE ES BCD
 * El DS1307 no guarda los numeros en binario normal, sino en BCD: cada digito decimal va
 * en 4 bits por separado. Por ejemplo, 59 se guarda como 0x59: el 5 en los 4 bits de
 * arriba (0101) y el 9 en los 4 de abajo (1001). Es comodo para mostrar, pero para hacer
 * cuentas hay que convertirlo. Por eso tengo bcd_to_bin() y bin_to_bcd() al final.
 *
 * POR QUE LEO TODO DE UNA VEZ
 * Leo los 7 registros juntos (0x00 a 0x06) en una sola lectura. El DS1307 copia todos en
 * el mismo instante. Si los leyera de a uno, podria pasar esto: leo los segundos (59),
 * justo cambia el minuto, y luego leo los minutos ya cambiados. Me daria una hora un
 * minuto adelantada. Leyendo todo junto eso no pasa.
 *
 * LA PRIMERA VEZ
 * Si al arrancar el bit CH esta en 1 (el reloj esta detenido: primera vez que se usa, o
 * se quedo sin pila), lo arranco en 01/01/26 00:00:00. Al escribir los segundos con
 * CH = 0, el reloj empieza a contar. Despues pongo la hora real con "hora" y "fecha".
 *
 * QUIEN LLAMA A QUIEN
 * rtc_init()                      <- main(), al arrancar (despues de i2c_bus_init)
 * rtc_set_time() / rtc_set_date() <- los comandos "hora <hh:mm:ss>" y "fecha <dd/mm/aa>" (commands.c)
 * rtc_get()                       <- los comandos "hora" y "fecha", y la pantalla (display.c)
 */

/* LIBRERIAS */
#include "stm32f4xx_hal.h"          /* HAL_I2C_Mem_Read() y HAL_I2C_Mem_Write() */
#include "rtc.h"                    /* mis propios prototipos y el tipo rtc_datetime_t */
#include "i2c_bus.h"                /* hi2c2 */

/* CONSTANTES
 * La direccion del DS1307 en el bus, los numeros de sus registros y los bits que uso. */
#define DS1307_ADDR      (0x68U << 1)   /* la HAL quiere la direccion corrida un bit */
#define REG_SECONDS      0x00U          /* el primer registro: los segundos */
#define REG_WEEKDAY      0x03U          /* donde empieza la fecha: el dia de la semana */
#define REG_CONTROL      0x07U          /* el registro de control (salida SQW) */
#define SECONDS_CH       0x80U          /* bit CH: reloj detenido */
#define HOURS_12H        0x40U          /* bit 12/24: 1 = formato de 12 horas */
#define RTC_TIMEOUT      10U            /* ms: 8 bytes a 100 kHz tardan ~1 ms */

/* VARIABLES
 * Solo una: si el DS1307 contesto la ultima vez que le hable. La usan "info" y los
 * mensajes de error, para decir si el problema es el reloj o lo que escribi. */
static bool rtc_ok = false;             /* true si el DS1307 contesto la ultima vez */

/* PROTOTIPOS
 * Funciones internas, escritas al final del archivo. */
static bool ds1307_read(uint8_t reg, uint8_t *data, uint16_t count);    /* lee registros */
static bool ds1307_write(uint8_t reg, uint8_t *data, uint16_t count);   /* escribe registros */
static uint8_t bcd_to_bin(uint8_t bcd);                                 /* 0x59 -> 59 */
static uint8_t bin_to_bcd(uint8_t value);                               /* Pasa de numero normal a BCD: 59 -> 0x59. Es lo contrario de la anterior.
 * Las decenas (59 / 10 = 5) las subo a los 4 bits de arriba con << 4, y las unidades
 * (59 % 10 = 9, el residuo) quedan en los 4 de abajo. Las junto con | (o). */
static uint8_t weekday_of(uint8_t day, uint8_t month, uint8_t year);    /* calcula el dia de la semana */

/* 1. ARRANQUE
 * QUE HACE: revisa que el DS1307 conteste y que este contando la hora.
 * CUANDO SE LLAMA: una vez, desde main(), despues de i2c_bus_init() (el bus tiene que
 *   estar listo antes de hablarle).
 * LOS PASOS:
 *   1. Leo los segundos, minutos y horas. Si no contesta, lo anoto y me salgo: los
 *      comandos van a avisar que revise los cables, los 5 V y la pila.
 *   2. Apago la salida SQW (un pin del modulo que puede sacar una onda cuadrada y que no uso).
 *   3. Si el reloj estaba detenido (CH = 1) o en formato de 12 horas, lo arranco en una
 *      fecha fija, 01/01/26 00:00:00, en formato de 24 horas. */
void rtc_init(void)
{
    uint8_t regs[3];                  /* aqui leo segundos, minutos y horas */
    uint8_t control = 0x00U;          /* SQW apagada: el pin SQ no se usa */

    /* 1. Leo segundos, minutos y horas para saber si el reloj esta corriendo */
    if (!ds1307_read(REG_SECONDS, regs, sizeof regs)) {
        rtc_ok = false;               /* no contesto: revisar cables, 5 V y pila */
        return;
    }
    rtc_ok = ds1307_write(REG_CONTROL, &control, 1U);   /* apago la salida SQW; si contesta, rtc_ok = true */

    /* 2. Si estaba detenido (CH = 1) o en formato de 12 horas, arranco en una fecha fija */
    if (((regs[0] & SECONDS_CH) != 0U) || ((regs[2] & HOURS_12H) != 0U)) {
        rtc_ok = rtc_ok && rtc_set_date(1U, 1U, 26U) && rtc_set_time(0U, 0U, 0U);   /* 01/01/26 00:00:00 */
    }
}

/* 2. CONSULTAR Y PONER LA HORA Y LA FECHA */

/* Dice si el DS1307 contesto la ultima vez. La usan "info" y los mensajes de error */
bool rtc_is_ok(void)
{
    return rtc_ok;
}

/* QUE HACE: pone la hora en el DS1307 (comando "hora hh:mm:ss").
 * LOS PASOS:
 *   1. Reviso que la hora exista (horas hasta 23, minutos y segundos hasta 59).
 *   2. Paso cada numero a BCD, que es como lo guarda el DS1307.
 *   3. Escribo los tres registros de una vez, empezando en el 0x00 (segundos).
 * Al escribir los segundos, el bit CH queda en 0, asi que el reloj queda contando.
 * Al escribir las horas, el bit 6 queda en 0, asi que queda en formato de 24 horas. */
bool rtc_set_time(uint8_t hours, uint8_t minutes, uint8_t seconds)
{
    uint8_t regs[3];                  /* los tres registros que voy a escribir */

    if ((hours > 23U) || (minutes > 59U) || (seconds > 59U)) {   /* reviso que la hora exista */
        return false;
    }
    regs[0] = bin_to_bcd(seconds);    /* bit 7 (CH) en 0: el reloj cuenta */
    regs[1] = bin_to_bcd(minutes);    /* los minutos en BCD */
    regs[2] = bin_to_bcd(hours);      /* bit 6 en 0: formato de 24 horas */
    rtc_ok = ds1307_write(REG_SECONDS, regs, sizeof regs);   /* escribo los 3 de una vez, desde 0x00 */
    return rtc_ok;
}

/* QUE HACE: pone la fecha en el DS1307 (comando "fecha dd/mm/aa").
 * LOS PASOS:
 *   1. Reviso que la fecha exista. Uso una tabla con los dias de cada mes para rechazar
 *      cosas como 31/04 o 30/02. Febrero esta con 29 en la tabla, y aparte reviso que el
 *      29 de febrero solo se acepte en ano bisiesto (cuando el ano se divide entre 4).
 *   2. Calculo el dia de la semana yo misma (weekday_of), para no tener que escribirlo.
 *   3. Paso todo a BCD y escribo los cuatro registros de una vez, desde el 0x03. */
bool rtc_set_date(uint8_t day, uint8_t month, uint8_t year)
{
    static const uint8_t days_in_month[12] = { 31, 29, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };   /* dias de cada mes (febrero con 29) */
    uint8_t regs[4];                         /* dia de la semana, dia, mes y ano */

    if ((month < 1U) || (month > 12U) || (year > 99U) || (day < 1U) ||   /* mes, ano o dia fuera de rango */
        (day > days_in_month[month - 1U])) {                             /* o el mes no tiene ese dia */
        return false;
    }
    if ((month == 2U) && (day == 29U) && ((year % 4U) != 0U)) {
        return false;                        /* 29 de febrero solo en ano bisiesto */
    }
    regs[0] = weekday_of(day, month, year);  /* 1 a 7: en BCD es el mismo numero */
    regs[1] = bin_to_bcd(day);               /* el dia en BCD */
    regs[2] = bin_to_bcd(month);             /* el mes en BCD */
    regs[3] = bin_to_bcd(year);              /* el ano en BCD */
    rtc_ok = ds1307_write(REG_WEEKDAY, regs, sizeof regs);   /* escribo los 4 de una vez, desde 0x03 */
    return rtc_ok;
}

/* QUE HACE: lee la hora y la fecha del DS1307.
 * QUIEN LA LLAMA: los comandos "hora" y "fecha", y la pantalla reloj de la OLED.
 * LOS PASOS:
 *   1. Leo los 7 registros de una sola vez (ver "POR QUE LEO TODO DE UNA VEZ" arriba).
 *   2. A cada registro le quito los bits que no son parte del numero (con & y una mascara),
 *      por ejemplo el bit CH de los segundos o el bit 12/24 de las horas.
 *   3. Paso cada numero de BCD a numero normal y lo guardo en 'now'.
 * Si el DS1307 no contesta, devuelvo false y dejo todo en 0, para que quien me llamo no
 * muestre basura. */
bool rtc_get(rtc_datetime_t *now)
{
    uint8_t regs[7];                                 /* los registros 0x00 a 0x06 */

    if (!ds1307_read(REG_SECONDS, regs, sizeof regs)) {   /* leo los 7 de una vez */
        rtc_ok = false;                              /* no contesto */
        *now = (rtc_datetime_t){0};                  /* devuelvo todo en 0 */
        return false;
    }
    rtc_ok = true;                                   /* si contesto */
    now->seconds = bcd_to_bin(regs[0] & 0x7FU);    /* quito el bit CH */
    now->minutes = bcd_to_bin(regs[1] & 0x7FU);    /* los 7 bits de los minutos */
    now->hours   = bcd_to_bin(regs[2] & 0x3FU);    /* quito el bit 12/24 */
    now->weekday = regs[3] & 0x07U;                /* 1 a 7: no hace falta convertir */
    now->day     = bcd_to_bin(regs[4] & 0x3FU);    /* los 6 bits del dia */
    now->month   = bcd_to_bin(regs[5] & 0x1FU);    /* los 5 bits del mes */
    now->year    = bcd_to_bin(regs[6]);            /* el ano completo */
    return true;
}


/* Convierte el numero del dia de la semana en su nombre (1 -> "lunes").
 * Uso una tabla con los 7 nombres. Como la tabla empieza en la posicion 0 y los dias en
 * 1, resto 1. Si llega un numero que no es dia, devuelvo "?" en vez de leer fuera de la tabla. */
const char *rtc_weekday_name(uint8_t weekday)
{
    static const char *const names[7] = {            /* tabla de nombres: posicion 0 = lunes */
        "lunes", "martes", "miercoles", "jueves", "viernes", "sabado", "domingo"
    };
    if ((weekday < 1U) || (weekday > 7U)) {          /* un numero que no es dia */
        return "?";
    }
    return names[weekday - 1U];                      /* resto 1 porque la tabla empieza en 0 */
}

/* 3. FUNCIONES INTERNAS */

/* Lee 'count' registros seguidos del DS1307, empezando en 'reg'.
 * HAL_I2C_Mem_Read() hace toda la conversacion I2C: dice la direccion del DS1307, le dice
 * desde que registro quiero leer y recibe los datos. Es "bloqueante": el programa espera
 * aqui hasta que termina, pero solo tarda ~1 ms a 100 kHz, asi que no se nota.
 * Si falla, destrabo el bus y lo intento UNA vez mas. Si vuelve a fallar, devuelvo false. */
static bool ds1307_read(uint8_t reg, uint8_t *data, uint16_t count)
{
    if (HAL_I2C_Mem_Read(&hi2c2, DS1307_ADDR, reg, I2C_MEMADD_SIZE_8BIT,   /* lectura bloqueante: espero aqui */
                         data, count, RTC_TIMEOUT) == HAL_OK) {            /* hasta 10 ms */
        return true;                  /* contesto bien */
    }
    i2c2_recover();                   /* fallo: destrabo el bus y pruebo una vez mas */
    return HAL_I2C_Mem_Read(&hi2c2, DS1307_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                            data, count, RTC_TIMEOUT) == HAL_OK;           /* true si el segundo intento sirvio */
}

/* Escribe 'count' registros seguidos en el DS1307, empezando en 'reg'.
 * Funciona igual que ds1307_read(), pero mandando datos en vez de recibirlos. */
static bool ds1307_write(uint8_t reg, uint8_t *data, uint16_t count)
{
    if (HAL_I2C_Mem_Write(&hi2c2, DS1307_ADDR, reg, I2C_MEMADD_SIZE_8BIT,  /* escritura bloqueante */
                          data, count, RTC_TIMEOUT) == HAL_OK) {
        return true;                  /* contesto bien */
    }
    i2c2_recover();                   /* fallo: destrabo el bus y pruebo una vez mas */
    return HAL_I2C_Mem_Write(&hi2c2, DS1307_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                             data, count, RTC_TIMEOUT) == HAL_OK;          /* true si el segundo intento sirvio */
}

/* Pasa de BCD a numero normal: 0x59 -> 59.
 * Las decenas estan en los 4 bits de arriba: las bajo con >> 4 (corro 4 bits a la
 * derecha) y las multiplico por 10. Las unidades estan en los 4 de abajo: las saco con
 * & 0x0F (borro los de arriba). Luego sumo: 5 x 10 + 9 = 59. */
static uint8_t bcd_to_bin(uint8_t bcd)
{
    return (uint8_t)(((bcd >> 4) * 10U) + (bcd & 0x0FU));   /* (5 x 10) + 9 = 59 */
}

/* 59 -> 0x59 */
static uint8_t bin_to_bcd(uint8_t value)
{
    return (uint8_t)(((value / 10U) << 4) | (value % 10U));   /* decenas (5) arriba, unidades (9) abajo */
}

/* Calcula que dia de la semana cae una fecha (1 = lunes ... 7 = domingo).
 * Uso el metodo de Sakamoto, una formula conocida para esto. La idea:
 *   - Cada ano normal corre el dia de la semana en 1 (365 dias = 52 semanas + 1 dia),
 *     y cada bisiesto en 2. Por eso se suman el ano y la cantidad de bisiestos
 *     (y/4 - y/100 + y/400).
 *   - La tabla t[] dice cuanto corre cada mes segun los dias de los meses anteriores.
 *   - Enero y febrero se cuentan como del ano anterior, porque el dia extra del bisiesto
 *     (29 de febrero) todavia no ha pasado.
 *   - Al final, el residuo de dividir entre 7 da el dia: 0 = domingo ... 6 = sabado.
 * Como el DS1307 usa 1 = lunes ... 7 = domingo, cambio el 0 (domingo) por 7.
 * Asi no hay que escribir el dia a mano en el comando "fecha". */
static uint8_t weekday_of(uint8_t day, uint8_t month, uint8_t year)
{
    static const uint8_t t[12] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };   /* corrimiento de cada mes (tabla del metodo) */
    uint32_t y = 2000U + year;                  /* el ano completo: 26 -> 2026 */
    uint32_t dow;                               /* 0 = domingo ... 6 = sabado */

    if (month < 3U) {                           /* enero y febrero cuentan como del ano anterior */
        y -= 1U;
    }
    dow = (y + y / 4U - y / 100U + y / 400U + t[month - 1U] + day) % 7U;   /* la formula: suma los bisiestos y saca el residuo de 7 */
    return (uint8_t)((dow == 0U) ? 7U : dow);   /* 1 = lunes ... 7 = domingo */
}
