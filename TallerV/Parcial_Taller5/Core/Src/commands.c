/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * commands.c: lo que hace cada comando de la UART (punto 3). Son 23 comandos.
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * Aqui esta lo que pasa cuando escribo un comando en CoolTerm. cmd_parser.c ya partio la
 * linea en palabras; este archivo mira que comando es, revisa que los datos esten bien
 * escritos, le pide al modulo que corresponde que haga el trabajo (al servo, al RTC, al
 * MCO...) y me responde en la terminal como quedo todo.
 * Este archivo casi no toca hardware: es como un recepcionista que recibe el pedido y lo
 * pasa al modulo que sabe hacerlo.
 *
 * Si un comando esta mal escrito, no hace nada y me responde "uso: ..." con la forma
 * correcta, para que sepa como escribirlo.
 *
 * LA LISTA DE COMANDOS (entre parentesis, el punto del examen que cumple):
 *
 *   help                         lista de comandos                       (3a)
 *   info                         velocidades del reloj (verifica 100 MHz)
 *   mco                          que senal sale por MCO1                 (3b)
 *   mco fuente <hsi|lse|pll>     cambia la senal de MCO1                 (3b)
 *   mco div <1..5>               cambia el preescaler de MCO1            (3b)
 *   hora                         lee la hora del RTC                     (3c)
 *   hora <hh:mm:ss>              pone la hora                            (3c)
 *   fecha                        lee la fecha del RTC                    (3c)
 *   fecha <dd/mm/aa>             pone la fecha                           (3c)
 *   acel ahora                   ultimo dato del acelerometro            (3d)
 *   acel capturar                llena los 3 arreglos de 512 datos       (3d)
 *   acel mostrar [x|y|z|todo]    manda los datos capturados              (3d)
 *   servo                        estado del servo                        (3e)
 *   servo angulo <0..180>        mueve el servo a un angulo              (3e)
 *   servo pulso <500..2500>      pone el pulso en us (para calibrar)     (3e)
 *   servo barrido <si|no>        barrido automatico de 0 a 180 grados    (3e)
 *   i2c buscar                   quien contesta en el I2C1 y el I2C2     (prueba del montaje)
 *   pantalla                     que pantalla muestra la OLED            (punto 8)
 *   pantalla reloj               dia, fecha y hora del RTC               (punto 8)
 *   pantalla bolita              pantalla de la bolita (acelerometro)    (punto 8)
 *   pantalla servo               angulo, pulso y barrido del servo       (punto 8)
 *   pantalla acel                los tres ejes del acelerometro en g     (punto 8)
 *
 * No hay comando para cambiar la frecuencia del servo: queda fija en 50 Hz, como
 * recomienda la hoja tecnica del MG995. Desde CoolTerm se cambia el ancho del pulso
 * ("servo pulso") o el angulo ("servo angulo").
 *
 * EL CASO ESPECIAL DE "acel mostrar"
 * "acel mostrar" son 512 renglones (unos 13 KB de texto). El espacio para texto de salida
 * de la UART es de 1,5 KB, asi que no cabe todo de una vez. Si me quedara esperando a
 * que salga todo, el programa se congelaria varios segundos (el servo, la OLED y los
 * demas comandos se quedarian quietos).
 * Por eso, el comando solo anota el pedido ("mandar los datos, empezando por el 0").
 * Despues, la maquina de estados de main.c llama a commands_dump_step() cada vez que
 * hay espacio, y esa funcion manda unos cuantos renglones mas. Asi los datos van
 * saliendo por pedazos y el resto del programa sigue funcionando entre pedazo y pedazo.
 *
 * QUIEN LLAMA A QUIEN
 * line_execute() (uart.c) -> commands_execute() -> cmd_mco(), cmd_time(), cmd_date(),
 *                                                  cmd_acc(), cmd_servo(), cmd_i2c(),
 *                                                  cmd_screen()
 * STATE_ACC_DONE (main.c) -> commands_capture_done()
 * STATE_ACC_DUMP (main.c) -> commands_dump_step()
 */

/* LIBRERIAS
 * Este archivo usa casi todos los modulos, porque cada comando manda a uno de ellos. */
#include <stdio.h>           /* snprintf() y sscanf() */
#include <stdlib.h>          /* strtoul() */
#include <string.h>          /* strcmp() */
#include "stm32f4xx_hal.h"   /* HAL_RCC_Get...Freq() y HAL_GetTick() para "info" */
#include "commands.h"        /* mis propios prototipos */
#include "uart.h"            /* uart_send_text() y uart_tx_free(): para responder */
#include "mco.h"             /* los comandos "mco" */
#include "rtc.h"             /* los comandos "hora" y "fecha" */
#include "servo.h"           /* los comandos "servo" */
#include "mpu6050.h"         /* los comandos "acel" y los arreglos acc_x, acc_y, acc_z */
#include "oled.h"            /* oled_is_ok() para "info" */
#include "display.h"           /* display_set_screen() */
#include "i2c_bus.h"           /* hi2c1, hi2c2, i2c_bus_probe() */

/* CONSTANTES
 * Textos y numeros que uso en varias partes del archivo. */
#define RTC_ERROR_TEXT "error: el DS1307 no responde (revise 5 V, pila, SCL=PB10, SDA=PB9)"   /* el mismo aviso para hora y fecha */
#define DUMP_LINE_MAX  32U           /* lo mas largo de un renglon de datos: "511,-32768,-32768,-32768\r\n" */

/* Que ejes pide "acel mostrar". Cada eje es un bit distinto dentro de un mismo numero:
   x = 001, y = 010, z = 100. Asi, con un solo numero guardo cualquier combinacion:
   "todo" = 111 (los tres prendidos). Para saber si un eje esta pedido, miro su bit. */
#define AXIS_X  0x01U   /* bit 0 */
#define AXIS_Y  0x02U   /* bit 1 */
#define AXIS_Z  0x04U   /* bit 2 */

/* VARIABLES
 * Como "acel mostrar" se manda por pedazos (en varias vueltas del while(1)), necesito
 * recordar entre una vuelta y otra por donde voy y que ejes pidieron. Para eso estan
 * estas variables. Son static: solo las toca este archivo. */
static bool     acc_have_data = false;   /* ya hay una captura completa en los arreglos */
static bool     dump_on = false;         /* true mientras "acel mostrar" tiene renglones por mandar */
static uint8_t  dump_axes = 0U;          /* que ejes pidio (AXIS_X, AXIS_Y, AXIS_Z sumados) */
static uint16_t dump_index = 0U;         /* el siguiente renglon que toca mandar (0 a 511) */

/* PROTOTIPOS
 * Tengo una funcion por cada comando, y unas funciones ayudantes. Todas son internas
 * (static): solo se usan dentro de este archivo. Las escribo mas abajo, pero las anuncio
 * aqui para poder llamarlas desde arriba. */
static void cmd_help(void);                     /* "help" */
static void cmd_info(void);                     /* "info" */
static void cmd_mco(const cmd_t *cmd);          /* "mco ..." */
static void cmd_time(const cmd_t *cmd);         /* "hora ..." */
static void cmd_date(const cmd_t *cmd);         /* "fecha ..." */
static void cmd_acc(const cmd_t *cmd);          /* "acel ..." */
static void cmd_servo(const cmd_t *cmd);        /* "servo ..." */
static void cmd_i2c(const cmd_t *cmd);          /* "i2c buscar" */
static void cmd_screen(const cmd_t *cmd);       /* "pantalla ..." */
static void scan_bus(I2C_HandleTypeDef *bus, bool is_i2c1, bool found[128]);   /* recorre un bus I2C */
static const char *device_name(bool is_i2c1, uint8_t addr);                     /* nombre del equipo en una direccion */
static bool parse_u32(const char *text, uint32_t *value);                       /* texto -> numero */
static void reply(const char *text);                                            /* manda un renglon de respuesta */

/* 1. REPARTIR EL COMANDO
 * QUE HACE: recibe el comando ya separado en palabras y llama a la funcion que lo hace.
 * QUIEN LA LLAMA: line_execute() (uart.c), cuando llega el Enter.
 * LOS PASOS:
 *   1. Si escribieron demasiadas palabras, aviso el error y no hago nada.
 *   2. Si todavia estoy mandando los datos de "acel mostrar", no acepto otro comando:
 *      su respuesta quedaria metida en medio de los datos y los danaria.
 *   3. Con un switch miro que comando es y llamo a su funcion. Un switch es como varios
 *      "si es esto, haz aquello" seguidos.
 *   4. Si la palabra no esta en la tabla, respondo "no conozco ..." y sugiero "help". */
void commands_execute(const cmd_t *cmd)
{
    if (cmd->too_many_args) {                                 /* mas de 4 palabras despues del comando */
        reply("error: demasiadas palabras");
        return;
    }
    if (dump_on) {                                            /* todavia estoy mandando los 512 datos */
        reply("error: espere a que termine acel mostrar");    /* no mezclo otra respuesta en medio */
        return;
    }
    switch (cmd->id) {                                        /* segun el comando que encontro cmd_parse()... */
    case CMD_HELP:  cmd_help();      break;                   /* ...llamo a su funcion */
    case CMD_INFO:  cmd_info();      break;
    case CMD_MCO:   cmd_mco(cmd);    break;
    case CMD_TIME:  cmd_time(cmd);   break;
    case CMD_DATE:  cmd_date(cmd);   break;
    case CMD_ACC:   cmd_acc(cmd);    break;
    case CMD_SERVO: cmd_servo(cmd);  break;
    case CMD_I2C:   cmd_i2c(cmd);    break;
    case CMD_SCREEN: cmd_screen(cmd); break;
    case CMD_UNKNOWN:                                         /* la palabra no esta en la tabla */
    default: {
        char msg[64];                                         /* aqui armo el mensaje de error */
        (void)snprintf(msg, sizeof msg, "error: no conozco '%s' (escriba help)", cmd->name);    /* %s pone la palabra que escribieron */
        reply(msg);                                           /* y lo mando */
        break;
    }
    }
}

/* 2. LO QUE LLAMA LA MAQUINA DE ESTADOS
 * Estas tres funciones no las llama un comando directamente, sino main.c. Son las
 * partes de "acel capturar" y "acel mostrar" que pasan despues, en otro momento. */

/* QUE HACE: avisa en CoolTerm que la captura de 512 datos termino.
 * QUIEN LA LLAMA: STATE_ACC_DONE (main.c), cuando el MPU ya lleno los tres arreglos.
 * Ademas del aviso, calculo a que frecuencia se capturo de verdad, para comprobar que
 * fue a 1 kHz. Entre el primer dato y el ultimo hay 511 espacios. Si se demoro "ms"
 * milisegundos: frecuencia = 511 / (ms / 1000) = 511 x 1000 / ms.
 * Por ejemplo, si se demoro 511 ms, da 1000 Hz. Tambien digo cuantos datos se perdieron
 * (deberia ser 0). */
void commands_capture_done(void)
{
    char msg[96];                                   /* el aviso que voy a mandar */
    uint32_t ms = mpu_capture_time_ms();            /* cuanto se demoro la captura, en ms */
    /* 511 intervalos entre el primer y el ultimo dato: f = 511 / tiempo */
    uint32_t hz = (ms > 0U) ? ((511U * 1000U) / ms) : 0U;   /* si ms fuera 0 no divido (pongo 0) */

    acc_have_data = true;                           /* desde ahora "acel mostrar" ya tiene datos */
    (void)snprintf(msg, sizeof msg,                 /* armo el aviso con los numeros */
                   "\r\nacel: captura lista, %u datos en %lu ms (~%lu Hz), perdidas %lu\r\n> ",
                   ACC_SAMPLES, (unsigned long)ms, (unsigned long)hz,
                   (unsigned long)mpu_get_missed());
    uart_send_text(msg);                            /* y lo mando */
}

/* Dice si todavia faltan renglones de "acel mostrar" por mandar.
 * La usa get_next_event() (main.c) para saber si tiene que generar el evento EV_ACC_DUMP. */
bool commands_dump_pending(void)
{
    return dump_on;                                 /* true = faltan renglones */
}

/* QUE HACE: manda el siguiente pedazo de los datos de "acel mostrar".
 * QUIEN LA LLAMA: STATE_ACC_DUMP (main.c), varias veces, hasta terminar.
 * COMO LO HACE:
 *   - Mientras falten datos y quepa un renglon mas en la UART, armo un renglon y lo mando.
 *   - Si ya no cabe, me salgo. Cuando el DMA haya mandado lo anterior, habra espacio y
 *     main.c me vuelve a llamar. dump_index recuerda por cual dato iba.
 *   - Cuando ya mande los 512, apago dump_on y aviso "fin de los datos".
 * COMO ES CADA RENGLON: formato CSV (valores separados por comas), que se puede pegar en
 *   Excel o Python para graficar. Por ejemplo "25,120,-340,16390" quiere decir: dato
 *   numero 25, x = 120, y = -340, z = 16390, en cuentas del sensor (16384 cuentas = 1 g).
 *   Armo el renglon por partes: primero el numero, y despues pego solo los ejes que
 *   pidieron. "used" lleva la cuenta de cuantas letras van, para pegar lo siguiente justo
 *   despues. */
void commands_dump_step(void)
{
    char row[DUMP_LINE_MAX + 8U];   /* un renglon, con un poco de espacio de sobra */
    int  used;                      /* cuantas letras llevo escritas en el renglon */

    while (dump_on && (uart_tx_free() >= DUMP_LINE_MAX)) {   /* mientras falten datos y quepa un renglon */
        if (dump_index >= ACC_SAMPLES) {                     /* ya mande los 512 */
            dump_on = false;                                 /* termine */
            uart_send_text("fin de los datos\r\n> ");        /* aviso y muestro el simbolo de comando */
            return;
        }
        used = snprintf(row, sizeof row, "%u", dump_index);  /* primero el numero del dato */
        if ((dump_axes & AXIS_X) != 0U) {                    /* si pidieron x... */
            used += snprintf(&row[used], sizeof row - (size_t)used, ",%d", acc_x[dump_index]);   /* ...lo pego despues de lo que ya hay */
        }
        if ((dump_axes & AXIS_Y) != 0U) {                    /* si pidieron y... */
            used += snprintf(&row[used], sizeof row - (size_t)used, ",%d", acc_y[dump_index]);
        }
        if ((dump_axes & AXIS_Z) != 0U) {                    /* si pidieron z... */
            used += snprintf(&row[used], sizeof row - (size_t)used, ",%d", acc_z[dump_index]);
        }
        (void)snprintf(&row[used], sizeof row - (size_t)used, "\r\n");   /* cierro el renglon */
        uart_send_text(row);                                 /* lo dejo en la cola de la UART */
        dump_index++;                                        /* el siguiente dato */
    }
}

/* 3. CADA COMANDO
 * Casi todas las funciones de comando siguen la misma idea:
 *   1. Miro cuantas palabras hay y cuales son, para saber que forma del comando es.
 *   2. Reviso que los numeros esten bien escritos y dentro del rango permitido.
 *      Si algo esta mal, respondo "uso: ..." con la forma correcta y no hago nada.
 *   3. Le pido al modulo que haga el trabajo.
 *   4. Respondo mostrando como quedo todo.
 * strcmp() compara dos textos: da 0 cuando son iguales. Por eso se ve tanto
 * "strcmp(...) == 0", que quiere decir "si la palabra es ...". */

/* "help": mando la lista de todos los comandos.
   Parece que son muchos textos, pero en C varios textos seguidos entre comillas se pegan
   solos en uno, asi que todo esto es UN solo texto de ~1 KB. Cabe completo en el espacio
   de salida de la UART (1,5 KB). */
static void cmd_help(void)
{
    uart_send_text(
        "Comandos:\r\n"
        "  help                      esta lista\r\n"
        "  info                      relojes del micro (SYSCLK 100 MHz)\r\n"
        "  mco                       senal actual en MCO1 (PA8)\r\n"
        "  mco fuente <hsi|lse|pll>  escoge la senal de MCO1\r\n"
        "  mco div <1..5>            escoge el preescaler de MCO1\r\n"
        "  hora                      hora del RTC\r\n"
        "  hora <hh:mm:ss>           pone la hora\r\n"
        "  fecha                     fecha del RTC\r\n"
        "  fecha <dd/mm/aa>          pone la fecha\r\n"
        "  acel ahora                ultimo dato del acelerometro\r\n"
        "  acel capturar             captura 512 datos por eje a 1 kHz\r\n"
        "  acel mostrar [x|y|z|todo] manda los datos capturados (CSV)\r\n"
        "  servo                     estado del servo\r\n"
        "  servo angulo <0..180>     mueve el servo (grados)\r\n"
        "  servo pulso <500..2500>   ancho de pulso en us\r\n"
        "  servo barrido <si|no>     barrido automatico\r\n"
        "  i2c buscar                quien contesta en cada bus I2C\r\n"
        "  pantalla                  cual pantalla muestra la OLED\r\n"
        "  pantalla reloj            OLED: dia, fecha y hora del RTC\r\n"
        "  pantalla bolita           OLED: juego de la bolita\r\n"
        "  pantalla servo            OLED: angulo y ancho de pulso\r\n"
        "  pantalla acel             OLED: ejes x, y, z en g\r\n");
}

/* "info": muestra las velocidades de reloj y si cada modulo responde.
   Sirve para comprobar el punto 2 del examen: SYSCLK y HCLK deben decir 100 000 000 Hz.
   Tambien dice si el cristal LSE arranco, si el DS1307, el MPU-6050 y la OLED
   contestaron, cuanto tiempo lleva prendida la placa y cuantas veces tuve que destrabar
   el bus I2C1.
   snprintf() arma un texto con datos: cada %lu o %s se reemplaza, en orden, por el dato
   que va despues. Uso snprintf (y no sprintf) porque no se pasa del tamano de msg. */
static void cmd_info(void)
{
    char msg[256];                                  /* el mensaje es largo: tres renglones */

    (void)snprintf(msg, sizeof msg,                 /* cada %lu o %s se cambia por el dato que va despues */
                   "SYSCLK %lu Hz, HCLK %lu Hz, PCLK1 %lu Hz, PCLK2 %lu Hz\r\n"
                   "LSE %s, DS1307 %s, MPU-6050 %s (WHO_AM_I 0x%02X), OLED %s, uptime %lu ms\r\n"
                   "I2C1 destrabado %lu veces\r\n",
                   (unsigned long)HAL_RCC_GetSysClockFreq(), (unsigned long)HAL_RCC_GetHCLKFreq(),   /* 100 MHz y 100 MHz */
                   (unsigned long)HAL_RCC_GetPCLK1Freq(), (unsigned long)HAL_RCC_GetPCLK2Freq(),     /* 50 MHz y 100 MHz */
                   mco_lse_ok() ? "ok" : "no arranco",       /* si arranco el cristal LSE */
                   rtc_is_ok() ? "ok" : "no responde",       /* si contesta el DS1307 */
                   mpu_is_ok() ? "ok" : "no responde", mpu_who_am_i(),   /* si contesta el MPU y su WHO_AM_I (0x68) */
                   oled_is_ok() ? "ok" : "no responde",      /* si contesta la OLED */
                   (unsigned long)HAL_GetTick(), (unsigned long)i2c1_recover_count());   /* ms desde que prendio y veces que destrabe el I2C1 */
    uart_send_text(msg);                            /* lo mando */
}

/* "mco": maneja el pin MCO1 (punto 2 y 3b). Tiene tres formas:
     mco                      solo muestra que esta saliendo
     mco fuente hsi|lse|pll   cambia la senal que sale por PA8
     mco div 1..5             cambia entre cuanto se divide
   En los tres casos, si todo salio bien, respondo como quedo y que frecuencia deberia
   medir el osciloscopio. Ejemplo: "MCO1 (PA8): PLL / 5 = 20000000 Hz". */
static void cmd_mco(const cmd_t *cmd)
{
    char msg[96];                                           /* la respuesta */
    uint32_t div;                                           /* el preescaler que escribieron */

    if (cmd->argc == 0U) {                                  /* "mco" solo */
        /* solo mostrar */
    } else if ((cmd->argc == 2U) && (strcmp(cmd->argv[0], "fuente") == 0)) {   /* "mco fuente ..." */
        if (strcmp(cmd->argv[1], "hsi") == 0) {             /* fuente hsi */
            mco_set_source(MCO_SRC_HSI);
        } else if (strcmp(cmd->argv[1], "lse") == 0) {      /* fuente lse */
            mco_set_source(MCO_SRC_LSE);
            if (!mco_lse_ok()) {                            /* si el cristal no arranco, aviso */
                uart_send_text("ojo: el cristal LSE no arranco, MCO1 no va a tener senal\r\n");
            }
        } else if (strcmp(cmd->argv[1], "pll") == 0) {      /* fuente pll */
            mco_set_source(MCO_SRC_PLL);
        } else {                                            /* otra palabra: no la conozco */
            reply("uso: mco fuente <hsi|lse|pll>");
            return;
        }
    } else if ((cmd->argc == 2U) && (strcmp(cmd->argv[0], "div") == 0)) {      /* "mco div ..." */
        if (!parse_u32(cmd->argv[1], &div) || !mco_set_div(div)) {             /* no es numero, o no esta entre 1 y 5 */
            reply("uso: mco div <1..5>");
            return;
        }
    } else {                                                /* cualquier otra forma */
        reply("uso: mco | mco fuente <hsi|lse|pll> | mco div <1..5>");
        return;
    }
    (void)snprintf(msg, sizeof msg, "MCO1 (PA8): %s / %lu = %lu Hz",          /* en todos los casos buenos */
                   mco_source_name(mco_get_source()), (unsigned long)mco_get_div(),   /* muestro como quedo */
                   (unsigned long)mco_expected_hz());                         /* y lo que deberia medir el osciloscopio */
    reply(msg);
}

/* "hora": lee o pone la hora del DS1307 (punto 3c).
     hora            solo la lee
     hora 14:30:00   la pone y despues la lee, para mostrar que si quedo
   Para leer "14:30:00" uso sscanf(), que busca tres numeros separados por ':'.
   sscanf devuelve cuantos datos logro leer: si no son exactamente 3, esta mal escrita.
   La variable 'extra' atrapa cualquier letra que sobre al final ("14:30:00x"): si
   aparece, sscanf devuelve 4 y tambien lo tomo como error.
   Reviso que los numeros esten en rango (horas hasta 23, minutos y segundos hasta 59)
   ANTES de pasarlos a uint8_t. Si no, un 256 se volveria 0 al pasarlo y pareceria bueno. */
static void cmd_time(const cmd_t *cmd)
{
    char msg[48];                 /* la respuesta */
    unsigned int h, m, s;         /* horas, minutos y segundos que escribieron */
    char extra;                   /* atrapa una letra de mas al final */
    rtc_datetime_t now;           /* aqui el RTC deja la hora leida */

    if (cmd->argc == 1U) {
        /* "hora hh:mm:ss" pone la hora; "hora" sola la lee.
           sscanf devuelve cuantos numeros leyo. 'extra' detecta letras de mas ("10:20:30x") */
        /* reviso el rango ANTES de pasar a uint8_t: si no, 256 se volveria 0 */
        if ((sscanf(cmd->argv[0], "%u:%u:%u%c", &h, &m, &s, &extra) != 3) ||   /* no tiene la forma hh:mm:ss */
            (h > 23U) || (m > 59U) || (s > 59U) ||                              /* o algun numero se pasa */
            !rtc_set_time((uint8_t)h, (uint8_t)m, (uint8_t)s)) {               /* o el DS1307 no la acepto */
            reply(rtc_is_ok() ? "uso: hora <hh:mm:ss>  (00:00:00 a 23:59:59)"   /* si el RTC responde, el error fue al escribir */
                              : RTC_ERROR_TEXT);                                /* si no, el problema es el RTC */
            return;
        }
    } else if (cmd->argc != 0U) {                       /* mas de una palabra */
        reply("uso: hora | hora <hh:mm:ss>");
        return;
    }
    if (!rtc_get(&now)) {                               /* leo la hora del DS1307 (tambien despues de ponerla) */
        reply(RTC_ERROR_TEXT);                          /* no contesto */
        return;
    }
    (void)snprintf(msg, sizeof msg, "hora: %02u:%02u:%02u", now.hours, now.minutes, now.seconds);   /* %02u: dos cifras con cero adelante */
    reply(msg);
}

/* "fecha": lee o pone la fecha del DS1307 (punto 3c). Funciona igual que "hora":
     fecha            solo la lee
     fecha 06/12/26   la pone y despues la lee
   El ano se escribe con dos cifras (26 = 2026), porque el DS1307 solo guarda 00 a 99.
   Aqui solo reviso que los numeros no se pasen. Si la fecha no existe (por ejemplo
   31/02), la rechaza rtc_set_date() en rtc.c, que sabe cuantos dias tiene cada mes.
   El dia de la semana no lo escribo yo: lo calcula rtc.c. */
static void cmd_date(const cmd_t *cmd)
{
    char msg[48];                 /* la respuesta */
    unsigned int d, m, y;         /* dia, mes y ano que escribieron */
    char extra;                   /* atrapa una letra de mas al final */
    rtc_datetime_t now;           /* aqui el RTC deja la fecha leida */

    if (cmd->argc == 1U) {
        /* "fecha dd/mm/aa" pone la fecha; "fecha" sola la lee */
        if ((sscanf(cmd->argv[0], "%u/%u/%u%c", &d, &m, &y, &extra) != 3) ||   /* no tiene la forma dd/mm/aa */
            (d > 31U) || (m > 12U) || (y > 99U) ||                              /* algun numero se pasa */
            !rtc_set_date((uint8_t)d, (uint8_t)m, (uint8_t)y)) {               /* o la fecha no existe (31/02) o fallo el RTC */
            reply(rtc_is_ok() ? "uso: fecha <dd/mm/aa>  (fecha valida, aa = 00..99)"
                              : RTC_ERROR_TEXT);
            return;
        }
    } else if (cmd->argc != 0U) {                       /* mas de una palabra */
        reply("uso: fecha | fecha <dd/mm/aa>");
        return;
    }
    if (!rtc_get(&now)) {                               /* leo la fecha del DS1307 */
        reply(RTC_ERROR_TEXT);
        return;
    }
    (void)snprintf(msg, sizeof msg, "fecha: %s %02u/%02u/20%02u",           /* por ejemplo "fecha: domingo 06/12/2026" */
                   rtc_weekday_name(now.weekday), now.day, now.month, now.year);
    reply(msg);
}

/* "acel": el acelerometro MPU-6050 (punto 3d). Tiene tres formas:
     acel ahora      muestra el ultimo dato que llego (el sensor manda 1000 por segundo)
     acel capturar   empieza a llenar los tres arreglos de 512 datos (x, y, z)
     acel mostrar    manda los datos capturados a CoolTerm (todos, o solo x, y o z)
   Si el sensor no contesto al arrancar, aviso el error y reviso los cables.

   COMO PASO DE CUENTAS A g
   El sensor no da los datos en g: los da en "cuentas". Con la escala de +-2 g que uso,
   16384 cuentas = 1 g. Para mostrarlo en milesimas de g (mg) hago:
       mg = cuentas x 1000 / 16384
   Ejemplo: la placa quieta sobre la mesa da z = 16384 cuentas = 1000 mg = 1 g (la gravedad).

   "acel capturar" no espera a que termine: solo la pone en marcha y responde
   "capturando...". Los datos llegan solos por interrupciones durante ~0,5 s, y el aviso
   de "captura lista" lo manda despues commands_capture_done().

   "acel mostrar" tampoco manda los datos aqui: solo revisa que haya una captura completa,
   manda el encabezado y anota el pedido. Los datos los manda commands_dump_step() por
   pedazos (ver arriba). */
static void cmd_acc(const cmd_t *cmd)
{
    char msg[112];                /* la respuesta */
    int16_t x, y, z;              /* el ultimo dato de cada eje, en cuentas */

    if (!mpu_is_ok()) {                                                    /* si el MPU no contesto al arrancar */
        reply("error: el MPU-6050 no responde (revise SCL=PB8, SDA=PB7, INT=PC2)");
        return;
    }
    if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "ahora") == 0)) {      /* "acel ahora" */
        mpu_get_latest(&x, &y, &z);                                        /* copio el ultimo dato */
        (void)snprintf(msg, sizeof msg,
                       "X %d  Y %d  Z %d cuentas | X %ld  Y %ld  Z %ld mg | perdidas %lu",
                       x, y, z,                                            /* en cuentas del sensor */
                       ((long)x * 1000L) / ACC_LSB_PER_G, ((long)y * 1000L) / ACC_LSB_PER_G,   /* en milesimas de g: */
                       ((long)z * 1000L) / ACC_LSB_PER_G, (unsigned long)mpu_get_missed());    /* cuentas x 1000 / 16384 */
        reply(msg);
    } else if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "capturar") == 0)) {   /* "acel capturar" */
        if (mpu_capture_start()) {                                         /* arranca a llenar los arreglos */
            reply("acel: capturando 512 datos a 1 kHz...");                /* el aviso de "lista" llega despues (STATE_ACC_DONE) */
        } else {
            reply("error: ya hay una captura en curso");                   /* ya estaba capturando */
        }
    } else if (((cmd->argc == 1U) || (cmd->argc == 2U)) && (strcmp(cmd->argv[0], "mostrar") == 0)) {   /* "acel mostrar ..." */
        uint8_t axes;                                                      /* los ejes que pidieron */

        if ((cmd->argc == 1U) || (strcmp(cmd->argv[1], "todo") == 0)) {    /* sin eje, o "todo" */
            axes = AXIS_X | AXIS_Y | AXIS_Z;                               /* los tres */
        } else if (strcmp(cmd->argv[1], "x") == 0) {                       /* solo x */
            axes = AXIS_X;
        } else if (strcmp(cmd->argv[1], "y") == 0) {                       /* solo y */
            axes = AXIS_Y;
        } else if (strcmp(cmd->argv[1], "z") == 0) {                       /* solo z */
            axes = AXIS_Z;
        } else {                                                           /* otra palabra */
            reply("uso: acel mostrar [x|y|z|todo]");
            return;
        }
        if (!acc_have_data || mpu_capture_running()) {                     /* no hay captura, o va por la mitad */
            reply("error: primero haga acel capturar y espere el aviso");
            return;
        }
        (void)snprintf(msg, sizeof msg, "n%s%s%s   (cuentas, %d = 1 g, 1 dato por ms)",   /* el encabezado del CSV */
                       ((axes & AXIS_X) != 0U) ? ",x" : "",                /* pongo ",x" solo si lo pidieron */
                       ((axes & AXIS_Y) != 0U) ? ",y" : "",
                       ((axes & AXIS_Z) != 0U) ? ",z" : "", ACC_LSB_PER_G);
        reply(msg);
        dump_axes = axes;                /* guardo que ejes mandar */
        dump_index = 0U;                 /* empiezo por el dato 0 */
        dump_on = true;                  /* la FSM lo va mandando por pedazos */
    } else {                                                               /* cualquier otra forma */
        reply("uso: acel ahora | acel capturar | acel mostrar [x|y|z|todo]");
    }
}

/* "servo": el servo MG995 (punto 3e). Tiene cuatro formas:
     servo                  solo muestra como esta
     servo angulo 0..180    lo mueve a ese angulo, en grados
     servo pulso 500..2500  le pone ese ancho de pulso, en microsegundos
     servo barrido si|no    prende o apaga el ir y venir automatico
   Con "servo pulso" cambio el ancho de pulso desde CoolTerm. La frecuencia no se puede
   cambiar: queda fija en 50 Hz, como recomienda la hoja tecnica del MG995, y solo la
   muestro en la respuesta para que se vea.
   Si el numero no es valido (no es numero o se sale del rango), respondo "uso: ...".
   Al final respondo como quedo. Ejemplo: "servo: 90 grados, pulso 1500 us, 50 Hz, barrido no". */
static void cmd_servo(const cmd_t *cmd)
{
    char msg[64];                 /* la respuesta */
    uint32_t value;               /* el numero que escribieron */

    if (cmd->argc == 0U) {                                                    /* "servo" solo */
        /* solo mostrar */
    } else if ((cmd->argc == 2U) && (strcmp(cmd->argv[0], "angulo") == 0)) { /* "servo angulo N" */
        if (!parse_u32(cmd->argv[1], &value) || !servo_set_angle(value)) {   /* no es numero o se pasa de 180 */
            reply("uso: servo angulo <0..180>");
            return;
        }
    } else if ((cmd->argc == 2U) && (strcmp(cmd->argv[0], "pulso") == 0)) {  /* "servo pulso N" */
        if (!parse_u32(cmd->argv[1], &value) || !servo_set_pulse_us(value)) {   /* no es numero o fuera de 500..2500 */
            reply("uso: servo pulso <500..2500>");
            return;
        }
    } else if ((cmd->argc == 2U) && (strcmp(cmd->argv[0], "barrido") == 0)) {   /* "servo barrido ..." */
        if (strcmp(cmd->argv[1], "si") == 0) {                                 /* lo prendo */
            servo_sweep_enable(true);
        } else if (strcmp(cmd->argv[1], "no") == 0) {                          /* lo apago */
            servo_sweep_enable(false);
        } else {
            reply("uso: servo barrido <si|no>");
            return;
        }
    } else {                                                                   /* cualquier otra forma */
        reply("uso: servo | servo angulo <0..180> | servo pulso <500..2500> | servo barrido <si|no>");
        return;
    }
    (void)snprintf(msg, sizeof msg, "servo: %lu grados, pulso %lu us, %lu Hz, barrido %s",   /* muestro como quedo */
                   (unsigned long)servo_get_angle(), (unsigned long)servo_get_pulse_us(),
                   (unsigned long)SERVO_PWM_HZ, servo_sweep_is_on() ? "si" : "no");
    reply(msg);
}

/* "i2c buscar": averigua que modulos estan conectados en cada bus I2C.
 * En I2C cada modulo tiene una direccion (un numero). Este comando "llama" a cada
 * direccion posible, de 0x08 a 0x77, y anota cuales contestan. Es como pasar lista.
 * Sirve para probar el montaje: si un modulo esta mal cableado, no aparece en la lista.
 * Lo que debe salir:
 *   I2C1: 0x3C (OLED) y 0x68 (MPU-6050)
 *   I2C2: 0x50 (EEPROM AT24C32, viene en el Tiny RTC) y 0x68 (DS1307)
 * Antes de buscar reviso dos cosas:
 *   - que no haya una captura del acelerometro andando, porque usa el I2C1;
 *   - que el I2C1 no este trabado (una linea pegada en 0). Si lo esta, lo destrabo primero.
 * Al final muestro un resumen de los tres modulos que importan: ok o FALTA.
 * Los arreglos found1 y found2 son static para que no ocupen la pila (la memoria
 * temporal de las funciones), que es pequena: son 256 casillas entre los dos. */
static void cmd_i2c(const cmd_t *cmd)
{
    static bool found1[128];      /* found1[dir] = true si alguien contesto en esa direccion del I2C1 */
    static bool found2[128];      /* lo mismo para el I2C2. static: no ocupan la pila */
    char msg[96];                 /* el resumen final */

    if ((cmd->argc != 1U) || (strcmp(cmd->argv[0], "buscar") != 0)) {   /* solo acepto "i2c buscar" */
        reply("uso: i2c buscar");
        return;
    }
    if (mpu_capture_running()) {                                        /* el I2C1 esta ocupado capturando */
        reply("error: espere a que termine acel capturar");
        return;
    }
    if (i2c1_line_busy()) {             /* una linea del I2C1 esta pegada en 0 */
        i2c1_mark_failed();             /* I2C1 trabado: lo destrabo antes de escanear */
        i2c_bus_service();              /* aqui se hace el destrabe */
    }
    uart_send_text("I2C1 (SCL PB8, SDA PB7, 400 kHz, 3.3 V):\r\n");
    scan_bus(&hi2c1, true, found1);                                     /* recorro el I2C1 */
    uart_send_text("I2C2 (SCL PB10, SDA PB9, 100 kHz, 5 V):\r\n");
    scan_bus(&hi2c2, false, found2);                                    /* recorro el I2C2 */
    (void)snprintf(msg, sizeof msg, "resultado: MPU-6050 %s, OLED %s, DS1307 %s",   /* resumen de los tres que importan */
                   found1[0x68] ? "ok" : "FALTA",
                   found1[0x3C] ? "ok" : "FALTA",
                   found2[0x68] ? "ok" : "FALTA");
    reply(msg);
}

/* "pantalla": cambia lo que muestra la OLED (punto 8).
 *   pantalla reloj   dia, fecha y hora
 *   pantalla bolita  la bolita (la inclinacion de ese momento queda como "plano")
 *   pantalla servo   angulo, pulso y barrido del servo
 *   pantalla acel    los tres ejes del acelerometro en g
 * Sin palabra, solo dice cual esta.
 * Esta funcion no dibuja nada: solo le dice a display.c cual pantalla quiero. El dibujo
 * lo hace display.c la proxima vez que la maquina de estados refresque la OLED.
 * Al final respondo cual pantalla quedo puesta. */
static void cmd_screen(const cmd_t *cmd)
{
    if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "reloj") == 0)) {          /* "pantalla reloj" */
        display_set_screen(DISPLAY_CLOCK);
    } else if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "bolita") == 0)) {  /* "pantalla bolita" */
        display_set_screen(DISPLAY_BALL);
    } else if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "servo") == 0)) {   /* "pantalla servo" */
        display_set_screen(DISPLAY_SERVO);
    } else if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "acel") == 0)) {    /* "pantalla acel" */
        display_set_screen(DISPLAY_ACC);
    } else if (cmd->argc != 0U) {                                             /* otra palabra */
        reply("uso: pantalla | pantalla reloj | pantalla bolita | pantalla servo | pantalla acel");
        return;
    }
    if (display_get_screen() == DISPLAY_BALL) {                               /* digo cual quedo */
        reply("pantalla: bolita (la inclinacion de ahora es el plano; incline la placa)");
    } else if (display_get_screen() == DISPLAY_SERVO) {
        reply("pantalla: servo (angulo, pulso y barrido)");
    } else if (display_get_screen() == DISPLAY_ACC) {
        reply("pantalla: acel (ejes x, y, z en g)");
    } else {
        reply("pantalla: reloj (dia, fecha y hora)");
    }
}

/* 4. AYUDANTES DE "i2c buscar" */

/* Recorre un bus I2C y anota quien contesta.
 * Las direcciones I2C tienen 7 bits (de 0x00 a 0x7F), pero las de 0x00 a 0x07 y de
 * 0x78 a 0x7F estan reservadas para usos especiales. Por eso solo pregunto de 0x08 a 0x77.
 * Para cada direccion, i2c_bus_probe() manda la direccion y mira si alguien responde
 * "aqui estoy" (en I2C esa respuesta se llama ACK). Hay tres resultados posibles:
 *   - HAL_OK: alguien contesto. Lo anoto y muestro su direccion y su nombre.
 *   - HAL_BUSY en el I2C2: el bus se quedo trabado. Lo destrabo UNA vez y repito la
 *     misma direccion (por eso el addr--: el for le vuelve a sumar 1).
 *   - HAL_BUSY otra vez: las lineas no suben, seguramente hay un cable a GND o falta la
 *     resistencia de pull-up. Paro, porque cada pregunta esperaria 25 ms y seria muy lento.
 * Si nadie contesto en todo el bus, aviso que revise los cables. */
static void scan_bus(I2C_HandleTypeDef *bus, bool is_i2c1, bool found[128])
{
    char msg[80];                 /* un renglon por cada equipo encontrado */
    uint32_t count = 0U;          /* cuantos contestaron */
    bool recovered = false;       /* si ya intente destrabar el I2C2 (solo lo hago una vez) */
    HAL_StatusTypeDef status;     /* lo que contesta la HAL en cada direccion */

    for (uint32_t i = 0U; i < 128U; i++) {           /* borro los resultados anteriores */
        found[i] = false;
    }
    for (uint8_t addr = 0x08U; addr <= 0x77U; addr++) {   /* pregunto en cada direccion */
        status = i2c_bus_probe(bus, addr);                 /* mando la direccion y miro si alguien responde ACK */
        if (status == HAL_OK) {                            /* alguien contesto */
            found[addr] = true;                            /* lo anoto */
            count++;
            (void)snprintf(msg, sizeof msg, "  0x%02X  %s\r\n", addr, device_name(is_i2c1, addr));   /* direccion y nombre */
            uart_send_text(msg);
        } else if ((status == HAL_BUSY) && !is_i2c1 && !recovered) {
            i2c2_recover();             /* BUSY pegado: destrabo el I2C2 una vez */
            recovered = true;
            addr--;                     /* y repito esta misma direccion */
        } else if (status == HAL_BUSY) {
            /* la linea no sube: cada pregunta esperaria 25 ms, mejor paro aqui */
            uart_send_text("  bus trabado: SDA o SCL pegado a GND, o sin pull-up\r\n");
            return;
        }
    }
    if (count == 0U) {                                     /* no contesto nadie en todo el bus */
        uart_send_text("  nadie contesto (revise VCC, GND, SCL y SDA)\r\n");
    }
}

/* Devuelve el nombre del modulo que normalmente esta en esa direccion de ese bus.
 * Tambien reconozco dos casos de error comunes: una OLED en 0x3D o un MPU en 0x69.
 * Esos modulos se pueden configurar en otra direccion, y si llegan asi el codigo no los
 * encontraria; con este mensaje se que tengo que revisar como vienen configurados. */
static const char *device_name(bool is_i2c1, uint8_t addr)
{
    if (is_i2c1) {                                   /* en el I2C1 */
        switch (addr) {
        case 0x3CU: return "OLED SSD1306";
        case 0x3DU: return "OLED SSD1306 en 0x3D (el codigo espera 0x3C)";      /* algunas OLED vienen en 0x3D */
        case 0x68U: return "MPU-6050";
        case 0x69U: return "MPU-6050 con AD0 = 1 (el codigo espera 0x68)";      /* si el pin AD0 esta en 1 */
        default:    return "desconocido";
        }
    }
    switch (addr) {                                  /* en el I2C2 */
    case 0x50U: return "EEPROM AT24C32 del Tiny RTC (no se usa)";
    case 0x68U: return "DS1307";
    default:    return "desconocido";
    }
}

/* 5. AYUDANTES GENERALES */

/* Convierte un texto en un numero sin signo ("90" -> 90).
 * Lo que llega de CoolTerm son letras, no numeros: "90" son las letras '9' y '0'. Para
 * usarlo como numero hay que convertirlo, y para eso uso strtoul().
 * Devuelve false si el texto no es un numero valido:
 *   - "abc" o "-5": no empiezan con un digito;
 *   - "12x": strtoul lee el 12 pero se detiene en la 'x'; si sobro algo, lo rechazo.
 * El numero lo devuelvo por el puntero 'value' (escribo directo en la variable de quien
 * me llamo), porque el return ya lo uso para decir si salio bien o mal. */
static bool parse_u32(const char *text, uint32_t *value)
{
    char *end = NULL;             /* strtoul me dice aqui donde dejo de leer */
    unsigned long v;              /* el numero leido */

    if ((text[0] < '0') || (text[0] > '9')) {   /* tiene que empezar con un digito (asi rechazo "-5") */
        return false;
    }
    v = strtoul(text, &end, 10);                /* convierto el texto a numero en base 10 */
    if (*end != '\0') {                         /* si sobraron letras despues del numero ("12x")... */
        return false;                           /* ...no es un numero valido */
    }
    *value = (uint32_t)v;                       /* lo devuelvo por el puntero */
    return true;
}

/* Manda una respuesta de un renglon: el texto y despues el salto de linea ("\r\n").
 * La uso en todos los comandos para no tener que escribir el salto de linea cada vez. */
static void reply(const char *text)
{
    uart_send_text(text);         /* el texto */
    uart_send_text("\r\n");       /* y el salto de linea */
}
