/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * cmd_parser.h: separa la linea en palabras para saber que comando es.
 *
 * Por ejemplo "servo angulo 90" queda como: comando = servo, palabras = "angulo", "90".
 *
 * Aqui estan dos cosas que usan varios archivos:
 *   - cmd_id_t: la lista de todos los comandos, cada uno con un nombre.
 *   - cmd_t: el "paquete" donde queda un comando ya separado en palabras.
 * uart.c llena el paquete con cmd_parse() y se lo pasa a commands.c para ejecutarlo.
 */

/* GUARDA DE INCLUSION
 * Evita que el compilador lea este archivo dos veces si varios archivos lo incluyen. */
#ifndef CMD_PARSER_H      /* guarda de inclusion: solo leo este archivo una vez */
#define CMD_PARSER_H

/* LIBRERIAS */
#include <stdbool.h>      /* el tipo bool */
#include <stdint.h>       /* el tipo uint8_t */

/* CONSTANTES */
#define CMD_MAX_ARGS  4U   /* cuantas palabras acepto despues del comando */

/* TIPOS */

/* Un nombre para cada comando. El enum le da un numero a cada nombre (CMD_HELP = 0,
   CMD_INFO = 1, ...). Uso los nombres porque se leen mejor que los numeros.
   commands_execute() mira este nombre para saber que hacer. */
typedef enum {
    CMD_HELP,       /* "help" */
    CMD_INFO,       /* "info": velocidades de reloj, para verificar los 100 MHz */
    CMD_MCO,        /* "mco ..." */
    CMD_TIME,       /* "hora ..." */
    CMD_DATE,       /* "fecha ..." */
    CMD_ACC,        /* "acel ..." */
    CMD_SERVO,      /* "servo ..." */
    CMD_I2C,        /* "i2c buscar": quien contesta en cada bus */
    CMD_SCREEN,     /* "pantalla ...": que pantalla muestra la OLED */
    CMD_UNKNOWN     /* la primera palabra no esta en la tabla */
} cmd_id_t;

/* El comando ya separado en palabras. Las palabras no se copian a otro lado: argv solo
   guarda donde empieza cada una dentro de la linea original. Ejemplo con "servo angulo 90":
     id = CMD_SERVO, name = "servo", argc = 2, argv[0] = "angulo", argv[1] = "90" */
typedef struct {
    cmd_id_t    id;                    /* que comando es (de la lista de arriba) */
    const char *name;                  /* la primera palabra, tal cual */
    uint8_t     argc;                  /* cuantas palabras hay despues del comando */
    const char *argv[CMD_MAX_ARGS];    /* las palabras despues del comando: argv[0], argv[1]... */
    bool        too_many_args;         /* true si escribieron mas de 4 palabras despues del comando */
} cmd_t;

/* FUNCIONES QUE OFREZCO */

/* Separa 'line' en palabras y deja el resultado en 'cmd'. Devuelve false si la linea
   estaba vacia (por ejemplo, si solo di Enter). La llama uart.c cuando llega el Enter. */
bool cmd_parse(char *line, cmd_t *cmd);

#endif                    /* fin de la guarda */
