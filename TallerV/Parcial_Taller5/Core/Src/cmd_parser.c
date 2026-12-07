/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * cmd_parser.c: separa la linea en palabras y busca cual comando es (igual que en la
 * Tarea 3, con la tabla de comandos del parcial). No usa nada de la placa, es solo texto.
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * Cuando escribo en CoolTerm "servo angulo 90" y doy Enter, a la placa le llega un texto
 * todo seguido. Este archivo lo parte en palabras y averigua que comando es:
 *     "servo angulo 90"  ->  comando = servo,  datos = "angulo" y "90"
 * No ejecuta nada: solo ordena el texto. El que hace el comando es commands.c.
 * Lo separe asi para que cada archivo haga una sola cosa: este entiende el texto y
 * commands.c sabe que hacer con el.
 *
 * QUIEN LLAMA A QUIEN
 * cmd_parse() <- la llama line_execute() (uart.c) cuando llega el Enter
 */

/* LIBRERIAS */
#include <string.h>          /* strcmp(): compara dos textos */
#include "cmd_parser.h"      /* mis tipos (cmd_t, cmd_id_t) y mi prototipo */

/* TABLA DE COMANDOS
 * Cada fila de la tabla une una palabra con el numero de su comando. Asi, para saber
 * que comando es, solo busco la palabra en la tabla. Si quiero agregar un comando nuevo,
 * agrego una fila aqui (y su caso en commands.c), sin tocar el resto del codigo. */
typedef struct {
    const char *name;        /* la palabra que escribe el usuario */
    cmd_id_t    id;          /* el comando que le corresponde */
} cmd_entry_t;

/* La lista de comandos. Es const (no cambia nunca), asi que queda guardada en la Flash
 * junto al programa y no gasta memoria RAM. */
static const cmd_entry_t cmd_table[] = {
    { "help",     CMD_HELP   },   /* la lista de comandos (el examen lo pide como "help") */
    { "info",     CMD_INFO   },   /* las velocidades de reloj */
    { "mco",      CMD_MCO    },   /* el pin MCO1 */
    { "hora",     CMD_TIME   },   /* leer o poner la hora */
    { "fecha",    CMD_DATE   },   /* leer o poner la fecha */
    { "acel",     CMD_ACC    },   /* el acelerometro */
    { "servo",    CMD_SERVO  },   /* el servo */
    { "i2c",      CMD_I2C    },   /* buscar equipos en los buses */
    { "pantalla", CMD_SCREEN },   /* cambiar la pantalla de la OLED */
};

/* Cuantas filas tiene la tabla. sizeof da el tamano en bytes: el tamano de toda la
 * tabla dividido entre el tamano de una fila da el numero de filas (9).
 * Asi, si agrego una fila, este numero se actualiza solo. */
#define CMD_TABLE_LEN (sizeof cmd_table / sizeof cmd_table[0])

/* PROTOTIPOS */
static bool is_separator(char c);   /* true si la letra separa palabras (esta al final del archivo) */

/* 1. SEPARAR Y BUSCAR EL COMANDO
 * QUE HACE: parte la linea en palabras y averigua que comando es.
 * QUE RECIBE: la linea que escribi (line) y un lugar donde dejar el resultado (cmd).
 * QUE DEVUELVE: false si la linea estaba vacia (solo Enter); true si habia algo.
 *
 * COMO SEPARO LAS PALABRAS (paso 1)
 * En C, un texto termina donde hay un '\0'. Aprovecho eso: recorro la linea letra por
 * letra y cada espacio lo cambio por '\0'. Asi la linea queda cortada en pedacitos y
 * cada palabra queda como un texto aparte. No copio las letras a otro lado: solo anoto
 * en words[] donde empieza cada palabra. Ejemplo:
 *     antes:   s e r v o _ a n g u l o _ 9 0 \0
 *     despues: s e r v o \0 a n g u l o \0 9 0 \0
 *              ^words[0]    ^words[1]      ^words[2]
 * Si hay varios espacios seguidos, no pasa nada: todos se vuelven '\0'.
 * Acepto el comando y hasta 4 palabras mas. Si hay mas, lo marco como error.
 *
 * COMO BUSCO EL COMANDO (paso 2)
 * Comparo la primera palabra con cada fila de la tabla. Si la encuentro, guardo su
 * numero. Si no, queda como CMD_UNKNOWN y commands.c avisa "comando desconocido".
 *
 * LOS DATOS DEL COMANDO (paso 3)
 * Las demas palabras son los datos. Los dejo en argv[] y cuantos son en argc:
 *     "servo angulo 90"  ->  argc = 2, argv[0] = "angulo", argv[1] = "90"
 */
bool cmd_parse(char *line, cmd_t *cmd)
{
    const char *words[CMD_MAX_ARGS + 1U];   /* donde empieza cada palabra: el comando + hasta 4 mas */
    uint8_t word_count = 0U;                /* cuantas palabras llevo */
    char *cursor = line;                    /* la letra que estoy mirando; empieza en la primera */

    cmd->too_many_args = false;             /* todavia no hay demasiadas palabras */

    /* 1. Separo la linea en palabras */
    while (*cursor != '\0') {                    /* recorro hasta llegar al final del texto */
        if (is_separator(*cursor)) {             /* si es un espacio... */
            *cursor = '\0';                      /* ...lo cambio por fin de texto: asi termina la palabra anterior */
            cursor++;                            /* y paso a la siguiente letra */
        } else if (word_count == (CMD_MAX_ARGS + 1U)) {   /* ya tengo 5 palabras y empieza otra */
            cmd->too_many_args = true;           /* lo marco como error */
            break;                               /* y dejo de separar */
        } else {                                 /* aqui empieza una palabra nueva */
            words[word_count] = cursor;          /* anoto donde empieza */
            word_count++;                        /* una palabra mas */
            while ((*cursor != '\0') && !is_separator(*cursor)) {   /* avanzo hasta el final de la palabra */
                cursor++;
            }
        }
    }
    if (word_count == 0U) {                      /* la linea estaba vacia (solo Enter o espacios) */
        return false;                            /* no hay comando */
    }

    /* 2. Busco la primera palabra en la tabla */
    cmd->name = words[0];                        /* guardo la palabra tal cual (para el mensaje de error si no existe) */
    cmd->id = CMD_UNKNOWN;                       /* supongo que no la conozco... */
    for (uint32_t i = 0U; i < CMD_TABLE_LEN; i++) {      /* ...y reviso fila por fila */
        if (strcmp(words[0], cmd_table[i].name) == 0) {  /* strcmp da 0 si los dos textos son iguales */
            cmd->id = cmd_table[i].id;                   /* la encontre: guardo que comando es */
            break;                                       /* y dejo de buscar */
        }
    }

    /* 3. Las demas palabras son los datos del comando */
    cmd->argc = (uint8_t)(word_count - 1U);      /* cuantos datos hay: todas las palabras menos la primera */
    for (uint8_t i = 0U; i < cmd->argc; i++) {   /* las paso una por una (solo donde empiezan, no las letras) */
        cmd->argv[i] = words[i + 1U];            /* argv[0] es la segunda palabra, argv[1] la tercera, y asi */
    }
    return true;                                 /* habia un comando */
}

/* 2. FUNCIONES INTERNAS */

/* Dice si una letra separa palabras. Cuento como separador el espacio, el tab y el
 * Enter (que puede llegar como '\r' o '\n'). */
static bool is_separator(char c)
{
    return (c == ' ') || (c == '\t') || (c == '\r') || (c == '\n');   /* true si es alguna de las cuatro */
}
