/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * oled.c: la pantalla OLED 0.96" de 4 pines (chip SSD1306, 128 x 64) por I2C1 (punto 8).
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * Es el "controlador" de la pantalla: sabe como prenderla, como dibujar letras, puntos y
 * cuadros, y como mandarle la imagen. Pero NO decide que se muestra: eso lo decide
 * display.c. Lo separe asi para que este archivo solo sepa "como dibujar" y display.c
 * solo sepa "que dibujar".
 * La pantalla tiene 128 x 64 puntitos (pixeles). Cada pixel solo puede estar prendido o
 * apagado (no hay colores).
 *
 * CONEXION (I2C1, el mismo bus del acelerometro; los pines los prepara i2c_bus.c)
 *   OLED   Nucleo
 *   GND -> GND         (riel GND)
 *   VCC -> 3V3         (riel +3V3; este modulo trae el orden GND VCC SCL SDA)
 *   SCL -> PB8  (tira de arriba, pin 8, AF4 = I2C1_SCL), en la columna del SCL del GY-521
 *   SDA -> PB7  (J1, pin 6, AF4 = I2C1_SDA), en la columna del SDA del GY-521
 * Comparte el bus con el MPU-6050 (direcciones distintas: 0x3C y 0x68). Mandar la
 * pantalla tarda ~25 ms; en ese tiempo el MPU no puede leer. Por eso:
 *   - antes de usar el bus pido el turno (i2c1_take_wait) y lo devuelvo al terminar
 *   - durante "acel capturar" la pantalla no se refresca (display.c)
 *
 * COMO SE DIBUJA
 * El SSD1306 no guarda la imagen pixel por pixel, sino en franjas. Divide la pantalla en
 * 8 franjas horizontales de 8 pixeles de alto, llamadas "paginas" (8 x 8 = 64 de alto).
 * Cada byte es una columnita de 8 pixeles dentro de una pagina: el bit 0 es el pixel de
 * arriba y el bit 7 el de abajo. Una pagina tiene 128 columnitas, asi que la imagen
 * completa son 128 x 8 = 1024 bytes.
 * No dibujo directo en la pantalla. Primero dibujo todo en un arreglo en la memoria del
 * micro (oled_fb, el "framebuffer", que es una copia de la pantalla). Cuando la imagen
 * esta lista, la mando completa de una sola vez con el DMA, sin que la CPU espere.
 * Es como dibujar en un cuaderno y despues mostrar la hoja terminada: asi no se ve la
 * pantalla parpadear mientras se dibuja.
 *
 * COMANDOS O PIXELES
 * A la pantalla le mando dos tipos de cosas: comandos (ordenes como "prendete" o "voy a
 * escribir en tal parte") y pixeles (la imagen). Para que sepa cual es cual, cada mensaje
 * I2C empieza con un byte de control:
 *   0x00 = lo que sigue son comandos       0x40 = lo que sigue son pixeles
 * Por eso uso HAL_I2C_Mem_Write con "registro" 0x00 o 0x40: la HAL manda ese byte primero.
 *
 * QUIEN LLAMA A QUIEN
 * oled_init()                          <- main(), al arrancar
 * oled_clear(), oled_print(), oled_print_big(),
 * oled_pixel(), oled_rect(), oled_send()  <- display_update() (display.c)
 * oled_tx_done()                       <- HAL_I2C_MemTxCpltCallback() (i2c_bus.c), cuando
 *                                         el DMA termino de mandar la imagen
 */
/* LIBRERIAS */
#include <string.h>          /* memset() */
#include "stm32f4xx_hal.h"   /* la HAL: HAL_I2C_Mem_Write(), HAL_I2C_Mem_Write_DMA() */
#include "oled.h"            /* mis propios prototipos y constantes */
#include "i2c_bus.h"          /* hi2c1 y el turno del bus */

/* CONSTANTES
 * La direccion de la pantalla en el bus, los dos bytes de control y los tiempos de espera.
 * La direccion 0x3C no la escojo yo: viene asi de fabrica en el modulo, porque su pin SA0
 * esta conectado a GND (con SA0 en 1 seria 0x3D). "i2c buscar" muestra cual tiene. */
#define OLED_ADDR        (0x3CU << 1)    /* direccion I2C del SSD1306 (0x78 escrita en 8 bits) */
#define OLED_CTRL_CMD    0x00U           /* byte de control: lo que sigue son comandos */
#define OLED_CTRL_DATA   0x40U           /* byte de control: lo que sigue son pixeles */
#define OLED_TIMEOUT     20U             /* ms, solo para los comandos cortos */
#define OLED_BUS_WAIT     3U             /* ms que espero el turno del I2C1 */
#define OLED_FB_SIZE     (OLED_WIDTH * OLED_LINES)    /* 1024 bytes */

/* VARIABLES
 * La imagen en memoria y dos marcas: si la pantalla contesto y si se esta mandando. */
static uint8_t oled_fb[OLED_FB_SIZE];    /* el framebuffer: la imagen en memoria, 1 bit por pixel */
static bool oled_ok = false;             /* true si la pantalla contesto al arrancar */
static volatile bool oled_busy = false;  /* true mientras el DMA manda la imagen (lo baja una interrupcion) */

/* LA LETRA (FUENTE)
 * Letras de 5 x 7 pixeles, del espacio (32) a la ~ (126). Cada letra son 5 columnas;
   en cada byte el bit 0 es el pixel de arriba. Entre letras dejo 1 columna vacia.
   Es const: queda en la Flash (475 bytes) y no gasta RAM. El comentario de cada
   renglon dice que letras son. */
static const uint8_t font5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00}, /*   ! " */
    {0x14,0x7F,0x14,0x7F,0x14}, {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62}, /* # $ % */
    {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00}, {0x00,0x1C,0x22,0x41,0x00}, /* & ' ( */
    {0x00,0x41,0x22,0x1C,0x00}, {0x08,0x2A,0x1C,0x2A,0x08}, {0x08,0x08,0x3E,0x08,0x08}, /* ) * + */
    {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00}, /* , - . */
    {0x20,0x10,0x08,0x04,0x02}, {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, /* / 0 1 */
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31}, {0x18,0x14,0x12,0x7F,0x10}, /* 2 3 4 */
    {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03}, /* 5 6 7 */
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00}, /* 8 9 : */
    {0x00,0x56,0x36,0x00,0x00}, {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14}, /* ; < = */
    {0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06}, {0x32,0x49,0x79,0x41,0x3E}, /* > ? @ */
    {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22}, /* A B C */
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01}, /* D E F */
    {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, /* G H I */
    {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40}, /* J K L */
    {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E}, /* M N O */
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46}, /* P Q R */
    {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F}, /* S T U */
    {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63}, /* V W X */
    {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00}, /* Y Z [ */
    {0x02,0x04,0x08,0x10,0x20}, {0x00,0x41,0x41,0x7F,0x00}, {0x04,0x02,0x01,0x02,0x04}, /* \ ] ^ */
    {0x40,0x40,0x40,0x40,0x40}, {0x00,0x01,0x02,0x04,0x00}, {0x20,0x54,0x54,0x54,0x78}, /* _ ` a */
    {0x7F,0x48,0x44,0x44,0x38}, {0x38,0x44,0x44,0x44,0x20}, {0x38,0x44,0x44,0x48,0x7F}, /* b c d */
    {0x38,0x54,0x54,0x54,0x18}, {0x08,0x7E,0x09,0x01,0x02}, {0x0C,0x52,0x52,0x52,0x3E}, /* e f g */
    {0x7F,0x08,0x04,0x04,0x78}, {0x00,0x44,0x7D,0x40,0x00}, {0x20,0x40,0x44,0x3D,0x00}, /* h i j */
    {0x7F,0x10,0x28,0x44,0x00}, {0x00,0x41,0x7F,0x40,0x00}, {0x7C,0x04,0x18,0x04,0x78}, /* k l m */
    {0x7C,0x08,0x04,0x04,0x78}, {0x38,0x44,0x44,0x44,0x38}, {0x7C,0x14,0x14,0x14,0x08}, /* n o p */
    {0x08,0x14,0x14,0x18,0x7C}, {0x7C,0x08,0x04,0x04,0x08}, {0x48,0x54,0x54,0x54,0x20}, /* q r s */
    {0x04,0x3F,0x44,0x40,0x20}, {0x3C,0x40,0x40,0x20,0x7C}, {0x1C,0x20,0x40,0x20,0x1C}, /* t u v */
    {0x3C,0x40,0x30,0x40,0x3C}, {0x44,0x28,0x10,0x28,0x44}, {0x0C,0x50,0x50,0x50,0x3C}, /* w x y */
    {0x44,0x64,0x54,0x4C,0x44}, {0x00,0x08,0x36,0x41,0x00}, {0x00,0x00,0x7F,0x00,0x00}, /* z { | */
    {0x00,0x41,0x36,0x08,0x00}, {0x08,0x04,0x08,0x10,0x08},                              /* } ~   */
};

/* PROTOTIPOS */
static bool oled_cmds(const uint8_t *cmds, uint16_t count);   /* manda comandos al SSD1306 */

/* 1. ARRANQUE
 * QUE HACE: prende la pantalla, la configura y la deja en negro.
 * CUANDO SE LLAMA: una vez, desde main(), despues de i2c_bus_init() y mpu_init().
 * QUE DEVUELVE: true si la pantalla contesto; false si no (el resto del programa sigue).
 * LOS PASOS:
 *   1. Espero 100 ms a que la pantalla se estabilice al recibir energia.
 *   2. Pido el turno del I2C1, porque el MPU ya esta leyendo a 1 kHz.
 *   3. Pregunto si hay alguien en la direccion 0x3C.
 *   4. Si contesta, le mando la lista de comandos de encendido (init_cmds). Cada comando
 *      es un numero que dice la hoja de datos del SSD1306: tamano de la pantalla, contraste,
 *      orientacion, etc. El ultimo (0xAF) la prende.
 *   5. Devuelvo el turno, borro la imagen y la mando: la pantalla queda en negro. */
bool oled_init(void)
{
    /* Secuencia de encendido del SSD1306 para 128 x 64 (hoja de datos del SSD1306) */
    static const uint8_t init_cmds[] = {
        0xAE,             /* pantalla apagada mientras configuro */
        0xD5, 0x80,       /* divisor del reloj interno: el valor recomendado */
        0xA8, 0x3F,       /* 64 renglones de pixeles (63 + 1) */
        0xD3, 0x00,       /* sin desplazamiento vertical */
        0x40,             /* la imagen empieza en el renglon 0 */
        0x8D, 0x14,       /* prendo la bomba de carga: la pantalla genera su propio voltaje */
        0x20, 0x00,       /* direccionamiento horizontal: al acabar una pagina pasa a la siguiente */
        0xA1,             /* espejo horizontal (para que no se vea al reves) */
        0xC8,             /* espejo vertical */
        0xDA, 0x12,       /* como estan cableados los renglones en las pantallas de 64 */
        0x81, 0xCF,       /* contraste */
        0xD9, 0xF1,       /* tiempo de precarga */
        0xDB, 0x40,       /* nivel de VCOMH */
        0xA4,             /* mostrar lo que hay en la memoria */
        0xA6,             /* normal (1 = pixel prendido) */
        0xAF              /* pantalla encendida */
    };

    HAL_Delay(100U);                         /* la pantalla necesita un momento al recibir energia */

    /* El MPU ya esta leyendo a 1 kHz: pido el turno del bus para la configuracion */
    if (!i2c1_take_wait(I2C1_OLED, OLED_BUS_WAIT)) {   /* espero el turno hasta 3 ms */
        oled_ok = false;                               /* no me lo dieron */
        return false;
    }
    if (HAL_I2C_IsDeviceReady(&hi2c1, OLED_ADDR, 2U, OLED_TIMEOUT) != HAL_OK) {   /* pregunto si hay alguien en 0x3C (2 intentos) */
        oled_ok = false;                     /* nadie contesto en 0x3C */
    } else {
        oled_ok = oled_cmds(init_cmds, sizeof init_cmds);   /* mando toda la secuencia de encendido */
    }
    i2c1_release();                          /* devuelvo el turno */
    if (oled_ok) {                           /* si prendio bien... */
        oled_clear();                        /* ...borro la imagen */
        (void)oled_send();                   /* y la mando: la pantalla queda en negro */
    }
    return oled_ok;
}

/* 2. CONSULTAS */

/* Dice si la pantalla contesto al arrancar (lo muestra "info") */
bool oled_is_ok(void)
{
    return oled_ok;
}

/* Dice si todavia se esta mandando la imagen anterior. display.c lo revisa antes de
   dibujar, porque si cambiara oled_fb mientras el DMA lo manda, saldria una imagen mezclada */
bool oled_is_busy(void)
{
    return oled_busy;
}

/* 3. DIBUJAR EN MEMORIA
 * Estas funciones solo cambian oled_fb[] (la copia en memoria). La pantalla de verdad no
 * cambia hasta que llamo a oled_send(). Asi puedo dibujar todo con calma y mostrarlo de una. */

/* Borra toda la imagen: pone los 1024 bytes en 0 (todos los pixeles apagados) */
void oled_clear(void)
{
    memset(oled_fb, 0, sizeof oled_fb);   /* pongo los 1024 bytes en 0 */
}

/* Escribe un texto en letra pequena (5 x 7 pixeles).
 * QUE RECIBE: el renglon (line, de 0 a 7), la columna en letras (column) y el texto.
 * COMO LO HACE: para cada letra del texto, busco sus 5 columnas en la tabla font5x7 y las
 *   copio al framebuffer, una al lado de la otra. Despues dejo una columna vacia para
 *   separarla de la siguiente letra. Cada letra ocupa 6 pixeles de ancho (5 + 1).
 * Como el renglon es una pagina entera (8 pixeles de alto) y la letra mide 7, cada letra
 *   cabe justo en un byte: copio la columna de la tabla tal cual, sin tener que partirla.
 * La tabla empieza en el espacio (codigo 32), por eso resto 32 para encontrar la letra.
 * Si la letra no esta en la tabla (por ejemplo una tilde), pongo '?'.
 * Si el texto no cabe, lo corto al llegar al borde derecho. */
void oled_print(uint8_t line, uint8_t column, const char *text)
{
    uint32_t x = (uint32_t)column * 6U;              /* 6 pixeles por letra (5 + 1 de espacio) */

    if (line >= OLED_LINES) {                        /* el renglon no existe */
        return;
    }
    while ((*text != '\0') && ((x + 5U) < OLED_WIDTH)) {   /* hasta el fin del texto o del ancho de la pantalla */
        uint8_t c = (uint8_t)*text;                  /* la letra que toca */
        if ((c < 32U) || (c > 126U)) {
            c = '?';                                 /* letra que no esta en la tabla */
        }
        for (uint32_t col = 0U; col < 5U; col++) {   /* copio sus 5 columnas */
            oled_fb[(line * OLED_WIDTH) + x + col] = font5x7[c - 32U][col];   /* la tabla empieza en el espacio (32) */
        }
        oled_fb[(line * OLED_WIDTH) + x + 5U] = 0x00U;   /* la columna vacia entre letras */
        x += 6U;                                     /* la siguiente letra va 6 pixeles a la derecha */
        text++;                                      /* paso a la siguiente letra del texto */
    }
}

/* Prende un solo pixel en la posicion (x, y).
 * Como la memoria esta en paginas de 8 pixeles, hay que encontrar el byte y el bit:
 *   - la pagina es y / 8 (division entera). Ejemplo: y = 20 -> pagina 2;
 *   - el bit dentro del byte es y % 8 (el residuo). Ejemplo: y = 20 -> bit 4.
 * Uso |= (o) para prender solo ese bit sin borrar los otros 7 pixeles del mismo byte.
 * Si el punto esta fuera de la pantalla, no hago nada (asi no escribo fuera del arreglo). */
void oled_pixel(uint8_t x, uint8_t y)
{
    if ((x >= OLED_WIDTH) || (y >= OLED_HEIGHT)) {   /* fuera de la pantalla: no hago nada */
        return;
    }
    oled_fb[((uint32_t)(y / 8U) * OLED_WIDTH) + x] |= (uint8_t)(1U << (y % 8U));   /* prendo solo ese bit */
}

/* Dibuja el borde de un rectangulo (no lo rellena).
 * Calculo donde quedan el lado derecho y el de abajo, y luego prendo pixel por pixel las
 * cuatro lineas: arriba, abajo, izquierda y derecha. Lo uso para el cuadro de la bolita
 * y para las barras de la pantalla servo y la pantalla acel. */
void oled_rect(uint8_t x, uint8_t y, uint8_t width, uint8_t height)
{
    uint8_t right  = (uint8_t)(x + width - 1U);     /* la columna del borde derecho */
    uint8_t bottom = (uint8_t)(y + height - 1U);    /* la fila del borde de abajo */

    for (uint8_t i = x; i <= right; i++) {           /* las dos lineas horizontales */
        oled_pixel(i, y);                  /* arriba */
        oled_pixel(i, bottom);             /* abajo */
    }
    for (uint8_t i = y; i <= bottom; i++) {          /* las dos lineas verticales */
        oled_pixel(x, i);                  /* izquierda */
        oled_pixel(right, i);              /* derecha */
    }
}

/* Escribe un texto en letra grande (el doble de alta y el doble de ancha).
 * La uso para la hora en la pantalla reloj, para que se lea de lejos.
 * No tengo otra tabla de letras grandes: estiro las pequenas.
 *   - Para hacerla el doble de ALTA: cada pixel de la columna lo repito dos veces hacia
 *     abajo. Una columna de 8 pixeles se vuelve de 16 (bit i -> bits 2i y 2i+1). Como 16
 *     pixeles no caben en una pagina, la parto en dos: la mitad de arriba va en 'line' y
 *     la de abajo en 'line + 1'.
 *   - Para hacerla el doble de ANCHA: cada columna la escribo dos veces seguidas.
 * Asi cada letra ocupa 10 pixeles de ancho, mas 2 de espacio = 12. */
void oled_print_big(uint8_t line, uint8_t x, const char *text)
{
    uint32_t px = x;                                 /* la columna de pixel donde va la letra */

    if ((line + 1U) >= OLED_LINES) {                 /* necesito dos renglones: line y line + 1 */
        return;
    }
    while ((*text != '\0') && ((px + 11U) < OLED_WIDTH)) {   /* hasta el fin del texto o de la pantalla */
        uint8_t c = (uint8_t)*text;                  /* la letra que toca */
        if ((c < 32U) || (c > 126U)) {
            c = '?';                                 /* letra que no esta en la tabla */
        }
        for (uint32_t col = 0U; col < 5U; col++) {   /* cada una de sus 5 columnas */
            uint8_t  narrow = font5x7[c - 32U][col]; /* la columna original (8 bits) */
            uint16_t tall = 0U;                      /* la columna estirada (16 bits) */
            for (uint32_t bit = 0U; bit < 8U; bit++) {          /* reviso cada bit */
                if ((narrow & (1U << bit)) != 0U) {             /* si ese pixel esta prendido... */
                    tall |= (uint16_t)(3U << (2U * bit));     /* el bit, dos veces */
                }
            }
            for (uint32_t twice = 0U; twice < 2U; twice++) {    /* cada columna la escribo 2 veces: doble de ancho */
                uint32_t pos = px + (2U * col) + twice;          /* la columna de pixel en la pantalla */
                oled_fb[(line * OLED_WIDTH) + pos]         = (uint8_t)(tall & 0xFFU);   /* mitad de arriba */
                oled_fb[((line + 1U) * OLED_WIDTH) + pos]  = (uint8_t)(tall >> 8);      /* mitad de abajo */
            }
        }
        px += 12U;                         /* 10 pixeles de letra + 2 de espacio */
        text++;                            /* la siguiente letra */
    }
}

/* 4. MANDAR LA IMAGEN
 * QUE HACE: manda la imagen que dibuje en oled_fb a la pantalla.
 * QUIEN LA LLAMA: display_update() (display.c), cuando termino de dibujar.
 * QUE DEVUELVE: true si el envio arranco; false si no se pudo (se intenta en el siguiente
 *   refresco, no pasa nada grave).
 * LOS PASOS:
 *   1. Si no hay pantalla o todavia se esta mandando la anterior, no hago nada.
 *   2. Pido el turno del I2C1. Espero maximo 3 ms; si el MPU lo tiene, se libera enseguida.
 *   3. Le digo a la pantalla en que parte voy a escribir: toda (columnas 0 a 127 y paginas
 *      0 a 7). Son solo 6 bytes y los mando esperando (~0,2 ms).
 *   4. Le pido al DMA que mande los 1024 bytes de la imagen. Eso tarda ~25 ms a 400 kHz,
 *      pero la CPU no espera: sigue con lo suyo mientras el DMA manda.
 * El turno no lo devuelvo aqui: lo devuelve i2c_bus.c cuando el DMA termina (o si hay error).
 * Mientras se manda, oled_busy queda en true para que nadie toque oled_fb. */
bool oled_send(void)
{
    static const uint8_t window[] = {
        0x21, 0x00, 0x7F,     /* columnas de 0 a 127 */
        0x22, 0x00, 0x07      /* paginas de 0 a 7 */
    };

    if (!oled_ok || oled_busy) {             /* no hay pantalla, o todavia esta mandando la anterior */
        return false;
    }
    if (!i2c1_take_wait(I2C1_OLED, OLED_BUS_WAIT)) {
        return false;                        /* el bus sigue ocupado: sera en el siguiente turno */
    }
    if (!oled_cmds(window, sizeof window)) { /* digo que voy a escribir toda la pantalla */
        i2c1_release();                      /* fallo: devuelvo el turno */
        i2c1_mark_failed();                  /* i2c_bus_service() revisa el bus */
        return false;
    }
    oled_busy = true;                        /* desde aqui no se puede tocar oled_fb */
    if (HAL_I2C_Mem_Write_DMA(&hi2c1, OLED_ADDR, OLED_CTRL_DATA, I2C_MEMADD_SIZE_8BIT,   /* control 0x40 + los 1024 bytes */
                              oled_fb, OLED_FB_SIZE) != HAL_OK) {                       /* el DMA los manda solo */
        oled_busy = false;                   /* no arranco */
        i2c1_release();                      /* devuelvo el turno */
        i2c1_mark_failed();                  /* y aviso para revisar el bus */
        return false;
    }
    return true;                             /* el DMA esta mandando; el turno lo devuelve el callback */
}

/* 5. AVISOS DE i2c_bus.c
 * i2c_bus.c me llama cuando el envio de la imagen termino, bien o mal. En los dos casos
 * bajo oled_busy, para que se pueda dibujar y mandar la siguiente imagen. */

/* La llama i2c_bus.c cuando el DMA termino de mandar la imagen: ya se puede dibujar otra */
void oled_tx_done(void)
{
    oled_busy = false;
}

/* La llama i2c_bus.c si el I2C1 tuvo un error mientras mandaba la imagen */
void oled_i2c_error(void)
{
    oled_busy = false;                       /* se vuelve a intentar en el siguiente refresco */
}

/* 6. FUNCIONES INTERNAS */

/* Manda una lista de comandos a la pantalla (con el byte de control 0x00 adelante).
 * Usa la funcion de la HAL que espera a que termine (sin DMA), porque son pocos bytes y
 * tarda muy poco. Devuelve true si la pantalla contesto. */
static bool oled_cmds(const uint8_t *cmds, uint16_t count)
{
    return HAL_I2C_Mem_Write(&hi2c1, OLED_ADDR, OLED_CTRL_CMD, I2C_MEMADD_SIZE_8BIT,   /* control 0x00 + los comandos */
                             (uint8_t *)cmds, count, OLED_TIMEOUT) == HAL_OK;          /* true si contesto */
}
