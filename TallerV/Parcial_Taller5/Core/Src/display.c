/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * display.c: arma lo que se ve en la OLED (punto 8). Hay cuatro pantallas para lo que
 * pide el examen, y se cambia con el comando "pantalla reloj", "pantalla bolita",
 * "pantalla servo" o "pantalla acel" (el examen dice que no todo tiene que aparecer a la vez).
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * Decide QUE se ve en la pantalla. oled.c sabe COMO dibujar (letras, puntos, cuadros);
 * este archivo usa esas funciones para armar cada pantalla con los datos del momento:
 * la hora del RTC, el angulo del servo o la inclinacion del acelerometro.
 * Cada cierto tiempo, la maquina de estados de main.c llama a display_update(), que
 * borra la imagen, dibuja la pantalla que este escogida y la manda a la OLED.
 *
 * COMO SE VE CADA PANTALLA
 *
 * PANTALLA "reloj" (se refresca cada 200 ms)      PANTALLA "bolita" (cada 40 ms)
 *   renglon 0        viernes            <- RTC            +--------+
 *   renglon 2-3   04/12/2026 (letras dobles)              |        |
 *   renglon 5-6    16:10:13  (letras dobles)              |   o    |
 *                                                         |        |
 *                                                         +--------+
 *                                              solo el cuadrado de 64 x 64 (en el centro)
 *                                              con la bolita <- sensor
 *
 * PANTALLA "servo" (cada 200 ms)  <- elemento de salida
 *   renglon 0          SERVO
 *   renglon 2-3    90 grados    (letras dobles)
 *   renglon 4      pulso 1500 us  50 Hz
 *   renglon 5      barrido: no
 *   renglon 6-7   [#####.....]  barra: que tan girado esta, de 0 a 180 grados
 *
 * PANTALLA "acel" (cada 200 ms)  <- sensor, en numeros
 *   renglon 0      ACELEROMETRO (g)
 *   renglon 1-2    X +0.02      (letras dobles)
 *   renglon 3-4    Y -0.01      (letras dobles)
 *   renglon 5-6    Z +0.98      (letras dobles: la placa quieta sobre la mesa marca ~1 g en Z)
 *   renglon 7      1 kHz  +-2 g
 *
 * CADA CUANTO SE REDIBUJA
 * El reloj, el servo y el acelerometro se redibujan cada 200 ms (5 veces por segundo).
 * Es suficiente: la hora cambia cada segundo y los numeros se alcanzan a leer.
 * La bolita va mas rapido, cada 40 ms (25 imagenes por segundo), para que se mueva suave,
 * como en un video. Mandar una imagen tarda ~25 ms, asi que con 40 ms entre imagenes
 * todavia queda tiempo libre en el bus para el acelerometro.
 *
 * SIN NUMEROS CON DECIMALES (sin float)
 * La aceleracion la paso a mili-g (milesimas de g: 1000 mg = 1 g) usando solo numeros
 * enteros:
 *   mg = cuentas x 1000 / 16 384      (16 384 cuentas = 1 g con rango +-2 g)
 * Asi evito los numeros con decimales (float), que gastan mas memoria y tiempo. Para
 * mostrar "0.98 g" separo la parte entera (980 / 1000 = 0) y los decimales (980 % 1000 = 980,
 * y me quedo con las dos primeras cifras: 98).
 *
 * DURANTE UNA CAPTURA NO SE REDIBUJA
 * Mientras corre "acel capturar" (0,5 s) no redibujo la pantalla. La OLED y el MPU-6050
 * comparten el I2C1, y mandar una imagen ocupa el bus ~25 ms. En ese tiempo se perderian
 * unos 25 datos del acelerometro. Durante la captura el bus es solo del acelerometro, y
 * apenas termina la pantalla vuelve a refrescarse.
 *
 * QUIEN LLAMA A QUIEN
 * display_update()      <- STATE_OLED (main.c), cada display_frame_ticks() tics de 20 ms
 * display_frame_ticks() <- la interrupcion del TIM4 (main.c)
 * display_set_screen()  <- el comando "pantalla" (commands.c)
 */

/* LIBRERIAS */
#include <stdio.h>           /* snprintf() */
#include <string.h>          /* strlen() */
#include "display.h"         /* mis propios prototipos y el tipo display_screen_t */
#include "oled.h"            /* las funciones para dibujar y mandar la imagen */
#include "rtc.h"             /* rtc_get(): la hora y la fecha */
#include "mpu6050.h"         /* mpu_get_latest(): el ultimo dato del acelerometro */
#include "ball.h"            /* la fisica de la bolita */
#include "servo.h"           /* el angulo, el pulso y el barrido del servo */

/* CONSTANTES
 * Cada cuanto se redibuja cada pantalla (en tics de 20 ms del TIM4) y donde van la barra
 * del servo y el cuadrado de la bolita (en pixeles). */
#define CLOCK_FRAME_TICKS  10U    /* 10 x 20 ms = 200 ms: la hora cambia cada segundo */
#define BALL_FRAME_TICKS    2U    /*  2 x 20 ms =  40 ms: lo mismo que DT_S de ball.c */
#define BAR_LEFT            4U    /* la barra del servo: 120 x 10 pixeles, centrada */
#define BAR_TOP            52U    /* empieza en el pixel 52 (renglones 6-7) */
#define BAR_WIDTH         120U    /* ancho de la barra */
#define BAR_HEIGHT         10U    /* alto de la barra */
#define BOX_LEFT           ((OLED_WIDTH - BALL_BOX_SIZE) / 2U)   /* 32: el cuadrado centrado */

/* VARIABLES
 * Solo una: cual pantalla esta escogida. */
static volatile display_screen_t screen = DISPLAY_CLOCK;   /* la pantalla actual. Arranca en el reloj.
                                                              volatile: la lee la interrupcion del TIM4 */

/* PROTOTIPOS */
static void draw_clock(void);                                /* dibuja la pantalla del reloj */
static void draw_ball(void);                                 /* dibuja la bolita */
static void draw_servo(void);                                /* dibuja la pantalla del servo */
static void draw_acc(void);                                  /* dibuja los tres ejes en g */
static void print_centered(uint8_t line, const char *text);  /* texto centrado en un renglon */
static int32_t to_mg(int16_t raw);                           /* cuentas -> mili-g */

/* 1. CAMBIAR Y CONSULTAR LA PANTALLA */

/* QUE HACE: cambia la pantalla que se muestra.
 * QUIEN LA LLAMA: el comando "pantalla ..." (commands.c).
 * Solo cambia la variable 'screen'. La pantalla nueva aparece en el siguiente refresco.
 * Si la pantalla nueva es la bolita, antes leo como esta inclinada la placa en ese momento
 * y se la paso a ball.c como "plano". Asi, si la mesa no esta perfectamente derecha, la
 * bolita igual arranca quieta en el centro y solo se mueve cuando yo inclino la placa. */
void display_set_screen(display_screen_t new_screen)
{
    int16_t x, y, z;                        /* el dato actual del acelerometro */

    if (new_screen == DISPLAY_BALL) {       /* si voy a la bolita... */
        mpu_get_latest(&x, &y, &z);         /* ...leo la inclinacion de ahora */
        ball_reset(to_mg(x), to_mg(y));     /* la inclinacion de ahora es el "plano" */
    }
    screen = new_screen;                    /* cambio de pantalla */
}

/* Dice cual pantalla esta escogida (la usa el comando "pantalla" para responder) */
display_screen_t display_get_screen(void)
{
    return screen;
}

/* Dice cada cuantos tics de 20 ms toca redibujar: 2 tics (40 ms) para la bolita y 10
 * tics (200 ms) para las demas. La usa la interrupcion del TIM4 (main.c) para saber
 * cuando levantar la bandera que pide redibujar. */
uint8_t display_frame_ticks(void)
{
    return (screen == DISPLAY_BALL) ? BALL_FRAME_TICKS : CLOCK_FRAME_TICKS;   /* 2 tics la bolita, 10 las demas */
}

/* 2. REDIBUJAR
 * QUE HACE: dibuja la pantalla escogida con los datos de ahora y la manda a la OLED.
 * QUIEN LA LLAMA: STATE_OLED (main.c), cada 40 ms (bolita) o 200 ms (las demas).
 * LOS PASOS:
 *   1. Si no hay pantalla, o hay una captura andando, no hago nada.
 *   2. Si estoy en la bolita, muevo la bolita un paso segun la inclinacion. Esto lo hago
 *      SIEMPRE, aunque no pueda dibujar, para que la fisica no se atrase.
 *   3. Si la imagen anterior todavia se esta mandando, no la toco y espero al siguiente
 *      refresco (si la cambiara a la mitad del envio, saldria una imagen mezclada).
 *   4. Borro la imagen, dibujo la pantalla que toca y la mando con el DMA. La CPU no
 *      espera a que salga: sigue con lo suyo. */
void display_update(void)
{
    int16_t x, y, z;                        /* el dato actual del acelerometro */

    /* Durante una captura no hago nada: el I2C1 es solo del MPU-6050 */
    if (!oled_is_ok() || mpu_capture_running()) {
        return;
    }

    /* La fisica avanza aunque la imagen anterior todavia este saliendo */
    if (screen == DISPLAY_BALL) {
        mpu_get_latest(&x, &y, &z);         /* la inclinacion de ahora */
        ball_step(to_mg(x), to_mg(y));      /* muevo la bolita un paso */
    }

    /* Si el DMA todavia esta mandando la imagen anterior, no la toco: espero al siguiente turno */
    if (oled_is_busy()) {
        return;
    }
    oled_clear();                           /* empiezo con la imagen en negro */
    if (screen == DISPLAY_BALL) {           /* y dibujo la pantalla que toca */
        draw_ball();
    } else if (screen == DISPLAY_SERVO) {
        draw_servo();
    } else if (screen == DISPLAY_ACC) {
        draw_acc();
    } else {
        draw_clock();
    }
    (void)oled_send();       /* el DMA manda los 1024 bytes y la CPU sigue */
}

/* 3. CADA PANTALLA
 * Una funcion por pantalla. Todas dibujan en la imagen en memoria; ninguna manda nada
 * (eso lo hace display_update() al final). */

/* PANTALLA RELOJ: el dia de la semana arriba, y la fecha y la hora en letra grande.
 * Le pido la hora al DS1307 con rtc_get(). Si no contesta, escribo "RTC no responde"
 * en vez de mostrar una hora falsa.
 * snprintf arma el texto con los numeros. %02u quiere decir "con dos cifras, con un cero
 * adelante si hace falta": asi las 9:05 salen como "09:05" y no "9:5".
 * Para centrar la letra grande calculo cuanto mide el texto (cada letra ocupa 12
 * pixeles) y lo que sobra de los 128 lo reparto a los dos lados. */
static void draw_clock(void)
{
    char text[24];                          /* aqui armo cada texto */
    rtc_datetime_t now;                     /* la hora leida del DS1307 */

    if (!rtc_get(&now)) {                   /* leo el RTC; si no contesta... */
        print_centered(3U, "RTC no responde");   /* ...lo digo en la pantalla */
        return;
    }
    print_centered(0U, rtc_weekday_name(now.weekday));          /* dia de la semana */

    (void)snprintf(text, sizeof text, "%02u/%02u/20%02u", now.day, now.month, now.year);   /* "06/12/2026" */
    oled_print_big(2U, 4U, text);       /* 10 letras x 12 pixeles = 120: (128 - 120) / 2 = 4 */

    (void)snprintf(text, sizeof text, "%02u:%02u:%02u", now.hours, now.minutes, now.seconds);   /* "16:10:13" */
    oled_print_big(5U, 16U, text);      /*  8 letras x 12 pixeles =  96: (128 - 96) / 2 = 16 */
}

/* PANTALLA BOLITA: un cuadrado de 64 x 64 en el centro, con una bolita adentro que rueda
 * hacia donde inclino la placa (la fisica esta en ball.c).
 * COMO DIBUJO LA BOLITA (un circulo lleno):
 *   Recorro todos los pixeles de un cuadradito alrededor del centro de la bolita. Para
 *   cada uno, calculo su distancia al centro con Pitagoras (dx^2 + dy^2). Si es menor que
 *   el radio al cuadrado, el pixel esta dentro del circulo y lo prendo.
 *   No saco raiz cuadrada: comparo los cuadrados directamente, que da lo mismo y es mas
 *   rapido. El + 1 hace que la bolita se vea mas redonda en una pantalla tan pequena.
 * ball.c cuenta la posicion desde el borde del cuadrado, asi que le sumo BOX_LEFT (32)
 * para pasarla a la posicion en la pantalla. */
static void draw_ball(void)
{
    int32_t cx = (int32_t)BOX_LEFT + (int32_t)ball_x();   /* ball.c cuenta desde el borde del cuadrado */
    int32_t cy = (int32_t)ball_y();                       /* la fila del centro de la bolita */
    int32_t r  = (int32_t)BALL_RADIUS;                    /* el radio: 3 pixeles */

    if (!mpu_is_ok()) {                                   /* sin sensor no hay bolita */
        print_centered(3U, "MPU-6050 no responde");
        return;
    }
    oled_rect(BOX_LEFT, 0U, BALL_BOX_SIZE, BALL_BOX_SIZE);   /* el borde del cuadrado */

    /* Bolita: los pixeles cuya distancia al centro es menor que el radio (circulo lleno).
       El + 1 la deja mas redonda en una pantalla tan pequena. */
    for (int32_t dy = -r; dy <= r; dy++) {                       /* recorro un cuadrado alrededor del centro */
        for (int32_t dx = -r; dx <= r; dx++) {
            if (((dx * dx) + (dy * dy)) <= ((r * r) + 1)) {      /* Pitagoras: esta dentro del circulo */
                oled_pixel((uint8_t)(cx + dx), (uint8_t)(cy + dy));   /* prendo ese pixel */
            }
        }
    }
}

/* PANTALLA SERVO: el angulo en letra grande, el ancho de pulso y la frecuencia (fija en
 * 50 Hz), si el barrido esta prendido, y una barra que se llena segun el angulo.
 * LA BARRA: es un rectangulo con borde. Por dentro lleno una columna por cada pixel de
 * 'filled'. 'filled' es una regla de tres: si 180 grados llenan toda la barra (118
 * pixeles por dentro), entonces 'angle' grados llenan angle x 118 / 180 pixeles.
 * Ejemplo: 90 grados -> 59 pixeles, la mitad. */
static void draw_servo(void)
{
    char text[24];                          /* aqui armo cada texto */
    uint32_t angle = servo_get_angle();     /* el angulo actual */
    /* cuantos pixeles de la barra se llenan: 0 grados -> nada, 180 grados -> todo */
    uint32_t filled = (angle * (BAR_WIDTH - 2U)) / 180U;

    print_centered(0U, "SERVO");            /* titulo */

    (void)snprintf(text, sizeof text, "%3lu grados", (unsigned long)angle);   /* %3lu: el numero ocupa 3 espacios */
    oled_print_big(2U, 4U, text);       /* 10 letras x 12 pixeles = 120: (128 - 120) / 2 = 4 */

    (void)snprintf(text, sizeof text, "pulso %lu us  %lu Hz", (unsigned long)servo_get_pulse_us(),
                   (unsigned long)SERVO_PWM_HZ);
    print_centered(4U, text);                                                 /* "pulso 1500 us  50 Hz" */
    print_centered(5U, servo_sweep_is_on() ? "barrido: si" : "barrido: no");  /* si el barrido esta prendido */

    /* Barra: el borde y por dentro una columna llena por cada pixel de 'filled' */
    oled_rect(BAR_LEFT, BAR_TOP, BAR_WIDTH, BAR_HEIGHT);       /* el borde */
    for (uint32_t x = 0U; x < filled; x++) {                   /* cada columna llena */
        for (uint32_t y = 2U; y < (BAR_HEIGHT - 2U); y++) {    /* dejo 1 pixel de aire arriba y abajo */
            oled_pixel((uint8_t)(BAR_LEFT + 1U + x), (uint8_t)(BAR_TOP + y));
        }
    }
}

/* PANTALLA ACEL: los tres ejes del acelerometro en g, con dos decimales y en letra grande.
 * Para cada eje:
 *   1. Paso el dato de cuentas a mili-g.
 *   2. Le quito el signo y lo escribo aparte ('+' o '-'). Lo hago asi porque si el
 *      valor fuera -50 mg, la parte entera seria 0, y "0" no tiene signo: saldria
 *      "0.05" en vez de "-0.05".
 *   3. Separo la parte entera (mg / 1000) y dos decimales ((mg % 1000) / 10).
 *      Ejemplo: 980 mg -> parte entera 0, decimales 98 -> "+0.98".
 * Con la placa quieta y plana se debe ver Z cerca de +1.00 (la gravedad) y X, Y cerca de 0. */
static void draw_acc(void)
{
    static const char axis_name[3] = { 'X', 'Y', 'Z' };   /* el nombre de cada renglon */
    char text[24];           /* aqui armo cada renglon */
    int16_t raw[3];          /* el ultimo dato de cada eje, en cuentas */
    int32_t mg;              /* el mismo dato en mili-g (1000 mg = 1 g) */
    uint32_t mg_abs;         /* mg sin signo, para separar la parte entera y los decimales */

    if (!mpu_is_ok()) {                                    /* sin sensor no hay datos */
        print_centered(3U, "MPU-6050 no responde");
        return;
    }
    mpu_get_latest(&raw[0], &raw[1], &raw[2]);      /* el ultimo dato que llego (se lee a 1 kHz) */
    print_centered(0U, "ACELEROMETRO (g)");                /* titulo */
    for (uint32_t i = 0U; i < 3U; i++) {                   /* un renglon por eje: X, Y, Z */
        mg = to_mg(raw[i]);                                    /* cuentas -> mili-g */
        mg_abs = (uint32_t)((mg < 0) ? -mg : mg);              /* le quito el signo */
        /* "X +0.98": el signo va aparte; si no, -0.05 saldria como 0.05 (la parte entera es 0).
           Enteros = mg / 1000, decimales = (mg % 1000) / 10 (dos cifras). Sin float. */
        (void)snprintf(text, sizeof text, "%c %c%lu.%02lu", axis_name[i], (mg < 0) ? '-' : '+',
                       (unsigned long)(mg_abs / 1000U), (unsigned long)((mg_abs % 1000U) / 10U));
        oled_print_big((uint8_t)(1U + (2U * i)), 22U, text);  /* renglones 1-2, 3-4 y 5-6. 7 letras x 12 = 84:
                                                                  (128 - 84) / 2 = 22 */
    }
    print_centered(7U, "1 kHz  +-2 g");                       /* como esta configurado el sensor */
}

/* 4. AYUDANTES */

/* Escribe un texto centrado en un renglon.
 * En un renglon caben 21 letras pequenas. Cuento cuantas letras tiene el texto, resto
 * eso de 21 y lo que sobra lo divido entre 2: esa es la columna donde empiezo.
 * Ejemplo: "SERVO" tiene 5 letras -> (21 - 5) / 2 = 8 -> empiezo en la columna 8.
 * Si el texto es mas largo que el renglon, empiezo en 0. */
static void print_centered(uint8_t line, const char *text)
{
    size_t length = strlen(text);                     /* cuantas letras tiene */
    uint8_t column = (length < OLED_COLUMNS) ? (uint8_t)((OLED_COLUMNS - length) / 2U) : 0U;   /* lo que sobra, dividido en 2 */

    oled_print(line, column, text);                   /* lo escribo desde esa columna */
}

/* Pasa de cuentas del sensor a mili-g: cuentas x 1000 / 16384.
 * Multiplico ANTES de dividir para no perder precision con los enteros (si dividiera
 * primero, todo lo menor a 16384 daria 0). Uso int32_t porque cuentas x 1000 no cabe
 * en un int16_t. */
static int32_t to_mg(int16_t raw)
{
    return ((int32_t)raw * 1000) / ACC_LSB_PER_G;     /* cuentas x 1000 / 16384 */
}
