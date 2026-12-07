/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * ball.c: la bolita que rueda dentro del cuadrado de la OLED (pantalla "pantalla bolita").
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * Calcula donde esta la bolita. No dibuja nada (eso lo hace display.c) ni lee el sensor
 * (display.c le pasa la inclinacion). Solo hace las cuentas de como se mueve.
 *
 * LA IDEA
 * Es como una canica dentro de una caja: si inclino la caja, la canica rueda hacia el lado
 * que baja. Con la placa quieta y plana, el acelerometro solo mide la gravedad en Z. Si la
 * inclino hacia un lado, parte de la gravedad aparece en X o en Y. Esa parte es la que
 * "empuja" a la bolita: entre mas inclino, mas rapido rueda.
 *
 * LA FISICA
 * Cada 40 ms (cada vez que se refresca la pantalla) doy un "paso" de fisica. Son las
 * formulas de movimiento de fisica basica, aplicadas de a poquitos:
 *   aceleracion = inclinacion (mg) x GAIN                     -> que tanto empuja
 *   velocidad   = (velocidad + aceleracion x DT) x FRICTION   -> la aceleracion cambia la
 *                                                                velocidad; el roce la frena un poco
 *   posicion    = posicion + velocidad x DT                   -> la velocidad cambia la posicion
 * DT es el tiempo de cada paso (0,04 s). GAIN es un numero que escogi probando, para que
 * la bolita no fuera ni muy lenta ni muy rapida.
 * Si la bolita choca con una pared, la dejo en el borde y le doy la vuelta a la velocidad
 * (cambia de signo), pero solo con la mitad de fuerza (BOUNCE): rebota y pierde energia,
 * como una pelota de verdad.
 * Aqui si uso float (numeros con decimales), porque las velocidades son pequenas y con
 * enteros la bolita se moveria a saltos. El STM32F411 tiene FPU (una parte del micro
 * especial para cuentas con decimales), asi que es rapido.
 *
 * EL "PLANO"
 * La mesa casi nunca esta perfectamente horizontal, y el sensor trae un pequeno error de
 * fabrica (en el nuestro, X marca ~60 mg con la placa plana). Si no hiciera nada, la
 * bolita se iria sola hacia un lado aunque yo no tocara la placa.
 * Por eso, al entrar a esta pantalla, guardo la lectura de ese momento como si fuera el
 * cero ("el plano"): ball_reset(). Despues solo cuenta lo que yo incline desde ahi.
 * Ademas tengo una "zona muerta": si la inclinacion es menor a 20 mg, hago como si fuera
 * 0. Asi el ruido del sensor (3 a 5 mg) y el pulso de la mano no mueven la bolita sola.
 *
 * LOS EJES
 * El sensor no esta montado en la misma direccion que la pantalla, asi que hay que decirle
 * al programa cual eje del sensor corresponde a cual direccion de la pantalla.
 * En nuestro montaje el GY-521 quedo girado respecto a la OLED (se comprobo inclinando
 * la placa el 04/12):
 *   - el eje Y del sensor va a lo ancho de la pantalla: bajar el lado derecho da Y > 0
 *   - el eje X del sensor va a lo alto: bajar el borde de abajo da X > 0
 * Por eso SWAP_XY = true y los dos signos quedan en +1. En la pantalla, y crece hacia abajo.
 *
 * QUIEN LLAMA A QUIEN
 * ball_reset()            <- display_set_screen() (display.c), al entrar a "pantalla bolita"
 * ball_step()             <- display_update() (display.c), cada 40 ms
 * ball_x() / ball_y()     <- display_update(), para dibujarla
 */

/* LIBRERIAS */
#include <stdbool.h>          /* true y false (para SWAP_XY) */
#include "ball.h"             /* mis propios prototipos y constantes */

/* CONSTANTES DE LA FISICA
 * Los numeros que deciden como se siente el movimiento. La f al final (0.040f) le dice
 * al compilador que es un float.
 * POR QUE ESTOS VALORES: no salen de ninguna formula. Los ajuste probando en la placa:
 * con GAIN mas bajo la bolita se sentia pesada y lenta, con mas alto se pegaba de una a
 * las paredes. FRICTION y BOUNCE hacen que frene y rebote como una bolita de verdad, y
 * DEAD_ZONE_MG evita que se mueva sola con la placa quieta en la mesa. */
#define DT_S           0.040f   /* s: un paso por cada refresco de la pantalla (2 tics de 20 ms) */
#define GAIN           2.0f     /* (pixeles/s^2) por cada mg: 1 g -> 2000 pixeles/s^2 */
#define FRICTION       0.98f    /* en cada paso la velocidad queda en el 98 % */
#define BOUNCE         0.5f     /* al rebotar conserva la mitad de la velocidad */
#define DEAD_ZONE_MG   20       /* inclinacion que se ignora (ruido y pulso de la mano) */

/* CONSTANTES DE LOS EJES
 * Si el sensor se montara de otra forma, solo cambio estas tres lineas. */
#define SWAP_XY        true     /* el GY-521 quedo girado: su eje Y va a lo ancho de la pantalla */
#define SIGN_X         (1.0f)   /* signo del movimiento a los lados (x de la pantalla) */
#define SIGN_Y         (1.0f)   /* signo del movimiento arriba y abajo (y de la pantalla) */

/* LIMITES DEL CUADRADO
 * Hasta donde puede llegar el CENTRO de la bolita sin que la bolita se salga del cuadrado.
 * No puede llegar hasta el borde: tiene que quedar a la distancia del radio, mas el pixel
 * de la linea del borde. */
#define POS_MIN        (1.0f + (float)BALL_RADIUS)                      /* 4: lo mas a la izquierda / arriba */
#define POS_MAX        ((float)BALL_BOX_SIZE - 2.0f - (float)BALL_RADIUS)   /* 59: lo mas a la derecha / abajo */
#define POS_CENTER     ((POS_MIN + POS_MAX) / 2.0f)                     /* la mitad */

/* VARIABLES
 * Donde esta la bolita, que tan rapido va y cual es el "plano". Las recuerdo de un paso
 * al siguiente. */
static float pos_x = POS_CENTER, pos_y = POS_CENTER;   /* pixeles */
static float vel_x = 0.0f, vel_y = 0.0f;                /* pixeles / s */
static int32_t zero_x = 0, zero_y = 0;                  /* mg del "plano" */

/* PROTOTIPOS */
static int32_t dead_zone(int32_t mg);                         /* quita el ruido pequeno */
static void move_axis(float *pos, float *vel, float accel);   /* un paso de fisica en un eje */

/* 1. REINICIAR
 * QUE HACE: pone la bolita quieta en el centro y guarda la inclinacion de ahora como "plano".
 * QUIEN LA LLAMA: display_set_screen() (display.c), al entrar a la pantalla bolita. */
void ball_reset(int32_t x_mg, int32_t y_mg)
{
    zero_x = x_mg;            /* la inclinacion de ahora es el cero en X */
    zero_y = y_mg;            /* y en Y */
    pos_x = POS_CENTER;       /* la bolita al centro */
    pos_y = POS_CENTER;
    vel_x = 0.0f;             /* y quieta */
    vel_y = 0.0f;
}

/* 2. UN PASO
 * QUE HACE: mueve la bolita un paso (40 ms) segun la inclinacion de ese momento.
 * QUIEN LA LLAMA: display_update() (display.c), cada 40 ms.
 * LOS PASOS:
 *   1. Le resto el "plano" a la inclinacion y le quito la zona muerta.
 *   2. Como el sensor esta girado, cambio X por Y (SWAP_XY): el eje Y del sensor mueve
 *      la bolita a los lados y el X arriba y abajo.
 *   3. Muevo la bolita en cada direccion con move_axis(). Las dos direcciones son
 *      independientes: es la misma cuenta hecha dos veces. */
void ball_step(int32_t x_mg, int32_t y_mg)
{
    int32_t tilt_x = dead_zone(x_mg - zero_x);         /* inclinacion en X respecto al "plano", sin el ruido */
    int32_t tilt_y = dead_zone(y_mg - zero_y);         /* lo mismo en Y */
    int32_t horizontal = SWAP_XY ? tilt_y : tilt_x;    /* lo que mueve a los lados */
    int32_t vertical   = SWAP_XY ? tilt_x : tilt_y;    /* lo que mueve arriba y abajo */

    move_axis(&pos_x, &vel_x, SIGN_X * (float)horizontal * GAIN);   /* muevo a los lados */
    move_axis(&pos_y, &vel_y, SIGN_Y * (float)vertical * GAIN);     /* muevo arriba y abajo */
}

/* 3. CONSULTAS
 * Dicen donde esta la bolita, en pixeles enteros, para que display.c la dibuje.
 * La posicion es un float (por ejemplo 31.7), pero los pixeles son enteros. Le sumo 0.5
 * antes de quitarle los decimales para redondear al mas cercano: 31.7 + 0.5 = 32.2 -> 32. */

uint8_t ball_x(void)
{
    return (uint8_t)(pos_x + 0.5f);       /* + 0.5 para redondear al pixel mas cercano */
}

uint8_t ball_y(void)
{
    return (uint8_t)(pos_y + 0.5f);       /* lo mismo en y */
}

/* 4. FUNCIONES INTERNAS */

/* Aplica la zona muerta: entre -20 y 20 mg devuelve 0 (no empuja).
 * Fuera de esa zona le resto los 20 mg, para que el empuje empiece suave desde 0. Si no lo
 * restara, al pasar de 20 a 21 mg la bolita pasaria de no moverse a empujar con 21 de
 * golpe; restando, 21 mg empuja como 1 mg y no hay salto. */
static int32_t dead_zone(int32_t mg)
{
    if (mg > DEAD_ZONE_MG) {          /* mas de +20 mg */
        return mg - DEAD_ZONE_MG;     /* le resto 20: asi 21 mg empuja como 1 mg, sin salto */
    }
    if (mg < -DEAD_ZONE_MG) {         /* menos de -20 mg */
        return mg + DEAD_ZONE_MG;     /* le sumo 20 */
    }
    return 0;                         /* entre -20 y 20: no empuja */
}

/* Un paso de fisica en una sola direccion (sirve igual para los lados y para arriba/abajo).
 * Recibe la posicion y la velocidad por puntero (*pos, *vel) para poder cambiarlas
 * directamente: asi la misma funcion sirve para X y para Y.
 * LOS PASOS:
 *   1. La aceleracion cambia la velocidad, y el roce la frena un poquito (98 %).
 *   2. La velocidad cambia la posicion.
 *   3. Si se paso de una pared, la dejo en el borde y rebota hacia el otro lado con la
 *      mitad de la velocidad. */
static void move_axis(float *pos, float *vel, float accel)
{
    *vel = (*vel + (accel * DT_S)) * FRICTION;   /* v = (v + a x dt) x roce */
    *pos = *pos + (*vel * DT_S);                 /* x = x + v x dt */

    if (*pos < POS_MIN) {                        /* se paso de la pared izquierda (o de arriba) */
        *pos = POS_MIN;                          /* la dejo en el borde */
        *vel = -(*vel) * BOUNCE;                 /* rebota con la mitad de la velocidad */
    } else if (*pos > POS_MAX) {                 /* se paso de la pared derecha (o de abajo) */
        *pos = POS_MAX;
        *vel = -(*vel) * BOUNCE;
    }
}
