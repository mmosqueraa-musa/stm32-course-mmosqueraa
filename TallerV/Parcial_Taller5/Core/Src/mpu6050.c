/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * mpu6050.c: el acelerometro MPU-6050 (GY-521) leido a 1 kHz con su propia interrupcion
 * y guardado en tres arreglos de 512 datos (punto 6).
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * Lee el acelerometro 1000 veces por segundo. Un acelerometro mide la aceleracion en tres
 * direcciones (ejes X, Y y Z). Cuando la placa esta quieta, lo unico que mide es la
 * gravedad: si esta plana, toda la gravedad cae en Z (1 g) y X e Y marcan casi 0. Si la
 * inclino, la gravedad se reparte entre los ejes. Asi se sabe hacia donde esta inclinada.
 * Este archivo:
 *   - configura el sensor para que mida 1000 veces por segundo;
 *   - lee cada dato apenas el sensor avisa que tiene uno nuevo;
 *   - guarda siempre el ultimo dato (para "acel ahora", la pantalla y la bolita);
 *   - cuando escribo "acel capturar", llena tres arreglos de 512 datos, uno por eje.
 *
 * CONEXION (I2C1, compartido con la OLED; los pines del bus los prepara i2c_bus.c)
 *   GY-521   Nucleo
 *   VCC   -> 3V3 (riel +3V3 de la protoboard)
 *   GND   -> GND
 *   SCL   -> PB8 (tira de arriba, pin 8, AF4 = I2C1_SCL)
 *   SDA   -> PB7 (J1, pin 6, AF4 = I2C1_SDA)
 *   INT   -> PC2 (J1, pin 11, EXTI2)
 *   AD0   sin conectar (el modulo lo tiene a GND: direccion 0x68)
 *
 * QUE ES EL PIN INT Y POR QUE EN PC2
 * INT es un pin del sensor que da un pulsito cada vez que tiene un dato nuevo, como un
 * timbre. Lo conecto a PC2 y configuro PC2 para que ese pulso genere una interrupcion
 * (EXTI = interrupcion externa). Asi el micro no tiene que estar preguntando "ya tienes
 * dato?" todo el tiempo: el sensor le avisa.
 * Escogi PC2 porque queda en J1 junto a PB7, cerca del modulo. La linea EXTI2 tiene su
 * propia interrupcion (EXTI2_IRQn), sin compartirla con otros pines. El puerto C se
 * escoge en SYSCFG_EXTICR1 (eso lo hace HAL_GPIO_Init por mi).
 * PC2 aguanta 5 V (FT) aunque aqui solo recibe 3.3 V.
 *
 * COMO SALEN LAS 1000 MUESTRAS POR SEGUNDO
 * El que marca el ritmo de 1 kHz es el propio sensor, no un timer del micro. El MPU-6050
 * tiene su propio reloj de muestreo y yo solo lo configuro:
 *   CONFIG     = 0x01 -> filtro DLPF de 184 Hz; con el filtro prendido el reloj base es 1 kHz
 *   SMPLRT_DIV = 0    -> tasa = 1 kHz / (1 + 0) = 1000 muestras por segundo
 * Cada vez que tiene un dato nuevo pone un pulso en su pin INT (INT_ENABLE = DATA_RDY_EN).
 *
 * POR QUE EL FILTRO DE 184 Hz
 * Sin filtro (CONFIG = 0) el reloj base del sensor es de 8 kHz y no de 1 kHz. El filtro
 * de 184 Hz es el mas abierto que deja el reloj base en 1 kHz. Ademas deja pasar sin
 * problema las senales de 10 a 100 Hz de la prueba del parlante, y quita el ruido de
 * frecuencias mas altas, que a 1000 muestras por segundo no se podrian medir bien
 * (con 1 kHz solo se pueden ver senales de hasta 500 Hz).
 *
 * POR QUE LA ESCALA DE +-2 g
 * Es la escala mas fina: 1 g = 16384 cuentas, asi que se notan vibraciones pequenas del
 * parlante. La desventaja es que si algo vibra con mas de 2 g, el dato se queda pegado
 * en 32767 o -32768 (se satura). Si eso pasa en la prueba, hay que bajar el volumen del
 * generador.
 *
 * LA CADENA DE CADA MUESTRA (todo por interrupciones, la CPU no espera nada)
 * Cada milisegundo pasa esto, solito, sin que el while(1) tenga que hacer nada:
 *   1. INT sube -> EXTI2 -> EXTI2_IRQHandler() -> HAL_GPIO_EXTI_Callback()
 *   2. pido el turno del I2C1 (i2c1_take) y pido 6 bytes desde ACCEL_XOUT_H (0x3B) con
 *      HAL_I2C_Mem_Read_DMA() (la direccion del registro sale por interrupcion del I2C
 *      y los 6 bytes los copia el DMA1 Stream0 canal 1)
 *   3. el DMA termina -> HAL_I2C_MemRxCpltCallback() (i2c_bus.c) -> mpu_rx_done():
 *      armo X, Y, Z y, si estoy capturando, los guardo en acc_x[], acc_y[], acc_z[]
 * Leer 6 bytes a 400 kHz tarda ~0,2 ms, menos que el 1 ms entre muestras: alcanza a
 * terminar una lectura antes de que llegue el siguiente dato.
 *
 * EL BUS ES COMPARTIDO CON LA OLED
 * Mientras la OLED manda su imagen (~25 ms) el I2C1 esta ocupado y esas lecturas se
 * pierden. Normalmente no importa: solo se pierde la actualizacion del "ultimo dato" y
 * al siguiente milisegundo llega otro.
 * Pero en una captura si importa, porque quiero 512 datos seguidos, sin huecos. Por eso,
 * durante "acel capturar" la pantalla NO se refresca (lo controla display.c). Asi el bus
 * queda solo para el MPU y salen las 512 muestras seguidas a 1 kHz.
 * La variable "perdidas" cuenta solo las muestras que faltaron durante una captura;
 * deberia dar 0.
 *
 * COMO SE ARMA CADA DATO
 * Cada eje es un numero de 16 bits, pero el I2C manda de a 8 bits (un byte). Por eso
 * cada eje llega en dos bytes: primero el alto (H) y despues el bajo (L). Para juntarlos,
 * corro el alto 8 posiciones a la izquierda y le pego el bajo:
 *   x = (int16_t)((byte_H << 8) | byte_L)
 * Es como escribir "12" y "34" juntos para formar "1234". El (int16_t) es porque el dato
 * tiene signo: puede ser negativo si el eje apunta hacia el otro lado.
 * Con el rango de +-2 g: 16 384 cuentas = 1 g. En reposo y plano, Z marca ~16 384 (1 g).
 *
 * QUIEN LLAMA A QUIEN
 * mpu_init()              <- main(), al arrancar
 * mpu_capture_start()     <- el comando "acel capturar" (commands.c)
 * mpu_capture_take_done() <- get_next_event() (main.c) -> EV_ACC_DONE
 * mpu_get_latest()        <- el comando "acel ahora" y la pantalla (display.c)
 */

/* LIBRERIAS */
#include "stm32f4xx_hal.h"           /* la HAL: I2C, GPIO, EXTI y NVIC */
#include "mpu6050.h"                 /* mis propios prototipos y constantes */
#include "i2c_bus.h"                 /* hi2c1 y el turno del bus */

/* CONSTANTES
 * Registros del MPU-6050 (mapa de registros, documento RM-MPU-6000A) */
#define MPU_ADDR          (0x68U << 1)   /* la HAL quiere la direccion corrida un bit */
#define REG_SMPLRT_DIV    0x19U          /* divisor de la tasa de muestreo */
#define REG_CONFIG        0x1AU          /* filtro DLPF */
#define REG_GYRO_CONFIG   0x1BU          /* rango del giroscopio */
#define REG_ACCEL_CONFIG  0x1CU          /* rango del acelerometro */
#define REG_INT_PIN_CFG   0x37U          /* como se comporta el pin INT */
#define REG_INT_ENABLE    0x38U          /* que eventos avisan por INT */
#define REG_ACCEL_XOUT_H  0x3BU          /* el primero de los 6 bytes de aceleracion */
#define REG_PWR_MGMT_1    0x6BU          /* encendido, reset y fuente de reloj */
#define REG_WHO_AM_I      0x75U          /* "quien soy" */

#define MPU_I2C_TIMEOUT   10U            /* ms, solo para la configuracion inicial */

/* LOS ARREGLOS DEL EXAMEN
 * Los tres arreglos de 512 datos que pide el punto 6, uno por eje. Cada casilla guarda
 * un dato de 16 bits con signo (int16_t), en cuentas del sensor.
 * No son static porque commands.c los tiene que leer para "acel mostrar". */
int16_t acc_x[ACC_SAMPLES];   /* 512 datos del eje X */
int16_t acc_y[ACC_SAMPLES];   /* 512 datos del eje Y */
int16_t acc_z[ACC_SAMPLES];   /* 512 datos del eje Z */

/* VARIABLES
 * Las volatile las cambian las interrupciones y las lee el while(1). Volatile le dice al
 * compilador que las lea siempre de la memoria, porque pueden cambiar en cualquier momento. */
static uint8_t mpu_raw[6];                    /* aqui el DMA deja los 6 bytes */
static bool mpu_ok = false;                   /* true si el sensor contesto al arrancar */
static uint8_t mpu_who = 0U;                  /* lo que respondio WHO_AM_I */
static volatile int16_t last_x, last_y, last_z;   /* el ultimo dato de cada eje */
static volatile uint32_t missed = 0U;         /* muestras perdidas en la captura */

static volatile bool capture_on = false;          /* true mientras lleno los arreglos */
static volatile bool capture_done = false;        /* true cuando termine (aviso para la FSM) */
static volatile uint16_t capture_index = 0U;      /* la siguiente casilla que toca llenar (0 a 511) */
static volatile uint32_t capture_t_first = 0U;    /* HAL_GetTick() del primer dato */
static volatile uint32_t capture_t_last = 0U;     /* HAL_GetTick() del ultimo dato */

/* PROTOTIPOS */
static void mpu_hw_init(void);                          /* prepara el pin INT */
static void count_missed(void);                         /* cuenta una muestra perdida */
static bool mpu_write_reg(uint8_t reg, uint8_t value);  /* escribe un registro del sensor */

/* 1. ARRANQUE
 * QUE HACE: revisa que el sensor conteste, lo configura y prende su interrupcion.
 * CUANDO SE LLAMA: una vez, desde main(), despues de i2c_bus_init().
 * QUE DEVUELVE: true si todo salio bien; false si el sensor no contesto.
 * LOS PASOS:
 *   0. Preparo el pin PC2, pero todavia sin su interrupcion: si la prendiera ya, el
 *      sensor podria avisar antes de estar configurado.
 *   1. Le pregunto "quien eres" (registro WHO_AM_I) para saber si esta conectado.
 *   2. Lo configuro escribiendo sus registros, uno por uno:
 *      - lo reinicio y espero 100 ms a que termine de reiniciarse;
 *      - lo despierto (al prender, el MPU viene "dormido");
 *      - 1000 datos por segundo, rango de +-2 g, y que avise por INT cada dato nuevo.
 *   3. Prendo la interrupcion de PC2. Desde aqui, cada dato nuevo dispara una lectura.
 * Aqui uso las funciones de la HAL que esperan (sin DMA), porque es una sola vez al
 * arrancar y todavia no hay nada mas andando. Igual pido el turno del bus. */
bool mpu_init(void)
{
    uint8_t who = 0U;                 /* aqui leo WHO_AM_I */

    mpu_hw_init();                    /* preparo PC2 (todavia sin prender su interrupcion) */

    /* La configuracion se hace esperando y antes de prender EXTI2: el bus es solo mio */
    if (!i2c1_take_wait(I2C1_MPU, MPU_I2C_TIMEOUT)) {   /* pido el turno del I2C1 */
        return false;                                   /* no me lo dieron */
    }

    /* 1. Pregunto quien es. Un MPU-6050 original responde 0x68, pero muchos GY-521
          traen copias que responden otro valor (0x70, 0x72, 0x98...) y funcionan igual.
          Por eso solo exijo que conteste; el valor lo muestra el comando "acel ahora". */
    if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT,   /* leo 1 byte del registro 0x75 */
                         &who, 1U, MPU_I2C_TIMEOUT) != HAL_OK) {
        mpu_ok = false;               /* no contesto */
        i2c1_release();               /* devuelvo el turno */
        return false;
    }
    mpu_who = who;                    /* guardo lo que contesto (para "info") */

    /* 2. Configuracion. Aqui si espero (HAL_I2C_Mem_Write), pero es una sola vez al arrancar */
    mpu_ok = mpu_write_reg(REG_PWR_MGMT_1, 0x80U);       /* reset del sensor */
    HAL_Delay(100U);                                     /* el reset tarda */
    mpu_ok = mpu_ok &&                                   /* con && si uno falla ya no sigue con los demas */
             mpu_write_reg(REG_PWR_MGMT_1, 0x01U) &&     /* despierto, reloj del giroscopio X (mas estable) */
             mpu_write_reg(REG_SMPLRT_DIV, 0x00U) &&     /* 1 kHz / (1 + 0) = 1 kHz */
             mpu_write_reg(REG_CONFIG, 0x01U) &&         /* DLPF 184 Hz -> reloj base 1 kHz */
             mpu_write_reg(REG_GYRO_CONFIG, 0x00U) &&    /* giroscopio +-250 grados/s (no lo uso) */
             mpu_write_reg(REG_ACCEL_CONFIG, 0x00U) &&   /* acelerometro +-2 g */
             mpu_write_reg(REG_INT_PIN_CFG, 0x10U) &&    /* INT activo en alto, push-pull, pulso de 50 us,
                                                            se borra con cualquier lectura */
             mpu_write_reg(REG_INT_ENABLE, 0x01U);       /* DATA_RDY_EN: avisa cada dato nuevo */
    i2c1_release();                   /* devuelvo el turno */
    if (!mpu_ok) {                    /* si algo de la configuracion fallo */
        return false;
    }

    /* 3. Desde aqui cada pulso de INT dispara una lectura */
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_2);   /* borro un aviso viejo que haya quedado pendiente */
    HAL_NVIC_EnableIRQ(EXTI2_IRQn);         /* prendo la interrupcion de PC2 */
    return true;
}

/* 2. CONSULTAS Y CAPTURA
 * Funciones cortas para que otros archivos sepan como esta el sensor y para manejar
 * la captura. Las variables son static, asi que otros archivos solo las ven por aqui. */

/* Dice si el sensor contesto y se configuro bien al arrancar */
bool mpu_is_ok(void)
{
    return mpu_ok;
}

/* Lo que respondio el sensor a "quien eres" (lo muestra "info") */
uint8_t mpu_who_am_i(void)
{
    return mpu_who;
}

/* QUE HACE: empieza una captura de 512 datos (comando "acel capturar").
 * No espera a que termine: solo deja todo listo y prende capture_on. Desde ahi, cada
 * dato que llega (cada 1 ms) lo guarda mpu_rx_done() en los arreglos. A los ~512 ms
 * los arreglos estan llenos y se avisa.
 * Devuelve false si ya habia una captura andando o si no hay sensor. */
bool mpu_capture_start(void)
{
    if (capture_on || !mpu_ok) {         /* ya estaba capturando, o no hay sensor */
        return false;
    }
    capture_done = false;                /* borro el aviso anterior */
    capture_index = 0U;                  /* empiezo por la casilla 0 */
    missed = 0U;                         /* "perdidas" es de esta captura */
    capture_on = true;                   /* el callback empieza a guardar con el siguiente dato */
    return true;
}

/* Dice si hay una captura andando (para no mostrar datos a medias ni escanear el bus) */
bool mpu_capture_running(void)
{
    return capture_on;
}

/* Dice si la captura acaba de terminar. La usa get_next_event() (main.c).
 * Devuelve true UNA sola vez: apenas lo dice, baja la marca. Asi el aviso de "captura
 * lista" se manda una vez y no en cada vuelta del while(1). */
bool mpu_capture_take_done(void)
{
    if (capture_done) {                  /* si termino... */
        capture_done = false;            /* el evento se atiende una sola vez */
        return true;
    }
    return false;
}

/* Cuanto se demoro la captura, en ms (del primer dato al ultimo). Sirve para calcular
   a que frecuencia se capturo de verdad (deberia dar ~511 ms -> ~1000 Hz) */
uint32_t mpu_capture_time_ms(void)
{
    return capture_t_last - capture_t_first;   /* hora del ultimo dato menos hora del primero */
}

/* Entrega el ultimo dato de los tres ejes.
 * Apago las interrupciones mientras copio. Si no, podria pasar que copio X, llega un dato
 * nuevo justo en ese momento, y luego copio Y y Z del dato nuevo: los tres no serian de
 * la misma medicion. Con las interrupciones apagadas, los tres salen de la misma. */
void mpu_get_latest(int16_t *x, int16_t *y, int16_t *z)
{
    __disable_irq();                     /* que los tres sean de la misma muestra */
    *x = last_x;
    *y = last_y;
    *z = last_z;
    __enable_irq();                      /* vuelvo a dejar pasar las interrupciones */
}

/* Cuantas muestras se perdieron en la ultima captura (deberia ser 0) */
uint32_t mpu_get_missed(void)
{
    return missed;
}

/* 3. INTERRUPCION DEL PIN INT
 * La llama el propio micro cada vez que el pin INT sube (cada 1 ms, un dato nuevo).
 * No hago nada aqui: se la paso a la HAL, que borra la bandera y llama a
 * HAL_GPIO_EXTI_Callback() (abajo).
 * Las interrupciones del I2C1 y su DMA no estan aqui sino en i2c_bus.c, porque ese bus
 * lo comparten el MPU y la OLED. */

void EXTI2_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_2);   /* la HAL borra la bandera y llama a HAL_GPIO_EXTI_Callback() */
}

/* QUE HACE: pide la lectura del dato nuevo.
 * QUIEN LA LLAMA: la HAL, cuando llega el pulso de INT (cada 1 ms).
 * LOS PASOS:
 *   1. Reviso que el aviso sea de PC2.
 *   2. Pido el turno del I2C1. Si lo tiene la OLED, no espero: cuento la muestra como
 *      perdida y me salgo. Al siguiente milisegundo llega otra.
 *   3. Si tengo el turno, le pido al DMA que traiga los 6 bytes y me salgo de una vez.
 *      No me quedo esperando: cuando el DMA termine, me avisa por mpu_rx_done().
 * Esta funcion corre dentro de una interrupcion que llega 1000 veces por segundo. Por
 * eso tiene que ser muy corta y nunca quedarse esperando. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin != GPIO_PIN_2) {        /* solo me interesa PC2 */
        return;
    }
    if (!i2c1_take(I2C1_MPU)) {          /* pido el turno del I2C1 */
        count_missed();                  /* el bus esta ocupado (OLED o lectura anterior) */
        return;
    }
    /* Si el bus quedo trabado, NO llamo a la HAL: se quedaria esperando hasta 25 ms aqui
       dentro, y como INT llega cada 1 ms el micro no haria nada mas. Aviso y salgo:
       i2c_bus_service() lo destraba desde el while(1). */
    if (i2c1_line_busy() ||                                                            /* bus trabado, o... */
        (HAL_I2C_Mem_Read_DMA(&hi2c1, MPU_ADDR, REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT,   /* pido 6 bytes desde 0x3B por DMA */
                              mpu_raw, sizeof mpu_raw) != HAL_OK)) {                   /* ...y no arranco */
        i2c1_release();                  /* devuelvo el turno */
        i2c1_mark_failed();              /* aviso para que lo destraben */
        count_missed();                  /* y cuento la muestra perdida */
    }
}

/* 4. LLEGARON LOS 6 BYTES
 * QUE HACE: arma los tres ejes con los 6 bytes que llegaron y los guarda.
 * QUIEN LA LLAMA: HAL_I2C_MemRxCpltCallback() (i2c_bus.c), cuando el DMA termino.
 * LOS PASOS:
 *   1. Armo X, Y y Z juntando su byte alto y su byte bajo (ver "COMO SE ARMA CADA DATO").
 *   2. Los guardo siempre como "ultimo dato".
 *   3. Si hay una captura andando, guardo el dato en la siguiente casilla de cada arreglo.
 *      En el primer dato y en el ultimo anoto la hora, para saber cuanto se demoro.
 *   4. Cuando lleno la casilla 512, termino la captura y prendo capture_done para que la
 *      maquina de estados mande el aviso. */
void mpu_rx_done(void)
{
    int16_t x, y, z;                     /* los tres ejes ya armados */

    x = (int16_t)(((uint16_t)mpu_raw[0] << 8) | mpu_raw[1]);   /* byte alto corrido 8 bits + byte bajo */
    y = (int16_t)(((uint16_t)mpu_raw[2] << 8) | mpu_raw[3]);
    z = (int16_t)(((uint16_t)mpu_raw[4] << 8) | mpu_raw[5]);
    last_x = x;                          /* guardo el ultimo dato (siempre) */
    last_y = y;
    last_z = z;

    if (capture_on) {                    /* si estoy capturando... */
        if (capture_index == 0U) {       /* el primer dato: */
            capture_t_first = HAL_GetTick();   /* anoto la hora */
        }
        acc_x[capture_index] = x;        /* guardo cada eje en su arreglo */
        acc_y[capture_index] = y;
        acc_z[capture_index] = z;
        capture_index++;                 /* la siguiente casilla */
        if (capture_index >= ACC_SAMPLES) {   /* ya llene las 512 */
            capture_t_last = HAL_GetTick();   /* anoto la hora del ultimo */
            capture_on = false;          /* dejo de capturar */
            capture_done = true;         /* get_next_event() lo vuelve EV_ACC_DONE */
        }
    }
}

/* La llama HAL_I2C_ErrorCallback() (i2c_bus.c) si la lectura fallo. Solo cuento la
   muestra como perdida: no reintento, porque en 1 ms llega la siguiente INT y vuelve a leer */
void mpu_i2c_error(void)
{
    count_missed();
}

/* 5. FUNCIONES INTERNAS */

/* Cuenta una muestra perdida, pero solo si hay una captura andando y ya llego el primer
 * dato. Fuera de una captura, perder una muestra no deja ningun hueco, asi que no la cuento. */
static void count_missed(void)
{
    if (capture_on && (capture_index > 0U)) {
        missed++;
    }
}

/* Prepara el pin PC2 para recibir el pulso de INT.
 * Lo configuro como entrada que genera una interrupcion cuando la senal SUBE (flanco de
 * subida), porque el pulso de INT es hacia arriba. Le pongo una resistencia interna a
 * GND (pull-down): si el cable se soltara, el pin quedaria en 0 en vez de quedar "al aire"
 * recibiendo ruido y dando avisos falsos.
 * El I2C1 y su DMA no los preparo aqui: ya los preparo i2c_bus_init(). */
static void mpu_hw_init(void)
{
    GPIO_InitTypeDef gpio = {0};             /* configuracion del pin, en ceros */

    __HAL_RCC_GPIOC_CLK_ENABLE();            /* reloj para el puerto C */

    /* PC2 = INT del MPU: interrupcion por flanco de subida (el pulso es activo en alto).
       Pull-down para que no de avisos falsos si el cable esta suelto. */
    gpio.Pin       = GPIO_PIN_2;             /* PC2 */
    gpio.Mode      = GPIO_MODE_IT_RISING;    /* entrada con interrupcion cuando sube */
    gpio.Pull      = GPIO_PULLDOWN;          /* resistencia interna a GND */
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = 0U;                     /* no es funcion alterna */
    HAL_GPIO_Init(GPIOC, &gpio);             /* aplico; tambien conecta EXTI2 al puerto C */

    /* Prioridad 1, como el I2C1: no se puede perder ninguna muestra de 1 kHz.
       EXTI2 se habilita al final de mpu_init(), cuando el sensor ya esta listo. */
    HAL_NVIC_SetPriority(EXTI2_IRQn, 1, 0);
}

/* Escribe un valor en un registro del MPU-6050.
 * Usa la funcion de la HAL que espera a que termine (sin DMA). Solo la uso en la
 * configuracion al arrancar, cuando esperar no le hace dano a nada. */
static bool mpu_write_reg(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT,   /* escribo 1 byte en el registro */
                             &value, 1U, MPU_I2C_TIMEOUT) == HAL_OK;        /* true si contesto */
}
