/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * i2c_bus.c: prepara los dos buses I2C y reparte el I2C1 entre el MPU-6050 y la OLED.
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * I2C es una forma de comunicarse con varios modulos usando solo dos cables:
 *   - SCL: el reloj. Lo pone el micro (el "maestro") y marca el ritmo.
 *   - SDA: los datos. Van y vienen por ese mismo cable.
 * Cada modulo tiene una direccion (un numero), y el micro la dice antes de hablarle, como
 * cuando se llama a alguien por su nombre en un salon.
 * Este archivo prepara los dos buses I2C que uso, decide quien usa el I2C1 en cada momento
 * (porque lo comparten dos modulos) y destraba los buses si se quedan pegados.
 * Los modulos (mpu6050.c, oled.c y rtc.c) no preparan el bus: solo lo usan.
 *
 * POR QUE DOS BUSES
 *   - El DS1307 funciona con VCC de 4.5 a 5.5 V y su modulo trae las pull-up a ese VCC:
 *     su bus queda a 5 V. El MPU-6050 y el SSD1306 son de 3.3 V y no van en ese bus.
 *   - El DS1307 tiene la direccion 0x68 fija, la misma del MPU-6050 (AD0 a GND).
 *   - El DS1307 llega maximo a 100 kHz; el MPU necesita 400 kHz para leer a 1 kHz.
 *
 * POR QUE ESTOS PINES (datasheet STM32F411, Table 9 de funciones alternas)
 *   - I2C3 no se puede: su SCL solo sale por PA8, que es el MCO1.
 *   - I2C2_SDA solo esta en PB3 o PB9 (PB11 no existe en el encapsulado de 64 pines).
 *     PB3 no llega a la protoboard, asi que I2C2 = PB10 (SCL, AF4) + PB9 (SDA, AF9).
 *   - Con PB9 ocupado, al I2C1 le queda PB7 para SDA. Para SCL uso PB8 (AF4), que esta
 *     en la tira de arriba al lado izquierdo, lejos del cableado del DS1307.
 *   - PB10 y PB9 son FT (Table 8: aguantan 5 V). Para eso las pull-up internas deben
 *     estar APAGADAS (Table 14, nota 6): por eso el I2C2 va con GPIO_NOPULL.
 *
 * EL TURNO DEL I2C1
 * En el I2C1 estan el MPU-6050 y la OLED. Por un mismo par de cables solo puede pasar
 * una conversacion a la vez, igual que en una llamada telefonica. El problema es que:
 *   - el MPU-6050 pide una lectura cada 1 ms, desde la interrupcion EXTI2;
 *   - la OLED manda su imagen desde el while(1), y se demora unos 25 ms.
 * Si los dos le hablan al bus al mismo tiempo, los datos se mezclan y el I2C se enreda.
 * La solucion es un turno, como el "baston de la palabra":
 *   - antes de usar el bus, cada uno pide el turno con i2c1_take();
 *   - si esta libre, se lo dan; si esta ocupado, le dicen que no y lo intenta despues;
 *   - cuando la transferencia termina, el turno se devuelve solo (en los callbacks de
 *     este archivo, seccion 7).
 * Pedir el turno se hace con las interrupciones apagadas un instante. Asi nadie puede
 * colarse entre "mirar si esta libre" y "marcarlo como mio". Si no fuera asi, los dos
 * podrian ver el bus libre al mismo tiempo y los dos creerian que es suyo.
 *
 * QUIEN LLAMA A QUIEN
 * i2c_bus_init()                <- main(), antes de rtc_init(), mpu_init() y oled_init()
 * i2c1_take() / i2c1_release()  <- mpu6050.c y oled.c
 * i2c_bus_probe()               <- el comando "i2c buscar" (commands.c)
 * i2c2_recover()                <- rtc.c, cuando el DS1307 no contesta
 * i2c_bus_service()             <- main(), en cada vuelta del while(1): destraba el I2C1
 *
 * BUS TRABADO (bandera BUSY pegada)
 * A veces el bus se queda "pegado" y ya nadie puede hablar. Pasa por dos razones:
 *   - Si el micro se reinicia a mitad de una lectura, el modulo se queda esperando el
 *     resto de los pulsos de reloj y deja SDA en 0. Mientras SDA este en 0, el micro
 *     cree que alguien esta hablando y no se atreve a empezar.
 *   - Si las lineas se mueven con el I2C prendido (por ejemplo al conectar un cable),
 *     el STM32F4 puede quedar con la bandera BUSY = 1 ("ocupado") aunque el bus este
 *     libre. Es un error conocido del micro (errata ES0287 del STM32F411).
 * bus_recover() arregla las dos cosas:
 *   1. Toma SCL y SDA como pines normales y da hasta 9 pulsos de reloj a mano. Con eso el
 *      modulo termina el byte que tenia a medias y suelta SDA. Luego hace un STOP a mano,
 *      que es la senal de "se acabo la conversacion".
 *   2. Reinicia el I2C del micro con el bit SWRST, que borra la bandera BUSY pegada, y
 *      lo vuelve a configurar.
 *
 * AVISOS DE "TERMINE" (callbacks)
 * HAL_I2C_MemRxCpltCallback()   -> mpu_rx_done()   (llegaron los 6 bytes del MPU)
 * HAL_I2C_MemTxCpltCallback()   -> oled_tx_done()  (salio la imagen de la OLED)
 * HAL_I2C_ErrorCallback()       -> mpu_i2c_error() o oled_i2c_error(), segun el turno
 */

/* LIBRERIAS */
#include "stm32f4xx_hal.h"   /* la HAL: I2C, DMA, GPIO y NVIC */
#include "i2c_bus.h"         /* mis propios prototipos y el tipo i2c1_owner_t */
#include "mpu6050.h"         /* mpu_rx_done() y mpu_i2c_error(): les aviso cuando termina su lectura */
#include "oled.h"            /* oled_tx_done() y oled_i2c_error(): le aviso cuando termina su envio */

/* HANDLES DE LA HAL
 * Un handle es un paquete de datos donde la HAL guarda la configuracion y el estado de
 * cada bus. hi2c1 y hi2c2 NO son static porque otros archivos (rtc.c, mpu6050.c, oled.c,
 * commands.c) los necesitan para hablar por el bus (ver "extern" en i2c_bus.h). */
I2C_HandleTypeDef hi2c1;                  /* el I2C1: MPU-6050 y OLED */
I2C_HandleTypeDef hi2c2;                  /* el I2C2: DS1307 */
static DMA_HandleTypeDef hdma_i2c1_rx;    /* el DMA que recibe del I2C1 (lecturas del MPU) */
static DMA_HandleTypeDef hdma_i2c1_tx;    /* el DMA que manda por el I2C1 (imagen de la OLED) */

/* CONSTANTES
 * Tiempos de espera. Sirven para no quedarme esperando para siempre si algo falla. */
#define PROBE_WAIT_MS     3U        /* cuanto espero el turno del I2C1 por cada direccion */
#define PROBE_TIMEOUT_MS  2U        /* una pregunta (START + direccion + STOP) tarda ~0,1 ms */
#define TURN_MAX_MS       20U       /* la imagen de la OLED (1 KB a 400 kHz) tarda ~25 ms;
                                       mas que TURN_MAX_MS + eso es una transferencia perdida */

/* VARIABLES DEL TURNO
 * Aqui anoto quien tiene el turno del I2C1, desde cuando, y si hubo un error.
 * Son volatile porque las cambian tanto las interrupciones como el while(1): volatile le
 * dice al compilador que las lea siempre de la memoria y no use una copia vieja. */
static volatile i2c1_owner_t i2c1_owner = I2C1_FREE;   /* quien tiene el I2C1 ahora. Arranca libre */
static volatile uint32_t     i2c1_taken_at = 0U;    /* HAL_GetTick() cuando se tomo el turno */
static volatile bool         i2c1_failed = false;   /* true = alguien aviso un error: hay que destrabar */
static uint32_t              i2c1_recoveries = 0U;  /* cuantas veces lo he destrabado (para "info") */

/* PROTOTIPOS
 * Funciones internas, escritas al final del archivo. */
static void i2c1_hw_init(void);   /* configura el I2C1 con sus DMA */
static void i2c2_hw_init(void);   /* configura el I2C2 */
static void bus_recover(I2C_HandleTypeDef *bus, uint16_t scl_pin, uint16_t sda_pin, uint32_t pull);   /* destraba un bus */
static void i2c1_pins_af(void);   /* PB8 y PB7 en funcion alterna I2C1 */
static void i2c2_pins_af(void);   /* PB10 y PB9 en funcion alterna I2C2 */
static void delay_5us(void);      /* espera ~5 us */

/* 1. ARRANQUE
 * QUE HACE: prepara los dos buses I2C.
 * CUANDO SE LLAMA: una vez, desde main(), ANTES de rtc_init(), mpu_init() y oled_init().
 *   Tiene que ser antes porque esos modulos hablan por el bus apenas arrancan, y si el
 *   bus no esta listo no les contestaria nadie. */
void i2c_bus_init(void)
{
    i2c1_hw_init();   /* primero el I2C1 (MPU y OLED) */
    i2c2_hw_init();   /* despues el I2C2 (DS1307) */
}

/* 2. DESTRABAR EL I2C2
 * QUE HACE: destraba el bus del DS1307 y lo deja listo otra vez.
 * QUIEN LA LLAMA: rtc.c, cuando el DS1307 no contesto; despues rtc.c intenta de nuevo.
 *   Tambien "i2c buscar", si encuentra el I2C2 trabado.
 * LOS PASOS: suelto las lineas a mano (bus_recover), devuelvo los pines al I2C2 y lo
 *   configuro otra vez. */
void i2c2_recover(void)
{
    bus_recover(&hi2c2, GPIO_PIN_10, GPIO_PIN_9, GPIO_NOPULL);   /* suelto las lineas y reinicio el periferico */
    i2c2_pins_af();                                              /* devuelvo los pines al I2C2 */
    (void)HAL_I2C_Init(&hi2c2);                                  /* y lo configuro otra vez */
}

/* 3. EL TURNO DEL I2C1
 * Las funciones para pedir y devolver el turno del I2C1 (ver "EL TURNO DEL I2C1" arriba). */

/* Pido el turno. Devuelve true si me lo dieron, false si el bus estaba ocupado.
 * No espera: si esta ocupado, contesta que no enseguida.
 * COMO LO HACE:
 *   1. Guardo si las interrupciones ya estaban apagadas (PRIMASK). Esta funcion la llaman
 *      tanto el while(1) como una interrupcion, y al final debo dejarlas como estaban.
 *   2. Apago las interrupciones para que nadie se cuele mientras miro.
 *   3. Si el bus esta libre, lo marco a nombre de quien lo pidio y anoto la hora.
 *   4. Dejo las interrupciones como estaban. */
bool i2c1_take(i2c1_owner_t who)
{
    bool ok = false;                        /* supongo que no me lo dan */
    uint32_t primask = __get_PRIMASK();     /* guardo si ya estaban apagadas */

    __disable_irq();                        /* apago las interrupciones: nadie se cuela mientras miro */
    if (i2c1_owner == I2C1_FREE) {          /* si el bus esta libre... */
        i2c1_owner = who;                   /* ...lo marco como mio */
        i2c1_taken_at = HAL_GetTick();      /* y anoto a que hora lo tome */
        ok = true;                          /* me lo dieron */
    }
    __set_PRIMASK(primask);                 /* las dejo como estaban */
    return ok;
}

/* Pido el turno y, si esta ocupado, insisto una y otra vez hasta timeout_ms.
 * Solo la usa "i2c buscar", que puede darse el lujo de esperar un poquito. El MPU y la
 * OLED nunca esperan: si el bus esta ocupado, lo intentan en la siguiente oportunidad. */
bool i2c1_take_wait(i2c1_owner_t who, uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();         /* la hora en que empece a esperar */

    /* Una lectura del MPU dura ~0,2 ms, asi que el turno se libera enseguida */
    while (!i2c1_take(who)) {                          /* mientras no me lo den... */
        if ((HAL_GetTick() - start) >= timeout_ms) {   /* ...si ya espere demasiado */
            return false;                              /* me rindo */
        }
    }
    return true;                                       /* lo consegui */
}

/* Devuelvo el turno: el bus queda libre para el siguiente que lo pida */
void i2c1_release(void)
{
    i2c1_owner = I2C1_FREE;                 /* el bus queda libre para el siguiente */
}

/* Dice si el I2C1 ve el bus ocupado (bandera BUSY del registro SR2).
 * La usa "i2c buscar" antes de empezar: si esta en 1 sin que nadie hable, el bus esta trabado. */
bool i2c1_line_busy(void)
{
    return __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET;
}

/* Marco que el I2C1 fallo. No lo arreglo aqui: lo arregla despues i2c_bus_service(),
 * desde el while(1) */
void i2c1_mark_failed(void)
{
    i2c1_failed = true;
}

/* Cuantas veces he destrabado el I2C1 desde que prendio la placa (lo muestra "info") */
uint32_t i2c1_recover_count(void)
{
    return i2c1_recoveries;
}

/* 4. DESTRABAR EL I2C1
 * QUE HACE: revisa si el I2C1 tiene un problema y, si lo tiene, lo arregla.
 * QUIEN LA LLAMA: main(), en cada vuelta del while(1). Casi siempre no hay problema y se
 *   sale enseguida.
 * POR QUE DESDE EL while(1) Y NO DESDE UNA INTERRUPCION: destrabar toma un rato (pulsos
 *   a mano, esperas de 5 us). Si lo hiciera dentro de una interrupcion, la del MPU (que
 *   llega cada 1 ms) tendria que esperar y se perderian datos.
 * HAY DOS CASOS QUE ARREGLAR:
 *   - Alguien aviso un error (i2c1_failed = true). Tomo el turno y destrabo.
 *   - Alguien tiene el turno hace mas de 45 ms. Ninguna transferencia dura tanto (la mas
 *     larga, la imagen de la OLED, tarda ~25 ms), asi que se perdio: el DMA nunca aviso
 *     que termino. Le quito el turno, destrabo y le aviso a su dueno.
 * LOS PASOS PARA DESTRABAR:
 *   1. Paro los dos DMA del I2C1, por si quedaron a medias.
 *   2. Suelto las lineas a mano, reinicio el I2C y lo configuro otra vez.
 *   3. Le aviso al dueno de la transferencia perdida: la OLED vuelve a mandar su imagen
 *      y el MPU cuenta una muestra perdida.
 *   4. Devuelvo el turno. */
void i2c_bus_service(void)
{
    i2c1_owner_t lost = I2C1_FREE;          /* de quien era la transferencia perdida (si hubo) */
    uint32_t primask;                       /* para guardar el estado de las interrupciones */

    if ((i2c1_owner != I2C1_FREE) &&                                  /* alguien tiene el turno... */
        ((HAL_GetTick() - i2c1_taken_at) > (TURN_MAX_MS + 25U))) {    /* ...hace mas de 45 ms: se perdio */
        primask = __get_PRIMASK();            /* guardo el estado de las interrupciones */
        __disable_irq();                      /* las apago para cambiar el dueno sin que me interrumpan */
        lost = i2c1_owner;                    /* anoto quien era */
        i2c1_owner = I2C1_FIX;                /* le quito el turno */
        __set_PRIMASK(primask);               /* las dejo como estaban */
        i2c1_failed = true;                   /* hay que destrabar */
    } else if (!i2c1_failed || !i2c1_take(I2C1_FIX)) {
        return;                               /* todo bien, o hay una transferencia andando */
    }

    /* 1. Paro los DMA del I2C1 por si quedaron a medias */
    (void)HAL_DMA_Abort(&hdma_i2c1_rx);       /* paro el de recibir */
    (void)HAL_DMA_Abort(&hdma_i2c1_tx);       /* paro el de mandar */

    /* 2. Suelto las lineas, reinicio el periferico y lo configuro otra vez */
    bus_recover(&hi2c1, GPIO_PIN_8, GPIO_PIN_7, GPIO_PULLUP);   /* pulsos en SCL, STOP y SWRST */
    i2c1_pins_af();                           /* devuelvo PB8 y PB7 al I2C1 */
    (void)HAL_I2C_Init(&hi2c1);               /* lo configuro de nuevo a 400 kHz */
    i2c1_recoveries++;                        /* cuento una destrabada mas */
    i2c1_failed = false;                      /* ya quedo arreglado */

    /* 3. Si la transferencia perdida era de la OLED, que vuelva a intentar */
    if (lost == I2C1_OLED) {
        oled_i2c_error();                     /* la OLED vuelve a mandar su imagen */
    } else if (lost == I2C1_MPU) {
        mpu_i2c_error();                      /* el MPU cuenta una muestra perdida */
    }
    i2c1_release();                           /* devuelvo el turno */
}

/* 5. PREGUNTAR QUIEN CONTESTA
 * QUE HACE: pregunta si hay alguien en una direccion del bus.
 * QUIEN LA LLAMA: el comando "i2c buscar" (commands.c), una vez por cada direccion.
 * COMO LO HACE: HAL_I2C_IsDeviceReady() manda la senal de inicio (START) y la direccion.
 *   Si hay un modulo con esa direccion, responde "aqui estoy" (ACK) y la HAL devuelve HAL_OK.
 * En el I2C1 pido el turno para CADA direccion y lo devuelvo enseguida. Asi, entre una
 * pregunta y la siguiente, el MPU puede seguir leyendo y la busqueda no lo detiene.
 * La HAL quiere la direccion corrida un bit a la izquierda (addr7 << 1), porque en el
 * cable la direccion va seguida de un bit que dice si se va a leer o a escribir. */
HAL_StatusTypeDef i2c_bus_probe(I2C_HandleTypeDef *bus, uint8_t addr7)
{
    HAL_StatusTypeDef status;                 /* lo que contesta la HAL */
    bool shared = (bus->Instance == I2C1);    /* el I2C1 es compartido: necesito el turno */

    if (shared && !i2c1_take_wait(I2C1_SCAN, PROBE_WAIT_MS)) {   /* pido el turno, espero hasta 3 ms */
        return HAL_TIMEOUT;                                      /* no me lo dieron */
    }
    status = HAL_I2C_IsDeviceReady(bus, (uint16_t)(addr7 << 1), 1U, PROBE_TIMEOUT_MS);   /* la HAL quiere la direccion corrida 1 bit; 1 intento */
    if (shared) {
        i2c1_release();                       /* devuelvo el turno enseguida */
    }
    return status;
}

/* 6. INTERRUPCIONES
 * Las llama el propio micro cuando el I2C1 o sus DMA tienen algo que avisar. Yo no reviso
 * nada aqui: se lo paso a la HAL, que mira que paso y llama al callback que toque
 * (seccion 7). El I2C2 no tiene interrupciones porque lo uso de forma sencilla, esperando. */

void I2C1_EV_IRQHandler(void)          /* eventos del I2C1 (START enviado, direccion enviada...) */
{
    HAL_I2C_EV_IRQHandler(&hi2c1);
}

void I2C1_ER_IRQHandler(void)          /* errores del I2C1 (no hubo ACK, bus enredado...) */
{
    HAL_I2C_ER_IRQHandler(&hi2c1);
}

void DMA1_Stream0_IRQHandler(void)     /* el DMA de recibir termino */
{
    HAL_DMA_IRQHandler(&hdma_i2c1_rx);
}

void DMA1_Stream7_IRQHandler(void)     /* el DMA de mandar termino */
{
    HAL_DMA_IRQHandler(&hdma_i2c1_tx);
}

/* 7. CALLBACKS DE LA HAL
 * La HAL llama estas funciones cuando una transferencia del I2C1 termino (bien o mal).
 * Aqui le aviso al modulo que corresponde y devuelvo el turno.
 * Como en el I2C1 el unico que LEE es el MPU y la unica que MANDA es la OLED, con solo
 * saber si fue lectura o envio ya se de quien era. */

/* La HAL la llama cuando el DMA termino una lectura: en el I2C1 solo lee el MPU */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1) {
        mpu_rx_done();          /* el MPU guarda los 6 bytes que llegaron */
        i2c1_release();         /* y devuelvo el turno */
    }
}

/* La HAL la llama cuando el DMA termino de mandar: en el I2C1 solo manda la OLED */
void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1) {
        oled_tx_done();         /* la OLED sabe que su imagen ya salio */
        i2c1_release();         /* y devuelvo el turno */
    }
}

/* La HAL la llama si el I2C1 tuvo un error (por ejemplo, un modulo no contesto).
 * Miro quien tenia el turno y le aviso: el MPU cuenta una muestra perdida y la OLED
 * vuelve a intentar. Marco el bus como fallado para que i2c_bus_service() lo revise y
 * lo destrabe desde el while(1), y devuelvo el turno. */
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance != I2C1) {
        return;                             /* el I2C2 no usa interrupciones */
    }
    if (i2c1_owner == I2C1_MPU) {           /* si era el MPU... */
        mpu_i2c_error();                    /* ...cuenta una muestra perdida */
    } else if (i2c1_owner == I2C1_OLED) {   /* si era la OLED... */
        oled_i2c_error();                   /* ...vuelve a intentar */
    }
    i2c1_failed = true;                     /* i2c_bus_service() revisa y destraba el bus */
    i2c1_release();                         /* devuelvo el turno */
}

/* 8. CONFIGURACION DEL HARDWARE */

/* QUE HACE: prepara el I2C1: PB8 (SCL) y PB7 (SDA) a 400 kHz, con DMA para recibir
 *   (lecturas del MPU) y para mandar (imagen de la OLED).
 * POR QUE 400 kHz: es el "modo rapido" del I2C. Lo necesito porque el MPU se lee 1000
 *   veces por segundo y ademas la OLED manda 1 KB cada rato; a 100 kHz no alcanzaria.
 * POR QUE DMA: asi el CPU no tiene que mover byte por byte. Le digo al DMA "trae 6 bytes"
 *   o "manda 1024 bytes" y me avisa cuando termina.
 * LOS PASOS:
 *   0. Si algun modulo quedo con SDA pegada en 0, lo suelto.
 *   1. Conecto PB8 y PB7 al I2C1.
 *   2. Configuro el I2C1 a 400 kHz, como maestro, con direcciones de 7 bits.
 *   3. y 4. Configuro los dos DMA, uno para recibir y otro para mandar.
 *   5. Activo las interrupciones con prioridad 1, la mas alta que uso. */
static void i2c1_hw_init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();   /* reloj para el puerto B */
    __HAL_RCC_I2C1_CLK_ENABLE();    /* reloj para el I2C1 */
    __HAL_RCC_DMA1_CLK_ENABLE();    /* reloj para el DMA1 */

    /* 0. Si algun modulo quedo con SDA en 0 (reinicio a mitad de una lectura), lo suelto */
    bus_recover(&hi2c1, GPIO_PIN_8, GPIO_PIN_7, GPIO_PULLUP);

    /* 1. PB8 = I2C1_SCL y PB7 = I2C1_SDA (AF4) */
    i2c1_pins_af();

    /* 2. I2C1 en modo rapido: 400 kHz */
    hi2c1.Instance             = I2C1;                       /* este handle es del I2C1 */
    hi2c1.Init.ClockSpeed      = 400000U;                    /* 400 kHz (modo rapido) */
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;            /* SCL: tiempo en 0 = 2 x tiempo en 1 */
    hi2c1.Init.OwnAddress1     = 0U;                         /* soy maestro: no necesito direccion propia */
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;    /* direcciones de 7 bits */
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;    /* sin segunda direccion */
    hi2c1.Init.OwnAddress2     = 0U;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;    /* no respondo a la llamada general */
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;      /* dejo que el esclavo frene el reloj si lo necesita */
    (void)HAL_I2C_Init(&hi2c1);                              /* escribo la configuracion */

    /* 3. DMA para recibir (MPU): DMA1 Stream0 canal 1 (RM0383, Table 27).
          El Stream5 tambien sirve para I2C1_RX, pero ese es de la UART. */
    hdma_i2c1_rx.Instance                 = DMA1_Stream0;            /* el stream */
    hdma_i2c1_rx.Init.Channel             = DMA_CHANNEL_1;           /* el canal de I2C1_RX */
    hdma_i2c1_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;    /* del I2C a la memoria */
    hdma_i2c1_rx.Init.PeriphInc           = DMA_PINC_DISABLE;        /* siempre el mismo registro DR */
    hdma_i2c1_rx.Init.MemInc              = DMA_MINC_ENABLE;         /* en memoria avanzo byte por byte */
    hdma_i2c1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;     /* de a 1 byte */
    hdma_i2c1_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_i2c1_rx.Init.Mode                = DMA_NORMAL;              /* una transferencia y para */
    hdma_i2c1_rx.Init.Priority            = DMA_PRIORITY_VERY_HIGH;   /* lo mas urgente */
    hdma_i2c1_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;    /* sin FIFO */
    (void)HAL_DMA_Init(&hdma_i2c1_rx);                               /* escribo la configuracion */
    __HAL_LINKDMA(&hi2c1, hdmarx, hdma_i2c1_rx);                     /* este es el DMA de recibir del I2C1 */

    /* 4. DMA para mandar (OLED): DMA1 Stream7 canal 1 (Table 27).
          El Stream6 canal 1 tambien es I2C1_TX, pero el Stream6 es de USART2_TX. */
    hdma_i2c1_tx.Instance                 = DMA1_Stream7;            /* el stream */
    hdma_i2c1_tx.Init.Channel             = DMA_CHANNEL_1;           /* el canal de I2C1_TX */
    hdma_i2c1_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;    /* de la memoria al I2C */
    hdma_i2c1_tx.Init.PeriphInc           = DMA_PINC_DISABLE;        /* siempre el mismo registro DR */
    hdma_i2c1_tx.Init.MemInc              = DMA_MINC_ENABLE;         /* recorro la imagen byte por byte */
    hdma_i2c1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_i2c1_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_i2c1_tx.Init.Mode                = DMA_NORMAL;
    hdma_i2c1_tx.Init.Priority            = DMA_PRIORITY_LOW;         /* la pantalla puede esperar */
    hdma_i2c1_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    (void)HAL_DMA_Init(&hdma_i2c1_tx);                               /* escribo la configuracion */
    __HAL_LINKDMA(&hi2c1, hdmatx, hdma_i2c1_tx);                     /* este es el DMA de mandar del I2C1 */

    /* 5. Prioridad 1, la mas alta que uso: el bus del acelerometro no puede esperar.
          Los dos DMA van con la misma prioridad que el I2C1 para que no se interrumpan
          entre ellos a mitad de una transferencia. */
    HAL_NVIC_SetPriority(I2C1_EV_IRQn, 1, 0);        /* eventos del I2C1 */
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_SetPriority(I2C1_ER_IRQn, 1, 0);        /* errores del I2C1 */
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 1, 0);   /* DMA de recibir */
    HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream7_IRQn, 1, 0);   /* DMA de mandar */
    HAL_NVIC_EnableIRQ(DMA1_Stream7_IRQn);
}

/* QUE HACE: prepara el I2C2: PB10 (SCL, AF4) y PB9 (SDA, AF9) a 100 kHz para el DS1307.
 * POR QUE 100 kHz: es lo maximo que aguanta el DS1307 (el "modo estandar" del I2C).
 * POR QUE SIN DMA NI INTERRUPCIONES: al reloj solo le pido 7 bytes de vez en cuando, y
 *   eso tarda menos de 1 ms. No vale la pena complicarlo; el micro simplemente espera.
 *   El examen dice que el I2C no necesita interrupciones ni DMA. */
static void i2c2_hw_init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();   /* reloj para el puerto B (ya estaba, no pasa nada) */
    __HAL_RCC_I2C2_CLK_ENABLE();    /* reloj para el I2C2 */

    /* 0. Si el DS1307 quedo con SDA en 0, lo suelto (sin pull-up interna: 5 V) */
    bus_recover(&hi2c2, GPIO_PIN_10, GPIO_PIN_9, GPIO_NOPULL);

    /* 1. PB10 = I2C2_SCL (AF4) y PB9 = I2C2_SDA (AF9) */
    i2c2_pins_af();

    /* 2. I2C2 en modo estandar: 100 kHz, lo maximo del DS1307 */
    hi2c2.Instance             = I2C2;                       /* este handle es del I2C2 */
    hi2c2.Init.ClockSpeed      = 100000U;                    /* 100 kHz */
    hi2c2.Init.DutyCycle       = I2C_DUTYCYCLE_2;            /* (solo cuenta en modo rapido) */
    hi2c2.Init.OwnAddress1     = 0U;                         /* soy maestro */
    hi2c2.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;    /* direcciones de 7 bits */
    hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c2.Init.OwnAddress2     = 0U;
    hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c2.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    (void)HAL_I2C_Init(&hi2c2);                              /* escribo la configuracion */
}

/* Conecta PB8 y PB7 al I2C1 (funcion alterna AF4).
 * Los pines van en "open-drain": el pin solo puede jalar la linea a 0 V o soltarla; nunca
 * la empuja a 1. El 1 lo ponen unas resistencias (pull-up) que suben la linea cuando nadie
 * la jala. Asi funciona el I2C: como varios modulos comparten el mismo cable, si dos
 * empujaran al tiempo uno a 0 y otro a 1 habria un corto. Con open-drain eso no pasa.
 * Las pull-up de verdad estan en los modulos (a 3.3 V); la interna del micro solo ayuda. */
static void i2c1_pins_af(void)
{
    GPIO_InitTypeDef gpio = {0};             /* configuracion de los pines, en ceros */

    gpio.Pin       = GPIO_PIN_8 | GPIO_PIN_7;   /* SCL y SDA */
    gpio.Mode      = GPIO_MODE_AF_OD;           /* funcion alterna, open-drain */
    gpio.Pull      = GPIO_PULLUP;            /* ayuda un poco; las de verdad estan en los modulos */
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;   /* 400 kHz no necesita VERY_HIGH: flancos mas suaves */
    gpio.Alternate = GPIO_AF4_I2C1;             /* AF4 = I2C1 */
    HAL_GPIO_Init(GPIOB, &gpio);                /* aplico */
}

/* Conecta PB10 y PB9 al I2C2. Tambien en open-drain (ver arriba).
 * Aqui la pull-up interna va APAGADA: el modulo del DS1307 sube las lineas a 5 V, y PB10
 * y PB9 aguantan 5 V solo si su pull-up interna esta apagada (lo dice el datasheet).
 * Ojo: los dos pines usan numeros de funcion alterna distintos (PB10 = AF4, PB9 = AF9),
 * por eso los configuro por separado. */
static void i2c2_pins_af(void)
{
    GPIO_InitTypeDef gpio = {0};             /* configuracion de los pines, en ceros */

    gpio.Mode      = GPIO_MODE_AF_OD;        /* funcion alterna, open-drain */
    gpio.Pull      = GPIO_NOPULL;            /* sin pull-up interna (5 V) */
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;    /* 100 kHz: no necesita mas */
    gpio.Pin       = GPIO_PIN_10;            /* primero PB10 = SCL */
    gpio.Alternate = GPIO_AF4_I2C2;          /* en PB10 el I2C2 es AF4 */
    HAL_GPIO_Init(GPIOB, &gpio);             /* aplico */
    gpio.Pin       = GPIO_PIN_9;             /* despues PB9 = SDA */
    gpio.Alternate = GPIO_AF9_I2C2;          /* ojo: en PB9 el I2C2 es AF9, no AF4 */
    HAL_GPIO_Init(GPIOB, &gpio);             /* aplico */
}

/* 9. DESTRABAR UN BUS (A MANO)
 * QUE HACE: destraba un bus I2C (ver "BUS TRABADO" al principio del archivo).
 * QUIEN LA LLAMA: el arranque de cada bus, i2c2_recover() e i2c_bus_service().
 * LOS PASOS:
 *   1. Le quito los pines al I2C y los manejo yo como salidas normales, las dos en 1.
 *   2. Mientras SDA siga en 0, doy pulsos de reloj en SCL (maximo 9). Un byte son 8 bits
 *      mas 1 de respuesta, asi que con 9 pulsos cualquier modulo termina lo que tenia a
 *      medias y suelta SDA.
 *   3. Hago un STOP a mano: SDA sube mientras SCL esta en 1. En I2C esa es la senal de
 *      "se acabo la conversacion", y todos los modulos quedan en reposo.
 *   4. Reinicio el I2C del micro con el bit SWRST, que borra la bandera BUSY pegada.
 * Despues de esto, quien la llamo tiene que devolver los pines al I2C y llamar
 * HAL_I2C_Init() para configurarlo otra vez. */
static void bus_recover(I2C_HandleTypeDef *bus, uint16_t scl_pin, uint16_t sda_pin, uint32_t pull)
{
    GPIO_InitTypeDef gpio = {0};             /* configuracion de los pines, en ceros */

    /* 1. SCL y SDA como salidas open-drain normales, las dos sueltas (en 1) */
    HAL_GPIO_WritePin(GPIOB, scl_pin | sda_pin, GPIO_PIN_SET);   /* primero dejo el valor en 1 (suelto) */
    gpio.Pin   = scl_pin | sda_pin;                              /* los dos pines */
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;                            /* salida open-drain: ahora los manejo yo */
    gpio.Pull  = pull;                                           /* con o sin pull-up, segun el bus */
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);                                 /* aplico */
    delay_5us();                                                 /* espero a que las lineas suban */

    /* 2. Hasta 9 pulsos de reloj: el esclavo termina de mandar su byte y suelta SDA */
    for (uint32_t i = 0U; (i < 9U) && (HAL_GPIO_ReadPin(GPIOB, sda_pin) == GPIO_PIN_RESET); i++) {   /* mientras SDA siga en 0 */
        HAL_GPIO_WritePin(GPIOB, scl_pin, GPIO_PIN_RESET);   /* SCL en 0 */
        delay_5us();
        HAL_GPIO_WritePin(GPIOB, scl_pin, GPIO_PIN_SET);     /* SCL en 1: un pulso de reloj */
        delay_5us();
    }

    /* 3. STOP a mano: SDA sube mientras SCL esta en 1. Todos en el bus quedan en reposo */
    HAL_GPIO_WritePin(GPIOB, scl_pin, GPIO_PIN_RESET);   /* SCL en 0 */
    delay_5us();
    HAL_GPIO_WritePin(GPIOB, sda_pin, GPIO_PIN_RESET);   /* SDA en 0 */
    delay_5us();
    HAL_GPIO_WritePin(GPIOB, scl_pin, GPIO_PIN_SET);     /* SCL sube */
    delay_5us();
    HAL_GPIO_WritePin(GPIOB, sda_pin, GPIO_PIN_SET);     /* SDA sube con SCL en 1: eso es el STOP */
    delay_5us();

    /* 4. Reinicio el periferico (SWRST): borra la bandera BUSY pegada */
    bus->Instance->CR1 |= I2C_CR1_SWRST;     /* prendo el bit de reinicio */
    bus->Instance->CR1 &= ~I2C_CR1_SWRST;    /* y lo apago: el periferico queda como recien prendido */
    bus->State = HAL_I2C_STATE_RESET;        /* HAL_I2C_Init() lo configura de cero */
}

/* Espera unos 5 us (medio pulso de un reloj de 100 kHz), para los pulsos a mano.
 * HAL_Delay() no sirve aqui porque su unidad minima es 1 ms, que es demasiado. Por eso
 * hago un ciclo vacio que da 125 vueltas: a 100 MHz cada vuelta tarda ~4 ciclos de reloj,
 * y 125 x 4 = 500 ciclos = 5 us.
 * La variable es volatile para que el compilador no "optimice" el ciclo borrandolo al ver
 * que no hace nada. */
static void delay_5us(void)
{
    for (volatile uint32_t i = 0U; i < 125U; i++) {   /* volatile: el compilador no puede borrar este ciclo vacio */
    }
}
