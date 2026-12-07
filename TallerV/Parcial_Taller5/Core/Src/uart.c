/*
 * Maria de los Angeles Mosquera Aristizabal - Parcial - Taller V
 * uart.c: la UART2 con DMA para recibir y para mandar (punto 3). Es la Etapa 4 de la
 * Tarea 3 (ping-pong), con el TX mas grande para poder mandar los 512 datos.
 *
 * PARA QUE SIRVE ESTE ARCHIVO
 * Es la conversacion entre la placa y el computador. Lo que escribo en CoolTerm llega
 * por aqui, y todas las respuestas de la placa salen por aqui. La UART2 va por el mismo
 * cable USB de la Nucleo (el ST-LINK la convierte en un puerto serial en el computador).
 *
 * QUE ES EL DMA Y POR QUE LO USO
 * El DMA es como un ayudante del micro que mueve datos de un lugar a otro sin que el CPU
 * tenga que hacerlo letra por letra. Sin DMA, el CPU tendria que parar a guardar cada
 * letra que llega y a mandar cada letra que sale. Con DMA:
 *   - al recibir, el DMA va guardando solo las letras en la memoria;
 *   - al mandar, le digo "manda estas 500 letras" y el DMA lo hace solo.
 * Mientras tanto el CPU queda libre para hacer otras cosas (el servo, el OLED, el sensor).
 *
 * COMO RECIBO (el "ping-pong")
 * Tengo dos cajas para las letras, A y B. Mientras yo leo una caja, el DMA llena la otra,
 * y despues se cambian. Como la pelota en el ping-pong: va y viene entre las dos.
 * El DMA entrega la caja cuando pasa una de dos cosas:
 *   - la linea se queda en silencio un momento (el evento IDLE): ya no estan llegando
 *     mas letras, asi que el grupo termino;
 *   - o la caja se lleno (32 letras).
 * Cada caja tiene una marca "ready" que dice de quien es en ese momento:
 *   false = es del DMA (la esta llenando), true = es mia (ya la puedo leer).
 *
 * COMO MANDO
 * Tengo dos arreglos para el texto de salida:
 *   - tx_fill[]: donde voy dejando el texto con uart_send_text(). El programa no espera,
 *     solo deja el texto ahi y sigue con lo suyo.
 *   - tx_dma_buf[]: de donde lee el DMA mientras manda.
 * En cada vuelta del while(1), uart_flush() mira si el DMA esta libre. Si lo esta, copia
 * el texto de tx_fill[] a tx_dma_buf[] y le dice al DMA que lo mande.
 * Uso dos arreglos para poder seguir escribiendo texto nuevo mientras el DMA todavia
 * esta mandando el anterior, sin danar lo que va saliendo.
 *
 * POR QUE 115200 BAUDIOS
 * Es la velocidad estandar del puerto serial del ST-LINK y la que trae CoolTerm en su
 * lista. A esa velocidad salen unas 11 500 letras por segundo, asi que los 512 renglones
 * de "acel mostrar" (unos 13 KB) salen en poco mas de 1 segundo. Mas lento (9600) se
 * demoraria unos 14 segundos.
 *
 * PINES Y DMA (sale de la tabla de peticiones del DMA1 en el manual de referencia)
 *   PA2 = TX (sale), PA3 = RX (entra), funcion alterna AF7 (USART2).
 *   La placa ya trae estos dos pines conectados al ST-LINK (el USB).
 *   Recibir: DMA1 Stream5 canal 4      Mandar: DMA1 Stream6 canal 4
 *
 * QUIEN LLAMA A QUIEN
 * Al arrancar:  main() -> uart_init() -> HAL_UART_Init() -> HAL_UART_MspInit() (pines y DMA)
 *                                     -> uart_start_rx() pone al DMA a llenar la caja A
 * Llega un grupo de letras: la HAL -> HAL_UARTEx_RxEventCallback() marca la caja y cambia
 * Termino de mandar:        la HAL -> HAL_UART_TxCpltCallback()
 * En la FSM: STATE_UART_RX -> uart_process_rx() -> line_add_byte() -> line_execute()
 *                                                   -> cmd_parse() y commands_execute()
 * En cada vuelta del while(1): main() -> uart_flush()
 */

/* LIBRERIAS */
#include <stdbool.h>         /* el tipo bool (true / false) */
#include <string.h>          /* strlen() (cuenta letras) y memcpy() (copia datos) */
#include "stm32f4xx_hal.h"   /* la HAL: funciones para UART, DMA, pines e interrupciones */
#include "uart.h"            /* mis propios prototipos */
#include "system.h"          /* Error_Handler() */
#include "cmd_parser.h"      /* cmd_parse(): parte la linea en palabras */
#include "commands.h"        /* commands_execute(): ejecuta el comando */

/* CONSTANTES */
#define RX_BLOCK_SIZE  32U      /* cuantas letras caben en cada caja de recibir */
#define TX_BUF_SIZE  1536U      /* cuanto texto puede quedar esperando para salir (la ayuda, ~1 KB, cabe completa) */
#define LINE_MAX_LEN   63U      /* lo mas largo que puede ser un comando */

/* TIPOS
 * Una caja para recibir letras. El struct junta en un solo paquete tres cosas:
 * las letras, cuantas son y de quien es la caja. */
typedef struct {
    uint8_t data[RX_BLOCK_SIZE];             /* aqui el DMA guarda las letras */
    volatile uint16_t size;                  /* cuantas letras llegaron */
    volatile bool ready;                     /* false: la esta usando el DMA. true: ya es mia para leer */
} rx_block_t;

/* VARIABLES DE RECEPCION
 * Algunas son "volatile" porque las cambia una interrupcion. Volatile le dice al
 * compilador: "esta variable puede cambiar en cualquier momento, leela siempre de la
 * memoria y no te fies de una copia vieja". Sin eso, el programa podria no ver el cambio. */
static rx_block_t rx_block[2];                   /* las dos cajas: A (posicion 0) y B (posicion 1) */
static volatile uint8_t rx_dma_index = 0U;       /* la caja que esta llenando el DMA ahora */
static volatile bool rx_paused = false;          /* true si las dos cajas estaban llenas y el DMA tuvo que parar */
static uint8_t rx_read_index = 0U;               /* la caja que me toca leer a mi */

/* HANDLES DE LA HAL
 * Un handle es un paquete de datos donde la HAL guarda la configuracion y el estado de
 * cada parte. Cada vez que le pido algo a la HAL, le paso el handle que corresponde. */
static UART_HandleTypeDef huart2;                /* la USART2 */
static DMA_HandleTypeDef hdma_usart2_rx;         /* el DMA de recibir (Stream5) */
static DMA_HandleTypeDef hdma_usart2_tx;         /* el DMA de mandar (Stream6) */

/* VARIABLES DE ENVIO */
static uint8_t tx_fill[TX_BUF_SIZE];             /* aqui voy dejando el texto que quiero mandar */
static uint16_t tx_fill_len = 0U;                /* cuantas letras hay esperando en tx_fill */
static uint8_t tx_dma_buf[TX_BUF_SIZE];          /* de aqui lee el DMA mientras manda */
static volatile bool tx_busy = false;            /* true mientras el DMA esta mandando */

/* VARIABLES DE LA LINEA DE COMANDO
 * Las letras llegan de a pocas. Las voy juntando aqui hasta que llega el Enter;
 * ahi tengo el comando completo y lo ejecuto. */
static char line[LINE_MAX_LEN + 1U];             /* la linea que se esta escribiendo (+1 para el '\0' del final) */
static uint16_t line_len = 0U;                   /* cuantas letras lleva la linea */
static bool line_too_long = false;               /* true si escribieron mas de 63 letras */

/* PROTOTIPOS
 * Funciones de uso interno. Las escribo al final del archivo, pero las anuncio aqui
 * para poder usarlas desde arriba. */
static void uart_start_rx(void);                                     /* pone al DMA a recibir */
static void uart_send_bytes(const uint8_t *data, uint16_t length);   /* agrega letras al texto de salida */
static void line_add_byte(uint8_t new_byte);                         /* procesa una letra que llego */
static void line_execute(void);                                      /* ejecuta la linea cuando llega el Enter */

/* 1. ARRANQUE
 * QUE HACE: deja la UART lista para hablar con CoolTerm y pone al DMA a recibir.
 * CUANDO SE LLAMA: una vez, desde main(), al arrancar.
 * COMO LO HACE:
 *   1. Lleno el handle con la forma de hablar: 115200 baudios (bits por segundo),
 *      8 bits por letra, sin paridad y 1 bit de parada. CoolTerm tiene que estar
 *      configurado igual, si no las letras llegan como basura.
 *   2. Llamo a HAL_UART_Init(). La HAL, por dentro, llama sola a HAL_UART_MspInit()
 *      (mas abajo), donde configuro los pines y los dos DMA.
 *   3. Pongo al DMA a llenar la caja A. Desde ahi la placa ya puede recibir comandos.
 */
void uart_init(void)
{
    huart2.Instance          = USART2;               /* este handle es de la USART2 */
    huart2.Init.BaudRate     = 115200U;              /* 115200 bits por segundo */
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;   /* 8 bits de datos por letra */
    huart2.Init.StopBits     = UART_STOPBITS_1;      /* 1 bit de parada al final de cada letra */
    huart2.Init.Parity       = UART_PARITY_NONE;     /* sin bit de paridad (sin revision de errores) */
    huart2.Init.Mode         = UART_MODE_TX_RX;      /* manda y recibe */
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;  /* sin los cables extra RTS/CTS (no los necesito) */
    huart2.Init.OverSampling = UART_OVERSAMPLING_16; /* mira cada bit 16 veces: aguanta mejor el ruido */
    if (HAL_UART_Init(&huart2) != HAL_OK) {          /* la HAL escribe todo; aqui llama a HAL_UART_MspInit() */
        Error_Handler();                             /* si falla, me detengo */
    }
    uart_start_rx();                       /* el DMA empieza a llenar la caja A */
}

/* 2. RECIBIR */

/* QUE HACE: dice si hay letras nuevas esperando.
 * QUIEN LA LLAMA: get_next_event() en main.c, en cada vuelta del while(1).
 * Hay algo para leer si la caja que me toca ya tiene la marca ready = true. */
bool uart_rx_pending(void)
{
    return rx_block[rx_read_index].ready;   /* true = el DMA ya me entrego esa caja */
}

/* QUE HACE: lee las letras que llegaron y le devuelve la caja al DMA.
 * QUIEN LA LLAMA: el estado STATE_UART_RX de main.c, cuando uart_rx_pending() dijo que si.
 * LOS PASOS:
 *   1. Si la caja no esta lista, me voy (no hay nada que leer).
 *   2. Paso cada letra de la caja a line_add_byte(), que la va juntando en la linea.
 *   3. Le devuelvo la caja al DMA (ready = false).
 *   4. Si el DMA se habia quedado parado porque no tenia caja libre, lo vuelvo a arrancar.
 *   5. Cambio de caja: la proxima vez leo la otra (A, B, A, B...).
 * En el paso 3 apago las interrupciones un instante. Lo hago porque el callback del DMA
 * (que corre dentro de una interrupcion) tambien cambia ready y rx_paused. Si me
 * interrumpiera justo a la mitad, las dos partes podrian pisarse y la caja quedaria mal
 * marcada. Con las interrupciones apagadas, esas tres lineas se hacen sin que nadie se meta. */
void uart_process_rx(void)
{
    bool restart_aux;   /* copia de rx_paused, para usarla despues de prender las interrupciones */

    if (!rx_block[rx_read_index].ready) {   /* si la caja no esta lista... */
        return;                             /* ...no hay nada que leer */
    }
    for (uint16_t i = 0U; i < rx_block[rx_read_index].size; i++) {   /* recorro cada letra que llego */
        line_add_byte(rx_block[rx_read_index].data[i]);              /* y la proceso: eco, borrar o Enter */
    }

    /* Apago las interrupciones un momento para que el callback no cambie estas
       variables justo a la mitad */
    __disable_irq();                         /* desde aqui ninguna interrupcion me interrumpe */
    rx_block[rx_read_index].ready = false;   /* la caja vuelve a ser del DMA */
    restart_aux = rx_paused;                 /* miro si el DMA se habia quedado parado */
    rx_paused = false;                       /* y bajo la marca */
    __enable_irq();                          /* vuelvo a dejar pasar las interrupciones */

    if (restart_aux) {                       /* si el DMA estaba parado... */
        rx_dma_index = rx_read_index;        /* ...lo pongo a llenar la caja que acabo de liberar */
        uart_start_rx();                     /* y lo arranco otra vez */
    }
    rx_read_index = (uint8_t)(1U - rx_read_index);   /* la proxima vez leo la otra caja: 1 - 0 = 1, 1 - 1 = 0 */
}

/* 3. MANDAR */

/* QUE HACE: agrega un texto a lo que va a salir por la UART.
 * La usan todos los modulos para responder. No espera a que el texto salga: solo lo
 * deja en la fila y sigue. El que lo manda de verdad es uart_flush(). */
void uart_send_text(const char *text)
{
    uart_send_bytes((const uint8_t *)text, (uint16_t)strlen(text));   /* strlen cuenta las letras hasta el '\0' */
}

/* QUE HACE: dice cuanto espacio libre queda para texto de salida.
 * La usa el comando "acel mostrar": como son 512 renglones, no caben todos de una vez,
 * asi que los manda por partes y antes de cada parte pregunta si hay espacio. */
uint16_t uart_tx_free(void)
{
    return (uint16_t)(TX_BUF_SIZE - tx_fill_len);   /* tamano total menos lo que ya esta ocupado */
}

/* QUE HACE: si hay texto esperando y el DMA esta libre, lo pone a salir.
 * QUIEN LA LLAMA: main(), en cada vuelta del while(1).
 * LOS PASOS:
 *   1. Si el DMA todavia esta mandando algo, o no hay texto, no hago nada.
 *   2. Copio el texto de tx_fill[] a tx_dma_buf[]. Asi tx_fill[] queda libre para
 *      seguir escribiendo mientras el DMA manda.
 *   3. Marco tx_busy = true ANTES de arrancar el DMA. Si lo marcara despues, el aviso
 *      de "termine" podria llegar antes (con textos cortos es muy rapido) y quedaria
 *      marcado como ocupado para siempre.
 *   4. Le digo al DMA que mande. Si arranco bien, vacio tx_fill[]. Si no, lo intento
 *      otra vez en la siguiente vuelta. */
void uart_flush(void)
{
    if ((!tx_busy) && (tx_fill_len > 0U)) {          /* el DMA esta libre y hay algo que mandar */
        memcpy(tx_dma_buf, tx_fill, tx_fill_len);    /* copio el texto al arreglo del DMA */
        tx_busy = true;                      /* lo marco antes de arrancar: el aviso de "termine" puede llegar muy rapido */
        if (HAL_UART_Transmit_DMA(&huart2, tx_dma_buf, tx_fill_len) == HAL_OK) {   /* el DMA empieza a mandar solo */
            tx_fill_len = 0U;                /* arranco bien: vacio tx_fill para el texto nuevo */
        } else {
            tx_busy = false;                 /* no arranco: lo intento en la siguiente vuelta */
        }
    }
}

/* 4. INTERRUPCIONES
 * Una interrupcion es un aviso del hardware: el micro deja lo que esta haciendo, corre
 * una de estas funciones y vuelve. Las llama el propio micro, no mi codigo, y por eso
 * el nombre tiene que ser exactamente este (es el que el micro busca).
 * Yo no reviso nada aqui: le paso el aviso a la HAL, que mira que paso (llego silencio,
 * se lleno la caja, termino de mandar...) y llama al callback que corresponde (seccion 6). */

void USART2_IRQHandler(void)                 /* la USART2 aviso algo (por ejemplo, silencio en la linea: IDLE) */
{
    HAL_UART_IRQHandler(&huart2);            /* la HAL lo revisa */
}

void DMA1_Stream5_IRQHandler(void)           /* el DMA de recibir aviso algo (por ejemplo, caja llena) */
{
    HAL_DMA_IRQHandler(&hdma_usart2_rx);     /* la HAL lo revisa */
}

void DMA1_Stream6_IRQHandler(void)           /* el DMA de mandar aviso algo (por ejemplo, termine) */
{
    HAL_DMA_IRQHandler(&hdma_usart2_tx);     /* la HAL lo revisa */
}

/* 5. PINES Y DMA
 * QUE HACE: prepara todo el hardware que usa la UART: relojes, pines, los dos DMA y las
 *   prioridades de las interrupciones.
 * QUIEN LA LLAMA: la HAL, sola, desde adentro de HAL_UART_Init(). Yo no la llamo.
 *   La HAL deja esta funcion "vacia" para que cada proyecto escriba la suya; como yo la
 *   escribo con el mismo nombre, la HAL usa la mia.
 * LOS PASOS:
 *   1. Le doy reloj a la UART2, al puerto A y al DMA1.
 *   2. Conecto PA2 y PA3 a la UART (funcion alterna AF7).
 *   3. Configuro el DMA de recibir: de la UART a la memoria.
 *   4. Configuro el DMA de mandar: de la memoria a la UART.
 *   5. Activo las tres interrupciones con prioridad 2.
 */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio = {0};             /* la configuracion de los pines, empezando en ceros */

    if (huart->Instance != USART2) {         /* solo configuro la USART2 */
        return;
    }

    /* 1. Reloj para la UART2, el puerto A y el DMA1 */
    __HAL_RCC_USART2_CLK_ENABLE();           /* reloj para la USART2 */
    __HAL_RCC_GPIOA_CLK_ENABLE();            /* reloj para el puerto A (PA2 y PA3) */
    __HAL_RCC_DMA1_CLK_ENABLE();             /* reloj para el DMA1 */

    /* 2. PA2 (TX) y PA3 (RX) en la funcion alterna AF7 = USART2 */
    gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;   /* configuro los dos pines a la vez */
    gpio.Mode      = GPIO_MODE_AF_PP;           /* funcion alterna: el pin lo maneja la UART, no el programa */
    gpio.Pull      = GPIO_PULLUP;               /* pull-up: en reposo la linea queda en 1, como pide la UART */
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;      /* cambios rapidos, para que los bits salgan limpios a 115200 */
    gpio.Alternate = GPIO_AF7_USART2;           /* en estos pines, la funcion alterna 7 es la USART2 */
    HAL_GPIO_Init(GPIOA, &gpio);                /* la HAL escribe esta configuracion */

    /* 3. DMA para recibir: Stream5 canal 4, de la UART a la memoria, letra por letra */
    hdma_usart2_rx.Instance                 = DMA1_Stream5;          /* el stream que la tabla le da a USART2_RX */
    hdma_usart2_rx.Init.Channel             = DMA_CHANNEL_4;         /* el canal de USART2_RX en ese stream */
    hdma_usart2_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;  /* de la UART a la memoria */
    hdma_usart2_rx.Init.PeriphInc           = DMA_PINC_DISABLE;   /* siempre lee del mismo registro de la UART (DR) */
    hdma_usart2_rx.Init.MemInc              = DMA_MINC_ENABLE;    /* en la memoria avanza una casilla por cada letra */
    hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;   /* lee de a 1 byte (una letra) */
    hdma_usart2_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;   /* escribe de a 1 byte */
    hdma_usart2_rx.Init.Mode                = DMA_NORMAL;            /* se detiene cuando llena la caja (no vuelve a empezar solo) */
    hdma_usart2_rx.Init.Priority            = DMA_PRIORITY_HIGH;     /* recibir es mas urgente: no se puede perder una letra */
    hdma_usart2_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;  /* paso directo, sin la memoria intermedia (FIFO) del DMA */
    if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK) {                   /* la HAL escribe la configuracion del DMA */
        Error_Handler();                                             /* si falla, me detengo */
    }
    __HAL_LINKDMA(huart, hdmarx, hdma_usart2_rx);                    /* le digo a la HAL: este es el DMA de recibir de la UART */

    /* 4. DMA para mandar: Stream6 canal 4, de la memoria a la UART */
    hdma_usart2_tx.Instance                 = DMA1_Stream6;          /* el stream que la tabla le da a USART2_TX */
    hdma_usart2_tx.Init.Channel             = DMA_CHANNEL_4;         /* el canal de USART2_TX */
    hdma_usart2_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;  /* de la memoria a la UART */
    hdma_usart2_tx.Init.PeriphInc           = DMA_PINC_DISABLE;      /* siempre escribe en el mismo registro de la UART (DR) */
    hdma_usart2_tx.Init.MemInc              = DMA_MINC_ENABLE;       /* en la memoria avanza letra por letra */
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;   /* de a 1 byte */
    hdma_usart2_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;   /* de a 1 byte */
    hdma_usart2_tx.Init.Mode                = DMA_NORMAL;            /* manda el texto una vez y para */
    hdma_usart2_tx.Init.Priority            = DMA_PRIORITY_LOW;      /* mandar puede esperar un poquito */
    hdma_usart2_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;  /* sin FIFO */
    if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK) {                   /* la HAL escribe la configuracion */
        Error_Handler();                                             /* si falla, me detengo */
    }
    __HAL_LINKDMA(huart, hdmatx, hdma_usart2_tx);                    /* le digo a la HAL: este es el DMA de mandar de la UART */

    /* 5. Prioridad 2: menos urgente que el acelerometro (1), que no puede perder datos
          a 1 kHz, pero mas urgente que el LED y la OLED (3), que pueden esperar */
    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0);   /* prioridad del DMA de recibir */
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);           /* y lo activo */
    HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 2, 0);   /* prioridad del DMA de mandar */
    HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);           /* y lo activo */
    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);         /* prioridad de la UART (para el aviso de silencio IDLE) */
    HAL_NVIC_EnableIRQ(USART2_IRQn);                 /* y la activo */
}

/* 6. CALLBACKS DE LA HAL
 * Un callback es una funcion mia que la HAL llama cuando termina algo. Yo no las llamo:
 * la HAL las llama desde las interrupciones de la seccion 4. Como corren dentro de una
 * interrupcion, las dejo cortas: solo anoto lo que paso y el trabajo pesado lo hace
 * despues el programa principal. */

/* La HAL la llama cuando termino un grupo de letras: hubo silencio (IDLE) o se lleno la caja.
 * LOS PASOS:
 *   1. Ignoro el aviso de "la caja va por la mitad" (HT), que no me sirve.
 *   2. Anoto cuantas letras llegaron y marco la caja como lista (ready = true).
 *   3. Si la otra caja esta libre, pongo al DMA a llenarla. Asi no se pierde nada de lo
 *      que siga llegando.
 *   4. Si la otra caja todavia no la he leido, el DMA se queda parado (rx_paused = true).
 *      uart_process_rx() lo vuelve a arrancar cuando libere una caja. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    /* el aviso de "va por la mitad" (HT) no lo uso */
    if ((huart->Instance == USART2) &&                              /* es mi UART */
        (HAL_UARTEx_GetRxEventType(huart) != HAL_UART_RXEVENT_HT)) { /* y no es el aviso de la mitad */
        uint8_t filled_index = rx_dma_index;                 /* la caja que el DMA acaba de llenar */
        uint8_t other_index = (uint8_t)(1U - filled_index);  /* la otra caja (si era 0 es 1, si era 1 es 0) */

        rx_block[filled_index].size = Size;      /* anoto cuantas letras llegaron */
        rx_block[filled_index].ready = true;     /* esta caja ya es del programa */

        if (!rx_block[other_index].ready) {      /* si la otra caja esta libre... */
            rx_dma_index = other_index;          /* ...el DMA pasa a esa */
            uart_start_rx();                     /* y sigue recibiendo */
        } else {
            rx_paused = true;                    /* no hay caja libre: el DMA para y uart_process_rx() lo rearranca */
        }
    }
}

/* La HAL la llama cuando salio la ultima letra: el DMA de mandar queda libre.
 * Solo bajo la marca tx_busy, asi en la siguiente vuelta uart_flush() puede mandar mas. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {   /* es mi UART */
        tx_busy = false;               /* uart_flush() ya puede mandar lo siguiente */
    }
}

/* La HAL la llama si hubo un error en la linea (ruido, una letra que se perdio...).
 * Cuando hay error, la HAL detiene el DMA. Si no hiciera nada, la placa dejaria de
 * escuchar comandos. Por eso:
 *   - si el error corto un envio, libero el DMA de mandar para no quedar trabada;
 *   - vuelvo a poner al DMA a recibir (salvo que estuviera parado a proposito, esperando
 *     a que yo libere una caja). */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {                  /* es mi UART */
        if (huart->gState == HAL_UART_STATE_READY) {  /* si el error corto el envio... */
            tx_busy = false;                          /* ...libero el TX para no quedarme trabada */
        }
        if (!rx_paused) {                             /* si el DMA no estaba parado a proposito... */
            uart_start_rx();                          /* ...lo vuelvo a poner a recibir */
        }
    }
}

/* 7. FUNCIONES INTERNAS */

/* Pone al DMA a llenar la caja rx_dma_index.
 * HAL_UARTEx_ReceiveToIdle_DMA() quiere decir "recibe con DMA hasta que haya silencio":
 * el DMA llena la caja y me avisa cuando la linea se queda callada o cuando la caja se
 * llena, lo que pase primero. Despues apago el aviso de "va por la mitad", que la HAL
 * prende sola y que yo no uso. */
static void uart_start_rx(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_block[rx_dma_index].data,   /* el DMA llena esta caja... */
                                     RX_BLOCK_SIZE) == HAL_OK) {             /* ...hasta 32 letras o hasta que haya silencio */
        __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);   /* apago el aviso de "va por la mitad" */
    }
}

/* Agrega letras al final del texto que espera para salir.
 * Si el texto no cabe completo, no agrego nada. Prefiero perder un mensaje entero que
 * mandar uno cortado a la mitad, que confundiria al leerlo en CoolTerm. */
static void uart_send_bytes(const uint8_t *data, uint16_t length)
{
    if (length > (TX_BUF_SIZE - tx_fill_len)) {        /* no cabe */
        return;                                        /* lo descarto entero (no lo corto a la mitad) */
    }
    memcpy(&tx_fill[tx_fill_len], data, length);       /* copio las letras justo despues de lo que ya habia */
    tx_fill_len = (uint16_t)(tx_fill_len + length);    /* ahora hay mas letras esperando */
}

/* Procesa UNA letra que llego desde CoolTerm. Hay cuatro casos:
 *   - Enter ('\r' o '\n'): la linea esta completa. Bajo de renglon, ejecuto el comando y
 *     muestro "> " para que se vea que espero el siguiente.
 *   - Borrar (backspace): quito la ultima letra de la linea y tambien de la pantalla de
 *     CoolTerm. "\b \b" quiere decir: me devuelvo un espacio, escribo un espacio encima
 *     de la letra (la tapo) y me devuelvo otra vez.
 *   - Una letra normal: la guardo en la linea y la devuelvo a CoolTerm (eco). Sin el eco,
 *     no veria lo que estoy escribiendo.
 *   - Si ya no cabe (mas de 63 letras): marco el error y lo aviso al dar Enter.
 * Algunas terminales mandan el Enter como dos letras ("\r\n"). Si veo un '\n' justo
 * despues de un '\r', lo ignoro, para no ejecutar el comando dos veces. */
static void line_add_byte(uint8_t new_byte)
{
    static uint8_t previous_byte = 0U;   /* la letra anterior. static: la recuerda entre una llamada y otra */

    /* \n justo despues de \r es el mismo Enter: lo ignoro */
    if ((new_byte == '\n') && (previous_byte == '\r')) {
        previous_byte = new_byte;        /* recuerdo esta letra */
        return;                          /* y no hago nada mas */
    }
    previous_byte = new_byte;            /* recuerdo esta letra para la proxima vez */

    if ((new_byte == '\r') || (new_byte == '\n')) {          /* Enter */
        uart_send_text("\r\n");                              /* bajo de renglon en la terminal */
        line_execute();                                      /* ejecuto el comando */
        uart_send_text("> ");                                /* y muestro el simbolo para el siguiente */
    } else if ((new_byte == '\b') || (new_byte == 0x7FU)) {  /* borrar (segun la terminal llega como 0x08 o 0x7F) */
        if (line_len > 0U) {                                 /* solo si hay algo que borrar */
            line_len--;                                      /* quito la ultima letra de la linea */
            uart_send_text("\b \b");                         /* borro la letra tambien en la terminal */
        }
    } else if (line_len < LINE_MAX_LEN) {                    /* una letra normal y todavia cabe */
        line[line_len] = (char)new_byte;                     /* la guardo al final de la linea */
        line_len++;                                          /* la linea crece en uno */
        uart_send_bytes(&new_byte, 1U);                      /* eco: la devuelvo para que se vea en CoolTerm */
    } else {                                                 /* ya no cabe */
        line_too_long = true;                                /* lo marco: al dar Enter aviso el error */
    }
}

/* Ejecuta la linea cuando llega el Enter.
 * LOS PASOS:
 *   1. Si la linea fue demasiado larga, aviso el error y no ejecuto nada.
 *   2. Si no, cierro el texto con '\0' (en C asi se marca donde termina un texto).
 *   3. cmd_parse() la parte en palabras ("servo angulo 90" -> "servo", "angulo", "90").
 *   4. Si el comando existe, commands_execute() lo hace y manda su propia respuesta.
 *   5. Dejo la linea vacia para el siguiente comando. */
static void line_execute(void)
{
    cmd_t cmd;   /* aqui cmd_parse() deja el comando separado en palabras */

    if (line_too_long) {                                   /* si la linea se paso de 63 letras... */
        uart_send_text("error: linea muy larga\r\n");      /* ...aviso y no ejecuto nada */
    } else {
        line[line_len] = '\0';                             /* cierro el texto: en C un texto termina en '\0' */
        if (cmd_parse(line, &cmd)) {                       /* si la linea tenia un comando conocido... */
            commands_execute(&cmd);              /* ...lo ejecuto; el comando manda su propia respuesta */
        }
    }
    line_len = 0U;                                         /* empiezo una linea nueva vacia */
    line_too_long = false;                                 /* y borro la marca de error */
}
