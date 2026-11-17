/*
 ******************************************************************************
 * @file    main.c
 * @author  Maria de los Angeles Mosquera Aristizabal
 * @brief   Tarea #2 - Taller V (2026-2): Timers en modo simple, captura, PWM y encoder.
 *          Codigo bare-metal con CMSIS para el STM32F411RE (sin HAL).
 ******************************************************************************
 *
 * ======================= DESCRIPCION GENERAL ======================= *
 *
 * El equipo usa 5 timers del microcontrolador, cada uno en un modo distinto:
 *   - Un LED de estado parpadea siempre para mostrar que el MCU esta funcionando.
 *   - Un encoder rotativo ajusta el "duty" de 4 senales PWM: los 3 colores de un
 *     LED RGB y un DAC simple (PWM -> filtro pasa-bajos -> buffer) de 0 a 3.3 V.
 *   - El boton (SW1) del encoder elige que senal controla el encoder (5 modos).
 *   - Un canal de captura mide la frecuencia de una senal externa.
 *
 *
 * ======================= HARDWARE UTILIZADO ======================= *
 *
 *  - Tarjeta NUCLEO-F411RE (STM32F411RE, ARM Cortex-M4).
 *    Reloj: HSI interno de 16 MHz, sin PLL. Todos los timers reciben 16 MHz.
 *  - Boton de reset: boton negro RESET (B2) de la NUCLEO, conectado a NRST.
 *    Disponible en todo momento.
 *  - LED de estado: LED de la tarjeta conectado a PH1.
 *  - LED RGB de ANODO COMUN: el anodo va a 3.3 V y cada catodo va a su pin PWM
 *    a traves de una resistencia propia que limita la corriente de cada color:
 *      R_rojo = R_verde = R_azul = 1 kohm.
 *    Corriente maxima por color: I = (3.3 V - Vf) / 1 kohm, unos pocos mA, muy por
 *    debajo del limite de un pin del MCU (25 mA).
 *    Un color se enciende cuando su pin esta en BAJO.
 *  - Modulo encoder de rotacion KY-040, alimentado a 3.3 V (+ a 3.3 V, GND a GND).
 *    Senales: CLK y DT (cuadratura, 20 pasos por vuelta: cada paso es un ciclo
 *    completo = 4 flancos) y SW (boton, activo en bajo: une el pin con GND).
 *    El modulo trae resistencias pull-up de 10 kohm en CLK y DT; el SW no siempre
 *    la trae, por eso PB0 usa la pull-up interna del MCU.
 *  - DAC simple (cuarta senal PWM), en cascada:
 *      1. Filtro pasa-bajos RC de segundo orden (dos etapas en cascada):
 *
 *           PB7 --[2.2k]--+--[22k]--+--> entrada (+) del opamp
 *                         |         |
 *                     [100 nF]   [10 nF]
 *                     (104)      (103)
 *                         |         |
 *                        GND       GND
 *
 *         Cada etapa tiene el mismo RC: 2.2 kohm x 100 nF = 22 kohm x 10 nF = 220 us
 *         -> fc por etapa = 1 / (2 x pi x R x C) ~= 723 Hz.
 *         La segunda etapa tiene R 10 veces mayor y C 10 veces menor para cargar poco
 *         a la primera. El conjunto corta en ~435 Hz (cerca de los 500 Hz pedidos) y
 *         cae 40 dB/decada: a 16 kHz el rizado del PWM queda en unos pocos mV.
 *      2. Amplificador operacional MCP6004 (Microchip, 4 opamps en un chip, entrada y
 *         salida rail-to-rail), alimentado a 3.3 V (la misma del MCU), con un capacitor
 *         de desacople de 100 nF entre VDD y GND. Se usa uno de sus 4 opamps
 *         como seguidor de voltaje (buffer, G = 1): salida unida a la entrada (-) y el
 *         filtro a la entrada (+). Aisla el filtro de la carga. Por ser rail-to-rail,
 *         su salida llega a ~25 mV de cada riel: con 3.3 V de alimentacion el DAC
 *         cubre practicamente todo el rango, de ~0 V a ~3.27 V.
 *      3. Resistencia de salida de 3.9 kohm despues del buffer: protege la salida del
 *         opamp (limita la corriente si el punto de medicion se pone en corto).
 *         Con un multimetro u osciloscopio (alta impedancia) casi no cae voltaje en ella.
 *      4. Punto de medicion (multimetro u osciloscopio) despues de la resistencia.
 *  - Captura: senal externa de 0 a 3.3 V conectada a PB10 (GND comun con la NUCLEO).
 *
 *
 * ======================= MAPA DE PINES ======================= *
 *
 *   Pin    Modo / AF            Periferico     Funcion
 *   -----  -------------------  -------------  ------------------------------------
 *   PH1    Salida push-pull     GPIO (TIM11)   LED de estado (blinky)
 *   PB6    AF2                  TIM4_CH1       PWM -> LED rojo
 *   PB7    AF2                  TIM4_CH2       PWM -> DAC (filtro RC + buffer)
 *   PB8    AF2                  TIM4_CH3       PWM -> LED azul
 *   PB9    AF2                  TIM4_CH4       PWM -> LED verde
 *   PA0    AF2, pull-up         TIM5_CH1       Encoder CLK
 *   PA1    AF2, pull-up         TIM5_CH2       Encoder DT
 *   PB0    Entrada, pull-up     EXTI linea 0   Encoder SW (SW1), flanco de bajada
 *   PB10   AF1                  TIM2_CH3       Entrada del captador de frecuencia
 *
 *
 * ======================= TIMERS ======================= *
 *
 *   Rol       Timer  Bits  Modo                 Configuracion
 *   --------  -----  ----  -------------------  ------------------------------------------
 *   Timer_A   TIM11  16    Base de tiempo + IRQ PSC 16000-1 (1 ms), ARR 250-1 -> 250 ms
 *   Timer_B   TIM4   16    PWM mode 1, 4 canales PSC 0 (62.5 ns), ARR 1000-1 -> 16 kHz
 *   Timer_C   TIM2   32    Captura (CH3) + IRQ  PSC 16-1 (1 us), ARR 0xFFFFFFFF
 *   Timer_D   TIM5   32    Encoder (esclavo)    Modo encoder 3, filtro maximo, ARR 0xFFFFFFFF
 *   Timer_E   TIM10  16    One-pulse + IRQ      PSC 16000-1 (1 ms), ARR 50-1 -> 50 ms
 *
 *
 * ======================= FUNCIONAMIENTO ======================= *
 *
 * 1. Blinky (Timer_A, TIM11): interrumpe cada 250 ms; el LED de PH1 cambia de estado
 *    en cada interrupcion (parpadeo de 2 Hz), sin importar lo que haga el resto.
 *
 * 2. PWM (Timer_B, TIM4): los 4 canales comparten la frecuencia (16 kHz) y cada uno
 *    tiene su duty de 0 a 1000 (0 % a 100 %) en su CCRx.
 *    - 16 kHz esta muy por encima del corte del filtro (~435 Hz): el DAC sale con poco
 *      rizado y el LED RGB no parpadea a la vista.
 *    - Como el LED es de anodo comun, cada color enciende cuando su pin esta en BAJO.
 *      Por eso pwm_SetDuty() INVIERTE el duty de los 3 colores antes de escribirlo:
 *        CCRx = 1000 - duty
 *      Asi, en todo el programa un duty mayor da MAS brillo y duty 0 lo apaga.
 *    - El duty del DAC NO se invierte (CCR2 = duty): Vout ~= 3.3 V x duty / 1000
 *      (resolucion de 3.3 mV por paso del duty).
 *
 * 3. Encoder (Timer_D, TIM5): en modo encoder 3 el contador ya no avanza con el reloj
 *    sino con los flancos de CLK y DT (modo esclavo). Cada paso fisico de la perilla
 *    suma 4 cuentas (CW) o resta 4 (CCW). El CNT se lee con signo (int32_t), se
 *    convierte en pasos (cuentas / 4) y se vuelve a 0. Cada paso cambia el duty un 5 %.
 *
 * 4. SW1 con debounce (EXTI0 + Timer_E, TIM10):
 *    - Primer flanco de bajada en PB0 -> la ISR de EXTI0 apaga la linea EXTI0 (los
 *      rebotes ya no interrumpen) y arranca TIM10 en un solo disparo de 50 ms.
 *    - A los 50 ms la ISR de TIM10 lee PB0: si sigue en 0 el toque es real y se avisa
 *      a la FSM; si ya esta en 1 era ruido y se descarta. Luego reactiva la linea EXTI0.
 *    - Resultado: exactamente un cambio de modo por cada toque, aunque el boton rebote.
 *
 * 5. Modos (los selecciona SW1, en orden circular):
 *      COLOR_ROJO -> COLOR_VERDE -> COLOR_AZUL -> COLOR_ALL -> OTHERS -> COLOR_ROJO
 *    (en el codigo: MODE_RED, MODE_GREEN, MODE_BLUE, MODE_ALL y MODE_OTHERS)
 *    - COLOR_ROJO / VERDE / AZUL: el encoder cambia solo el duty de ese color;
 *      los demas no cambian.
 *    - COLOR_ALL: el encoder cambia el duty de los tres colores a la vez.
 *    - OTHERS: el encoder cambia el duty del DAC -> voltaje de 0 V a 3.3 V.
 *    Al arrancar: modo COLOR_ROJO, los tres colores al 50 % y el DAC al 50 % (~1.65 V).
 *    Todos los duty se saturan entre 0 y 1000.
 *
 * 6. Captador (Timer_C, TIM2): CNT cuenta microsegundos sin parar. En cada flanco de
 *    subida de PB10 el hardware copia CNT en CCR3 y la ISR calcula:
 *      periodo [us]    = captura actual - captura anterior
 *      frecuencia [Hz] = 1 / (periodo x 10^-6) = 1 000 000 / periodo
 *    El resultado queda en frequency_hz (se observa en el depurador). La resolucion es
 *    de 1 us: por ejemplo, el PWM de 16 kHz (62.5 us) se lee como 62 o 63 us.
 *
 * 7. Organizacion del codigo: Maquina de Estados Finitos (FSM), patron switch-case.
 *    Las ISR solo levantan banderas volatile; fsm_GetNextEvent() las convierte en UN
 *    evento (prioridad: encoder > SW1 > blinky > captura) y el while(1) nunca se
 *    bloquea. STATE_IDLE es el unico estado que lee eventos; cada evento lleva a un
 *    estado que hace UNA tarea y vuelve a IDLE.
 *
 *     Estado actual             Evento              Estado siguiente          Accion [ENTER]
 *     ------------------------  ------------------  ------------------------  ----------------------
 *     STATE_IDLE                EV_ENCODER_CHANGED  STATE_UPDATE_DUTY         -
 *     STATE_IDLE                EV_SW_PRESSED       STATE_CHANGE_MODE         -
 *     STATE_IDLE                EV_BLINK_TICK       STATE_BLINK               -
 *     STATE_IDLE                EV_CAPTURE_READY    STATE_MEASURE_FREQUENCY   -
 *     STATE_UPDATE_DUTY         (incondicional)     STATE_IDLE                duty_ApplySteps()
 *     STATE_CHANGE_MODE         (incondicional)     STATE_IDLE                mode_SelectNext()
 *     STATE_BLINK               (incondicional)     STATE_IDLE                led_Toggle()
 *     STATE_MEASURE_FREQUENCY   (incondicional)     STATE_IDLE                frequency_Compute()
 *     STATE_ERROR               (cualquiera)        STATE_IDLE                recuperacion
 *
 ******************************************************************************
 */

#include <stdint.h>
#include "stm32f411xe.h"

/* ---------- Blinky (TIM11) ---------- */
/* 16 MHz / 16000 = 1 kHz -> 1 tick = 1 ms */
#define TIM11_PSC_1MS		(16000U - 1U)
/* 250 ticks de 1 ms = 250 ms entre cada UpdateEvent */
#define BLINKY_ARR			(250U - 1U)

/* ---------- PWM (TIM4) ---------- */
/* Sin division: 16 MHz / 1 = 16 MHz -> 1 tick = 62.5 ns */
#define TIM4_PSC			(0U)
/* 1000 ticks de 62.5 ns = 62.5 us -> 16 kHz.
 * 16 kHz esta muy por encima del corte del filtro (~435 Hz, 2do orden): el filtro deja
 * un voltaje DC con poco rizado en el DAC y el ojo no ve parpadeo en el LED RGB.
 * Con 1000 pasos, cada paso del duty vale 3.3 V / 1000 = 3.3 mV en el DAC. */
#define TIM4_ARR			(1000U - 1U)
/* Duty maximo: CCR = ARR + 1 deja la salida siempre en alto (100 %) */
#define PWM_DUTY_MAX		(TIM4_ARR + 1U)

/* Canal de TIM4 que usa cada salida */
#define PWM_CH_RED			(1U)
#define PWM_CH_OPAMP		(2U)
#define PWM_CH_BLUE			(3U)
#define PWM_CH_GREEN		(4U)

/* ---------- DAC simple (CH2 -> filtro RC + opamp buffer) ---------- */
/* Vout ~= 3.3 V x duty / 1000. Con signo para comparar con los limites al restar */
#define DAC_DUTY_INIT		(500)	/* 50 % -> ~1.65 V al arrancar */
#define DAC_DUTY_STEP		(50)	/* 5 % por paso del encoder -> ~0.165 V */

/* ---------- Limites del duty (LED RGB y DAC) ---------- */
/* Con signo (int32_t) para poder comparar resultados negativos al bajar el duty */
#define DUTY_MIN		(0)
#define DUTY_MAX		((int32_t)PWM_DUTY_MAX)

/* ---------- LED RGB (lo controla el encoder) ---------- */
#define LED_DUTY_INIT		(500)	/* Brillo inicial de cada color: 50 % */
#define LED_DUTY_STEP		(50)	/* Lo que sube o baja el duty por cada paso del encoder: 5 % */

/* ---------- Encoder (TIM5) ---------- */
/* TIM5 es de 32 bits: con el maximo no se desborda en uso normal */
#define ENCODER_ARR			(0xFFFFFFFFU)
/* El modo encoder 3 cuenta 4 flancos por cada paso fisico.
 * Sin 'U' a proposito: se compara con numeros negativos */
#define COUNTS_PER_STEP		(4)

/* ---------- Debounce del SW (TIM10) ---------- */
/* 16 MHz / 16000 = 1 kHz -> 1 tick = 1 ms */
#define TIM10_PSC_1MS		(16000U - 1U)
/* Tiempo de espera del debounce: 50 ticks de 1 ms = 50 ms.
 * Un rebote mecanico dura pocos ms; 50 ms lo cubre y sigue sintiendose inmediato. */
#define DEBOUNCE_ARR		(50U - 1U)

/* ---------- Captador de frecuencia (TIM2, 32 bits) ---------- */
/* 16 MHz / 16 = 1 MHz -> 1 tick = 1 us: el periodo sale directamente en microsegundos */
#define TIM2_PSC_1US		(16U - 1U)
/* ARR al maximo de 32 bits: CNT corre libre de 0 a 0xFFFFFFFF (unos 71 minutos) */
#define CAPTURE_ARR			(0xFFFFFFFFU)
/* frecuencia = 1 / (periodo x 10^-6) = 1 000 000 / periodo, con el periodo en us */
#define US_PER_SECOND		(1000000U)

/* Flag que levanta la ISR de TIM11 y que atiende main() */
volatile uint8_t blinky_flag = 0U;

/* Flag que levanta la ISR de TIM10 cuando confirma un toque real del SW (ya sin rebote) */
volatile uint8_t sw_flag = 0U;

/* Captador: la ISR de TIM2 deja el ultimo periodo medido (en us) y levanta la bandera */
volatile uint32_t capture_period_us = 0U;
volatile uint8_t  capture_flag      = 0U;

/* Ultima frecuencia calculada (en Hz). Verla en el depurador (Watch) */
uint32_t frequency_hz = 0U;

/* ---------- FSM ---------- */

/* Estados de la FSM (el QUE) */
typedef enum
{
	STATE_IDLE,					/* Reposo: espera un evento sin hacer nada mas (no bloquea) */
	STATE_UPDATE_DUTY,			/* Atiende el giro del encoder: cambia el duty segun el modo */
	STATE_CHANGE_MODE,			/* Atiende el SW: pasa al siguiente color */
	STATE_BLINK,				/* Atiende el tick de TIM11: cambia el LED de estado */
	STATE_MEASURE_FREQUENCY,	/* Atiende una captura nueva: calcula la frecuencia */
	STATE_ERROR,				/* Estado invalido: se recupera hacia STATE_IDLE */
	NUM_STATES					/* Centinela: cantidad de estados, sirve para validar el rango */
} State_t;

/* Eventos de la FSM (lo que hace cambiar de estado) */
typedef enum
{
	EV_NONE,					/* No ha ocurrido nada */
	EV_ENCODER_CHANGED,			/* El encoder avanzo o retrocedio al menos un paso */
	EV_SW_PRESSED,				/* Se presiono el SW (ya filtrado el rebote) */
	EV_BLINK_TICK,				/* Vencio el periodo del blinky (250 ms) */
	EV_CAPTURE_READY			/* El captador midio un periodo nuevo */
} Event_t;

/* Lo que controla el encoder (lo cambia el SW) */
typedef enum
{
	MODE_RED,					/* Solo el rojo */
	MODE_GREEN,					/* Solo el verde */
	MODE_BLUE,					/* Solo el azul */
	MODE_ALL,					/* Los tres colores a la vez */
	MODE_OTHERS					/* El DAC: duty del CH2 -> voltaje de 0 a 3.3 V */
} Mode_t;

State_t current_state = STATE_IDLE;		/* Estado actual, siempre inicia en reposo */
uint8_t state_entry_flag = 1U;			/* 1 al llegar a un estado: su [ENTER] corre una sola vez */
Mode_t current_mode = MODE_RED;			/* Lo que controla el encoder */

/* Duty de cada color (con signo para comparar con los limites al restar) */
int32_t duty_red   = LED_DUTY_INIT;
int32_t duty_green = LED_DUTY_INIT;
int32_t duty_blue  = LED_DUTY_INIT;

/* Duty del DAC (CH2): define el voltaje a la salida del filtro + buffer */
int32_t duty_dac   = DAC_DUTY_INIT;


/* Prototipos de funciones privadas */

/* Inicializacion del hardware */
static void gpio_Config(void);
static void tim11_Config(void);
static void tim4_Config(void);
static void tim5_EncoderConfig(void);
static void exti0_Config(void);
static void tim2_CaptureConfig(void);
static void tim10_DebounceConfig(void);

/* Drivers (cambian el hardware en ejecucion) */
static void led_Toggle(void);
static void pwm_SetDuty(uint8_t channel, uint16_t duty);

/* Drivers de la FSM (el COMO) */
static Event_t fsm_GetNextEvent(void);
static void duty_ApplySteps(void);
static int32_t duty_Saturate(int32_t duty);
static void mode_SelectNext(void);
static void frequency_Compute(void);

int main(void)
{
	Event_t current_event = EV_NONE;	/* Evento que se evalua en cada pasada del ciclo */

	gpio_Config();
	tim4_Config();
	tim5_EncoderConfig();
	tim10_DebounceConfig();	/* Antes del EXTI: la ISR de EXTI0 lo arranca */
	exti0_Config();
	tim2_CaptureConfig();
	tim11_Config();		/* Ultimo: las interrupciones empiezan con todo el hardware listo */

	/* Valores iniciales del PWM */
	pwm_SetDuty(PWM_CH_RED,   (uint16_t)duty_red);
	pwm_SetDuty(PWM_CH_GREEN, (uint16_t)duty_green);
	pwm_SetDuty(PWM_CH_BLUE,  (uint16_t)duty_blue);
	pwm_SetDuty(PWM_CH_OPAMP, (uint16_t)duty_dac);

	/* Ciclo infinito: lee un evento, evalua el estado y reacciona.
	 * Sin delays: cada pasada procesa a lo sumo UN evento y UNA transicion. */
	while (1)
	{
		/* Safeguard: si el estado esta fuera de rango, recuperarse por STATE_ERROR */
		if (current_state >= NUM_STATES)
		{
			current_state = STATE_ERROR;
			state_entry_flag = 1U;
		}

		switch (current_state)
		{
			case STATE_IDLE:
				/* [ENTER] Aqui no hay nada que preparar */
				if (state_entry_flag == 1U)
				{
					state_entry_flag = 0U;
				}

				/* [DO] Solo IDLE consume eventos */
				current_event = fsm_GetNextEvent();

				/* Transiciones */
				if (current_event == EV_ENCODER_CHANGED)
				{
					current_state = STATE_UPDATE_DUTY;
					state_entry_flag = 1U;
				}
				else if (current_event == EV_SW_PRESSED)
				{
					current_state = STATE_CHANGE_MODE;
					state_entry_flag = 1U;
				}
				else if (current_event == EV_BLINK_TICK)
				{
					current_state = STATE_BLINK;
					state_entry_flag = 1U;
				}
				else if (current_event == EV_CAPTURE_READY)
				{
					current_state = STATE_MEASURE_FREQUENCY;
					state_entry_flag = 1U;
				}
				else
				{
					/* EV_NONE: se queda en reposo */
				}
				break;

			case STATE_UPDATE_DUTY:
				/* [ENTER] Cambiar el duty segun el modo, una vez por cada evento del encoder */
				if (state_entry_flag == 1U)
				{
					duty_ApplySteps();
					state_entry_flag = 0U;
				}
				/* Transicion incondicional: tarea atendida, volver al reposo */
				current_state = STATE_IDLE;
				state_entry_flag = 1U;
				break;

			case STATE_CHANGE_MODE:
				/* [ENTER] Pasar al siguiente modo, una vez por cada toque del SW */
				if (state_entry_flag == 1U)
				{
					mode_SelectNext();
					state_entry_flag = 0U;
				}
				current_state = STATE_IDLE;
				state_entry_flag = 1U;
				break;

			case STATE_BLINK:
				/* [ENTER] Cambiar el LED de estado */
				if (state_entry_flag == 1U)
				{
					led_Toggle();
					state_entry_flag = 0U;
				}
				current_state = STATE_IDLE;
				state_entry_flag = 1U;
				break;

			case STATE_MEASURE_FREQUENCY:
				/* [ENTER] Calcular la frecuencia con el ultimo periodo medido */
				if (state_entry_flag == 1U)
				{
					frequency_Compute();
					state_entry_flag = 0U;
				}
				current_state = STATE_IDLE;
				state_entry_flag = 1U;
				break;

			case STATE_ERROR:	/* Comparte codigo con default: la recuperacion es la misma */
			default:			/* Cualquier estado desconocido se recupera hacia el reposo */
				current_state = STATE_IDLE;
				state_entry_flag = 1U;
				break;
		}
	}
}

/* ==================== Inicializacion del hardware ==================== */

/* Configura todos los pines del proyecto */
static void gpio_Config(void)
{
	/* PH1: LED de estado, salida push-pull, sin pull, velocidad baja */
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOHEN;

	GPIOH->ODR     &= ~GPIO_ODR_OD1;			/* Arranca apagado */
	GPIOH->MODER   &= ~GPIO_MODER_MODE1;		/* Limpiar (00) */
	GPIOH->MODER   |=  GPIO_MODER_MODE1_0;		/* (01) salida */
	GPIOH->OTYPER  &= ~GPIO_OTYPER_OT1;			/* Push-pull */
	GPIOH->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED1;	/* Velocidad baja */
	GPIOH->PUPDR   &= ~GPIO_PUPDR_PUPD1;		/* Sin pull-up / pull-down */

	/* PWM TIM4: PB6 (CH1), PB7 (CH2), PB8 (CH3), PB9 (CH4), todos en AF2 */
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;

	/* MODER: limpiar (00) y poner (10) funcion alterna en los 4 pines */
	GPIOB->MODER &= ~(GPIO_MODER_MODE6 | GPIO_MODER_MODE7 |
					  GPIO_MODER_MODE8 | GPIO_MODER_MODE9);
	GPIOB->MODER |=  (GPIO_MODER_MODE6_1 | GPIO_MODER_MODE7_1 |
					  GPIO_MODER_MODE8_1 | GPIO_MODER_MODE9_1);

	/* AFR[0] (AFRL, pines 0 a 7): PB6 y PB7 en (0010) AF2 */
	GPIOB->AFR[0] &= ~(GPIO_AFRL_AFSEL6 | GPIO_AFRL_AFSEL7);
	GPIOB->AFR[0] |=  (GPIO_AFRL_AFSEL6_1 | GPIO_AFRL_AFSEL7_1);

	/* AFR[1] (AFRH, pines 8 a 15): PB8 y PB9 en (0010) AF2 */
	GPIOB->AFR[1] &= ~(GPIO_AFRH_AFSEL8 | GPIO_AFRH_AFSEL9);
	GPIOB->AFR[1] |=  (GPIO_AFRH_AFSEL8_1 | GPIO_AFRH_AFSEL9_1);

	/* SW del encoder: PB0 como entrada (00) con pull-up (01).
	 * Suelto = 1 (pull-up); presionado = 0 (el SW une el pin con GND).
	 * El reloj de GPIOB ya esta activado arriba. */
	GPIOB->MODER &= ~GPIO_MODER_MODE0;
	GPIOB->PUPDR &= ~GPIO_PUPDR_PUPD0;
	GPIOB->PUPDR |=  GPIO_PUPDR_PUPD0_0;

	/* Captador TIM2: PB10 (CH3) en (10) funcion alterna, (0001) AF1.
	 * Sin pull-up / pull-down: la senal externa maneja el pin. */
	GPIOB->MODER  &= ~GPIO_MODER_MODE10;
	GPIOB->MODER  |=  GPIO_MODER_MODE10_1;
	GPIOB->PUPDR  &= ~GPIO_PUPDR_PUPD10;
	GPIOB->AFR[1] &= ~GPIO_AFRH_AFSEL10;
	GPIOB->AFR[1] |=  GPIO_AFRH_AFSEL10_0;

	/* Encoder TIM5: PA0 (CH1, CLK) y PA1 (CH2, DT), ambos en AF2.
	 * Con AF1 estos mismos pines irian a TIM2; con AF2 van a TIM5 (sin mover cables). */
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;

	/* MODER: limpiar (00) y poner (10) funcion alterna */
	GPIOA->MODER &= ~(GPIO_MODER_MODE0 | GPIO_MODER_MODE1);
	GPIOA->MODER |=  (GPIO_MODER_MODE0_1 | GPIO_MODER_MODE1_1);

	/* PUPDR: pull-up interna (01) por si el modulo no trae resistencias en CLK y DT */
	GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPD0 | GPIO_PUPDR_PUPD1);
	GPIOA->PUPDR |=  (GPIO_PUPDR_PUPD0_0 | GPIO_PUPDR_PUPD1_0);

	/* AFR[0] (AFRL, pines 0 a 7): PA0 y PA1 en (0010) AF2 */
	GPIOA->AFR[0] &= ~(GPIO_AFRL_AFSEL0 | GPIO_AFRL_AFSEL1);
	GPIOA->AFR[0] |=  (GPIO_AFRL_AFSEL0_1 | GPIO_AFRL_AFSEL1_1);
}

/* Configura TIM11 para generar un UpdateEvent con interrupcion cada 250 ms */
static void tim11_Config(void)
{
	RCC->APB2ENR |= RCC_APB2ENR_TIM11EN;		/* Reloj de TIM11 (bus APB2) */

	TIM11->CR1 &= ~TIM_CR1_CEN;					/* Detenido mientras se configura */
	TIM11->PSC  = TIM11_PSC_1MS;				/* Tick de 1 ms */
	TIM11->ARR  = BLINKY_ARR;					/* 250 ms */
	TIM11->CNT  = 0U;

	TIM11->EGR  = TIM_EGR_UG;					/* Cargar PSC y ARR ya */
	TIM11->SR  &= ~TIM_SR_UIF;					/* El UG levanta UIF: bajarlo */

	TIM11->DIER |= TIM_DIER_UIE;				/* Primer interruptor: el timer pide */
	NVIC_EnableIRQ(TIM1_TRG_COM_TIM11_IRQn);	/* Segundo interruptor: el NVIC acepta */

	TIM11->CR1 |= TIM_CR1_CEN;					/* Arrancar, siempre de ultimo */
}

/* Configura TIM4 en PWM mode 1 en los 4 canales.
 * Los 4 canales comparten PSC y ARR (misma frecuencia); cada uno tiene su CCR (su duty).
 * El PWM lo genera el hardware: no necesita interrupcion. */
static void tim4_Config(void)
{
	RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;			/* Reloj de TIM4 (bus APB1) */

	TIM4->CR1 &= ~TIM_CR1_CEN;					/* Detenido mientras se configura */

	/* Base de tiempo, compartida por los 4 canales */
	TIM4->PSC = TIM4_PSC;						/* Tick de 62.5 ns (sin division) */
	TIM4->ARR = TIM4_ARR;						/* Periodo de 62.5 us -> 16 kHz */
	TIM4->CNT = 0U;

	/* Todo apagado hasta que main() fije los valores:
	 * - LED de anodo comun: CCR = PWM_DUTY_MAX deja el pin siempre en ALTO -> apagado
	 * - DAC: CCR = 0 deja el pin siempre en BAJO -> 0 V */
	TIM4->CCR1 = PWM_DUTY_MAX;
	TIM4->CCR2 = 0U;
	TIM4->CCR3 = PWM_DUTY_MAX;
	TIM4->CCR4 = PWM_DUTY_MAX;

	TIM4->CR1 |= TIM_CR1_ARPE;					/* ARR con precarga */

	/* CCMR1: CH1 y CH2 como salida (CCxS = 00), PWM mode 1 (OCxM = 110), CCR con precarga */
	TIM4->CCMR1 &= ~(TIM_CCMR1_CC1S | TIM_CCMR1_OC1M |
					 TIM_CCMR1_CC2S | TIM_CCMR1_OC2M);
	TIM4->CCMR1 |=  (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
					 TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE);

	/* CCMR2: lo mismo para CH3 y CH4 */
	TIM4->CCMR2 &= ~(TIM_CCMR2_CC3S | TIM_CCMR2_OC3M |
					 TIM_CCMR2_CC4S | TIM_CCMR2_OC4M);
	TIM4->CCMR2 |=  (TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3PE |
					 TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4PE);

	/* CCER: polaridad normal en los 4 canales (CCxP = 0): pin en ALTO mientras CNT < CCRx.
	 * La inversion que necesita el LED de anodo comun se hace en pwm_SetDuty(). */
	TIM4->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC2P | TIM_CCER_CC3P | TIM_CCER_CC4P);

	/* CCER: salida de los 4 canales al pin (CCxE = 1) */
	TIM4->CCER |=  (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E);

	TIM4->EGR = TIM_EGR_UG;						/* Cargar PSC, ARR y CCRx ya */
	TIM4->SR &= ~TIM_SR_UIF;					/* El UG levanta UIF: bajarlo */

	TIM4->CR1 |= TIM_CR1_CEN;					/* Arrancar, siempre de ultimo */
}

/* Configura TIM5 en modo encoder 3 (igual que init_tim2_encoder del taller, pero en TIM5).
 * TIM5 trabaja como ESCLAVO: el CNT ya no avanza con el reloj de 16 MHz sino con
 * los flancos de CLK (TI1) y DT (TI2). El sentido de giro decide si sube o baja. */
static void tim5_EncoderConfig(void)
{
	RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;			/* Reloj de TIM5 (bus APB1) */

	TIM5->CR1 &= ~TIM_CR1_CEN;					/* Detenido mientras se configura */

	TIM5->PSC = 0U;								/* Sin division: cada flanco del encoder cuenta */
	TIM5->ARR = ENCODER_ARR;					/* 32 bits: no se desborda en uso normal */

	/* CCMR1: CC1 y CC2 como ENTRADAS mapeadas a TI1 y TI2 (CCxS = 01),
	 * con el filtro digital maximo (ICxF = 1111) para rechazar el rebote */
	TIM5->CCMR1 &= ~(TIM_CCMR1_CC1S | TIM_CCMR1_IC1F |
					 TIM_CCMR1_CC2S | TIM_CCMR1_IC2F);
	TIM5->CCMR1 |=  (TIM_CCMR1_CC1S_0 | TIM_CCMR1_IC1F |
					 TIM_CCMR1_CC2S_0 | TIM_CCMR1_IC2F);

	/* CCER: polaridad sin invertir (CCxP = 0, CCxNP = 0) y los dos canales habilitados */
	TIM5->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC1NP |
					TIM_CCER_CC2P | TIM_CCER_CC2NP);
	TIM5->CCER |=  (TIM_CCER_CC1E | TIM_CCER_CC2E);

	/* SMCR: modo esclavo encoder 3 (SMS = 011), cuenta los flancos de TI1 y TI2 */
	TIM5->SMCR &= ~TIM_SMCR_SMS;
	TIM5->SMCR |=  (TIM_SMCR_SMS_1 | TIM_SMCR_SMS_0);

	TIM5->CNT = 0U;								/* Posicion inicial de la perilla = 0 */

	TIM5->CR1 |= TIM_CR1_CEN;					/* Arrancar, siempre de ultimo */
}

/* Configura la interrupcion externa de PB0 (SW del encoder) en la linea EXTI0,
 * por flanco de bajada (el momento en que se presiona el boton). */
static void exti0_Config(void)
{
	RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;		/* Reloj de SYSCFG (bus APB2) */

	/* Selector de la linea 0: puerto B (0001). La linea 0 la comparten PA0, PB0, PC0...
	 * y solo uno puede usarla. PA0 es del encoder (TIM5), no de EXTI: no hay conflicto. */
	SYSCFG->EXTICR[0] &= ~SYSCFG_EXTICR1_EXTI0;
	SYSCFG->EXTICR[0] |=  SYSCFG_EXTICR1_EXTI0_PB;

	EXTI->FTSR |=  EXTI_FTSR_TR0;				/* Flanco de bajada: 1 -> 0 al presionar */
	EXTI->RTSR &= ~EXTI_RTSR_TR0;				/* Sin flanco de subida (al soltar) */

	EXTI->PR = EXTI_PR_PR0;						/* Borrar un pendiente viejo (se borra escribiendo 1) */

	EXTI->IMR |= EXTI_IMR_MR0;					/* Primer interruptor: la linea pide interrupcion */
	NVIC_EnableIRQ(EXTI0_IRQn);					/* Segundo interruptor: el NVIC acepta */
}

/* Configura TIM2 como captador de frecuencia en CH3 (PB10).
 * CNT cuenta microsegundos sin parar; en cada flanco de subida de PB10 el hardware
 * copia el valor de CNT en CCR3 (captura) y levanta CC3IF, que dispara la ISR. */
static void tim2_CaptureConfig(void)
{
	RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;			/* Reloj de TIM2 (bus APB1) */

	TIM2->CR1 &= ~TIM_CR1_CEN;					/* Detenido mientras se configura */

	TIM2->PSC = TIM2_PSC_1US;					/* Tick de 1 us */
	TIM2->ARR = CAPTURE_ARR;					/* 0xFFFFFFFF: el maximo de 32 bits */
	TIM2->CNT = 0U;								/* CNT arranca en 0 */

	/* CCMR2: CH3 como ENTRADA mapeada a TI3 (CC3S = 01),
	 * captura en cada flanco (IC3PSC = 00) y filtro corto (IC3F = 0011):
	 * la senal debe sostenerse 8 ciclos de 16 MHz (0.5 us) para contar, rechaza glitches */
	TIM2->CCMR2 &= ~(TIM_CCMR2_CC3S | TIM_CCMR2_IC3PSC | TIM_CCMR2_IC3F);
	TIM2->CCMR2 |=  (TIM_CCMR2_CC3S_0 | TIM_CCMR2_IC3F_1 | TIM_CCMR2_IC3F_0);

	/* CCER: flanco de subida (CC3P = 0, CC3NP = 0) y captura habilitada (CC3E = 1) */
	TIM2->CCER &= ~(TIM_CCER_CC3P | TIM_CCER_CC3NP);
	TIM2->CCER |=  TIM_CCER_CC3E;

	TIM2->EGR = TIM_EGR_UG;						/* Cargar PSC y ARR ya */
	TIM2->SR &= ~(TIM_SR_UIF | TIM_SR_CC3IF);	/* Bajar las banderas que hayan quedado */

	TIM2->DIER |= TIM_DIER_CC3IE;				/* Primer interruptor: interrupcion por captura en CH3 */
	NVIC_EnableIRQ(TIM2_IRQn);					/* Segundo interruptor: el NVIC acepta */

	TIM2->CR1 |= TIM_CR1_CEN;					/* Arrancar, siempre de ultimo */
}

/* Configura TIM10 (Timer_E) para el debounce del SW en modo UN SOLO DISPARO (one-pulse):
 * cuando la ISR de EXTI0 lo arranca, cuenta 50 ms, genera UN UpdateEvent y se detiene solo.
 * Aqui NO se arranca: queda listo, esperando el primer toque del SW. */
static void tim10_DebounceConfig(void)
{
	RCC->APB2ENR |= RCC_APB2ENR_TIM10EN;		/* Reloj de TIM10 (bus APB2) */

	TIM10->CR1 &= ~TIM_CR1_CEN;					/* Detenido */
	TIM10->CR1 |=  TIM_CR1_OPM;					/* One-pulse: al llegar a ARR se apaga solo (CEN = 0) */

	TIM10->PSC = TIM10_PSC_1MS;					/* Tick de 1 ms */
	TIM10->ARR = DEBOUNCE_ARR;					/* 50 ms */
	TIM10->CNT = 0U;

	TIM10->EGR = TIM_EGR_UG;					/* Cargar PSC y ARR ya (con OPM no arranca el contador) */
	TIM10->SR &= ~TIM_SR_UIF;					/* El UG levanta UIF: bajarlo */

	TIM10->DIER |= TIM_DIER_UIE;				/* Primer interruptor: el timer pide */
	NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);			/* Segundo interruptor: el NVIC acepta */
}

/* ==================== Drivers ==================== */

/* Cambia el estado del LED de estado (PH1) */
static void led_Toggle(void)
{
	GPIOH->ODR ^= GPIO_ODR_OD1;					/* XOR: invierte solo el bit 1 */
}

/* Cambia el duty de un canal de TIM4.
 * channel: PWM_CH_RED, PWM_CH_OPAMP, PWM_CH_BLUE o PWM_CH_GREEN (1 a 4)
 * duty:    0 (0 %) a PWM_DUTY_MAX (100 %). Con OCxPE = 1 el valor nuevo
 *          entra al terminar el periodo en curso (no corta pulsos).
 *
 * LED RGB de ANODO COMUN: el color enciende con el pin en BAJO, y en PWM mode 1 el pin
 * esta en BAJO cuando CNT >= CCRx. Por eso, para los 3 colores, se escribe el duty
 * INVERTIDO: CCRx = PWM_DUTY_MAX - duty.
 *   duty 0    -> CCR = 1000 -> pin siempre en ALTO -> color apagado
 *   duty 250  -> CCR = 750  -> pin en BAJO el 25 % -> brillo al 25 %
 *   duty 1000 -> CCR = 0    -> pin siempre en BAJO -> brillo maximo
 * El DAC (CH2) NO se invierte: el filtro necesita el duty real (CCR2 = duty). */
static void pwm_SetDuty(uint8_t channel, uint16_t duty)
{
	uint16_t inverted_duty = 0U;

	/* Saturacion: un duty mayor al maximo se deja en 100 % */
	if (duty > PWM_DUTY_MAX)
	{
		duty = PWM_DUTY_MAX;
	}

	/* Duty invertido para el LED de anodo comun */
	inverted_duty = (uint16_t)(PWM_DUTY_MAX - duty);

	switch (channel)
	{
		case PWM_CH_RED:
			TIM4->CCR1 = inverted_duty;
			break;

		case PWM_CH_OPAMP:
			TIM4->CCR2 = duty;			/* DAC: sin invertir */
			break;

		case PWM_CH_BLUE:
			TIM4->CCR3 = inverted_duty;
			break;

		case PWM_CH_GREEN:
			TIM4->CCR4 = inverted_duty;
			break;

		default:
			/* Canal invalido: no se cambia nada */
			break;
	}
}

/* ==================== Drivers de la FSM ==================== */

/* Convierte las banderas de las ISR y la lectura del encoder en UN evento.
 * Prioridad: encoder > SW > blinky > captador.
 * El captador va de ultimo porque puede llegar miles de veces por segundo:
 * asi nunca tapa a los demas eventos. */
static Event_t fsm_GetNextEvent(void)
{
	Event_t event = EV_NONE;
	int32_t counts = (int32_t)TIM5->CNT;	/* Con signo: hacia atras desde 0, 0xFFFFFFFC = -4 */

	if ((counts >= COUNTS_PER_STEP) || (counts <= -COUNTS_PER_STEP))
	{
		/* Hay al menos un paso completo del encoder (4 cuentas) */
		event = EV_ENCODER_CHANGED;
	}
	else if (sw_flag == 1U)
	{
		/* El toque ya llega filtrado por TIM10: es un toque real */
		sw_flag = 0U;
		event = EV_SW_PRESSED;
	}
	else if (blinky_flag == 1U)
	{
		blinky_flag = 0U;
		event = EV_BLINK_TICK;
	}
	else if (capture_flag == 1U)
	{
		capture_flag = 0U;
		event = EV_CAPTURE_READY;
	}
	else
	{
		/* Nada pendiente: EV_NONE */
	}

	return event;
}

/* Lee los pasos del encoder y sube o baja el duty segun el modo:
 * el brillo de un color, el de los tres, o el voltaje del DAC */
static void duty_ApplySteps(void)
{
	int32_t steps = 0;
	int32_t delta = 0;
	int32_t delta_dac = 0;

	steps = ((int32_t)TIM5->CNT) / COUNTS_PER_STEP;	/* Division entera: 7 cuentas = 1 paso */
	TIM5->CNT = 0U;			/* Las cuentas ya se usaron; el residuo de un paso incompleto se descarta */

	delta     = steps * LED_DUTY_STEP;	/* LED: positivo sube el brillo, negativo baja */
	delta_dac = steps * DAC_DUTY_STEP;	/* DAC: positivo sube el voltaje, negativo baja */

	if ((current_mode == MODE_RED) || (current_mode == MODE_ALL))
	{
		duty_red = duty_Saturate(duty_red + delta);
		pwm_SetDuty(PWM_CH_RED, (uint16_t)duty_red);
	}

	if ((current_mode == MODE_GREEN) || (current_mode == MODE_ALL))
	{
		duty_green = duty_Saturate(duty_green + delta);
		pwm_SetDuty(PWM_CH_GREEN, (uint16_t)duty_green);
	}

	if ((current_mode == MODE_BLUE) || (current_mode == MODE_ALL))
	{
		duty_blue = duty_Saturate(duty_blue + delta);
		pwm_SetDuty(PWM_CH_BLUE, (uint16_t)duty_blue);
	}

	if (current_mode == MODE_OTHERS)
	{
		duty_dac = duty_Saturate(duty_dac + delta_dac);
		pwm_SetDuty(PWM_CH_OPAMP, (uint16_t)duty_dac);
	}
}

/* Mantiene el duty dentro de los limites [DUTY_MIN, DUTY_MAX] (sirve para LED y DAC) */
static int32_t duty_Saturate(int32_t duty)
{
	int32_t result = duty;

	if (result < DUTY_MIN)
	{
		result = DUTY_MIN;
	}
	else if (result > DUTY_MAX)
	{
		result = DUTY_MAX;
	}
	else
	{
		/* Dentro del rango: no se cambia */
	}

	return result;
}

/* Pasa al siguiente modo: ROJO -> VERDE -> AZUL -> TODOS -> OTHERS (DAC) -> ROJO */
static void mode_SelectNext(void)
{
	switch (current_mode)
	{
		case MODE_RED:
			current_mode = MODE_GREEN;
			break;

		case MODE_GREEN:
			current_mode = MODE_BLUE;
			break;

		case MODE_BLUE:
			current_mode = MODE_ALL;
			break;

		case MODE_ALL:
			current_mode = MODE_OTHERS;
			break;

		case MODE_OTHERS:
		default:		/* Valor invalido: volver al inicio de forma segura */
			current_mode = MODE_RED;
			break;
	}
}

/* Calcula la frecuencia a partir del ultimo periodo medido.
 * frecuencia = 1 / (periodo x 10^-6) = 1 000 000 / periodo   (periodo en us -> Hz) */
static void frequency_Compute(void)
{
	uint32_t period = capture_period_us;		/* Copia local: la ISR puede cambiarlo en cualquier momento */

	/* Un periodo de 0 no es valido (y dividir por 0 colgaria el micro) */
	if (period > 0U)
	{
		frequency_hz = US_PER_SECOND / period;
	}
}

/* ==================== ISR ==================== */

/* ISR de TIM11 (vector compartido con eventos de TIM1, que no se usa).
 * Solo baja la bandera del hardware y avisa a main(): nada de logica aqui. */
void TIM1_TRG_COM_TIM11_IRQHandler(void)
{
	if ((TIM11->SR & TIM_SR_UIF) != 0U)
	{
		TIM11->SR &= ~TIM_SR_UIF;
		blinky_flag = 1U;
	}
}

/* ISR de la linea EXTI0 (PB0, SW del encoder): primer flanco de bajada de un toque.
 * No avisa a main() todavia: apaga la linea (los rebotes ya no interrumpen) y
 * arranca TIM10 para revisar el pin cuando el rebote haya terminado. */
void EXTI0_IRQHandler(void)
{
	if ((EXTI->PR & EXTI_PR_PR0) != 0U)
	{
		EXTI->PR = EXTI_PR_PR0;					/* Se borra escribiendo 1, con '=' y no con '|=' */
		EXTI->IMR &= ~EXTI_IMR_MR0;				/* Linea EXTI0 apagada mientras dura el debounce */

		TIM10->CNT = 0U;						/* Empezar la espera de 50 ms desde cero */
		TIM10->CR1 |= TIM_CR1_CEN;				/* Arrancar TIM10 (se apaga solo por OPM) */
	}
}

/* ISR de TIM10 (Timer_E, debounce). Corre 50 ms despues del primer flanco del SW.
 * Vector compartido con el update de TIM1, que no se usa. */
void TIM1_UP_TIM10_IRQHandler(void)
{
	if ((TIM10->SR & TIM_SR_UIF) != 0U)
	{
		TIM10->SR &= ~TIM_SR_UIF;

		/* Si PB0 sigue en 0 (presionado) despues de 50 ms, el toque es real */
		if ((GPIOB->IDR & GPIO_IDR_ID0) == 0U)
		{
			sw_flag = 1U;
		}

		/* Volver a escuchar el SW: borrar lo que dejaron los rebotes y encender la linea */
		EXTI->PR = EXTI_PR_PR0;
		EXTI->IMR |= EXTI_IMR_MR0;
	}
}

/* ISR de TIM2 (captador). Corre en cada flanco de subida de PB10.
 * Solo calcula el periodo y avisa a main(): la division se hace en la FSM. */
void TIM2_IRQHandler(void)
{
	static uint32_t previous_capture = 0U;		/* Captura anterior: solo la usa esta ISR */
	uint32_t current_capture = 0U;

	if ((TIM2->SR & TIM_SR_CC3IF) != 0U)
	{
		current_capture = TIM2->CCR3;			/* Valor de CNT en el flanco. Leer CCR3 baja CC3IF */

		/* Periodo = ticks de 1 us entre dos flancos de subida seguidos.
		 * La resta sin signo da bien aunque CNT haya pasado de 0xFFFFFFFF a 0. */
		capture_period_us = current_capture - previous_capture;
		previous_capture  = current_capture;

		capture_flag = 1U;
	}
}
