/*
 ******************************************************************************
 * @file    main.c
 * @author  Maria de los Angeles Mosquera Aristizabal
 * @brief   Tarea #2 - Taller V (2026-2): Timers en modo simple, captura, PWM y encoder.
 ******************************************************************************
 *
 * DESCRIPCION DEL CODIGO *
 *
 * Codigo bare-metal con CMSIS (sin HAL) para la NUCLEO-F411RE, reloj HSI de 16 MHz.
 *   1. main() configura los pines y los 5 timers (A a E) y fija el arranque:
 *      modo ROJO, los 3 colores del LED RGB al 25 % y el DAC al 50 %.
 *   2. Las interrupciones (TIM11, EXTI0, TIM10 y TIM2) solo bajan su bandera de
 *      hardware y levantan una bandera volatile para avisar a main().
 *   3. En el while(1), una maquina de estados (FSM) revisa el encoder y esas banderas,
 *      las convierte en UN evento y ejecuta la tarea que toca: cambiar el duty,
 *      cambiar de modo, parpadear el LED de estado o calcular la frecuencia.
 *   4. Los drivers (pwm_EscribirDuty, duty_AplicarPasos, modo_SeleccionarSiguiente...) escriben los
 *      registros. El LED RGB es de anodo comun: su duty se escribe invertido.
 *
 *
 * MAPA DE PINES *
 *
 *   Pin    Modo / AF            Periferico     Funcion
 *   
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
 *  TIMERS *
 *
 *   Rol       Timer  Bits  Modo                 Configuracion
 *   
 *   Timer_A   TIM11  16    Base de tiempo + IRQ PSC 16000-1 (1 ms), ARR 250-1 -> 250 ms
 *   Timer_B   TIM4   16    PWM mode 1, 4 canales PSC 0 (62.5 ns), ARR 1000-1 -> 16 kHz
 *   Timer_C   TIM2   32    Captura (CH3) + IRQ  PSC 16-1 (1 us), ARR 0xFFFFFFFF
 *   Timer_D   TIM5   32    Encoder (esclavo)    Modo encoder 3, filtro maximo, ARR 0xFFFFFFFF
 *   Timer_E   TIM10  16    One-pulse + IRQ      PSC 16000-1 (1 ms), ARR 50-1 -> 50 ms
 *
 *
 *  FUNCIONAMIENTO *
 *
 * - Blinky (TIM11): interrupcion cada 250 ms; el LED de PH1 parpadea a 2 Hz.
 * - PWM (TIM4, 16 kHz, duty de 0 a 1000): el LED es de anodo comun, por eso
 *   pwm_EscribirDuty() escribe el duty invertido en los colores (CCRx = 1000 - duty).
 *   El DAC no se invierte: Vout ~= 3.3 V x duty / 1000.
 * - Encoder (TIM5, modo esclavo encoder 3): 4 cuentas por paso; girar CW sube y
 *   CCW baja el duty un 5 % por paso.
 * - SW1 (EXTI0 + TIM10): el primer flanco apaga el EXTI y arranca TIM10 (50 ms);
 *   si despues PB0 sigue en 0, el toque es valido. Un cambio de modo por toque.
 * - Modos (SW1, en orden): COLOR_ROJO -> COLOR_VERDE -> COLOR_AZUL -> COLOR_ALL ->
 *   OTHERS (DAC) -> COLOR_ROJO. Al reset: COLOR_ROJO, colores al 25 % y DAC al 50 %.
 * - Captador (TIM2, 1 us por tick): periodo = diferencia entre dos capturas de CCR3;
 *   frecuencia = 1 000 000 / periodo (queda en frecuencia_hz).
 * - FSM: las ISR solo levantan banderas; ESTADO_REPOSO las convierte en UN evento
 *   (prioridad: encoder > SW1 > blinky > captura), pasa al estado que lo atiende
 *   (ACTUALIZAR_DUTY, CAMBIAR_MODO, PARPADEO o MEDIR_FRECUENCIA) y vuelve a REPOSO.
 *
 ******************************************************************************
 */


/* INCLUDES */

#include <stdint.h>			/* Tipos de tamano fijo: uint8_t, uint16_t, uint32_t, int32_t */
#include "stm32f411xe.h"	/* CMSIS del F411: nombres de perifericos (TIM4, GPIOB...), mascaras y NVIC */


/* CONSTANTES */

/* Blinky (Timer_A = TIM11) */
#define TIM11_PSC_1MS		(16000U - 1U)	/* PSC: 16 MHz / (15999 + 1) = 1 kHz -> 1 tick = 1 ms */
#define BLINKY_ARR			(250U - 1U)		/* ARR: cuenta de 0 a 249 = 250 ticks = 250 ms por UpdateEvent */

/* PWM (Timer_B = TIM4) */
#define TIM4_PSC			(0U)			/* PSC = 0: sin division, 16 MHz -> 1 tick = 62.5 ns */
/* ARR: 1000 ticks de 62.5 ns = 62.5 us de periodo -> 16 kHz.
 * 16 kHz esta muy por encima del corte del filtro (~435 Hz, 2do orden): el filtro deja
 * un voltaje DC con poco rizado en el DAC y el ojo no ve parpadeo en el LED RGB.
 * Con 1000 pasos, cada paso del duty vale 3.3 V / 1000 = 3.3 mV en el DAC. */
#define TIM4_ARR			(1000U - 1U)
#define PWM_DUTY_MAX		(TIM4_ARR + 1U)	/* Duty maximo = 1000: con CCR = ARR + 1 la salida queda siempre en ALTO */

/* Numero de canal de TIM4 que usa cada salida (lo recibe pwm_EscribirDuty) */
#define PWM_CH_RED			(1U)			/* CH1 -> PB6 -> LED rojo */
#define PWM_CH_OPAMP		(2U)			/* CH2 -> PB7 -> DAC (filtro RC + opamp buffer) */
#define PWM_CH_BLUE			(3U)			/* CH3 -> PB8 -> LED azul */
#define PWM_CH_GREEN		(4U)			/* CH4 -> PB9 -> LED verde */

/* DAC simple (CH2 -> filtro RC + opamp buffer) */
/* Vout ~= 3.3 V x duty / 1000. Sin 'U' (con signo) para poder comparar al restar */
#define DAC_DUTY_INIT		(500)			/* Duty del DAC al arrancar: 50 % -> ~1.65 V */
#define DAC_DUTY_STEP		(50)			/* Cambio del DAC por cada paso del encoder: 5 % -> ~0.165 V */

/* Limites del duty (LED RGB y DAC) */
/* Con signo (int32_t) porque al bajar el duty el resultado puede quedar negativo */
#define DUTY_MIN			(0)						/* 0 % */
#define DUTY_MAX			((int32_t)PWM_DUTY_MAX)	/* 100 % (1000), convertido a con signo */

/* LED RGB (lo controla el encoder) */
#define LED_DUTY_INIT		(250)			/* Brillo inicial de cada color al hacer reset: 25 % */
#define LED_DUTY_STEP		(50)			/* Cambio de brillo por cada paso del encoder: 5 % */

/* Encoder (Timer_D = TIM5) */
#define ENCODER_ARR			(0xFFFFFFFFU)	/* ARR maximo de 32 bits: el contador no se desborda en uso normal */
/* El modo encoder 3 cuenta 4 flancos por cada paso fisico de la perilla.
 * Sin 'U' a proposito: se compara con numeros negativos (giro hacia atras) */
#define COUNTS_PER_STEP		(4)

/* Debounce del SW (Timer_E = TIM10) */
#define TIM10_PSC_1MS		(16000U - 1U)	/* PSC: 16 MHz / 16000 = 1 kHz -> 1 tick = 1 ms */
/* ARR: 50 ticks de 1 ms = 50 ms de espera. Un rebote mecanico dura pocos ms;
 * 50 ms lo cubre y el boton sigue sintiendose inmediato. */
#define DEBOUNCE_ARR		(50U - 1U)

/* Captador de frecuencia (Timer_C = TIM2, 32 bits) */
#define TIM2_PSC_1US		(16U - 1U)		/* PSC: 16 MHz / 16 = 1 MHz -> 1 tick = 1 us (periodo en microsegundos) */
#define CAPTURE_ARR			(0xFFFFFFFFU)	/* ARR maximo de 32 bits: CNT corre libre (~71 minutos por vuelta) */
#define US_PER_SECOND		(1000000U)		/* frecuencia = 1 / (periodo x 10^-6) = 1 000 000 / periodo */


/* VARIABLES GLOBALES */

volatile uint8_t bandera_blinky = 0U;			/* La pone en 1 la ISR de TIM11 cada 250 ms; la baja la FSM */

volatile uint8_t bandera_sw = 0U;				/* La pone en 1 la ISR de TIM10 cuando confirma un toque real del SW */

volatile uint32_t periodo_captura_us = 0U;	/* Ultimo periodo medido por el captador, en us (lo escribe la ISR de TIM2) */
volatile uint8_t  bandera_captura      = 0U;	/* La pone en 1 la ISR de TIM2 cuando hay un periodo nuevo */

uint32_t frecuencia_hz = 0U;					/* Ultima frecuencia calculada, en Hz (verla en el depurador, Watch) */

/* FSM */

/* Estados de la FSM (el QUE): lo que el programa esta haciendo en cada momento */
typedef enum
{
	ESTADO_REPOSO,					/* Reposo: espera un evento sin hacer nada mas (no bloquea) */
	ESTADO_ACTUALIZAR_DUTY,			/* Atiende el giro del encoder: cambia el duty segun el modo */
	ESTADO_CAMBIAR_MODO,			/* Atiende el SW: pasa al siguiente modo */
	ESTADO_PARPADEO,				/* Atiende el tick de TIM11: cambia el LED de estado */
	ESTADO_MEDIR_FRECUENCIA,	/* Atiende una captura nueva: calcula la frecuencia */
	ESTADO_ERROR,				/* Estado invalido: se recupera hacia ESTADO_REPOSO */
	NUM_ESTADOS					/* Centinela: cantidad de estados, sirve para validar el rango */
} Estado_t;

/* Eventos de la FSM: lo que hace cambiar de estado */
typedef enum
{
	EV_NINGUNO,					/* No ha ocurrido nada */
	EV_GIRO_ENCODER,			/* El encoder avanzo o retrocedio al menos un paso */
	EV_SW_PRESIONADO,				/* Se presiono el SW (ya filtrado el rebote) */
	EV_TICK_PARPADEO,				/* Vencio el periodo del blinky (250 ms) */
	EV_CAPTURA_LISTA			/* El captador midio un periodo nuevo */
} Evento_t;

/* Modos: lo que controla el encoder (los cambia el SW en este orden) */
typedef enum
{
	MODO_ROJO,					/* 1. COLOR_ROJO:  solo el rojo */
	MODO_VERDE,					/* 2. COLOR_VERDE: solo el verde */
	MODO_AZUL,					/* 3. COLOR_AZUL:  solo el azul */
	MODO_TODOS,					/* 4. COLOR_ALL:   los tres colores a la vez */
	MODO_OTROS					/* 5. OTHERS:      el DAC (duty del CH2 -> voltaje de 0 a 3.3 V) */
} Modo_t;

Estado_t estado_actual = ESTADO_REPOSO;		/* Estado actual de la FSM: siempre inicia en reposo */
uint8_t bandera_entrada_estado = 1U;			/* Vale 1 al llegar a un estado: su accion [ENTER] corre una sola vez */
Modo_t modo_actual = MODO_ROJO;			/* Modo actual: al arrancar el encoder controla el rojo */

/* Duty de cada color, de 0 a 1000 (con signo para comparar con los limites al restar) */
int32_t duty_rojo   = LED_DUTY_INIT;		/* Rojo: arranca al 25 % */
int32_t duty_verde = LED_DUTY_INIT;		/* Verde: arranca al 25 % */
int32_t duty_azul  = LED_DUTY_INIT;		/* Azul: arranca al 25 % */

int32_t duty_dac   = DAC_DUTY_INIT;		/* Duty del DAC (CH2): define el voltaje de salida. Arranca al 50 % */


/* PROTOTIPOS DE FUNCIONES */

/* Inicializacion del hardware */
static void gpio_Configurar(void);				/* Configura todos los pines */
static void tim11_Configurar(void);				/* Timer_A: blinky con interrupcion */
static void tim4_Configurar(void);				/* Timer_B: PWM de 4 canales */
static void tim5_ConfigurarEncoder(void);		/* Timer_D: encoder en modo esclavo */
static void exti0_Configurar(void);				/* Interrupcion externa del SW (PB0) */
static void tim2_ConfigurarCaptura(void);		/* Timer_C: captador de frecuencia */
static void tim10_ConfigurarAntirrebote(void);		/* Timer_E: debounce del SW */

/* Drivers (cambian el hardware mientras el programa corre) */
static void led_Alternar(void);								/* Cambia el LED de estado */
static void pwm_EscribirDuty(uint8_t canal, uint16_t duty);	/* Escribe el duty de un canal PWM */

/* Drivers de la FSM (el COMO) */
static Evento_t fsm_ObtenerSiguienteEvento(void);		/* Convierte banderas y encoder en UN evento */
static void duty_AplicarPasos(void);			/* Aplica los pasos del encoder segun el modo */
static int32_t limite_duty(int32_t duty);	/* Limita el duty entre 0 y 1000 aunque el encoder siga girando */
static void modo_SeleccionarSiguiente(void);			/* Pasa al siguiente modo */
static void frecuencia_Calcular(void);		/* Calcula la frecuencia a partir del periodo */


/* MAIN: MAQUINA DE ESTADOS */

int main(void)
{
	Evento_t evento_actual = EV_NINGUNO;		/* Evento que se evalua en cada pasada del ciclo infinito */

	/* Inicializacion del hardware (una sola vez) */
	gpio_Configurar();							/* 1. Pines: sin esto ningun periferico llega al exterior */
	tim4_Configurar();							/* 2. PWM de 16 kHz en los 4 canales (arranca con todo apagado) */
	tim5_ConfigurarEncoder();					/* 3. Encoder: TIM5->CNT empieza a contar los giros */
	tim10_ConfigurarAntirrebote();					/* 4. Debounce: va ANTES del EXTI porque la ISR de EXTI0 lo arranca */
	exti0_Configurar();							/* 5. Interrupcion del SW en PB0 */
	tim2_ConfigurarCaptura();					/* 6. Captador de frecuencia en PB10 */
	tim11_Configurar();							/* 7. Blinky: de ultimo, las interrupciones empiezan con todo listo */

	/* Valores iniciales del PWM */
	pwm_EscribirDuty(PWM_CH_RED,   (uint16_t)duty_rojo);		/* Rojo al 25 % */
	pwm_EscribirDuty(PWM_CH_GREEN, (uint16_t)duty_verde);	/* Verde al 25 % */
	pwm_EscribirDuty(PWM_CH_BLUE,  (uint16_t)duty_azul);		/* Azul al 25 % */
	pwm_EscribirDuty(PWM_CH_OPAMP, (uint16_t)duty_dac);		/* DAC al 50 % (~1.65 V) */

	/* Ciclo infinito: lee un evento, evalua el estado y reacciona
	 * Sin delays: cada pasada procesa a lo sumo UN evento y UNA transicion. */
	while (1)								/* Un microcontrolador nunca "termina": este ciclo corre para siempre */
	{
		/* Safeguard: si el estado quedo fuera de rango (error de memoria), recuperarse */
		if (estado_actual >= NUM_ESTADOS)	/* NUM_ESTADOS es el primer valor que NO es un estado valido */
		{
			estado_actual = ESTADO_ERROR;	/* Ir al estado de error */
			bandera_entrada_estado = 1U;			/* Marcar que se acaba de entrar a un estado */
		}

		switch (estado_actual)				/* Ejecutar el codigo del estado actual */
		{
			case ESTADO_REPOSO:				/* Reposo: el unico estado que lee eventos */
				if (bandera_entrada_estado == 1U)	/* [ENTER] Primera pasada en este estado... */
				{
					bandera_entrada_estado = 0U;	/* ...no hay nada que preparar: solo bajar la marca */
				}

				evento_actual = fsm_ObtenerSiguienteEvento();		/* [DO] Preguntar si paso algo */

				/* Transiciones: segun el evento, ir al estado que lo atiende */
				if (evento_actual == EV_GIRO_ENCODER)		/* Se giro el encoder */
				{
					estado_actual = ESTADO_ACTUALIZAR_DUTY;			/* Ir a cambiar el duty */
					bandera_entrada_estado = 1U;						/* Para que su [ENTER] corra una vez */
				}
				else if (evento_actual == EV_SW_PRESIONADO)		/* Se presiono el SW */
				{
					estado_actual = ESTADO_CAMBIAR_MODO;			/* Ir a cambiar de modo */
					bandera_entrada_estado = 1U;
				}
				else if (evento_actual == EV_TICK_PARPADEO)		/* Pasaron 250 ms */
				{
					estado_actual = ESTADO_PARPADEO;				/* Ir a cambiar el LED de estado */
					bandera_entrada_estado = 1U;
				}
				else if (evento_actual == EV_CAPTURA_LISTA)		/* Hay un periodo nuevo medido */
				{
					estado_actual = ESTADO_MEDIR_FRECUENCIA;	/* Ir a calcular la frecuencia */
					bandera_entrada_estado = 1U;
				}
				else
				{
					/* EV_NINGUNO: no paso nada, se queda en reposo */
				}
				break;						/* Fin de la pasada por REPOSO */

			case ESTADO_ACTUALIZAR_DUTY:			/* Atiende el giro del encoder */
				if (bandera_entrada_estado == 1U)	/* [ENTER] Solo una vez por evento */
				{
					duty_AplicarPasos();		/* Sumar o restar los pasos al duty del modo actual */
					bandera_entrada_estado = 0U;	/* Ya se hizo la accion */
				}
				estado_actual = ESTADO_REPOSO;	/* Transicion incondicional: tarea atendida, volver al reposo */
				bandera_entrada_estado = 1U;		/* Marcar la entrada a REPOSO */
				break;

			case ESTADO_CAMBIAR_MODO:			/* Atiende el toque del SW */
				if (bandera_entrada_estado == 1U)	/* [ENTER] Solo una vez por toque */
				{
					modo_SeleccionarSiguiente();		/* ROJO -> VERDE -> AZUL -> TODOS -> OTHERS -> ROJO */
					bandera_entrada_estado = 0U;
				}
				estado_actual = ESTADO_REPOSO;	/* Volver al reposo */
				bandera_entrada_estado = 1U;
				break;

			case ESTADO_PARPADEO:				/* Atiende el tick de 250 ms */
				if (bandera_entrada_estado == 1U)	/* [ENTER] Solo una vez por tick */
				{
					led_Alternar();			/* Cambiar el LED de estado (PH1) */
					bandera_entrada_estado = 0U;
				}
				estado_actual = ESTADO_REPOSO;	/* Volver al reposo */
				bandera_entrada_estado = 1U;
				break;

			case ESTADO_MEDIR_FRECUENCIA:	/* Atiende una captura nueva */
				if (bandera_entrada_estado == 1U)	/* [ENTER] Solo una vez por captura */
				{
					frecuencia_Calcular();	/* frecuencia = 1 000 000 / periodo */
					bandera_entrada_estado = 0U;
				}
				estado_actual = ESTADO_REPOSO;	/* Volver al reposo */
				bandera_entrada_estado = 1U;
				break;

			case ESTADO_ERROR:				/* Estado de error: comparte codigo con default */
			default:						/* Cualquier estado desconocido... */
				estado_actual = ESTADO_REPOSO;	/* ...se recupera de forma segura hacia el reposo */
				bandera_entrada_estado = 1U;
				break;
		}
	}
}


/* CONFIGURACION DEL HARDWARE */

/* Configuracion de los pines */
static void gpio_Configurar(void)
{
	/* PH1: LED de estado (salida digital) */
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOHEN;		/* Dar reloj al puerto H (sin reloj, el puerto ignora lo que se escriba) */

	GPIOH->ODR     &= ~GPIO_ODR_OD1;			/* ODR bit 1 = 0: el LED arranca apagado */
	GPIOH->MODER   &= ~GPIO_MODER_MODE1;		/* MODER pin 1: limpiar los 2 bits (00) */
	GPIOH->MODER   |=  GPIO_MODER_MODE1_0;		/* MODER pin 1 = 01: salida de proposito general */
	GPIOH->OTYPER  &= ~GPIO_OTYPER_OT1;			/* OTYPER pin 1 = 0: push-pull (maneja 1 y 0) */
	GPIOH->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED1;	/* OSPEEDR pin 1 = 00: velocidad baja, suficiente para un LED */
	GPIOH->PUPDR   &= ~GPIO_PUPDR_PUPD1;		/* PUPDR pin 1 = 00: sin pull-up ni pull-down (es salida) */

	/* PB6, PB7, PB8, PB9: PWM de TIM4 (funcion alterna AF2) */
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;		/* Dar reloj al puerto B */

	/* MODER de los 4 pines: primero limpiar (00)... */
	GPIOB->MODER &= ~(GPIO_MODER_MODE6 | GPIO_MODER_MODE7 |
					  GPIO_MODER_MODE8 | GPIO_MODER_MODE9);
	/* ...y luego poner 10 = funcion alterna: el pin lo maneja un periferico, no el ODR */
	GPIOB->MODER |=  (GPIO_MODER_MODE6_1 | GPIO_MODER_MODE7_1 |
					  GPIO_MODER_MODE8_1 | GPIO_MODER_MODE9_1);

	/* AFR[0] (AFRL) controla los pines 0 a 7, con 4 bits por pin */
	GPIOB->AFR[0] &= ~(GPIO_AFRL_AFSEL6 | GPIO_AFRL_AFSEL7);		/* PB6 y PB7: limpiar (0000) */
	GPIOB->AFR[0] |=  (GPIO_AFRL_AFSEL6_1 | GPIO_AFRL_AFSEL7_1);	/* PB6 y PB7 = 0010 = AF2 -> TIM4_CH1 y TIM4_CH2 */

	/* AFR[1] (AFRH) controla los pines 8 a 15 */
	GPIOB->AFR[1] &= ~(GPIO_AFRH_AFSEL8 | GPIO_AFRH_AFSEL9);		/* PB8 y PB9: limpiar (0000) */
	GPIOB->AFR[1] |=  (GPIO_AFRH_AFSEL8_1 | GPIO_AFRH_AFSEL9_1);	/* PB8 y PB9 = 0010 = AF2 -> TIM4_CH3 y TIM4_CH4 */

	/* PB0: SW del encoder (entrada con pull-up)
	 * Suelto = 1 (lo sube la pull-up); presionado = 0 (el SW une el pin con GND).
	 * El reloj del puerto B ya esta activado arriba. */
	GPIOB->MODER &= ~GPIO_MODER_MODE0;			/* MODER pin 0 = 00: entrada digital */
	GPIOB->PUPDR &= ~GPIO_PUPDR_PUPD0;			/* PUPDR pin 0: limpiar (00) */
	GPIOB->PUPDR |=  GPIO_PUPDR_PUPD0_0;		/* PUPDR pin 0 = 01: pull-up interna */

	/* PB10: entrada del captador (TIM2_CH3, AF1) */
	GPIOB->MODER  &= ~GPIO_MODER_MODE10;		/* MODER pin 10: limpiar (00) */
	GPIOB->MODER  |=  GPIO_MODER_MODE10_1;		/* MODER pin 10 = 10: funcion alterna */
	GPIOB->PUPDR  &= ~GPIO_PUPDR_PUPD10;		/* PUPDR pin 10 = 00: sin pull, la senal externa maneja el pin */
	GPIOB->AFR[1] &= ~GPIO_AFRH_AFSEL10;		/* AFRH pin 10: limpiar (0000) */
	GPIOB->AFR[1] |=  GPIO_AFRH_AFSEL10_0;		/* AFRH pin 10 = 0001 = AF1 -> TIM2_CH3 */

	/* PA0 (CLK) y PA1 (DT): encoder en TIM5 (AF2)
	 * Con AF1 estos mismos pines irian a TIM2; con AF2 van a TIM5 (sin mover cables). */
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;		/* Dar reloj al puerto A */

	GPIOA->MODER &= ~(GPIO_MODER_MODE0 | GPIO_MODER_MODE1);			/* MODER PA0 y PA1: limpiar (00) */
	GPIOA->MODER |=  (GPIO_MODER_MODE0_1 | GPIO_MODER_MODE1_1);		/* MODER PA0 y PA1 = 10: funcion alterna */

	GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPD0 | GPIO_PUPDR_PUPD1);			/* PUPDR PA0 y PA1: limpiar (00) */
	GPIOA->PUPDR |=  (GPIO_PUPDR_PUPD0_0 | GPIO_PUPDR_PUPD1_0);		/* PUPDR PA0 y PA1 = 01: pull-up (refuerzo de las del KY-040) */

	GPIOA->AFR[0] &= ~(GPIO_AFRL_AFSEL0 | GPIO_AFRL_AFSEL1);		/* AFRL PA0 y PA1: limpiar (0000) */
	GPIOA->AFR[0] |=  (GPIO_AFRL_AFSEL0_1 | GPIO_AFRL_AFSEL1_1);	/* AFRL PA0 y PA1 = 0010 = AF2 -> TIM5_CH1 y TIM5_CH2 */
}

/* Blinky: TIM11 cada 250 ms */
static void tim11_Configurar(void)
{
	RCC->APB2ENR |= RCC_APB2ENR_TIM11EN;		/* Dar reloj a TIM11 (esta en el bus APB2) */

	TIM11->CR1 &= ~TIM_CR1_CEN;					/* CEN = 0: contador detenido mientras se configura */
	TIM11->PSC  = TIM11_PSC_1MS;				/* Prescaler: 1 tick = 1 ms */
	TIM11->ARR  = BLINKY_ARR;					/* Auto-reload: 250 ticks = 250 ms */
	TIM11->CNT  = 0U;							/* El contador empieza en 0 */

	TIM11->EGR  = TIM_EGR_UG;					/* UG: fuerza un update para cargar PSC y ARR de inmediato */
	TIM11->SR  &= ~TIM_SR_UIF;					/* El UG levanto la bandera UIF: bajarla para no tener una IRQ falsa */

	TIM11->DIER |= TIM_DIER_UIE;				/* UIE = 1: primer interruptor, el timer PIDE interrupcion en cada update */
	NVIC_EnableIRQ(TIM1_TRG_COM_TIM11_IRQn);	/* Segundo interruptor: el NVIC ACEPTA la interrupcion de TIM11 */

	TIM11->CR1 |= TIM_CR1_CEN;					/* CEN = 1: arrancar el contador, siempre de ultimo */
}

/* PWM: TIM4, 4 canales a 16 kHz */
static void tim4_Configurar(void)
{
	RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;			/* Dar reloj a TIM4 (esta en el bus APB1) */

	TIM4->CR1 &= ~TIM_CR1_CEN;					/* CEN = 0: detenido mientras se configura */

	/* Base de tiempo, compartida por los 4 canales */
	TIM4->PSC = TIM4_PSC;						/* Prescaler 0: 1 tick = 62.5 ns */
	TIM4->ARR = TIM4_ARR;						/* 1000 ticks = 62.5 us -> PWM de 16 kHz */
	TIM4->CNT = 0U;								/* El contador empieza en 0 */

	/* Todo apagado hasta que main() fije los valores de arranque */
	TIM4->CCR1 = PWM_DUTY_MAX;					/* Rojo (anodo comun): CCR = 1000 -> pin siempre en ALTO -> apagado */
	TIM4->CCR2 = 0U;							/* DAC: CCR = 0 -> pin siempre en BAJO -> 0 V */
	TIM4->CCR3 = PWM_DUTY_MAX;					/* Azul: apagado */
	TIM4->CCR4 = PWM_DUTY_MAX;					/* Verde: apagado */

	TIM4->CR1 |= TIM_CR1_ARPE;					/* ARPE = 1: un ARR nuevo entra al terminar el periodo (precarga) */

	/* CCMR1 (canales 1 y 2): primero limpiar CCxS (00 = el canal es SALIDA) y OCxM... */
	TIM4->CCMR1 &= ~(TIM_CCMR1_CC1S | TIM_CCMR1_OC1M |
					 TIM_CCMR1_CC2S | TIM_CCMR1_OC2M);
	/* ...luego OCxM = 110 (PWM mode 1: pin en ALTO mientras CNT < CCRx) y OCxPE = 1
	 * (precarga del CCR: un duty nuevo entra al terminar el periodo, sin cortar pulsos) */
	TIM4->CCMR1 |=  (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
					 TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE);

	/* CCMR2 (canales 3 y 4): lo mismo, limpiar... */
	TIM4->CCMR2 &= ~(TIM_CCMR2_CC3S | TIM_CCMR2_OC3M |
					 TIM_CCMR2_CC4S | TIM_CCMR2_OC4M);
	/* ...y poner PWM mode 1 con precarga */
	TIM4->CCMR2 |=  (TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3PE |
					 TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4PE);

	/* CCER: polaridad normal en los 4 canales (CCxP = 0): pin en ALTO mientras CNT < CCRx.
	 * La inversion que necesita el LED de anodo comun se hace en pwm_EscribirDuty(). */
	TIM4->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC2P | TIM_CCER_CC3P | TIM_CCER_CC4P);

	/* CCER: CCxE = 1 conecta la senal de cada canal a su pin (sin esto no sale nada) */
	TIM4->CCER |=  (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E);

	TIM4->EGR = TIM_EGR_UG;						/* UG: cargar PSC, ARR y los CCRx de inmediato */
	TIM4->SR &= ~TIM_SR_UIF;					/* Bajar la bandera UIF que dejo el UG */

	TIM4->CR1 |= TIM_CR1_CEN;					/* CEN = 1: arrancar, siempre de ultimo */
}

/* Encoder: TIM5 en modo esclavo */
static void tim5_ConfigurarEncoder(void)
{
	RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;			/* Dar reloj a TIM5 (esta en el bus APB1) */

	TIM5->CR1 &= ~TIM_CR1_CEN;					/* CEN = 0: detenido mientras se configura */

	TIM5->PSC = 0U;								/* Sin division: cada flanco del encoder cuenta */
	TIM5->ARR = ENCODER_ARR;					/* 32 bits al maximo: no se desborda en uso normal */

	/* CCMR1: limpiar CCxS (seleccion de entrada) e ICxF (filtro) de los canales 1 y 2... */
	TIM5->CCMR1 &= ~(TIM_CCMR1_CC1S | TIM_CCMR1_IC1F |
					 TIM_CCMR1_CC2S | TIM_CCMR1_IC2F);
	/* ...CCxS = 01: CH1 y CH2 son ENTRADAS conectadas a TI1 (CLK) y TI2 (DT);
	 * ICxF = 1111: filtro digital maximo para rechazar el ruido y el rebote */
	TIM5->CCMR1 |=  (TIM_CCMR1_CC1S_0 | TIM_CCMR1_IC1F |
					 TIM_CCMR1_CC2S_0 | TIM_CCMR1_IC2F);

	/* CCER: polaridad sin invertir en los dos canales (CCxP = 0, CCxNP = 0)... */
	TIM5->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC1NP |
					TIM_CCER_CC2P | TIM_CCER_CC2NP);
	TIM5->CCER |=  (TIM_CCER_CC1E | TIM_CCER_CC2E);	/* ...y los dos canales habilitados */

	/* SMCR: modo ESCLAVO encoder 3 (SMS = 011): cuenta los flancos de TI1 y TI2 */
	TIM5->SMCR &= ~TIM_SMCR_SMS;						/* Limpiar SMS (000) */
	TIM5->SMCR |=  (TIM_SMCR_SMS_1 | TIM_SMCR_SMS_0);	/* SMS = 011 */

	TIM5->CNT = 0U;								/* Posicion inicial de la perilla = 0 */

	TIM5->CR1 |= TIM_CR1_CEN;					/* CEN = 1: arrancar, siempre de ultimo */
}

/* Boton SW: interrupcion EXTI0 en PB0 */
static void exti0_Configurar(void)
{
	RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;		/* Dar reloj a SYSCFG (tiene el selector de puertos del EXTI) */

	/* Selector de la linea 0: la comparten PA0, PB0, PC0... y solo uno puede usarla.
	 * PA0 es del encoder (TIM5), no de EXTI: no hay conflicto. */
	SYSCFG->EXTICR[0] &= ~SYSCFG_EXTICR1_EXTI0;		/* EXTICR1, linea 0: limpiar */
	SYSCFG->EXTICR[0] |=  SYSCFG_EXTICR1_EXTI0_PB;	/* Linea 0 = 0001 = puerto B (PB0) */

	EXTI->FTSR |=  EXTI_FTSR_TR0;				/* Disparar con el flanco de BAJADA (1 -> 0, al presionar) */
	EXTI->RTSR &= ~EXTI_RTSR_TR0;				/* NO disparar con el flanco de subida (al soltar) */

	EXTI->PR = EXTI_PR_PR0;						/* Borrar un pendiente viejo (se borra escribiendo 1) */

	EXTI->IMR |= EXTI_IMR_MR0;					/* Primer interruptor: la linea 0 PIDE interrupcion */
	NVIC_EnableIRQ(EXTI0_IRQn);					/* Segundo interruptor: el NVIC ACEPTA la interrupcion */
}

/* Captador de frecuencia: TIM2 CH3 en PB10 */
static void tim2_ConfigurarCaptura(void)
{
	RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;			/* Dar reloj a TIM2 (esta en el bus APB1) */

	TIM2->CR1 &= ~TIM_CR1_CEN;					/* CEN = 0: detenido mientras se configura */

	TIM2->PSC = TIM2_PSC_1US;					/* Prescaler: 1 tick = 1 us */
	TIM2->ARR = CAPTURE_ARR;					/* ARR = 0xFFFFFFFF: el maximo de 32 bits */
	TIM2->CNT = 0U;								/* CNT arranca en 0 */

	/* CCMR2: limpiar la configuracion del canal 3... */
	TIM2->CCMR2 &= ~(TIM_CCMR2_CC3S | TIM_CCMR2_IC3PSC | TIM_CCMR2_IC3F);
	/* ...CC3S = 01: CH3 es ENTRADA conectada a TI3 (PB10); IC3PSC = 00: captura en cada flanco;
	 * IC3F = 0011: filtro corto, la senal debe durar 8 ciclos de 16 MHz (0.5 us) para contar */
	TIM2->CCMR2 |=  (TIM_CCMR2_CC3S_0 | TIM_CCMR2_IC3F_1 | TIM_CCMR2_IC3F_0);

	TIM2->CCER &= ~(TIM_CCER_CC3P | TIM_CCER_CC3NP);	/* CC3P = 0 y CC3NP = 0: capturar en el flanco de SUBIDA */
	TIM2->CCER |=  TIM_CCER_CC3E;						/* CC3E = 1: captura habilitada */

	TIM2->EGR = TIM_EGR_UG;						/* UG: cargar PSC y ARR de inmediato */
	TIM2->SR &= ~(TIM_SR_UIF | TIM_SR_CC3IF);	/* Bajar las banderas que hayan quedado */

	TIM2->DIER |= TIM_DIER_CC3IE;				/* Primer interruptor: interrupcion por captura en CH3 */
	NVIC_EnableIRQ(TIM2_IRQn);					/* Segundo interruptor: el NVIC acepta */

	TIM2->CR1 |= TIM_CR1_CEN;					/* CEN = 1: arrancar, siempre de ultimo */
}

/* Debounce del SW: TIM10 one-pulse de 50 ms */
static void tim10_ConfigurarAntirrebote(void)
{
	RCC->APB2ENR |= RCC_APB2ENR_TIM10EN;		/* Dar reloj a TIM10 (esta en el bus APB2) */

	TIM10->CR1 &= ~TIM_CR1_CEN;					/* CEN = 0: detenido */
	TIM10->CR1 |=  TIM_CR1_OPM;					/* OPM = 1 (one-pulse): al llegar a ARR se apaga solo */

	TIM10->PSC = TIM10_PSC_1MS;					/* Prescaler: 1 tick = 1 ms */
	TIM10->ARR = DEBOUNCE_ARR;					/* 50 ticks = 50 ms */
	TIM10->CNT = 0U;							/* El contador empieza en 0 */

	TIM10->EGR = TIM_EGR_UG;					/* UG: cargar PSC y ARR (con OPM no arranca el contador) */
	TIM10->SR &= ~TIM_SR_UIF;					/* Bajar la bandera UIF que dejo el UG */

	TIM10->DIER |= TIM_DIER_UIE;				/* Primer interruptor: el timer pide interrupcion al terminar */
	NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);			/* Segundo interruptor: el NVIC acepta */
}


/* DRIVERS DEL PWM Y DEL LED */

/* Cambiar el LED de estado */
static void led_Alternar(void)
{
	GPIOH->ODR ^= GPIO_ODR_OD1;					/* XOR con 1: invierte solo el bit 1 (encendido <-> apagado) */
}

/* Escribir el duty de un canal PWM (invertido para el LED RGB) */
static void pwm_EscribirDuty(uint8_t canal, uint16_t duty)
{
	uint16_t duty_invertido = 0U;				/* Duty invertido para los LED de anodo comun */

	if (duty > PWM_DUTY_MAX)					/* Limite: si piden mas de 100 %... */
	{
		duty = PWM_DUTY_MAX;					/* ...se deja en 100 % */
	}

	duty_invertido = (uint16_t)(PWM_DUTY_MAX - duty);	/* 1000 - duty: invertir para el anodo comun */

	switch (canal)							/* Escribir en el CCR del canal pedido */
	{
		case PWM_CH_RED:						/* Rojo (CH1) */
			TIM4->CCR1 = duty_invertido;			/* Invertido (anodo comun) */
			break;

		case PWM_CH_OPAMP:						/* DAC (CH2) */
			TIM4->CCR2 = duty;					/* SIN invertir: el filtro necesita el duty real */
			break;

		case PWM_CH_BLUE:						/* Azul (CH3) */
			TIM4->CCR3 = duty_invertido;			/* Invertido (anodo comun) */
			break;

		case PWM_CH_GREEN:						/* Verde (CH4) */
			TIM4->CCR4 = duty_invertido;			/* Invertido (anodo comun) */
			break;

		default:								/* Canal invalido... */
			break;								/* ...no se cambia nada */
	}
}


/* FUNCIONES DE LA MAQUINA DE ESTADOS */

/* Generador de eventos de la FSM */
static Evento_t fsm_ObtenerSiguienteEvento(void)
{
	Evento_t evento = EV_NINGUNO;					/* Si no pasa nada, se devuelve EV_NINGUNO */
	int32_t cuentas = (int32_t)TIM5->CNT;		/* Cuentas del encoder, CON SIGNO: hacia atras desde 0, 0xFFFFFFFC = -4 */

	if ((cuentas >= COUNTS_PER_STEP) || (cuentas <= -COUNTS_PER_STEP))	/* Al menos un paso completo (4 cuentas) hacia cualquier lado? */
	{
		evento = EV_GIRO_ENCODER;				/* Se giro el encoder */
	}
	else if (bandera_sw == 1U)						/* La ISR de TIM10 confirmo un toque del SW? */
	{
		bandera_sw = 0U;							/* Bajar la bandera (ya se atendio) */
		evento = EV_SW_PRESIONADO;					/* Se presiono el SW */
	}
	else if (bandera_blinky == 1U)					/* La ISR de TIM11 aviso que pasaron 250 ms? */
	{
		bandera_blinky = 0U;						/* Bajar la bandera */
		evento = EV_TICK_PARPADEO;					/* Toca cambiar el LED de estado */
	}
	else if (bandera_captura == 1U)				/* La ISR de TIM2 midio un periodo nuevo? */
	{
		bandera_captura = 0U;						/* Bajar la bandera */
		evento = EV_CAPTURA_LISTA;				/* Toca calcular la frecuencia */
	}
	else
	{
		/* Nada pendiente: se devuelve EV_NINGUNO */
	}

	return evento;								/* Entregar el evento a la FSM */
}

/* Aplicar los pasos del encoder segun el modo */
static void duty_AplicarPasos(void)
{
	int32_t pasos = 0;							/* Pasos del encoder (+ adelante, - atras) */
	int32_t cambio_duty_led = 0;				/* Cuanto sube o baja el duty de los LED en este giro */
	int32_t cambio_duty_dac = 0;				/* Cuanto sube o baja el duty del DAC en este giro */

	pasos = ((int32_t)TIM5->CNT) / COUNTS_PER_STEP;	/* Cuentas / 4 = pasos (division entera: 7 cuentas = 1 paso) */
	TIM5->CNT = 0U;								/* Las cuentas ya se usaron: el contador vuelve a 0 */

	/* Convertir clics en unidades de duty (0 a 1000). Cada clic vale 50 unidades (5 %).
	 * El signo indica el sentido de giro: positivo sube, negativo baja.
	 * Ejemplo: 2 clics adelante -> pasos = +2 -> cambio = +100 (sube 10 %).
	 *          1 clic atras     -> pasos = -1 -> cambio = -50  (baja 5 %).
	 * Como el cambio ya trae su signo, la misma suma sirve para subir y para bajar.
	 * Son dos variables para poder ajustar por separado la rapidez de los LED y del DAC. */
	cambio_duty_led = pasos * LED_DUTY_STEP;	/* LED: 50 unidades (5 %) por clic */
	cambio_duty_dac = pasos * DAC_DUTY_STEP;	/* DAC: 50 unidades por clic (~0.165 V) */

	if ((modo_actual == MODO_ROJO) || (modo_actual == MODO_TODOS))		/* El modo controla el rojo? */
	{
		duty_rojo = limite_duty(duty_rojo + cambio_duty_led);		/* Nuevo duty del rojo, entre 0 y 1000 */
		pwm_EscribirDuty(PWM_CH_RED, (uint16_t)duty_rojo);	/* Escribirlo en el CH1 */
	}

	if ((modo_actual == MODO_VERDE) || (modo_actual == MODO_TODOS))		/* El modo controla el verde? */
	{
		duty_verde = limite_duty(duty_verde + cambio_duty_led);		/* Nuevo duty del verde */
		pwm_EscribirDuty(PWM_CH_GREEN, (uint16_t)duty_verde);	/* Escribirlo en el CH4 */
	}

	if ((modo_actual == MODO_AZUL) || (modo_actual == MODO_TODOS))		/* El modo controla el azul? */
	{
		duty_azul = limite_duty(duty_azul + cambio_duty_led);		/* Nuevo duty del azul */
		pwm_EscribirDuty(PWM_CH_BLUE, (uint16_t)duty_azul);		/* Escribirlo en el CH3 */
	}

	if (modo_actual == MODO_OTROS)									/* El modo controla el DAC? */
	{
		duty_dac = limite_duty(duty_dac + cambio_duty_dac);		/* Nuevo duty del DAC */
		pwm_EscribirDuty(PWM_CH_OPAMP, (uint16_t)duty_dac);		/* Escribirlo en el CH2 -> cambia el voltaje */
	}
}

/* Limitar el duty entre 0 y 1000.
 * El encoder no tiene tope: si se sigue girando, la variable pasaria de 1000 o bajaria
 * de 0. Un duty negativo, al convertirlo a uint16_t, da la vuelta (-50 -> 65486) y el
 * LED saltaria al 100 %. Este limite mantiene el duty siempre en el rango valido. */
static int32_t limite_duty(int32_t duty)
{
	int32_t resultado = duty;						/* Por defecto, el valor queda igual */

	if (resultado < DUTY_MIN)						/* Bajo de 0 %? */
	{
		resultado = DUTY_MIN;						/* Se queda en 0 % */
	}
	else if (resultado > DUTY_MAX)					/* Paso de 100 %? */
	{
		resultado = DUTY_MAX;						/* Se queda en 100 % */
	}
	else
	{
		/* Dentro del rango: no se cambia */
	}

	return resultado;								/* Devolver el duty ya limitado */
}

/* Cambiar al siguiente modo */
static void modo_SeleccionarSiguiente(void)
{
	switch (modo_actual)						/* Segun el modo actual... */
	{
		case MODO_ROJO:							/* Rojo... */
			modo_actual = MODO_VERDE;			/* ...pasa a verde */
			break;

		case MODO_VERDE:						/* Verde... */
			modo_actual = MODO_AZUL;			/* ...pasa a azul */
			break;

		case MODO_AZUL:							/* Azul... */
			modo_actual = MODO_TODOS;			/* ...pasa a todos los colores */
			break;

		case MODO_TODOS:							/* Todos... */
			modo_actual = MODO_OTROS;			/* ...pasa al DAC */
			break;

		case MODO_OTROS:						/* DAC... */
		default:								/* (o un valor invalido)... */
			modo_actual = MODO_ROJO;			/* ...vuelve a rojo */
			break;
	}
}

/* Calcular la frecuencia */
static void frecuencia_Calcular(void)
{
	uint32_t periodo = periodo_captura_us;		/* Copia local: la ISR puede cambiar el original en cualquier momento */

	if (periodo > 0U)							/* Un periodo de 0 no es valido (dividir por 0 colgaria el micro) */
	{
		frecuencia_hz = US_PER_SECOND / periodo;	/* Frecuencia en Hz */
	}
}


/* INTERRUPCIONES (ISR) */

/* ISR del blinky (TIM11) */
void TIM1_TRG_COM_TIM11_IRQHandler(void)
{
	if ((TIM11->SR & TIM_SR_UIF) != 0U)			/* La causa fue el update de TIM11? */
	{
		TIM11->SR &= ~TIM_SR_UIF;				/* Bajar UIF (si no, la ISR se repetiria sin parar) */
		bandera_blinky = 1U;						/* Avisar a la FSM: pasaron 250 ms */
	}
}

/* ISR del boton SW (EXTI0) */
void EXTI0_IRQHandler(void)
{
	if ((EXTI->PR & EXTI_PR_PR0) != 0U)			/* La causa fue la linea 0? */
	{
		EXTI->PR = EXTI_PR_PR0;					/* Borrar el pendiente: se borra escribiendo 1, con '=' y no con '|=' */
		EXTI->IMR &= ~EXTI_IMR_MR0;				/* Apagar la linea EXTI0 mientras dura el debounce */

		TIM10->CNT = 0U;						/* Empezar la espera de 50 ms desde cero */
		TIM10->CR1 |= TIM_CR1_CEN;				/* Arrancar TIM10 (se apaga solo por OPM) */
	}
}

/* ISR del debounce (TIM10) */
void TIM1_UP_TIM10_IRQHandler(void)
{
	if ((TIM10->SR & TIM_SR_UIF) != 0U)			/* Terminaron los 50 ms? */
	{
		TIM10->SR &= ~TIM_SR_UIF;				/* Bajar UIF */

		if ((GPIOB->IDR & GPIO_IDR_ID0) == 0U)	/* PB0 sigue en 0 (boton presionado)? */
		{
			bandera_sw = 1U;						/* Si: el toque es real, avisar a la FSM */
		}										/* No: era ruido o rebote, se descarta */

		EXTI->PR = EXTI_PR_PR0;					/* Borrar lo que dejaron los rebotes */
		EXTI->IMR |= EXTI_IMR_MR0;				/* Volver a encender la linea EXTI0 para el siguiente toque */
	}
}

/* ISR del captador (TIM2) */
void TIM2_IRQHandler(void)
{
	static uint32_t captura_anterior = 0U;		/* Captura anterior. 'static': conserva su valor entre llamadas */
	uint32_t captura_actual = 0U;				/* Captura actual */

	if ((TIM2->SR & TIM_SR_CC3IF) != 0U)		/* La causa fue una captura en CH3? */
	{
		captura_actual = TIM2->CCR3;			/* Valor de CNT en el instante del flanco. Leer CCR3 baja CC3IF */

		/* Periodo = microsegundos entre dos flancos de subida seguidos.
		 * La resta sin signo da bien aunque CNT haya pasado de 0xFFFFFFFF a 0. */
		periodo_captura_us = captura_actual - captura_anterior;
		captura_anterior  = captura_actual;	/* Guardar esta captura para la proxima resta */

		bandera_captura = 1U;						/* Avisar a la FSM: hay un periodo nuevo */
	}
}
