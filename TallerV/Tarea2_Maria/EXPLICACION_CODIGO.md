# Tarea 2 — Explicación del código (`Src/main.c`)

Guía para entender cómo funciona el programa, bloque por bloque. Los nombres de funciones y variables son los mismos de `main.c`, así que puedes buscarlos con **Ctrl+F**.

---

## 1. Qué hace el equipo, en una página

```
                    ┌──────────────────────── NUCLEO-F411RE ────────────────────────┐
                    │                                                               │
 Encoder KY-040     │  TIM5 (encoder) ──┐                                           │
 CLK → PA0 ─────────┤                   │                                           │
 DT  → PA1 ─────────┤                   ▼                                           │
 SW  → PB0 ─────────┤  EXTI0 + TIM10 ─► FSM (while(1) + switch) ─► TIM4 (PWM 16 kHz)├─► PB6 LED rojo
                    │  (debounce)       ▲   ▲                                       ├─► PB9 LED verde
                    │                   │   │                                       ├─► PB8 LED azul
                    │  TIM11 (250 ms) ──┘   │                                       ├─► PB7 DAC ─► filtro RC ─► MCP6004 ─► 3.9k ─► medir
 Señal externa      │                       │                                       │
 → PB10 ────────────┤  TIM2 (captura) ──────┘                                       ├─► PH1 LED de estado
                    └───────────────────────────────────────────────────────────────┘
```

- **LED de estado** (PH1): parpadea siempre, a 2 Hz. Muestra que el micro está vivo.
- **Encoder**: al girarlo sube (CW) o baja (CCW) el duty de lo que esté seleccionado.
- **Botón del encoder (SW1)**: cambia lo que controla el encoder, en 5 modos:
  `ROJO → VERDE → AZUL → TODOS → OTHERS (DAC) → ROJO`.
- **LED RGB**: cada color es una señal PWM. Más duty = más brillo.
- **DAC simple**: la 4ª señal PWM pasa por un filtro y un opamp, y da un voltaje estable de 0 a ~3.3 V.
- **Captador**: mide la frecuencia de una señal que entra por PB10.
- **Al hacer reset**: modo ROJO, los tres colores al 25 % y el DAC al 50 % (~1.65 V).

---

## 2. Los 5 timers

| Rol en el enunciado | Timer | Bits | Modo | PSC | ARR | Resultado |
|---|---|---|---|---|---|---|
| Timer_A: Blinky | **TIM11** | 16 | Base de tiempo + interrupción | 16000-1 | 250-1 | Interrupción cada **250 ms** |
| Timer_B: PWM | **TIM4** | 16 | PWM mode 1, 4 canales | 0 | 1000-1 | PWM de **16 kHz** |
| Timer_C: Captura | **TIM2** | 32 | Input capture (CH3) + interrupción | 16-1 | 0xFFFFFFFF | Cuenta en **µs** |
| Timer_D: Encoder | **TIM5** | 32 | Encoder (modo esclavo) | 0 | 0xFFFFFFFF | Cuenta los **giros** |
| Timer_E: Debounce | **TIM10** | 16 | One-pulse + interrupción | 16000-1 | 50-1 | Espera de **50 ms** |

Todos los timers reciben **16 MHz** (oscilador interno HSI, sin PLL).

## 3. Los pines

| Pin | Modo | Periférico | Para qué |
|---|---|---|---|
| PH1 | Salida | GPIO | LED de estado |
| PB6 | AF2 | TIM4_CH1 | LED rojo |
| PB7 | AF2 | TIM4_CH2 | DAC (al filtro) |
| PB8 | AF2 | TIM4_CH3 | LED azul |
| PB9 | AF2 | TIM4_CH4 | LED verde |
| PA0 | AF2 + pull-up | TIM5_CH1 | Encoder CLK |
| PA1 | AF2 + pull-up | TIM5_CH2 | Encoder DT |
| PB0 | Entrada + pull-up | EXTI línea 0 | Encoder SW |
| PB10 | AF1 | TIM2_CH3 | Entrada del captador |

**¿Qué es AF (función alterna)?** Con `MODER = 10` el pin deja de manejarse con el ODR y pasa a manejarlo un periférico. El número de AF (en `AFR`) dice **cuál**. Por ejemplo, PA0 con AF1 va a TIM2, y con AF2 va a TIM5. Así se movió el encoder de timer sin mover ningún cable.

---

## 4. Conceptos que se repiten en todo el código

### 4.1 La historia de un timer

```
16 MHz ──► [PSC] ──► tick ──► [CNT] cuenta 0, 1, 2 ... ARR ──► UpdateEvent ──► CNT vuelve a 0
           divide                      ▲
           por PSC+1                   └─ compara con ARR
```

```
Periodo = (PSC + 1) × (ARR + 1) / 16 MHz
```

Ejemplo, TIM11: `(15999 + 1) × (249 + 1) / 16 000 000 = 0.25 s = 250 ms`.

### 4.2 Cómo se cambian bits sin dañar los demás

```c
REG &= ~MASCARA;   /* pone en 0 los bits de la máscara (limpiar)  */
REG |=  MASCARA;   /* pone en 1 los bits de la máscara            */
REG  =  valor;     /* escribe el registro completo                */
```

Casi siempre se **limpia primero y luego se pone el valor**. Si no, quedan bits viejos mezclados. Ejemplo, PB6 en función alterna (`10`):

```c
GPIOB->MODER &= ~GPIO_MODER_MODE6;     /* bits 13:12 = 00 */
GPIOB->MODER |=  GPIO_MODER_MODE6_1;   /* bits 13:12 = 10 */
```

### 4.3 Interrupciones: dos interruptores

```
Periférico ──[ 1er interruptor: DIER / IMR ]──► NVIC ──[ 2º: NVIC_EnableIRQ() ]──► CPU salta a la ISR
```

Cada ISR hace **solo tres cosas**:
1. Revisa que la causa sea la esperada (`if (SR & bandera)`).
2. **Baja la bandera del hardware.** Si no lo hace, la ISR se repite para siempre.
3. Levanta una **bandera `volatile`** para avisar a `main()`.

El nombre de la ISR debe ser **idéntico** al que aparece en `startup_stm32f411xx.S`. Por eso hay nombres raros como `TIM1_TRG_COM_TIM11_IRQHandler`: TIM11 comparte el vector con TIM1.

### 4.4 ¿Por qué `volatile`?

Las banderas (`bandera_blinky`, `bandera_sw`, `bandera_captura`) las cambia una ISR, por fuera del flujo normal del programa. `volatile` obliga al compilador a **leerlas de memoria cada vez**. Sin `volatile`, el compilador podría "suponer" que nunca cambian dentro del `while(1)` y borrar los `if`.

### 4.5 El orden de configuración de un timer (siempre igual)

1. Reloj del timer en RCC.
2. `CEN = 0` (detenido).
3. PSC, ARR, CNT.
4. Configuración del modo (CCMR, CCER, SMCR...).
5. `EGR = UG`: carga PSC y ARR **de inmediato** (si no, esperan al primer update).
6. Bajar `UIF`, porque el UG la levanta.
7. Interrupción (DIER + NVIC), si se usa.
8. `CEN = 1`, **siempre al final**.

---

## 5. Bloque por bloque

### 5.1 Blinky — TIM11 (`tim11_Configurar`, `led_Alternar`)

```
CNT  0 → 249 │ 0 → 249 │ 0 → 249 │ ...      (1 tick = 1 ms)
             ▲         ▲         ▲
          update    update    update        cada 250 ms
             │
   TIM1_TRG_COM_TIM11_IRQHandler: baja UIF, bandera_blinky = 1
             │
   FSM: EV_TICK_PARPADEO → ESTADO_PARPADEO → led_Alternar()  (GPIOH->ODR ^= bit 1)
```

El LED cambia cada 250 ms: encendido 250 ms y apagado 250 ms, es decir **2 Hz**.

### 5.2 PWM — TIM4 (`tim4_Configurar`, `pwm_EscribirDuty`)

**PWM mode 1:** cada canal compara el CNT con su CCR.

```
CNT   999 ┤    /|    /|
          │   / |   / |
 CCRx ────┤--/--|--/--|---     CNT <  CCRx → pin en ALTO
          │ /   | /   |        CNT >= CCRx → pin en BAJO
        0 ┤/    |/    |
pin       ┌─┐   ┌─┐
          ┘ └───┘ └───         duty = CCRx / 1000
```

- **Los 4 canales comparten ARR**, así que tienen la misma frecuencia: 16 MHz / 1000 = **16 kHz**.
- **Cada canal tiene su CCR**, y por eso su propio duty.
- `OCxPE = 1` y `ARPE = 1` activan la **precarga**: un valor nuevo entra al terminar el periodo, sin cortar un pulso a la mitad.

**¿Por qué 16 kHz?** El filtro del DAC corta en ~435 Hz. Cuanto más lejos esté el PWM del corte, menos rizado queda. Además, a 16 kHz el ojo no ve parpadeo en el LED.

**El truco del ánodo común.** El LED RGB tiene el ánodo a 3.3 V, así que **cada color enciende cuando su pin está en BAJO**. Como en PWM mode 1 el pin está en BAJO cuando `CNT >= CCR`, `pwm_EscribirDuty()` escribe el duty **invertido** en los colores:

```c
duty_invertido = 1000 - duty;    /* solo para rojo, verde y azul */
```

| duty pedido | CCR escrito | Pin en BAJO | Brillo |
|---|---|---|---|
| 0 | 1000 | 0 % | apagado |
| 250 | 750 | 25 % | 25 % |
| 1000 | 0 | 100 % | máximo |

Gracias a esto, **en todo el programa "más duty = más brillo"**. Solo `pwm_EscribirDuty()` sabe que el LED es de ánodo común.

El **DAC (CH2) no se invierte**: el filtro necesita el duty real.

### 5.3 DAC simple (canal 2 + hardware)

```
PB7 ──[2.2k]──┬──[22k]──┬──► MCP6004 (+)          ┌──► 3.9k ──► punto de medición
   PWM       [104]     [103]   buffer G=1  salida ─┤
   16 kHz     │         │      (salida a (−))      
             GND       GND
```

- **Filtro de 2º orden:** cada etapa tiene RC = 220 µs (723 Hz). Juntas cortan en **~435 Hz**. Convierte el PWM en su **valor promedio**.
- **Buffer (MCP6004, rail-to-rail, a 3.3 V):** copia el voltaje sin cargar el filtro.
- **Fórmula:** `Vout ≈ 3.3 V × duty / 1000`. Ejemplo: duty 500 da ~1.65 V.
- **Resolución:** 3.3 mV por unidad de duty. El encoder mueve 50 unidades por clic (~0.165 V).

### 5.4 Encoder — TIM5 en modo esclavo (`tim5_ConfigurarEncoder`)

El KY-040 entrega dos señales cuadradas desfasadas (cuadratura). El orden en que cambian dice hacia dónde gira:

```
            un paso (clic)
          ◄──────────────►
CLK  ─────┐     ┌─────┐
          └─────┘     └──     CW:  CLK cambia antes que DT → CNT sube
DT   ────────┐     ┌─────
             └─────┘          CCW: DT cambia antes que CLK → CNT baja
          ↑  ↑  ↑  ↑
          4 flancos = 4 cuentas por paso (modo encoder 3)
```

- **Modo esclavo (`SMCR.SMS = 011`):** el CNT **ya no avanza con el reloj**. Lo mueven los flancos de CLK y DT.
- **Filtro máximo (`ICxF = 1111`):** ignora ruido y rebotes de los contactos.
- **El truco del negativo:** si giras hacia atrás desde 0, el CNT pasa a `0xFFFFFFFC`. Leído como `int32_t` (con signo), eso es **-4**. Por eso se lee así:

```c
int32_t cuentas = (int32_t)TIM5->CNT;
```

- En `duty_AplicarPasos()`: `pasos = cuentas / 4` y luego `CNT = 0`. Las cuentas ya usadas se descartan.

### 5.5 SW1 con debounce — EXTI0 + TIM10

Un botón mecánico **rebota**: al presionarlo, el pin cambia muchas veces en pocos milisegundos.

```
PB0  ───┐ ┌┐ ┌┐┌──────────────────────┐ ┌┐┌───
        └─┘└─┘└┘                      └─┘└┘
        ↑                     ↑
   1. EXTI0_IRQHandler:   2. TIM1_UP_TIM10_IRQHandler (50 ms después):
      - borra PR0            - ¿PB0 sigue en 0?  SÍ → bandera_sw = 1 (toque real)
      - APAGA la línea                           NO → ruido, se descarta
        EXTI0 (IMR)          - borra PR0 y vuelve a ENCENDER la línea EXTI0
      - arranca TIM10
        |←──── 50 ms ────→|
```

- **TIM10 en one-pulse (`OPM = 1`):** cuenta 50 ms, genera **un** update y se apaga solo.
- **La clave:** el toque no se acepta por el **flanco** (donde están los rebotes), sino por el **nivel del pin 50 ms después**, cuando ya está quieto.
- **Resultado:** un cambio de modo por toque. Mantener presionado no repite, y los rebotes al soltar se descartan.
- **¿Por qué PB0 en la línea EXTI 0?** Cada línea EXTI acepta un solo puerto, que se elige en `SYSCFG->EXTICR`. PA0 también es línea 0, pero lo usa el encoder como timer, no como EXTI, así que no hay conflicto.
- **`EXTI->PR = PR0` con `=` y no con `|=`:** el registro se borra escribiendo 1. Con `|=` se borrarían también los pendientes de otras líneas.

### 5.6 Captador — TIM2 (`tim2_ConfigurarCaptura`, `TIM2_IRQHandler`, `frecuencia_Calcular`)

```
CNT (µs)    ... 1000 ........ 1062 ........ 1125 ...       (cuenta sin parar)
PB10            ┌──┐          ┌──┐          ┌──┐
              ──┘  └──────────┘  └──────────┘  └──
                ↑             ↑             ↑
            CCR3=1000     CCR3=1062     CCR3=1125           el HARDWARE copia CNT en CCR3
                      └─ 62 µs ─┘
```

1. **El hardware** copia el CNT en `CCR3` en el instante exacto del flanco de subida. Es una "foto" del tiempo.
2. **La ISR** resta la captura anterior: `periodo = actual − anterior` (en µs).
3. **La FSM** calcula: `frecuencia = 1 / (periodo × 10⁻⁶) = 1 000 000 / periodo` (en Hz) y la guarda en `frecuencia_hz`.

**¿Por qué restar dos capturas y no poner `CNT = 0` en cada flanco?** El micro tarda unos µs en entrar a la ISR. Si ahí se pusiera `CNT = 0`, ese tiempo se perdería en cada medición. `CCR3` guarda el tiempo exacto del flanco, y la resta sin signo funciona aunque el CNT dé la vuelta.

**Resolución de 1 µs:** el PWM de 16 kHz tiene un periodo de 62.5 µs, y se lee como 62 o 63 µs (16129 o 15873 Hz). No es un error: es la resolución que pide el enunciado.

---

## 6. La máquina de estados (FSM)

### 6.1 La idea
- **Las ISR no toman decisiones:** solo levantan banderas.
- **La FSM decide QUÉ hacer:** el `switch` en `main()`.
- **Los drivers hacen el CÓMO:** `duty_AplicarPasos()`, `modo_SeleccionarSiguiente()`, `led_Alternar()`, `frecuencia_Calcular()`.
- **El `while(1)` nunca se bloquea:** no hay delays. Cada vuelta atiende como máximo un evento.

### 6.2 Diagrama

```
                         ┌────────────────────┐
         ┌──────────────►│     ESTADO_REPOSO     │◄─────────────┐
         │               │ (único que lee     │              │
         │               │  eventos)          │              │
         │               └─┬─────┬─────┬────┬─┘              │
         │  EV_ENCODER_    │     │     │    │  EV_CAPTURE_   │
         │  CHANGED        │     │     │    │  READY         │
         │                 ▼     │     │    ▼                │
         │  ┌──────────────────┐ │     │ ┌───────────────────────┐
         ├──┤ ESTADO_ACTUALIZAR_DUTY│ │     │ │ESTADO_MEDIR_FRECUENCIA├┤
         │  │ duty_AplicarPasos()│ │     │ │ frecuencia_Calcular()   │
         │  └──────────────────┘ │     │ └───────────────────────┘
         │      EV_SW_PRESIONADO    ▼     ▼  EV_TICK_PARPADEO
         │      ┌──────────────────┐ ┌──────────────┐
         ├──────┤ESTADO_CAMBIAR_MODO │ │ ESTADO_PARPADEO  ├────────────┘
         │      │ modo_SeleccionarSiguiente()│ │ led_Alternar() │
         │      └──────────────────┘ └──────────────┘
         │      ┌──────────────────┐
         └──────┤   ESTADO_ERROR    │ (si estado_actual se corrompe)
                └──────────────────┘
```

### 6.3 Sus piezas en el código

| Pieza | Nombre en el código | Qué hace |
|---|---|---|
| Estados | `enum Estado_t` | REPOSO, ACTUALIZAR_DUTY, CAMBIAR_MODO, PARPADEO, MEDIR_FRECUENCIA, ERROR |
| Eventos | `enum Evento_t` | NINGUNO, GIRO_ENCODER, SW_PRESIONADO, TICK_PARPADEO, CAPTURA_LISTA |
| Memoria | `estado_actual`, `bandera_entrada_estado` | En qué estado está, y si la acción del estado ya corrió |
| Motor | `while (1)` + `switch (estado_actual)` | Ejecuta el código del estado actual |
| Generador de eventos | `fsm_ObtenerSiguienteEvento()` | Revisa el encoder y las banderas, y devuelve **un** evento |

### 6.4 Prioridad de los eventos

`fsm_ObtenerSiguienteEvento()` revisa en este orden y devuelve **el primero** que encuentra:

```
1. Encoder  (¿|TIM5->CNT| >= 4?)
2. SW1      (¿bandera_sw == 1?)
3. Blinky   (¿bandera_blinky == 1?)
4. Captura  (¿bandera_captura == 1?)   ← de último: llega miles de veces por segundo
                                       y así no tapa a los demás
```

### 6.5 Cómo se ve un estado por dentro

```c
case ESTADO_ACTUALIZAR_DUTY:
    if (bandera_entrada_estado == 1U)     /* [ENTER]: solo la primera vez   */
    {
        duty_AplicarPasos();          /* la tarea del estado            */
        bandera_entrada_estado = 0U;
    }
    estado_actual = ESTADO_REPOSO;     /* vuelve a REPOSO sin condición    */
    bandera_entrada_estado = 1U;
    break;
```

### 6.6 La segunda máquina: los modos

`modo_actual` es un ciclo de 5 modos que avanza con cada toque de SW1 (`modo_SeleccionarSiguiente()`):

```
MODO_ROJO ──► MODO_VERDE ──► MODO_AZUL ──► MODO_TODOS ──► MODO_OTROS ──┐
   ▲                                                                 │
   └─────────────────────────────────────────────────────────────────┘
```

El modo decide qué cambia `duty_AplicarPasos()` al girar el encoder:

| Modo | Nombre del profe | Qué cambia al girar |
|---|---|---|
| `MODO_ROJO` | COLOR_ROJO | `duty_rojo` (CH1) |
| `MODO_VERDE` | COLOR_VERDE | `duty_verde` (CH4) |
| `MODO_AZUL` | COLOR_AZUL | `duty_azul` (CH3) |
| `MODO_TODOS` | COLOR_ALL | los tres colores |
| `MODO_OTROS` | OTHERS | `duty_dac` (CH2) → voltaje |

Todos los duty pasan por `limite_duty()`, que los mantiene **entre 0 y 1000**.

---

## 7. Dos recorridos completos

### "Estoy en modo AZUL y giro el encoder un clic a la derecha"

```
1. CLK y DT cambian 4 veces       → TIM5->CNT pasa de 0 a 4 (lo hace el hardware solo)
2. while(1) → ESTADO_REPOSO          → fsm_ObtenerSiguienteEvento() ve cuentas = 4 ≥ 4
                                  → devuelve EV_GIRO_ENCODER
3. REPOSO → ESTADO_ACTUALIZAR_DUTY
4. duty_AplicarPasos():  pasos = 4 / 4 = 1      TIM5->CNT = 0
                       cambio_duty_led = 1 × 50 = 50
                       modo AZUL → duty_azul = 250 + 50 = 300
                       pwm_EscribirDuty(PWM_CH_BLUE, 300) → TIM4->CCR3 = 1000 − 300 = 700
5. Al terminar el periodo en curso → el azul pasa de 25 % a 30 % de brillo
6. ESTADO_ACTUALIZAR_DUTY → ESTADO_REPOSO
```

### "Presiono el SW una vez"

```
1. PB0 cae a 0 (con rebotes)      → EXTI0_IRQHandler: apaga EXTI0 y arranca TIM10
2. 50 ms después                  → TIM1_UP_TIM10_IRQHandler: PB0 = 0 → bandera_sw = 1
                                     y vuelve a encender EXTI0
3. while(1) → ESTADO_REPOSO          → fsm_ObtenerSiguienteEvento() ve bandera_sw = 1, la baja
                                  → devuelve EV_SW_PRESIONADO
4. REPOSO → ESTADO_CAMBIAR_MODO       → modo_SeleccionarSiguiente(): AZUL → TODOS
5. ESTADO_CAMBIAR_MODO → ESTADO_REPOSO
```

---

## 8. El orden de `main()`

```c
gpio_Configurar();            /* 1. Pines                                              */
tim4_Configurar();            /* 2. PWM (arranca con todo apagado)                     */
tim5_ConfigurarEncoder();     /* 3. Encoder                                            */
tim10_ConfigurarAntirrebote();   /* 4. Debounce: ANTES del EXTI, porque la ISR del EXTI lo usa */
exti0_Configurar();           /* 5. Interrupción del SW                                */
tim2_ConfigurarCaptura();     /* 6. Captador                                           */
tim11_Configurar();           /* 7. Blinky: al final, cuando todo está listo           */

pwm_EscribirDuty(...);         /* colores al 25 %, DAC al 50 %                          */

while (1) { ... FSM ... }
```

---

## 9. Cómo verlo funcionar en el depurador

Agrega estas variables al **Watch**:

| Variable | Qué deberías ver |
|---|---|
| `modo_actual` | Cambia con cada toque del SW: MODO_ROJO → MODO_VERDE → ... |
| `duty_rojo`, `duty_verde`, `duty_azul` | Arrancan en 250 y cambian de 50 en 50 al girar |
| `duty_dac` | Arranca en 500; cambia solo en MODO_OTROS |
| `frecuencia_hz` | Con un cable de PB7 a PB10 (DAC en un valor intermedio): ~16 kHz |
| `periodo_captura_us` | 62 o 63 en esa misma prueba |

En la vista **SFR**:
- **TIM5 → CNT**: sube o baja de 4 en 4 al girar. Vuelve a 0 cuando la FSM lo usa.
- **TIM4 → CCR3**: muestra el valor **invertido** (700 cuando `duty_azul` vale 300). Es lo esperado.

---

## 10. Preguntas que te pueden hacer (y respuestas cortas)

**¿Por qué TIM2 y TIM5 para captura y encoder?**
Son los de 32 bits. El captador mide µs sin desbordarse, y el encoder puede leer valores negativos con `int32_t`.

**¿Qué significa "modo esclavo" en el encoder?**
Que el contador no lo mueve el reloj interno sino una señal externa: los flancos de CLK y DT. Lo configura `SMCR.SMS = 011`.

**¿Por qué 4 cuentas por paso?**
El modo encoder 3 cuenta los flancos de subida y de bajada de las dos señales. Un clic del KY-040 es un ciclo completo, es decir 4 flancos.

**¿Cómo funciona el debounce?**
El primer flanco apaga el EXTI y arranca TIM10. 50 ms después se revisa el **nivel** del pin: si sigue presionado, el toque es real.

**¿Por qué se invierte el duty del LED?**
Porque es de ánodo común: cada color enciende con el pin en BAJO. Se escribe `1000 − duty` para que "más duty = más brillo".

**¿Cómo sale un voltaje de un PWM?**
El filtro pasa-bajos deja pasar solo el valor promedio del PWM, que es `3.3 V × duty`. El opamp en buffer lo entrega sin que la carga afecte al filtro.

**¿Por qué el PWM a 16 kHz?**
Para quedar muy por encima del corte del filtro (~435 Hz), con poco rizado en el DAC, y para que el LED no parpadee.

**¿Cómo se calcula la frecuencia?**
`periodo = CCR3 actual − CCR3 anterior` (en µs) y `frecuencia = 1 000 000 / periodo` (en Hz).

**¿Por qué las ISR son tan cortas?**
Para que el micro vuelva rápido a lo que hacía. Toda la lógica vive en la FSM: así es fácil de seguir y no se mezclan datos a medias.

**¿Qué pasa si no se limpia la bandera en una ISR?**
La interrupción se dispara otra vez apenas sale, y el programa queda atrapado en la ISR.
