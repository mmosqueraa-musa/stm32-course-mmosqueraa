# Parcial Taller V — NUCLEO-F411RE

Maria de los Angeles Mosquera Aristizabal · 2026-2S

Servo MG995 (salida) · acelerometro MPU-6050 / GY-521 (entrada) · OLED 0.96" SSD1306 I2C · RTC DS1307 (modulo Tiny RTC) · MCO1 · UART con DMA · micro a 100 MHz.

## Conexiones (mapa v2)

Pines segun la protoboard `Breadboard_NucleoSTM_v3_rev2` (no saca PA2, PA3, PA13, PA14, PA15, PB3, PB4, PC14, PC15) y segun el datasheet del STM32F411 (Table 8: tipo de E/S, Table 9: funciones alternas). Los modulos van pinchados en la protoboard con sus pines header y jumpers cortos; el servo es lo unico que llega con jumpers largos.

### Por que dos buses I2C

| Bus | Pines | Velocidad | Voltaje | Dispositivos |
|---|---|---|---|---|
| I2C1 | PB8 SCL (AF4) · PB7 SDA (AF4) | 400 kHz | 3.3 V | MPU-6050 (0x68) + OLED (0x3C), con DMA |
| I2C2 | PB10 SCL (AF4) · PB9 SDA (AF9) | 100 kHz | 5 V | DS1307 (0x68), sin DMA |

- El DS1307 pide VCC de 4.5 a 5.5 V y el modulo trae las pull-up a su VCC: su bus queda a 5 V. El MPU-6050 y el SSD1306 son de 3.3 V.
- El DS1307 y el MPU-6050 tienen la misma direccion (0x68).
- El DS1307 llega maximo a 100 kHz; el MPU necesita 400 kHz para leer a 1 kHz.
- I2C3 no se puede: su SCL solo sale por PA8, que es el MCO1.
- I2C2_SDA solo existe en PB3 (no llega a la protoboard) y PB9 → I2C2 = PB10/PB9 → al I2C1 le queda PB7 para SDA.
- PB10 y PB9 son FT (aguantan 5 V) **con la pull-up interna apagada** (Table 14, nota 6): el I2C2 va con `GPIO_NOPULL`. PA0 y PB5 son TC (no aguantan 5 V).
- La OLED y el MPU comparten el I2C1: cada uno pide el turno (`i2c1_take()` en `i2c_bus.c`) y durante `acel capturar` la pantalla no se refresca.

### Codigo de colores de los cables

| Color | Funcion |
|---|---|
| 🔴 Rojo | +3V3 (GY-521 y OLED) |
| 🟠 Naranja | +5V (solo el DS1307) |
| ⚫ Negro | GND |
| 🟡 Amarillo / 🔵 Azul | SCL1 / SDA1 (I2C1) |
| 🟣 Morado / ⚪ Gris | SCL2 / SDA2 (I2C2, DS1307) |
| 🟢 Verde | INT del MPU-6050 |
| ⚪ Blanco | Senal PWM del servo |

### Sin cables (en la placa)

| Elemento | Nucleo | Periferico |
|---|---|---|
| LED de estado | PH1 (LED de la protoboard) | TIM2, 250 ms |
| UART | PA2 / PA3 (por el USB del ST-LINK) | USART2 + DMA1 S6 / S5 canal 4 |
| MCO1 | PA8 (fila de arriba, pin 16): punta del osciloscopio | RCC, AF0 |
| Cristal LSE | PC14 / PC15 (X2 de la Nucleo) | solo para MCO1 |

### Alimentacion

J2 tiene un solo +3V3 y un solo GND: van primero a los rieles de la protoboard y de ahi a cada modulo.

| Desde | Cable | Va a |
|---|---|---|
| J2 +3V3 (pin 3) | 🔴 rojo | riel +3V3 |
| J2 GND (pin 5) | ⚫ negro | riel GND |
| J2 +5V (pin 2) | 🟠 naranja | VCC del DS1307 |

### Acelerometro GY-521 (MPU-6050) · I2C1

| Pin del modulo | Cable | Va a | Donde en la protoboard | Periferico |
|---|---|---|---|---|
| VCC | 🔴 rojo | riel +3V3 | | |
| GND | ⚫ negro | riel GND | | |
| SCL | 🟡 amarillo | **PB8** | fila de arriba, pin 8 (el cable rodea la base) | I2C1_SCL, AF4 |
| SDA | 🔵 azul | **PB7** | J1, 6.o pin (despues de BOOT0) | I2C1_SDA, AF4 + DMA1 S0 |
| INT | 🟢 verde | **PC2** | J1, 11.o pin | EXTI2 |
| XDA, XCL, AD0 | — | sin conectar | | (AD0 a GND en el modulo: direccion 0x68) |

### Pantalla OLED 0.96" (SSD1306) · I2C1

| Pin del modulo | Cable | Va a | Periferico |
|---|---|---|---|
| GND | ⚫ negro | riel GND | |
| VCC | 🔴 rojo | riel +3V3 | |
| SCL | 🟡 amarillo | columna del SCL del GY-521 (PB8) | I2C1_SCL |
| SDA | 🔵 azul | columna de PB7 | I2C1_SDA + DMA1 S7 canal 1 |

### RTC DS1307 (Tiny RTC) · I2C2

Los pines del modulo, en el orden impreso: **DS · SCL · SDA · VCC · GND**.

| Pin del modulo | Cable | Va a | Donde en la protoboard |
|---|---|---|---|
| DS | — | **sin conectar** | (es el sensor de temperatura DS18B20 opcional, no es del reloj) |
| SCL | 🟣 morado | **PB10** | fila de arriba, pin 17 (AF4) |
| SDA | ⚪ gris | **PB9** | fila de arriba, pin 9 (AF9) |
| VCC | 🟠 naranja | **+5V** de J2 | J2, 2.o pin |
| GND | ⚫ negro | **GND de la Nucleo, directo** | (no por el riel: ahi fallo el GY-521) |

El 04/12 el oscilador del DS1307 no arrancaba: el cristal X1 estaba doblado en diagonal, tocando el pad de D1. Se acomodo sobre su rectangulo y, al volver a montar el modulo, el reloj conto bien.

### Servo MG995 (jumpers)

| Cable del servo | Cable | Va a | Periferico |
|---|---|---|---|
| Naranja (senal) | ⚪ blanco | **PB1** (fila de arriba, pin 24) **a traves de una resistencia de 330 Ω** | TIM3_CH4, AF2, PWM 50 Hz |
| Rojo (+) | 🔴 rojo | **+5V de la fuente externa** | |
| Cafe (−) | ⚫ negro | GND de la fuente externa (directo, no por la protoboard) | |
| — | ⚫ negro | GND de la fuente externa → riel GND (**tierra comun**, un solo cable) | |

```
PB1 ──[ 330 Ω ]── naranja del servo
```

La resistencia de 330 Ω (sirve de 330 Ω a 1 kΩ) va **en serie** con la senal: si el servo falla o la tierra salta cuando arranca el motor, limita la corriente que puede entrar a PB1. El servo casi no consume corriente por la senal, asi que el pulso le llega igual.

### Cuidados

- **Naranja = 5 V:** el unico cable de 5 V de la Nucleo va al DS1307. Si llega al GY-521 o a la OLED, se danan.
- **Pila del Tiny RTC:** el modulo trae un circuito de carga (D1 + R5 de 200 Ω) para pila recargable **LIR2032**. Con una CR2032 normal ese circuito la fuerza (se midieron 3.5 V): usar una LIR2032, o quitar D1, R4, R5 y R6 y puentear R6.
- **Servo con fuente externa** (5 V, 2 A o mas) y tierra comun. El USB de la Nucleo da maximo 500 mA y el MG995 pide mas de 1 A en los picos.
- Condensador **electrolitico** de 470 a 1000 µF (16 V o mas) entre + y − de la fuente del servo, con la franja al −. Opcional, en paralelo: un ceramico de 100 nF ("104") contra el ruido del motor. El de 100 nF solo no reemplaza al electrolitico.
- No hace falta regulador de corriente: el micro solo da la senal (con la resistencia de 330 Ω) y comparte la tierra; la corriente del motor va de la fuente al servo y vuelve a la fuente. Solo si la fuente da mas de 7.2 V se necesita un reductor (buck) a 5 V de 3 A o mas, no un 7805.
- Cablear con el USB desconectado y medir continuidad entre +3V3/GND y +5V/GND antes de energizar.

## Comandos (115200 8N1, terminar con Enter)

| Comando | Que hace |
|---|---|
| `help` | lista de comandos |
| `info` | SYSCLK, HCLK, PCLK1, PCLK2 (debe decir 100 000 000 Hz) y estado de cada modulo |
| `mco` · `mco fuente <hsi\|lse\|pll>` · `mco div <1..5>` | senal y preescaler en PA8 |
| `hora` · `hora hh:mm:ss` | lee o pone la hora del DS1307 |
| `fecha` · `fecha dd/mm/aa` | lee o pone la fecha del DS1307 (se muestra como dd/mm/aaaa) |
| `acel ahora` | ultimo dato X, Y, Z (cuentas y mg) |
| `acel capturar` | llena `acc_x[512]`, `acc_y[512]`, `acc_z[512]` a 1 kHz y avisa cuanto tardo y cuantas se perdieron |
| `acel mostrar [x\|y\|z\|todo]` | manda los datos en CSV (`n,x,y,z`) |
| `servo` · `servo angulo <0..180>` · `servo pulso <500..2500>` · `servo barrido <si\|no>` | servo (PWM fijo a 50 Hz, como pide la hoja técnica del MG995) |
| `i2c buscar` | pregunta en los dos buses quien contesta. Debe salir I2C1: 0x3C (OLED) y 0x68 (MPU); I2C2: 0x50 (EEPROM del Tiny RTC) y 0x68 (DS1307) |
| `pantalla` · `pantalla reloj` · `pantalla bolita` · `pantalla servo` · `pantalla acel` | que muestra la OLED: dia, fecha y hora; la bolita que rueda con la inclinacion; el angulo, pulso y barrido del servo; o los ejes X, Y, Z del acelerometro en g |

## Pruebas en la placa

1. Al conectar: el LED de la protoboard (PH1) parpadea (2 veces por segundo) y la terminal muestra el saludo con `ok` en LSE, DS1307, MPU-6050 y OLED.
2. `info` → `SYSCLK 100000000 Hz`.
   - `i2c buscar` → `resultado: MPU-6050 ok, OLED ok, DS1307 ok`. Si alguno dice `FALTA`, revisar sus cables antes de seguir. Se puede usar en cada etapa del montaje (lo que aun no esta conectado sale `FALTA`).
3. Osciloscopio en PA8: `mco fuente pll` + `mco div 5` → 20 MHz; `mco fuente hsi` → 16 MHz / div; `mco fuente lse` + `mco div 1` → 32.768 kHz.
4. `hora 10:30:00`, `fecha 07/12/26`, esperar, `hora` y `fecha`. Desconectar el USB, esperar y volver a conectar: la hora sigue (la lleva la pila del DS1307; sin pila se detiene y hay que volver a ponerla).
5. `servo angulo 0`, `90`, `180`; `servo barrido si` / `no`. Si zumba en los extremos, reducir con `servo pulso`.
6. `acel ahora` con la placa quieta: Z cerca de 1000 mg. `acel capturar` → "512 datos en ~511 ms (~1000 Hz), perdidas 0". `acel mostrar` y graficar.
7. `pantalla reloj`: la OLED muestra solo el dia, la fecha y la hora (estas dos en letras grandes, cada 200 ms). `pantalla bolita`: solo un cuadrado con la bolita, que rueda hacia el lado que se inclina la placa (cada 40 ms). `pantalla servo`: el angulo en grande, el pulso, el barrido y una barra de 0 a 180 grados (cada 200 ms). `pantalla acel`: X, Y y Z en g con dos decimales; con la placa quieta sobre la mesa, Z marca cerca de +1.00 (cada 200 ms).

## Arquitectura

`main.c` tiene una maquina de estados (mismo patron del Taller Servo Maquina de Estados): las interrupciones levantan banderas, `get_next_event()` las vuelve un evento y `STATE_IDLE` reparte. El LED (TIM2) y el muestreo a 1 kHz del MPU (EXTI2 → I2C1 DMA) **no** pasan por la FSM para que nunca se atrasen. `i2c_bus.c` prepara los dos buses y reparte el turno del I2C1 entre el MPU y la OLED.
