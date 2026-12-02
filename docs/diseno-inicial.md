# Diseño inicial — Auto RC 4x2 con ESP32 (TFI Sistemas de Control)

Resumen de la sesión de diseño: arquitectura, decisiones de hardware, módulos de la PCB, asignación de pines, esquemático borrador y pendientes.

- **Enunciado del TP:** [`enunciado/Guia-TFI-Sistemas-de-Control-V5.pdf`](enunciado/Guia-TFI-Sistemas-de-Control-V5.pdf)
- **Página de módulos de la PCB:** https://claude.ai/artifact/8taz7C5n3iicjVLKj5faFa
- **Esquemático borrador por módulo:** https://claude.ai/artifact/AtryZqG5H32vc9E5og1sEo
- **Pizarra con el diagrama de arquitectura:** https://claude.ai/artifact/AmjWeNRCJegC5CtEajhCg1

> Los links de los artefactos son privados hasta que el dueño los comparte desde el menú *Share* de cada página.

---

## 1. Punto de partida

- Auto impreso en 3D, **tracción trasera (4x2)**.
- Motor **brushless** con **ESC de 30 A**.
- Servo **MG995** para la dirección.
- Ya hubo un trabajo previo de Microcontroladores con este auto. Ahora se pasa a un **ESP32** para el TFI de Sistemas de Control.
- Joystick con **dongle USB** (aparentemente HID genérico, falta confirmar con `lsusb`).
- Batería disponible: pack de aspiradora de **16 V**, probablemente **4S Li-ion** (16,8 V cargada, 14,4 V nominal). Falta confirmar.
- Sensor de distancia de Arduino disponible: **HC-SR04**.

## 2. Objetivo de control

Dos sistemas **SISO independientes**, corriendo en el ESP32 del auto:

| Lazo | Actuador (entrada) | Sensor (salida) | Controlador | Frecuencia |
|---|---|---|---|---|
| **Dirección** | PWM al puente H, que mueve el motor DC del MG995 (sin su placa) | Ángulo: potenciómetro del servo o AS5600 | PD / PID, o cascada corriente + posición | 500 Hz – 1 kHz |
| **Velocidad** | PWM al ESC (1000–2000 µs) | Velocidad: Hall en rueda delantera | PI con anti-windup | 50–100 Hz |

En la realidad los ejes se acoplan un poco (al doblar el auto frena). Para el trabajo eso se trata como una **perturbación** del lazo de velocidad.

**Modelos esperados:**

- Dirección (motor DC con reductora, de tensión a ángulo): `G(s) = K / (s (τs + 1))`. Tiene un integrador propio; la fricción, la zona muerta y el juego de engranajes son no linealidades a modelar.
- Velocidad (ESC + motor + auto): `G(s) = K e^(−θs) / (τs + 1)`. Identificar con el auto en el piso, no con las ruedas en el aire.

**Extras si hay tiempo:**

- **Crucero:** es el mismo lazo de velocidad con referencia fija.
- **Crucero adaptativo:** lazo externo de distancia (HC-SR04) en cascada con el de velocidad.
- **Control de tracción:** con un segundo Hall en el eje trasero se calcula el patinaje `λ = (v_trasera − v_delantera) / v_trasera` y se recorta el acelerador.
- **Feedforward de pendiente** con la IMU.

### Relación con la guía del TFI

La guía pide: definición del problema (sensor, actuador, perturbaciones, no linealidades), análisis de la planta (diagrama de bloques, modelo, función de transferencia, estabilidad, respuesta temporal, tipo de sistema, polos dominantes), especificaciones, diseño con los métodos de clase (cancelación de polos, bisectriz, frecuencia, PID), simulación con no linealidades y conclusiones. La implementación es opcional.

Por eso los agregados se eligieron para que además den **contenido de control**:

- Comparar compensadores diseñados con distintos métodos (adelanto por bisectriz, PID, diseño en frecuencia) sobre la misma planta.
- Incluir en la simulación la zona muerta del ESC y del motor, la saturación, el juego de engranajes y la cuantización de sensores, y compararlas con los datos reales.
- Medir la batería: la ganancia del ESC baja con la descarga, lo que es una perturbación que el PI tiene que rechazar.

### Metodología por lazo

1. Identificación con escalón en lazo abierto (o PRBS), registrando datos.
2. Ajuste del modelo en MATLAB o Python (`scipy`, `control`).
3. Diseño por lugar de raíces, Bode o ubicación de polos, con especificaciones de sobrepico, tiempo de establecimiento y error.
4. Discretización (Tustin), justificando el período de muestreo.
5. Implementación con frecuencia fija: FreeRTOS con `vTaskDelayUntil`, lazos en el núcleo 1 y comunicación en el núcleo 0.
6. Validación: simulación contra respuesta real.

## 3. Comunicación

| Opción | Latencia | Alcance | Comentario |
|---|---|---|---|
| ESP-NOW (ESP32 a ESP32) | ~1–5 ms | 100–200 m, más con antena externa | **Elegida** |
| nRF24L01+ PA/LNA | ~1–3 ms | 300 m – 1 km | Alternativa barata |
| ExpressLRS | ~2–7 ms | > 1 km | Si se usara una radio RC comercial |
| Radio RC (FlySky) | ~10–20 ms | 300–500 m | Lo más simple |
| Bluetooth (joystick) | 8–15 ms, picos 30–50 ms | 10–20 m | El problema es el alcance, no la latencia |

La latencia del control remoto **no afecta la estabilidad** de los lazos: corren dentro del ESP32 del auto y el remoto solo manda referencias. Lo que sí importa es el **failsafe**: 200 ms sin paquetes → acelerador a neutro.

**Arquitectura elegida (dos ESP32):**

```
Joystick ──(dongle USB)──► ESP32-S3 base ──(ESP-NOW)──► ESP32 del auto
                               │  ▲
                        USB-UART  └── telemetría
                               ▼
                         PC (Python): gráficos en vivo, ajuste de PID, logs
```

- El **ESP32 clásico no puede ser host USB**; el **ESP32-S3** sí (USB OTG). El dongle va a un conector USB-A hembra: D− → GPIO19, D+ → GPIO20, VBUS a 5 V con un PTC de 500 mA.
- Software: ESP-IDF con el componente `usb_host_hid`. Probar primero el ejemplo `hid_host`.
- Si el dongle resultara **XInput** (tipo Xbox) en vez de HID, conviene enchufarlo a la PC.

**Software en la PC:** telemetría y ajuste de ganancias en vivo (sin regrabar firmware), generador de ensayos (escalón, rampa, senoidal, PRBS) ejecutado en el auto para que sea repetible, logs CSV.

## 4. Sensores

| Sensor | Uso | Notas |
|---|---|---|
| **Hall A3144 + imanes, rueda delantera** | Velocidad real del auto | Las delanteras no tienen tracción, no patinan. Medir el **tiempo entre pulsos**, no contar pulsos en una ventana |
| **Hall en eje trasero** | Velocidad de las ruedas motrices | Para el control de tracción |
| Potenciómetro interno del MG995 | Ángulo de dirección | A 3,3 V, solo ADC1 |
| AS5600 (opcional) | Ángulo de dirección | 12 bits, sin contacto, imán diametral |
| IMU (ICM-42688-P o MPU6050) | Pendiente, yaw rate | `θ = asen((a_medida − dv/dt) / g)` |
| HC-SR04 | Distancia (crucero adaptativo) | ECHO a 5 V: divisor obligatorio. 16–25 mediciones/s |
| Divisor de batería | Tensión de batería | Corte y compensación de ganancia |
| ACS758-050U (opcional) | Corriente de batería | En el cable del ESC, no en la placa |

Descartados o postergados: **GPS** (malo a baja velocidad, solo afuera), **flujo óptico** (no hace falta con tracción trasera), **sensado de fase del brushless** (la señal trae el PWM del ESC a una frecuencia parecida a la que se quiere medir; un segundo Hall es más simple).

## 5. Alimentación

- **Entrada:** XT60. El ESC toma la batería **antes del fusible**, por cable de 14 AWG. La placa pasa por un **fusible de 3 A**.
- **Protección:** MOSFET P **AO3401A** contra polaridad invertida, con zener de 10 V entre compuerta y fuente (la compuerta aguanta ±12 V y la batería llega a 16,8 V). TVS **SMBJ18A**. Capacitor de 470 µF / 35 V.
- **5 V lógica:** buck **LM2596S-5.0** (versión fija, entrada hasta 40 V). El MP1584 se descartó: entrada máxima de 28 V, poco margen con 4S.
- **6 V dirección:** buck **XL4015** ajustado a 6,0 V. El motor del MG995 es para 4,8–7,2 V y conviene un riel separado para que sus trabas (~2,5 A) no reinicien el ESP32.
- **3,3 V:** del regulador de la DevKit.

Consumo de la placa con la batería en el corte (13,2 V): lógica ≈ 0,24 A + dirección ≈ 1,34 A → **≈ 1,6 A pico**.

### JP1 — selector de la fuente de 5 V

Header 1×3 con serigrafía `BEC | 5V | BUCK`. El pin del medio es el riel +5V; un solo jumper solo puede unirlo con un lado, así que **es imposible conectar las dos fuentes en paralelo**.

| Posición | Fuente |
|---|---|
| 1–2 | BEC del ESC. Solo si el BEC es **switching** y de ≥ 2 A |
| 2–3 | Buck propio. **Recomendada con 4S** |
| Sin jumper | Solo USB de la DevKit (programar en la mesa) |

Un BEC lineal con 4S disiparía (16,8 − 5) × 0,5 A ≈ 5,9 W: se recalienta y corta. La masa del ESC y la de la placa van siempre unidas.

Si la DevKit no tiene diodo entre el USB y el pin 5V, agregar un **Schottky SS14** (D3) o sacar el jumper al enchufar el USB con la batería conectada.

### JP2 — armado del ESC

Header 1×2 en serie con la señal del ESC, con **pull-down de 10 kΩ del lado del ESC**. Sin el jumper, el ESC no recibe pulsos y el motor no puede arrancar aunque falle el software. Ubicarlo en un borde accesible.

## 6. Módulos de la PCB

| Bloque | Componente | Tipo |
|---|---|---|
| MCU | ESP32-DevKitC con **WROOM-32U** (antena u.FL) en tiras hembra | Base |
| Puente H | **DRV8874** (6 A pico, IPROPI para medir corriente, límite por hardware) | Base |
| Señal ESC + JP2 | Header 3 pines, LEDC a 50 Hz (probar 400 Hz) | Base |
| Hall delantero / trasero | A3144 suelto + pull-up a 3,3 V + RC + 74LVC1G17 | Base / Recomendado |
| Alimentación | XT60, fusible, AO3401A, SMBJ18A, LM2596S-5.0, XL4015, JP1 | Base |
| Batería | Divisor 100 k / 15 k; ACS758-050U opcional | Recomendado / Opcional |
| IMU | ICM-42688-P o MPU6050, I2C | Recomendado |
| Distancia | HC-SR04 con divisor en ECHO | Recomendado |
| I2C extra | JST-SH 4 pines (Qwiic) | Opcional |
| microSD | SPI, log a 1 kHz | Opcional |
| LED + botón | LED externo en GPIO2, botón BOOT en GPIO0 | Base |

Detalles de diseño:

- **DRV8874 en vez de DRV8871 o L298N:** mide la corriente del motor (salida IPROPI), lo que habilita un control en cascada de la dirección y la detección de trabas. El L298N pierde ~2 V.
- **IPROPI:** R = 1,5 kΩ → 0,68 V/A (con 455 µA/A típico, a verificar). Límite por hardware: VREF = 1,73 V (divisor 9,1 k / 10 k) → I_TRIP ≈ 2,5 A.
- **PWM de la dirección:** 20 kHz (inaudible), 11 bits de resolución con LEDC.
- **ESC:** a 50 Hz agrega hasta 20 ms de tiempo muerto al modelo. Muchos ESC aceptan 400–490 Hz. Saber si es de avión (1000 µs = parado) o de auto con reversa (1500 µs = neutro).
- **Potenciómetro:** filtro antialiasing 3,3 kΩ + 100 nF → fc ≈ 482 Hz, por debajo de la mitad de 1 kHz.
- **Hall:** con rueda de 65 mm (ejemplo) y 8 imanes, cada pulso son 25,5 mm. A 30 km/h hay 327 pulsos/s; a 0,5 km/h, uno cada 184 ms. Si no llega pulso en 250 ms → v = 0. Medir con captura MCPWM.
- **HC-SR04:** a 8,33 m/s el auto recorre 0,33 m entre mediciones, así que el crucero adaptativo conviene probarlo a menos de ~2 m/s.
- **ADC:** solo ADC1 (GPIO 32–39). **El ADC2 no funciona con WiFi / ESP-NOW activos.**
- **FPU:** usar `float`, no `double`.

## 7. Asignación de pines (ESP32 del auto)

| GPIO | Función | Notas |
|---|---|---|
| 0 | Botón usuario | Botón BOOT. En bajo al encender = modo programación |
| 1 / 3 | UART0 | Programación: no usar |
| 2 | LED de estado | Pin de arranque |
| 4 | SD CS | Pull-up 10 kΩ |
| 13 | DRV nSLEEP | Pull-down 10 kΩ |
| 14 | DRV nFAULT | Pull-up 10 kΩ, 1 kΩ en serie |
| 16 | Hall delantero | Captura MCPWM |
| 17 | Hall trasero | Captura MCPWM |
| 18 / 19 / 23 | SD SCK / MISO / MOSI | VSPI |
| 21 / 22 | I2C SDA / SCL | IMU 0x68, AS5600 0x36, VL53L1X 0x29 |
| 25 | Señal ESC | LEDC, pasa por JP2 |
| 26 / 27 | DRV IN1 / IN2 | LEDC 20 kHz |
| 32 | HC-SR04 ECHO | Divisor 1 kΩ / 2 kΩ |
| 33 | HC-SR04 TRIG | |
| 34 | V batería | ADC1_CH6 |
| 35 | I batería | ADC1_CH7 |
| 36 | IPROPI | ADC1_CH0 |
| 39 | Potenciómetro | ADC1_CH3 |
| 5 / 12 / 15 | Libres | Pines de arranque |

Usar **WROOM**, no WROVER: en el WROVER los GPIO 16 y 17 son de la PSRAM.

## 8. Esquemático borrador

Doce hojas, una por módulo, con dibujo, lista de componentes y notas: https://claude.ai/artifact/AtryZqG5H32vc9E5og1sEo

1. Entrada y protección
2. 5 V para la lógica y JP1
3. 6 V para la dirección
4. Medición de batería
5. ESP32 del auto
6. Puente H de dirección (DRV8874)
7. Sensor de ángulo de dirección
8. Señal del ESC y JP2
9. Sensores Hall de rueda
10. Bus I2C, IMU y conector extra
11. Sensor de distancia HC-SR04
12. microSD

Los pines de los integrados están por nombre, no por número: tomarlos del datasheet al dibujar en KiCad / EasyEDA.

## 9. Costo aproximado (AliExpress, sin envío)

| Ítem | USD |
|---|---|
| ESP32-DevKitC WROOM-32U + antena | 6–8 |
| ESP32-S3-DevKitC-1 + USB-A + PTC | 8–10 |
| DRV8874 | 3–6 |
| LM2596S-5.0 + XL4015 | 3–4 |
| Protección y pasivos | 3 |
| Headers, jumpers, conectores | 2 |
| 2 × A3144 + imanes + 2 × 74LVC1G17 | 3 |
| IMU | 2–8 |
| Opcionales (AS5600, VL53L1X, ACS758, microSD) | 13–20 |

Si se compra otra batería: **LiPo 3S 2200 mAh, 25C o más** (USD 20–30).

## 10. Pendientes

- [ ] **Batería:** medir recién cargada. 16,8 V = 4S, 12,6 V = 3S. Con 4S el motor gira ~33% más rápido: limitar el acelerador por software. El BMS del pack puede cortar en los picos.
- [ ] **ESC:** ¿admite 4S? ¿BEC lineal o switching, de cuántos amperes? ¿De avión o de auto con reversa?
- [ ] **Dongle:** confirmar con `lsusb` y `cat /proc/bus/input/devices` que es HID genérico.
- [ ] **Medidas del auto:** diámetro de rueda, cuántos imanes entran, corriente del motor del MG995 trabado (medir a 6 V).
- [ ] **Datasheets a verificar:** ganancia de IPROPI del DRV8874 (455 µA/A), niveles de PMODE / IMODE, capacitores de la bomba de carga, orden de pines de la DevKit que se compre (30 o 38 pines).
