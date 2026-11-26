# DINAVEX – Sistema embebido

Código del sistema embebido del robot autoequilibrado **DINAVEX**, desarrollado como proyecto integrador de Ingeniería Mecatrónica en la Facultad de Ingeniería de la Universidad Autónoma de San Luis Potosí (UASLP).

## Descripción

El sistema embebido está basado en un microcontrolador **STM32F446RE** y se encarga de la adquisición de datos y del control necesario para mantener al robot en equilibrio.

Funciones principales:

- Lectura de la IMU MPU-6050 por I²C y estimación del ángulo de inclinación con un **filtro de Kalman**.
- Control de equilibrio **PD** (ángulo) y control de velocidad **PI** con anti-windup.
- Comunicación **Modbus-RTU por RS-485** con los drivers de los motores: lectura de velocidad y escritura de la corriente objetivo (modo par).
- Comunicación con la Raspberry Pi en formato **JSON**: recepción de comandos y envío de telemetría por DMA.
- Funciones de seguridad: paro, corte de motores por caída, detección de falla de drivers y watchdog.

## Hardware principal

| Componente | Uso |
|---|---|
| STM32 Nucleo-64 (STM32F446RE) | Controlador principal |
| MPU-6050 (módulo GY-521) | Medición de inclinación y velocidad angular |
| 2 motores BLDC con drivers ZLAC8015 | Actuadores, controlados por RS-485 (Modbus-RTU) |
| Raspberry Pi 400 | Interfaz de usuario y visualización de datos |

## Funcionamiento general

El programa se ejecuta en una interrupción del temporizador **TIM2 cada 25 ms**:

| Tarea | Frecuencia |
|---|---|
| Lectura de IMU, filtro de Kalman y control PD | 40 Hz |
| Control PI de velocidad y lectura de velocidad de los drivers | 20 Hz |
| Envío de telemetría a la Raspberry Pi | 20 Hz |

Al encender, el robot espera el comando `inicio` de la Raspberry Pi antes de activar el control.

## Comunicación con la Raspberry Pi

USART2 a 115200 baudios, un mensaje JSON por línea.

**Comandos (Raspberry Pi → STM32):**

| Comando | Acción |
|---|---|
| `{"cmd":"inicio"}` | Activa el robot al arrancar |
| `{"cmd":"arranque"}` / `{"cmd":"paro"}` | Activa o detiene los motores |
| `{"cmd":"adelante"}` / `{"cmd":"atras"}` | Avance o retroceso |
| `{"cmd":"izquierda"}` / `{"cmd":"derecha"}` | Giro sobre su eje |
| `{"cmd":"centro"}` | Detiene el movimiento |
| `{"cmd":"opcion","valor":N}` | Cambia las ganancias: 1 óptimo, 2 marginalmente estable, 3 inestable |

**Telemetría (STM32 → Raspberry Pi):** inclinación, velocidad de cada rueda, par, ganancias del controlador, estado, voltaje de batería y modo de movimiento.

## Estructura del repositorio

| Archivo | Descripción |
|---|---|
| `Src/main.c` | Programa principal: inicialización, espera de la Raspberry Pi, interrupción de control (TIM2), transacciones Modbus, lectura de velocidad y escritura de corriente a los drivers, conversión par → corriente, giro, estados (paro/activo), seguridad, comandos y telemetría |
| `Src/control.c` | Controlador PD (equilibrio) y PI (velocidad) con anti-windup, rampa de referencia y cambio de ganancias |
| `Src/KalmanFilter.c` | Filtro de Kalman para estimar el ángulo de inclinación |
| `Src/IMU.c` | Lectura y calibración de la MPU-6050 |
| `Src/I2C.c` | Comunicación I²C con la IMU |
| `Src/ZLAC8015.c` | Tramas Modbus-RTU (lectura y escritura de registros) y CRC para los drivers |
| `Src/uart.c` | USART2 (Raspberry Pi) con DMA, USART3 (RS-485) |
| `Src/adc.c` | Lectura del ADC para medir el voltaje de la batería |
| `Src/tim.c` | Configuración de TIM2 (interrupción cada 25 ms) |
| `Src/leds_indicadores.c` | LEDs indicadores y buzzer |
| `Src/systick.c` | Retardos usados durante la inicialización |
| `Inc/robot_config.h` | **Parámetros ajustables**: ganancias, límites, velocidades y giro |
| `Inc/IMU_calibration.h` | Valores de calibración de la IMU |
| `Inc/` | Archivos de cabecera de cada módulo |
| `Startup/` | Arranque del microcontrolador |
| `.project`, `.cproject` | Configuración de STM32CubeIDE |
| `STM32F446RETX_FLASH.ld`, `STM32F446RETX_RAM.ld` | Configuración de memoria |

## Cómo abrir el proyecto

1. Descargar el repositorio con **Code → Download ZIP** y descomprimirlo.
2. Abrir **STM32CubeIDE**.
3. Seleccionar **File → Import → General → Existing Projects into Workspace**.
4. Elegir la carpeta que contiene `.project` y `.cproject`.
5. Compilar con **Project → Build Project** y programar la tarjeta.

> **Nota:** Para que el sistema funcione se necesitan los drivers, la IMU y la Raspberry Pi conectados. Este repositorio documenta el código del sistema embebido; no es por sí solo una guía completa de construcción del robot.

## Seguridad

DINAVEX es una plataforma didáctica y experimental de uso académico. La operación del prototipo debe realizarse bajo supervisión y con las medidas de seguridad correspondientes (paro de emergencia accesible y área despejada).
