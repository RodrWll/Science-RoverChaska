# Asignación de Pines

## MOTORES PASO A PASO

| GPIO    | FUNCIÓN           | PERIFÉRICO   | NOTAS               |
|---------|-------------------|--------------|---------------------|
| GPIO 1  | Motor 1 - DIR     | Digital Out  | -                   |
| GPIO 2  | Motor 1 - STEP    | Digital Out  | Puede usar PWM      |
| GPIO 3  | Motor 2 - DIR     | Digital Out  | -                   |
| GPIO 4  | Motor 2 - STEP    | Digital Out  | Puede usar PWM      |

## LIMIT SWITCHES

| GPIO    | FUNCIÓN           | PERIFÉRICO      | NOTAS                |
|---------|-------------------|-----------------|----------------------|
| GPIO 5  | Limit Switch 1    | Digital In + INT| Pull-down externo    |
| GPIO 6  | Limit Switch 2    | Digital In + INT| Pull-down externo    |

## MOTOR DC - BTS7960

| GPIO    | FUNCIÓN           | PERIFÉRICO   | NOTAS               |
|---------|-------------------|--------------|---------------------|
| GPIO 7  | RPWM (Forward)    | PWM Out      | 1-20 kHz            |
| GPIO 15 | LPWM (Reverse)    | PWM Out      | 1-20 kHz            |
| GPIO 16 | R_EN              | Digital Out  | Mantener HIGH       |
| GPIO 17 | L_EN              | Digital Out  | Mantener HIGH       |

## SENSOR NPK (RS485→TTL)

| GPIO    | FUNCIÓN   | PERIFÉRICO | NOTAS          |
|---------|-----------|------------|----------------|
| GPIO 18 | UART2 TX  | UART2 TX   | Al módulo TTL  |
| GPIO 8  | UART2 RX  | UART2 RX   | Al módulo TTL  |

## SENSOR AS7265X

| GPIO    | FUNCIÓN   | PERIFÉRICO | NOTAS             |
|---------|-----------|------------|-------------------|
| GPIO 9  | I2C0 SDA  | I2C Data   | Pull-up 4.7kΩ     |
| GPIO 10 | I2C0 SCL  | I2C Clock  | Pull-up 4.7kΩ     |

## ALIMENTACIÓN

| GPIO/Pin | FUNCIÓN     | PERIFÉRICO | NOTAS                          |
|----------|-------------|------------|--------------------------------|
| 3V3      | Power 3.3V  | -          | Sensores AS7265x               |
| 5V       | Power 5V    | -          | Driver BTS7960 (VCC)           |
| GND      | Ground      | -          | Común a todos                  |

´´´

// ===== MOTORES PASO A PASO =====
#define MOTOR1_DIR_PIN    1
#define MOTOR1_STEP_PIN   2
#define MOTOR2_DIR_PIN    3
#define MOTOR2_STEP_PIN   4

// ===== LIMIT SWITCHES =====
#define LIMIT_SWITCH_1    5  // Interrupción
#define LIMIT_SWITCH_2    6  // Interrupción

// ===== DRIVER BTS7960 (MOTOR DC) =====
#define MOTOR_DC_RPWM     7   // PWM Forward
#define MOTOR_DC_LPWM     15  // PWM Reverse
#define MOTOR_DC_R_EN     16  // Enable Right
#define MOTOR_DC_L_EN     17  // Enable Left

// ===== SENSOR NPK (UART2) =====
#define NPK_TX_PIN        18
#define NPK_RX_PIN        8
#define NPK_UART_NUM      UART_NUM_2

// ===== SENSOR AS7265X (I2C) =====
#define AS7265X_SDA       9
#define AS7265X_SCL       10
#define AS7265X_I2C_ADDR  0x49
´´´
