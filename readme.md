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