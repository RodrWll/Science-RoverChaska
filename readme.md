# Tabla de Asignación de Pines - Science Rover Chaska

| GPIO    | FUNCIÓN           | PERIFÉRICO   | NOTAS               |
|---------|-------------------|--------------|---------------------|
| GPIO 1  | Motor 2 - DIR     | Digital Out  | -                   |
| GPIO 2  | Motor 2 - STEP    | Digital Out  | Puede usar PWM      |
| GPIO 3  | LPWM (Reverse)    | PWM Out      | 1-20 kHz            |
| GPIO 6  | Motor 1 - DIR     | Digital Out  | -                   |
| GPIO 7  | Motor 1 - STEP    | Digital Out  | Puede usar PWM      |
| GPIO 8  | RPWM (Forward)    | PWM Out      | 1-20 kHz            |
| GPIO 9  | I2C0 SDA          | I2C Data     | Pull-up 4.7kΩ       |
| GPIO 10 | I2C0 SCL          | I2C Clock    | Pull-up 4.7kΩ       |
| GPIO 15 | Limit Switch 1    | Digital In   | Pull-down externo   |
| GPIO 17 | UART2 TX          | UART2 TX     | Sensor NPK          |
| GPIO 18 | UART2 RX          | UART2 RX     | Sensor NPK          |
| GPIO 42 | Limit Switch 2    | Digital In   | Pull-down externo   |
| 3V3     | R_EN + L_EN       | Digital Out  | Conectar directo    |
| 5V      | Power (BTS7960)   | -            | Driver motor DC     |
| GND     | Ground            | -            | Común a todos       |



# ESP32-S3-DevKitC-1

LADO IZQUIERDO:                    LADO DERECHO:
┌─────────────────┐               ┌─────────────────┐
│ 3V3             │               │ GND             │
│ 3V3 ← R_EN      │               │ GPIO43          │
│ RST             │               │ GPIO44          │
│ GPIO4           │               │ GPIO1  ← M2_DIR │
│ GPIO5           │               │ GPIO2  ← M2_STEP│
│ GPIO6  ← M1_DIR │               │ GPIO42 ← LIMIT2 │
│ GPIO7  ← M1_STEP│               │ GPIO41          │
│ GPIO15 ← LIMIT1 │               │ GPIO40          │
│ GPIO16          │               │ GPIO39          │
│ GPIO17 ← NPK_TX │               │ GPIO38          │
│ GPIO18 ← NPK_RX │               │ GPIO37          │
│ GPIO8  ← RPWM   │               │ GPIO36          │
│ GPIO3  ← LPWM   │               │ GPIO35          │
│ GPIO46          │               │ GPIO0           │
│ GPIO9  ← SDA    │               │ GPIO45          │
│ GPIO10 ← SCL    │               │ GPIO48          │
│ GPIO11          │               │ GPIO47          │
│ GPIO12          │               │ GPIO21          │
│ GPIO13          │               │ GPIO20          │
│ GPIO14          │               │ GPIO19          │
│ 5V              │               │ GND             │
│ GND             │               │ GND             │
└─────────────────┘               └─────────────────┘