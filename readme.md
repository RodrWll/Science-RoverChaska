# Tabla de Asignación de Pines - Science Rover Chaska

| GPIO | Función | Periférico | Notas |
|------|---------|------------|-------|
| GPIO 4 | Motor 1 - DIR | Stepper | |
| GPIO 5 | Motor 1 - STEP | Stepper | |
| GPIO 6 | Motor 2 - DIR | Stepper | |
| GPIO 7 | Motor 2 - STEP | Stepper | |
| GPIO 8 | RS485 DE/RE | Control Flujo | Unir pines DE y RE aquí |
| GPIO 9 | I2C0 SDA | Pantalla/Sensor | Pull-up 4.7kΩ necesario |
| GPIO 10 | I2C0 SCL | Pantalla/Sensor | Pull-up 4.7kΩ necesario |
| GPIO 11 | RPWM (Fwd) | Motor DC | Libre de logs de arranque |
| GPIO 12 | LPWM (Rev) | Motor DC | Libre de logs de arranque |
| GPIO 15 | Limit Switch 1 | Final Carrera | Libre de JTAG |
| GPIO 16 | Limit Switch 2 | Final Carrera | Libre de JTAG |
| GPIO 17 | UART2 TX | Sensor NPK | Conectar a DI del módulo RS485 |
| GPIO 18 | UART2 RX | Sensor NPK | Conectar a RO del módulo RS485 |






## ESP32-S3-DevKitC-1 - Disposición de Pines

### Vista General del Desarrollo

| LADO IZQUIERDO (Pin / Función) | LADO DERECHO (Pin / Función) |
|--------------------------------|------------------------------|
| 3V3 (Alimentación) | GND (Tierra) |
| 3V3 (Alimentación) | GPIO 43 (TX0 - USB Log) |
| RST (Reset) | GPIO 44 (RX0 - USB Log) |
| GPIO 4 → Motor 1 - DIR | GPIO 1 |
| GPIO 5 → Motor 1 - STEP | GPIO 2 |
| GPIO 6 → Motor 2 - DIR | GPIO 42 |
| GPIO 7 → Motor 2 - STEP | GPIO 41 |
| GPIO 15 → Limit Switch 1 | GPIO 40 |
| GPIO 16 → Limit Switch 2 | GPIO 39 |
| GPIO 17 → UART2 TX (Sensor NPK) | GPIO 38 (RGB LED) |
| GPIO 18 → UART2 RX (Sensor NPK) | GPIO 37 |
| GPIO 8 → RS485 DE/RE (Control) | GPIO 36 |
| GPIO 3 (Strapping - No usar) | GPIO 35 |
| GPIO 46 (Log - No usar) | GPIO 0 (Boot - Botón) |
| GPIO 9 → I2C SDA (Pantalla) | GPIO 45 |
| GPIO 10 → I2C SCL (Pantalla) | GPIO 48 |
| GPIO 11 → Motor DC (RPWM) | GPIO 47 |
| GPIO 12 → Motor DC (LPWM) | GPIO 21 |
| GPIO 13 (Libre) | GPIO 20 (USB D+) |
| GPIO 14 (Libre) | GPIO 19 (USB D-) |
| 5V (Entrada/Salida 5V) | GND (Tierra) |
| GND (Tierra) | GND (Tierra) |
