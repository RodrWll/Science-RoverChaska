#include <Arduino.h>

// ===== DEFINICIÓN DE PINES =====
// Motores Paso a Paso
#define MOTOR1_DIR_PIN 1
#define MOTOR1_STEP_PIN 2
#define MOTOR2_DIR_PIN 3
#define MOTOR2_STEP_PIN 4

// Limit Switches
#define LIMIT_SWITCH_1 5 // Motor 1
#define LIMIT_SWITCH_2 6 // Motor 2

// Driver BTS7960 (Motor DC)
#define MOTOR_DC_RPWM 7  // PWM Forward
#define MOTOR_DC_LPWM 15 // PWM Reverse
#define MOTOR_DC_R_EN 16 // Enable Right
#define MOTOR_DC_L_EN 17 // Enable Left

// ===== CONFIGURACIÓN PWM =====
// PWM para motores paso a paso
#define PWM_FREQ_STEPPER 1000 // 1 kHz para motores paso a paso
#define PWM_RESOLUTION 8      // 8 bits (0-255)
#define PWM_CHANNEL_M1 0
#define PWM_CHANNEL_M2 1

// PWM para motor DC
#define PWM_FREQ_DC 10000 // 10 kHz para motor DC
#define PWM_CHANNEL_RPWM 2
#define PWM_CHANNEL_LPWM 3

// ===== VARIABLES GLOBALES =====
volatile bool motor1Stopped = false;
volatile bool motor2Stopped = false;
volatile unsigned long lastDebounceTime1 = 0;
volatile unsigned long lastDebounceTime2 = 0;
const unsigned long DEBOUNCE_TIME = 50; // ms

// Control de motores paso a paso
bool motor1Running = false;
bool motor2Running = false;
int motor1Speed = 0; // Duty cycle (0-255)
int motor2Speed = 0;
bool motor1Direction = HIGH; // HIGH = adelante, LOW = atrás
bool motor2Direction = HIGH;

// Control motor DC
int motorDCSpeed = 0; // -255 a 255 (negativo = reversa)

// ===== PROTOTIPOS DE FUNCIONES =====
void setupPins();
void setupPWM();
void setupInterrupts();
void IRAM_ATTR limitSwitch1ISR();
void IRAM_ATTR limitSwitch2ISR();
void processSerialCommand();
void printHelp();
void controlStepperMotor1(int speed, bool direction);
void controlStepperMotor2(int speed, bool direction);
void controlDCMotor(int speed);
void stopAllMotors();
void printStatus();

// ===== SETUP =====
void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n\n================================");
    Serial.println("ESP32-S3 - SISTEMA DE ACTUADORES");
    Serial.println("================================\n");

    setupPins();
    setupPWM();
    setupInterrupts();

    Serial.println("✓ Sistema inicializado correctamente");
    Serial.println("✓ Escribe 'help' para ver comandos disponibles\n");
    printHelp();
}

// ===== LOOP PRINCIPAL =====
void loop()
{
    // Procesar comandos seriales
    if (Serial.available() > 0)
    {
        processSerialCommand();
    }

    // Verificar limit switches (seguridad adicional)
    if (motor1Stopped && motor1Running)
    {
        controlStepperMotor1(0, motor1Direction);
        Serial.println("⚠️  MOTOR 1 DETENIDO POR LIMIT SWITCH");
    }

    if (motor2Stopped && motor2Running)
    {
        controlStepperMotor2(0, motor2Direction);
        Serial.println("⚠️  MOTOR 2 DETENIDO POR LIMIT SWITCH");
    }

    delay(10);
}

// ===== CONFIGURACIÓN DE PINES =====
void setupPins()
{
    // Motores paso a paso
    pinMode(MOTOR1_DIR_PIN, OUTPUT);
    pinMode(MOTOR1_STEP_PIN, OUTPUT);
    pinMode(MOTOR2_DIR_PIN, OUTPUT);
    pinMode(MOTOR2_STEP_PIN, OUTPUT);

    digitalWrite(MOTOR1_DIR_PIN, LOW);
    digitalWrite(MOTOR2_DIR_PIN, LOW);

    // Limit switches (pull-down externo requerido)
    pinMode(LIMIT_SWITCH_1, INPUT);
    pinMode(LIMIT_SWITCH_2, INPUT);

    // Motor DC - Enable pins
    pinMode(MOTOR_DC_R_EN, OUTPUT);
    pinMode(MOTOR_DC_L_EN, OUTPUT);
    digitalWrite(MOTOR_DC_R_EN, HIGH); // Habilitar driver
    digitalWrite(MOTOR_DC_L_EN, HIGH);

    Serial.println("✓ Pines configurados");
}

// ===== CONFIGURACIÓN PWM =====
void setupPWM()
{
    // PWM para motor paso a paso 1
    ledcSetup(PWM_CHANNEL_M1, PWM_FREQ_STEPPER, PWM_RESOLUTION);
    ledcAttachPin(MOTOR1_STEP_PIN, PWM_CHANNEL_M1);
    ledcWrite(PWM_CHANNEL_M1, 0);

    // PWM para motor paso a paso 2
    ledcSetup(PWM_CHANNEL_M2, PWM_FREQ_STEPPER, PWM_RESOLUTION);
    ledcAttachPin(MOTOR2_STEP_PIN, PWM_CHANNEL_M2);
    ledcWrite(PWM_CHANNEL_M2, 0);

    // PWM para motor DC (BTS7960)
    ledcSetup(PWM_CHANNEL_RPWM, PWM_FREQ_DC, PWM_RESOLUTION);
    ledcAttachPin(MOTOR_DC_RPWM, PWM_CHANNEL_RPWM);
    ledcWrite(PWM_CHANNEL_RPWM, 0);

    ledcSetup(PWM_CHANNEL_LPWM, PWM_FREQ_DC, PWM_RESOLUTION);
    ledcAttachPin(MOTOR_DC_LPWM, PWM_CHANNEL_LPWM);
    ledcWrite(PWM_CHANNEL_LPWM, 0);

    Serial.println("✓ PWM configurado");
}

// ===== CONFIGURACIÓN DE INTERRUPCIONES =====
void setupInterrupts()
{
    attachInterrupt(digitalPinToInterrupt(LIMIT_SWITCH_1), limitSwitch1ISR, RISING);
    attachInterrupt(digitalPinToInterrupt(LIMIT_SWITCH_2), limitSwitch2ISR, RISING);
    Serial.println("✓ Interrupciones configuradas");
}

// ===== ISR LIMIT SWITCH 1 =====
void IRAM_ATTR limitSwitch1ISR()
{
    unsigned long currentTime = millis();
    if (currentTime - lastDebounceTime1 > DEBOUNCE_TIME)
    {
        motor1Stopped = true;
        ledcWrite(PWM_CHANNEL_M1, 0); // Detener inmediatamente
        lastDebounceTime1 = currentTime;
    }
}

// ===== ISR LIMIT SWITCH 2 =====
void IRAM_ATTR limitSwitch2ISR()
{
    unsigned long currentTime = millis();
    if (currentTime - lastDebounceTime2 > DEBOUNCE_TIME)
    {
        motor2Stopped = true;
        ledcWrite(PWM_CHANNEL_M2, 0); // Detener inmediatamente
        lastDebounceTime2 = currentTime;
    }
}

// ===== CONTROL MOTOR PASO A PASO 1 =====
void controlStepperMotor1(int speed, bool direction)
{
    if (motor1Stopped && direction == motor1Direction)
    {
        Serial.println("⚠️  MOTOR 1: Limit switch activado. Mueve en dirección contraria primero.");
        return;
    }

    motor1Direction = direction;
    motor1Speed = constrain(speed, 0, 255);
    motor1Running = (motor1Speed > 0);

    digitalWrite(MOTOR1_DIR_PIN, direction);
    ledcWrite(PWM_CHANNEL_M1, motor1Speed);

    if (motor1Speed == 0)
    {
        motor1Stopped = false; // Reset flag cuando se detiene manualmente
    }

    Serial.printf("✓ Motor 1: Speed=%d, Dir=%s\n",
                  motor1Speed,
                  direction ? "ADELANTE" : "ATRÁS");
}

// ===== CONTROL MOTOR PASO A PASO 2 =====
void controlStepperMotor2(int speed, bool direction)
{
    if (motor2Stopped && direction == motor2Direction)
    {
        Serial.println("⚠️  MOTOR 2: Limit switch activado. Mueve en dirección contraria primero.");
        return;
    }

    motor2Direction = direction;
    motor2Speed = constrain(speed, 0, 255);
    motor2Running = (motor2Speed > 0);

    digitalWrite(MOTOR2_DIR_PIN, direction);
    ledcWrite(PWM_CHANNEL_M2, motor2Speed);

    if (motor2Speed == 0)
    {
        motor2Stopped = false; // Reset flag cuando se detiene manualmente
    }

    Serial.printf("✓ Motor 2: Speed=%d, Dir=%s\n",
                  motor2Speed,
                  direction ? "ADELANTE" : "ATRÁS");
}

// ===== CONTROL MOTOR DC (BTS7960) =====
void controlDCMotor(int speed)
{
    motorDCSpeed = constrain(speed, -255, 255);

    if (motorDCSpeed > 0)
    {
        // Adelante
        ledcWrite(PWM_CHANNEL_RPWM, motorDCSpeed);
        ledcWrite(PWM_CHANNEL_LPWM, 0);
        Serial.printf("✓ Motor DC: Speed=%d (ADELANTE)\n", motorDCSpeed);
    }
    else if (motorDCSpeed < 0)
    {
        // Reversa
        ledcWrite(PWM_CHANNEL_RPWM, 0);
        ledcWrite(PWM_CHANNEL_LPWM, -motorDCSpeed);
        Serial.printf("✓ Motor DC: Speed=%d (REVERSA)\n", -motorDCSpeed);
    }
    else
    {
        // Detenido
        ledcWrite(PWM_CHANNEL_RPWM, 0);
        ledcWrite(PWM_CHANNEL_LPWM, 0);
        Serial.println("✓ Motor DC: DETENIDO");
    }
}

// ===== DETENER TODOS LOS MOTORES =====
void stopAllMotors()
{
    controlStepperMotor1(0, motor1Direction);
    controlStepperMotor2(0, motor2Direction);
    controlDCMotor(0);
    Serial.println("\n⏹️  TODOS LOS MOTORES DETENIDOS\n");
}

// ===== MOSTRAR ESTADO =====
void printStatus()
{
    Serial.println("\n┌─────────────────────────────────────┐");
    Serial.println("│       ESTADO DEL SISTEMA            │");
    Serial.println("├─────────────────────────────────────┤");
    Serial.printf("│ Motor 1: Speed=%3d Dir=%s LS=%s │\n",
                  motor1Speed,
                  motor1Direction ? "FWD" : "REV",
                  motor1Stopped ? "ON " : "OFF");
    Serial.printf("│ Motor 2: Speed=%3d Dir=%s LS=%s │\n",
                  motor2Speed,
                  motor2Direction ? "FWD" : "REV",
                  motor2Stopped ? "ON " : "OFF");
    Serial.printf("│ Motor DC: Speed=%4d               │\n", motorDCSpeed);
    Serial.println("└─────────────────────────────────────┘\n");
}

// ===== AYUDA =====
void printHelp()
{
    Serial.println("┌────────────────────────────────────────────────────┐");
    Serial.println("│              COMANDOS DISPONIBLES                  │");
    Serial.println("├────────────────────────────────────────────────────┤");
    Serial.println("│ MOTORES PASO A PASO:                               │");
    Serial.println("│  m1f <speed>  - Motor 1 adelante (0-255)           │");
    Serial.println("│  m1r <speed>  - Motor 1 atrás (0-255)              │");
    Serial.println("│  m2f <speed>  - Motor 2 adelante (0-255)           │");
    Serial.println("│  m2r <speed>  - Motor 2 atrás (0-255)              │");
    Serial.println("│                                                    │");
    Serial.println("│ MOTOR DC:                                          │");
    Serial.println("│  dcf <speed>  - Motor DC adelante (0-255)          │");
    Serial.println("│  dcr <speed>  - Motor DC reversa (0-255)           │");
    Serial.println("│                                                    │");
    Serial.println("│ CONTROL GENERAL:                                   │");
    Serial.println("│  stop         - Detener todos los motores          │");
    Serial.println("│  status       - Mostrar estado del sistema         │");
    Serial.println("│  reset        - Resetear flags de limit switches   │");
    Serial.println("│  help         - Mostrar esta ayuda                 │");
    Serial.println("└────────────────────────────────────────────────────┘");
    Serial.println("\n💡 Ejemplo: m1f 128  (Motor 1 adelante al 50%)\n");
}

// ===== PROCESAR COMANDOS SERIALES =====
void processSerialCommand()
{
    String command = Serial.readStringUntil('\n');
    command.trim();
    command.toLowerCase();

    if (command.length() == 0)
        return;

    Serial.println("────────────────────────────────────────");
    Serial.println("Comando: " + command);
    Serial.println("────────────────────────────────────────");

    // Separar comando y parámetro
    int spaceIndex = command.indexOf(' ');
    String cmd = command;
    int param = 0;

    if (spaceIndex > 0)
    {
        cmd = command.substring(0, spaceIndex);
        param = command.substring(spaceIndex + 1).toInt();
    }

    // ===== MOTOR PASO A PASO 1 =====
    if (cmd == "m1f")
    {
        controlStepperMotor1(param, HIGH);
    }
    else if (cmd == "m1r")
    {
        controlStepperMotor1(param, LOW);
    }

    // ===== MOTOR PASO A PASO 2 =====
    else if (cmd == "m2f")
    {
        controlStepperMotor2(param, HIGH);
    }
    else if (cmd == "m2r")
    {
        controlStepperMotor2(param, LOW);
    }

    // ===== MOTOR DC =====
    else if (cmd == "dcf")
    {
        controlDCMotor(param);
    }
    else if (cmd == "dcr")
    {
        controlDCMotor(-param);
    }

    // ===== COMANDOS GENERALES =====
    else if (cmd == "stop")
    {
        stopAllMotors();
    }
    else if (cmd == "status")
    {
        printStatus();
    }
    else if (cmd == "reset")
    {
        motor1Stopped = false;
        motor2Stopped = false;
        Serial.println("✓ Flags de limit switches reseteados");
    }
    else if (cmd == "help")
    {
        printHelp();
    }

    // ===== COMANDO NO RECONOCIDO =====
    else
    {
        Serial.println("❌ Comando no reconocido");
        Serial.println("   Escribe 'help' para ver comandos disponibles");
    }

    Serial.println("");
}