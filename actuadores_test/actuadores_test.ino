#include <Arduino.h>
#include <AccelStepper.h>

// ===== PINES =====
#define STEP_PIN 6     // Pin STEP del motor
#define DIR_PIN 7      // Pin DIR del motor
#define LIMIT_SWITCH 5 // Limit switch (requiere pull-down externo 10kΩ)

// ===== CONFIGURACIÓN DEL MOTOR =====
#define MAX_SPEED 100    // Velocidad máxima (steps/s)
#define ACCELERATION 100  // Aceleración (steps/s²)
#define STEPS_PER_REV 200 // Pasos por revolución (típico 200 para motores 1.8°)

// ===== OBJETO MOTOR =====
AccelStepper motor(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

// ===== VARIABLES =====
volatile bool limitHit = false;
volatile unsigned long lastDebounce = 0;
const unsigned long DEBOUNCE_TIME = 50; // ms

// ===== PROTOTIPOS =====
void IRAM_ATTR limitSwitchISR();
void processCommand();
void printHelp();
void moveSteps(long steps, int speed);
void runContinuous(int speed);
void stopMotor();
void printStatus();

// ===== SETUP =====
void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n╔════════════════════════════════════════╗");
    Serial.println("║   TEST MOTOR PASO A PASO + LIMIT SW    ║");
    Serial.println("╚════════════════════════════════════════╝\n");

    // Configurar motor
    motor.setMaxSpeed(MAX_SPEED);
    motor.setAcceleration(ACCELERATION);
    motor.setCurrentPosition(0);

    // Configurar limit switch
    pinMode(LIMIT_SWITCH, INPUT); // Requiere pull-down externo
    attachInterrupt(digitalPinToInterrupt(LIMIT_SWITCH), limitSwitchISR, RISING);

    Serial.println("✓ Motor configurado");
    Serial.println("✓ Limit switch configurado (GPIO 5)");
    Serial.printf("✓ Velocidad máxima: %d steps/s\n", MAX_SPEED);
    Serial.printf("✓ Aceleración: %d steps/s²\n\n", ACCELERATION);

    printHelp();
}

// ===== LOOP =====
void loop()
{
    // Leer comandos
    if (Serial.available() > 0)
    {
        processCommand();
    }

    // Actualizar motor (crítico - no bloquea)
    if (!limitHit)
    {
        motor.run();
    }
    else
    {
        motor.stop(); // Desacelera suavemente
    }

    // Mostrar cuando se activa limit switch
    static bool lastLimitState = false;
    if (limitHit && !lastLimitState)
    {
        Serial.println("\n⚠️  ¡LIMIT SWITCH ACTIVADO! Motor detenido.");
        Serial.println("   Usa velocidad negativa para liberar\n");
        lastLimitState = true;
    }
    if (!limitHit && lastLimitState)
    {
        lastLimitState = false;
    }
}

// ===== INTERRUPCIÓN LIMIT SWITCH =====
void IRAM_ATTR limitSwitchISR()
{
    unsigned long now = millis();
    if (now - lastDebounce > DEBOUNCE_TIME)
    {
        limitHit = true;
        lastDebounce = now;
    }
}

// ===== AYUDA =====
void printHelp()
{
    Serial.println("┌──────────────────────────────────────────────┐");
    Serial.println("│           COMANDOS DISPONIBLES               │");
    Serial.println("├───────────────���──────────────────────────────┤");
    Serial.println("│ MODO CONTINUO (velocidad constante):        │");
    Serial.println("│   c <vel>    - Girar continuo                │");
    Serial.println("│                Ejemplo: c 500                │");
    Serial.println("│                (negativo = reversa)          │");
    Serial.println("│                                              │");
    Serial.println("│ MODO PASOS (movimiento preciso):            │");
    Serial.println("│   s <pasos> <vel>  - Mover N pasos          │");
    Serial.println("│                Ejemplo: s 200 600           │");
    Serial.println("│                (negativo = reversa)          │");
    Serial.println("│                                              │");
    Serial.println("│ OTROS COMANDOS:                              │");
    Serial.println("│   stop       - Detener motor                │");
    Serial.println("│   status     - Ver estado                   │");
    Serial.println("│   reset      - Resetear posición a cero     │");
    Serial.println("│   home       - Marcar posición actual=0     │");
    Serial.println("│   help       - Mostrar esta ayuda           │");
    Serial.println("└──────────────────────────────────────────────┘");
    Serial.println("\n💡 Ejemplos rápidos:");
    Serial.println("   c 300        → Gira continuo a 300 steps/s");
    Serial.println("   c -200       → Gira reversa a 200 steps/s");
    Serial.println("   s 400 500    → Avanza 400 pasos (2 vueltas)");
    Serial.println("   s -200 800   → Retrocede 200 pasos rápido");
    Serial.println("   c 0          → Detener\n");
}

// ===== MOVER CONTINUO =====
void runContinuous(int speed)
{
    // Verificar limit switch
    if (limitHit && speed > 0)
    {
        Serial.println("⚠️  Limit switch activo. Usa velocidad negativa.");
        return;
    }

    // Permitir movimiento inverso para liberar
    if (speed < 0)
    {
        limitHit = false;
    }

    motor.setSpeed(speed);

    if (speed == 0)
    {
        motor.stop();
        Serial.println("✓ Motor detenido");
    }
    else
    {
        Serial.printf("✓ Velocidad continua: %d steps/s %s\n",
                      abs(speed),
                      (speed > 0) ? "(adelante)" : "(reversa)");
    }
}

// ===== MOVER PASOS =====
void moveSteps(long steps, int speed)
{
    // Verificar limit switch
    if (limitHit && steps > 0)
    {
        Serial.println("⚠️  Limit switch activo. Usa pasos negativos.");
        return;
    }

    // Permitir movimiento inverso
    if (steps < 0)
    {
        limitHit = false;
    }

    motor.setMaxSpeed(constrain(speed, 1, MAX_SPEED));
    motor.move(steps); // Movimiento relativo

    Serial.printf("✓ Moviendo %ld pasos a %d steps/s\n", steps, speed);

    // Calcular tiempo estimado
    float tiempo = abs(steps) / (float)speed;
    Serial.printf("  (Tiempo estimado: %.1f segundos)\n", tiempo);
}

// ===== DETENER MOTOR =====
void stopMotor()
{
    motor.stop(); // Desacelera hasta detenerse
    Serial.println("⏹️  Motor deteniendo (con desaceleración)...");
}

// ===== ESTADO =====
void printStatus()
{
    Serial.println("\n┌─────────────────────────────────────┐");
    Serial.println("│        ESTADO DEL MOTOR             │");
    Serial.println("├─────────────────────────────────────┤");
    Serial.printf("│ Posición actual: %8ld pasos   │\n", motor.currentPosition());
    Serial.printf("│ Posición target: %8ld pasos   │\n", motor.targetPosition());
    Serial.printf("│ Velocidad:       %8.0f steps/s│\n", motor.speed());
    Serial.printf("│ En movimiento:   %s              │\n",
                  motor.isRunning() ? "SÍ " : "NO ");
    Serial.printf("│ Distancia restante: %6ld pasos   │\n", motor.distanceToGo());
    Serial.printf("│ Limit switch:    %s         │\n",
                  limitHit ? "ACTIVADO " : "OK       ");
    Serial.println("└─────────────────────────────────────┘\n");

    // Información adicional
    long pos = motor.currentPosition();
    float vueltas = pos / (float)STEPS_PER_REV;
    Serial.printf("🔄 Vueltas desde inicio: %.2f\n\n", vueltas);
}

// ===== PROCESAR COMANDOS =====
void processCommand()
{
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toLowerCase();

    if (cmd.length() == 0)
        return;

    Serial.println("╔════════════════════════════════════╗");
    Serial.print("║ Comando: ");
    Serial.print(cmd);
    for (int i = cmd.length(); i < 24; i++)
        Serial.print(" ");
    Serial.println("║");
    Serial.println("╚════════════════════════════════════╝");

    // Parsear
    int space1 = cmd.indexOf(' ');
    int space2 = cmd.indexOf(' ', space1 + 1);

    String comando = cmd;
    long param1 = 0;
    int param2 = 0;

    if (space1 > 0)
    {
        comando = cmd.substring(0, space1);
        param1 = cmd.substring(space1 + 1, (space2 > 0) ? space2 : cmd.length()).toInt();

        if (space2 > 0)
        {
            param2 = cmd.substring(space2 + 1).toInt();
        }
    }

    // ===== EJECUTAR COMANDO =====

    // Modo continuo
    if (comando == "c")
    {
        runContinuous(param1);
    }

    // Modo pasos
    else if (comando == "s")
    {
        if (param2 == 0)
            param2 = MAX_SPEED / 2; // Velocidad por defecto
        moveSteps(param1, param2);
    }

    // Detener
    else if (comando == "stop")
    {
        stopMotor();
    }

    // Estado
    else if (comando == "status")
    {
        printStatus();
    }

    // Reset completo
    else if (comando == "reset")
    {
        motor.setCurrentPosition(0);
        motor.stop();
        limitHit = false;
        Serial.println("✓ Sistema reseteado");
        Serial.println("  - Posición = 0");
        Serial.println("  - Limit switch liberado");
    }

    // Home (marcar posición actual como cero)
    else if (comando == "home")
    {
        motor.setCurrentPosition(0);
        Serial.println("✓ Posición actual marcada como cero");
    }

    // Ayuda
    else if (comando == "help")
    {
        printHelp();
    }

    // Desconocido
    else
    {
        Serial.println("❌ Comando no reconocido");
        Serial.println("   Escribe 'help' para ver comandos\n");
    }
}