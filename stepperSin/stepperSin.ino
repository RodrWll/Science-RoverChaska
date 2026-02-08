#include <Arduino.h>

// ===== PINES =====
#define STEP_PIN 5
#define DIR_PIN  4

// ===== VARIABLES GLOBALES =====
bool motorRunning = false;
bool motorDirection = HIGH;  // HIGH = adelante, LOW = reversa
unsigned long stepDelay = 1000;  // microsegundos entre pasos (1000us = 1000 steps/s)
unsigned long lastStepTime = 0;
long stepsToMove = 0;
long currentSteps = 0;

void setup() {
  Serial.begin(115200);
  
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, HIGH);
  
  Serial.println("Motor listo (sin librerias).");
  Serial.println("Comandos:");
  Serial.println("  c <vel>         -> continuo (steps/s, negativo=reversa, 0=stop)");
  Serial.println("  s <pasos>       -> mover N pasos (negativo=reversa)");
  Serial.println("  d <delay>       -> ajustar delay entre pasos (microsegundos)");
  Serial.println("  stop            -> detener");
  Serial.println("  reset           -> contador = 0");
}

void loop() {
  // Ejecutar pasos si el motor está activo
  if (motorRunning) {
    unsigned long currentTime = micros();
    
    if (currentTime - lastStepTime >= stepDelay) {
      // Generar pulso en STEP
      digitalWrite(STEP_PIN, HIGH);
      delayMicroseconds(5);  // Pulso mínimo
      digitalWrite(STEP_PIN, LOW);
      
      lastStepTime = currentTime;
      
      // Actualizar contador
      if (motorDirection == HIGH) {
        currentSteps++;
      } else {
        currentSteps--;
      }
      
      // Si hay un objetivo de pasos, verificar si se alcanzó
      if (stepsToMove != 0) {
        stepsToMove--;
        if (stepsToMove == 0) {
          motorRunning = false;
          Serial.print("Movimiento completado. Posicion: ");
          Serial.println(currentSteps);
        }
      }
    }
  }
  
  // Leer comandos por Serial
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toLowerCase();
    if (cmd.length() == 0) return;

    int sp1 = cmd.indexOf(' ');
    String op = cmd;
    long param = 0;

    if (sp1 > 0) {
      op = cmd.substring(0, sp1);
      param = cmd.substring(sp1 + 1).toInt();
    }

    if (op == "c") {
      // Modo continuo
      if (param == 0) {
        motorRunning = false;
        Serial.println("Motor detenido.");
      } else {
        stepsToMove = 0;  // Sin límite de pasos
        motorDirection = (param > 0) ? HIGH : LOW;
        digitalWrite(DIR_PIN, motorDirection);
        
        // Calcular delay según velocidad deseada
        stepDelay = 1000000 / abs(param);  // 1000000 us = 1 segundo
        
        motorRunning = true;
        Serial.print("Continuo: ");
        Serial.print(param);
        Serial.print(" steps/s (delay=");
        Serial.print(stepDelay);
        Serial.println("us)");
      }
    }
    else if (op == "s") {
      // Mover N pasos
      if (param == 0) {
        Serial.println("Error: especifica numero de pasos");
        return;
      }
      
      stepsToMove = abs(param);
      motorDirection = (param > 0) ? HIGH : LOW;
      digitalWrite(DIR_PIN, motorDirection);
      motorRunning = true;
      
      Serial.print("Moviendo ");
      Serial.print(param);
      Serial.print(" pasos (delay=");
      Serial.print(stepDelay);
      Serial.println("us)");
    }
    else if (op == "d") {
      // Ajustar delay
      if (param < 100) param = 100;  // Mínimo 100us
      stepDelay = param;
      Serial.print("Delay ajustado a ");
      Serial.print(stepDelay);
      Serial.print("us (");
      Serial.print(1000000 / stepDelay);
      Serial.println(" steps/s max)");
    }
    else if (op == "stop") {
      motorRunning = false;
      stepsToMove = 0;
      Serial.println("Motor detenido.");
    }
    else if (op == "reset") {
      currentSteps = 0;
      Serial.println("Contador reseteado a 0.");
    }
    else {
      Serial.println("Comando no reconocido.");
    }
  }
}