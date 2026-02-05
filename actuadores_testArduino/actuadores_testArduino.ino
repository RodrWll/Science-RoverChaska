#include <Arduino.h>
#include <AccelStepper.h>

// ===== PINES =====
#define STEP_PIN 6
#define DIR_PIN  7

// ===== CONFIGURACIÓN =====
#define MAX_SPEED     500   // steps/s
#define ACCELERATION  10    // steps/s^2

// Driver tipo STEP/DIR
AccelStepper motor(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

void setup() {
  Serial.begin(115200);

  motor.setMaxSpeed(MAX_SPEED);
  //motor.setAcceleration(ACCELERATION);
  //motor.setCurrentPosition(0);

  Serial.println("Motor listo.");
  Serial.println("Comandos:");
  Serial.println("  c <vel>         -> continuo (steps/s, negativo=reversa, 0=stop)");
  Serial.println("  s <pasos> <vel> -> mover pasos a velocidad (negativo=reversa)");
  Serial.println("  stop            -> detener con desaceleracion");
  Serial.println("  reset           -> posicion = 0");
}

void loop() {
  // Ejecuta movimientos por aceleración (comandos s)
  motor.run();

  // Para modo continuo (comando c)
  motor.runSpeed();

  // Leer comandos por Serial
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toLowerCase();
    if (cmd.length() == 0) return;

    int sp1 = cmd.indexOf(' ');
    int sp2 = cmd.indexOf(' ', sp1 + 1);

    String op = cmd;
    long p1 = 0;
    int  p2 = 0;

    if (sp1 > 0) {
      op = cmd.substring(0, sp1);
      p1 = cmd.substring(sp1 + 1, (sp2 > 0) ? sp2 : cmd.length()).toInt();
      if (sp2 > 0) p2 = cmd.substring(sp2 + 1).toInt();
    }

    if (op == "c") {
      // continuo: usa setSpeed + runSpeed()
      motor.setSpeed((float)p1);
      
      if (p1 == 0) {
        motor.stop();
        Serial.println("Motor detenido (continuo).");
      } else {
        Serial.print("Continuo: ");
        Serial.print(p1);
        Serial.println(" steps/s");
      }
    }
    else if (op == "s") {
      // pasos: usa move() + run()
      if (p2 == 0) p2 = MAX_SPEED / 2;
      int v = constrain(abs(p2), 1, MAX_SPEED);
      motor.setMaxSpeed(v);
      motor.move(p1);
      Serial.print("Moviendo ");
      Serial.print(p1);
      Serial.print(" pasos a ");
      Serial.print(v);
      Serial.println(" steps/s");
    }
    else if (op == "stop") {
      motor.stop();
      Serial.println("Deteniendo con desaceleracion...");
    }
    else if (op == "reset") {
      motor.setCurrentPosition(0);
      Serial.println("Posicion reseteada a 0.");
    }
    else {
      Serial.println("Comando no reconocido.");
    }
  }
}
