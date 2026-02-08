#include <Arduino.h>
#include <FastAccelStepper.h>

// ===== PINES =====
#define STEP_PIN 5
#define DIR_PIN  4

// ===== CONFIGURACIÓN TB6600 =====
#define STEPS_PER_REV     200      // steps/revolución
#define DEFAULT_SPEED     1000     // steps/s
#define MAX_SPEED         10000    // steps/s
#define MIN_SPEED         100      // steps/s (velocidad mínima)
#define ACCELERATION      5000     // steps/s²

FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper *motor = NULL;

void setup() {
  Serial.begin(115200);

  engine.init();
  motor = engine.stepperConnectToPin(STEP_PIN);
  
  if (motor) {
    motor->setDirectionPin(DIR_PIN);
    motor->setSpeedInHz(DEFAULT_SPEED);      // 1000 steps/s por defecto
    motor->setAcceleration(ACCELERATION);    // 5000 steps/s²
    motor->setCurrentPosition(0);
  }

  Serial.println("Motor TB6600 listo.");
  Serial.println("Comandos:");
  Serial.println("  c <vel>         -> continuo (steps/s, negativo=reversa, 0=stop)");
  Serial.println("  s <pasos>       -> mover N pasos (negativo=reversa)");
  Serial.println("  v <velocidad>   -> cambiar velocidad (steps/s)");
  Serial.println("  stop            -> detener");
  Serial.println("  reset           -> posicion = 0");
}

void loop() {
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
      if (param == 0) {
        motor->stopMove();
        Serial.println("Motor detenido.");
      } else if (param > 0) {
        motor->setSpeedInHz(constrain(param, MIN_SPEED, MAX_SPEED));
        motor->runForward();
        Serial.print("Continuo adelante: ");
        Serial.print(param);
        Serial.println(" steps/s");
      } else {
        motor->setSpeedInHz(constrain(abs(param), MIN_SPEED, MAX_SPEED));
        motor->runBackward();
        Serial.print("Continuo reversa: ");
        Serial.print(abs(param));
        Serial.println(" steps/s");
      }
    }
    else if (op == "s") {
      motor->move(param);
      Serial.print("Moviendo ");
      Serial.print(param);
      Serial.print(" pasos. Pos actual: ");
      Serial.println(motor->getCurrentPosition());
    }
    else if (op == "v") {
      // Cambiar velocidad
      int v = constrain(param, MIN_SPEED, MAX_SPEED);
      motor->setSpeedInHz(v);
      Serial.print("Velocidad: ");
      Serial.print(v);
      Serial.println(" steps/s");
    }
    else if (op == "stop") {
      motor->stopMove();
      Serial.println("Motor detenido.");
    }
    else if (op == "reset") {
      motor->setCurrentPosition(0);
      Serial.println("Posicion reseteada a 0.");
    }
    else {
      Serial.println("Comando no reconocido.");
    }
  }
}