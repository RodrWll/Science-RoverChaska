#include <Arduino.h>
#include <FastAccelStepper.h>

// ===== PINES =====
#define STEP_PIN 5
#define DIR_PIN  4

//Negativo baja - taladro
//Negativo sube - base


// ===== CONFIGURACIÓN TB6600 =====
#define STEPS_PER_REV     200      // steps/revolución
#define MM_PER_REV        8.0      // mm/revolución (tornillo sin fin)
#define STEPS_PER_MM      (STEPS_PER_REV / MM_PER_REV)  // 25 steps/mm

// ===== VELOCIDADES EN MM/S =====
#define DEFAULT_SPEED_MM  10.0     // mm/s
#define MAX_SPEED_MM      100.0    // mm/s
#define MIN_SPEED_MM      1.0      // mm/s
#define ACCELERATION_MM   50.0     // mm/s²

FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper *motor = NULL;

// Conversión mm <-> steps
long mmToSteps(float mm) {
  return (long)(mm * STEPS_PER_MM);
}

float stepsToMm(long steps) {
  return steps / STEPS_PER_MM;
}

void setup() {
  Serial.begin(115200);

  engine.init();
  motor = engine.stepperConnectToPin(STEP_PIN);
  
  if (motor) {
    motor->setDirectionPin(DIR_PIN);
    motor->setSpeedInHz(1000);      // Velocidad por defecto en steps/s
    motor->setAcceleration(5000);    // Aceleración en steps/s²
    motor->setCurrentPosition(0);
  }

  Serial.println("Motor TB6600 con tornillo sin fin (8mm/rev) listo.");
  Serial.println("Comandos:");
  Serial.println("  c <vel>         -> continuo (mm/s, negativo=reversa, 0=stop)");
  Serial.println("  s <distancia>   -> mover N mm (negativo=reversa)");
  Serial.println("  v <velocidad>   -> cambiar velocidad (mm/s)");
  Serial.println("  stop            -> detener");
  Serial.println("  reset           -> posicion = 0");
  Serial.println("  pos             -> mostrar posicion actual");
}

void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toLowerCase();
    if (cmd.length() == 0) return;

    int sp1 = cmd.indexOf(' ');
    String op = cmd;
    float param = 0;

    if (sp1 > 0) {
      op = cmd.substring(0, sp1);
      param = cmd.substring(sp1 + 1).toFloat();
    }

    if (op == "c") {
      // Modo continuo
      if (param == 0) {
        motor->stopMove();
        Serial.println("Motor detenido.");
      } else if (param > 0) {
        int speedSteps = mmToSteps(constrain(param, MIN_SPEED_MM, MAX_SPEED_MM));
        motor->setSpeedInHz(speedSteps);
        motor->runForward();
        Serial.print("Continuo adelante: ");
        Serial.print(param);
        Serial.println(" mm/s");
      } else {
        int speedSteps = mmToSteps(constrain(abs(param), MIN_SPEED_MM, MAX_SPEED_MM));
        motor->setSpeedInHz(speedSteps);
        motor->runBackward();
        Serial.print("Continuo reversa: ");
        Serial.print(abs(param));
        Serial.println(" mm/s");
      }
    }
    else if (op == "s") {
      // Mover distancia específica
      long steps = mmToSteps(param);
      motor->move(steps);
      Serial.print("Moviendo ");
      Serial.print(param);
      Serial.print(" mm (");
      Serial.print(steps);
      Serial.print(" steps). Pos actual: ");
      Serial.print(stepsToMm(motor->getCurrentPosition()));
      Serial.println(" mm");
    }
    else if (op == "v") {
      // Cambiar velocidad
      float v = constrain(param, MIN_SPEED_MM, MAX_SPEED_MM);
      motor->setSpeedInHz(mmToSteps(v));
      Serial.print("Velocidad: ");
      Serial.print(v);
      Serial.println(" mm/s");
    }
    else if (op == "stop") {
      motor->stopMove();
      Serial.println("Motor detenido.");
    }
    else if (op == "reset") {
      motor->setCurrentPosition(0);
      Serial.println("Posicion reseteada a 0 mm.");
    }
    else if (op == "pos") {
      Serial.print("Posicion actual: ");
      Serial.print(stepsToMm(motor->getCurrentPosition()));
      Serial.println(" mm");
    }
    else {
      Serial.println("Comando no reconocido.");
    }
  }
}