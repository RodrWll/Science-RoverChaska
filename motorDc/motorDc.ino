#include <Arduino.h>

// ===== PINES BTS7960 =====
#define RPWM_PIN 11  // Forward (adelante)
#define LPWM_PIN 12 // Reverse (reversa)

// ===== CONFIGURACIÓN PWM =====
#define PWM_FREQ 5000    // Frecuencia PWM en Hz (1-20 kHz)
#define PWM_RESOLUTION 8 // 8 bits = 0-255

// ===== VARIABL  ES =====
int currentSpeed = 0; // -255 a 255 (negativo=reversa, positivo=adelante)

void setup()
{
  Serial.begin(115200);

  // Configurar PWM en ESP32 Core 3.x (nueva API)
  ledcAttach(RPWM_PIN, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(LPWM_PIN, PWM_FREQ, PWM_RESOLUTION);

  // Iniciar motor detenido
  stopMotor();

  Serial.println("╔════════════════════════════════════════╗");
  Serial.println("║   Motor DC - BTS7960 Controller       ║");
  Serial.println("╚════════════════════════════════════════╝");
  Serial.println("\nComandos:");
  Serial.println("  f <velocidad>  -> Adelante (0-255)");
  Serial.println("  r <velocidad>  -> Reversa (0-255)");
  Serial.println("  s <velocidad>  -> Set velocidad con signo (-255 a 255)");
  Serial.println("  stop           -> Detener motor");
  Serial.println("  status         -> Ver estado actual\n");
}

void loop()
{
  if (Serial.available())
  {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toLowerCase();
    if (cmd.length() == 0)
      return;

    int sp = cmd.indexOf(' ');
    String op = (sp > 0) ? cmd.substring(0, sp) : cmd;
    int value = (sp > 0) ? cmd.substring(sp + 1).toInt() : 0;

    if (op == "f")
    {
      // Adelante
      value = constrain(value, 0, 255);
      setMotorSpeed(value);
      Serial.printf("⬆️  Adelante: %d/255\n", value);
    }
    else if (op == "r")
    {
      // Reversa
      value = constrain(value, 0, 255);
      setMotorSpeed(-value);
      Serial.printf("⬇️  Reversa: %d/255\n", value);
    }
    else if (op == "s")
    {
      // Set con signo (-255 a 255)
      value = constrain(value, -255, 255);
      setMotorSpeed(value);
      if (value > 0)
      {
        Serial.printf("⬆️  Adelante: %d/255\n", value);
      }
      else if (value < 0)
      {
        Serial.printf("⬇️  Reversa: %d/255\n", abs(value));
      }
      else
      {
        Serial.println("⏸️  Motor detenido");
      }
    }
    else if (op == "stop")
    {
      stopMotor();
      Serial.println("⏸️  Motor detenido");
    }
    else if (op == "status")
    {
      printStatus();
    }
    else
    {
      Serial.println("❌ Comando no reconocido");
    }
  }
}

// ===== FUNCIONES =====

void setMotorSpeed(int speed)
{
  currentSpeed = constrain(speed, -255, 255);

  if (speed > 0)
  {
    // Adelante: RPWM activo, LPWM en 0
    ledcWrite(RPWM_PIN, speed);
    ledcWrite(LPWM_PIN, 0);
  }
  else if (speed < 0)
  {
    // Reversa: LPWM activo, RPWM en 0
    ledcWrite(RPWM_PIN, 0);
    ledcWrite(LPWM_PIN, abs(speed));
  }
  else
  {
    // Detener: ambos en 0
    ledcWrite(RPWM_PIN, 0);
    ledcWrite(LPWM_PIN, 0);
  }
}

void stopMotor()
{
  setMotorSpeed(0);
  currentSpeed = 0;
}

void printStatus()
{
  Serial.println("\n┌─────────────────────────────┐");
  Serial.println("│      ESTADO DEL MOTOR       │");
  Serial.println("├─────────────────────────────┤");
  Serial.printf("│ Velocidad: %4d/255        │\n", abs(currentSpeed));
  Serial.printf("│ Dirección: %-16s│\n",
                (currentSpeed > 0) ? "Adelante ⬆️" : (currentSpeed < 0) ? "Reversa ⬇️"
                                                                       : "Detenido ⏸️");
  Serial.printf("│ RPWM (GPIO7):  %3d         │\n",
                (currentSpeed > 0) ? currentSpeed : 0);
  Serial.printf("│ LPWM (GPIO15): %3d         │\n",
                (currentSpeed < 0) ? abs(currentSpeed) : 0);
  Serial.println("└─────────────────────────────┘\n");
}
