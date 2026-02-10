/*
 * ESP32-S3 - Sensor NPK con MAX485
 * Baudrate confirmado: 9600 bps
 */

#include <Arduino.h>

// ===== PINES =====
#define RS485_TX 17
#define RS485_RX 18
#define RS485_DE_RE 8

// ===== COMANDOS MODBUS =====
const byte nitro_inquiry_frame[] = {0x01, 0x03, 0x00, 0x1E, 0x00, 0x01, 0xE4, 0x0C};
const byte phos_inquiry_frame[] = {0x01, 0x03, 0x00, 0x1F, 0x00, 0x01, 0xB5, 0xCC};
const byte pota_inquiry_frame[] = {0x01, 0x03, 0x00, 0x20, 0x00, 0x01, 0x85, 0xC0};

byte values[11];
HardwareSerial modbus(2);

// Estadísticas
uint16_t successfulReads = 0;
uint16_t failedReads = 0;

// ===== PROTOTIPOS =====
int16_t nitrogen(); // Cambio a int16_t para valores más grandes
int16_t phosphorous();
int16_t potassium();
void printSensorData(int16_t n, int16_t p, int16_t k);
void printStatistics();

void setup()
{
  Serial.begin(115200);
  delay(1000);

  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║   ESP32-S3 - SENSOR NPK (Modbus)      ║");
  Serial.println("║   Baudrate: 9600 bps ✓                ║");
  Serial.println("╚════════════════════════════════════════╝\n");

  // IMPORTANTE: Baudrate confirmado es 9600
  modbus.begin(9600, SERIAL_8N1, RS485_RX, RS485_TX);

  pinMode(RS485_DE_RE, OUTPUT);
  digitalWrite(RS485_DE_RE, LOW);

  Serial.println("✓ Sistema configurado");
  Serial.printf("  TX: GPIO%d → MAX485 DI\n", RS485_TX);
  Serial.printf("  RX: GPIO%d ← MAX485 RO\n", RS485_RX);
  Serial.printf("  Control: GPIO%d → MAX485 DE+RE\n", RS485_DE_RE);
  Serial.println("  Baudrate: 9600 bps ✓");
  Serial.println("\n⏳ Esperando sensor...\n");

  delay(2000);
}

void loop()
{
  Serial.println("═══════════════════════════════════════");
  Serial.println("📊 Leyendo valores NPK...");
  Serial.println("═══════════════════════════════════════");

  int16_t nitrogen_val = nitrogen();
  delay(250);

  int16_t phosphorus_val = phosphorous();
  delay(250);

  int16_t potassium_val = potassium();
  delay(250);

  printSensorData(nitrogen_val, phosphorus_val, potassium_val);
  printStatistics();

  Serial.println("\n⏳ Esperando 5 segundos...\n");
  delay(5000);
}

// ===== LEER NITRÓGENO =====
int16_t nitrogen()
{
  digitalWrite(RS485_DE_RE, HIGH);
  delay(10);

  if (modbus.write(nitro_inquiry_frame, sizeof(nitro_inquiry_frame)) == 8)
  {
    modbus.flush();
    digitalWrite(RS485_DE_RE, LOW);
    delay(10);

    unsigned long startTime = millis();
    while (modbus.available() < 7 && millis() - startTime < 1000)
    {
      delay(10);
    }

    if (modbus.available() >= 7)
    {
      for (byte i = 0; i < 7; i++)
      {
        values[i] = modbus.read();
      }

      Serial.print("  N raw: ");
      for (byte i = 0; i < 7; i++)
      {
        if (values[i] < 0x10)
          Serial.print("0");
        Serial.print(values[i], HEX);
        Serial.print(" ");
      }
      Serial.println();

      // Valor como 16-bit (por si acaso)
      int16_t value16 = (values[3] << 8) | values[4];

      successfulReads++;
      return value16; // Retorna valor de 16 bits
    }
    else
    {
      Serial.println("  ❌ N: Sin respuesta");
      failedReads++;
      return -1; // Error
    }
  }

  Serial.println("  ❌ N: Error al enviar");
  failedReads++;
  return -1;
}

// ===== LEER FÓSFORO =====
int16_t phosphorous()
{
  digitalWrite(RS485_DE_RE, HIGH);
  delay(10);

  if (modbus.write(phos_inquiry_frame, sizeof(phos_inquiry_frame)) == 8)
  {
    modbus.flush();
    digitalWrite(RS485_DE_RE, LOW);
    delay(10);

    unsigned long startTime = millis();
    while (modbus.available() < 7 && millis() - startTime < 1000)
    {
      delay(10);
    }

    if (modbus.available() >= 7)
    {
      for (byte i = 0; i < 7; i++)
      {
        values[i] = modbus.read();
      }

      Serial.print("  P raw: ");
      for (byte i = 0; i < 7; i++)
      {
        if (values[i] < 0x10)
          Serial.print("0");
        Serial.print(values[i], HEX);
        Serial.print(" ");
      }
      Serial.println();

      int16_t value16 = (values[3] << 8) | values[4];
      successfulReads++;
      return value16;
    }
    else
    {
      Serial.println("  ❌ P: Sin respuesta");
      failedReads++;
      return -1;
    }
  }

  Serial.println("  ❌ P: Error al enviar");
  failedReads++;
  return -1;
}

// ===== LEER POTASIO =====
int16_t potassium()
{
  digitalWrite(RS485_DE_RE, HIGH);
  delay(10);

  if (modbus.write(pota_inquiry_frame, sizeof(pota_inquiry_frame)) == 8)
  {
    modbus.flush();
    digitalWrite(RS485_DE_RE, LOW);
    delay(10);

    unsigned long startTime = millis();
    while (modbus.available() < 7 && millis() - startTime < 1000)
    {
      delay(10);
    }

    if (modbus.available() >= 7)
    {
      for (byte i = 0; i < 7; i++)
      {
        values[i] = modbus.read();
      }

      Serial.print("  K raw: ");
      for (byte i = 0; i < 7; i++)
      {
        if (values[i] < 0x10)
          Serial.print("0");
        Serial.print(values[i], HEX);
        Serial.print(" ");
      }
      Serial.println();

      int16_t value16 = (values[3] << 8) | values[4];
      successfulReads++;
      return value16;
    }
    else
    {
      Serial.println("  ❌ K: Sin respuesta");
      failedReads++;
      return -1;
    }
  }

  Serial.println("  ❌ K: Error al enviar");
  failedReads++;
  return -1;
}

// ===== MOSTRAR DATOS =====
void printSensorData(int16_t n, int16_t p, int16_t k)
{
  Serial.println("\n┌─────────────────────────────────────┐");
  Serial.println("│       VALORES DEL SUELO (NPK)       │");
  Serial.println("├─────────────────────────────────────┤");

  if (n >= 0)
  {
    Serial.printf("│ 🌱 Nitrógeno (N):   %5d mg/kg    │\n", n);
    if (n == 0)
      Serial.println("│    ⚠️ Puede estar en aire/sin tierra│");
  }
  else
  {
    Serial.println("│ 🌱 Nitrógeno (N):     ERROR         │");
  }

  if (p >= 0)
  {
    Serial.printf("│ 🌿 Fósforo (P):     %5d mg/kg    │\n", p);
    if (p == 0)
      Serial.println("│    ⚠️ Puede estar en aire/sin tierra│");
  }
  else
  {
    Serial.println("│ 🌿 Fósforo (P):       ERROR         │");
  }

  if (k >= 0)
  {
    Serial.printf("│ 🍃 Potasio (K):     %5d mg/kg    │\n", k);
    if (k == 0)
      Serial.println("│    ⚠️ Puede estar en aire/sin tierra│");
  }
  else
  {
    Serial.println("│ 🍃 Potasio (K):       ERROR         │");
  }

  Serial.println("└─────────────────────────────────────┘");
}

// ===== ESTADÍSTICAS =====
void printStatistics()
{
  float successRate = 0;
  if (successfulReads + failedReads > 0)
  {
    successRate = (successfulReads * 100.0) / (successfulReads + failedReads);
  }

  Serial.println("\n📈 Estadísticas de comunicación:");
  Serial.printf("   Lecturas exitosas: %d\n", successfulReads);
  Serial.printf("   Lecturas fallidas: %d\n", failedReads);
  Serial.printf("   Tasa de éxito: %.1f%%\n", successRate);
}