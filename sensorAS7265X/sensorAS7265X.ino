/*
 * ESP32-S3 - AS7265X Spectral Triad (Versión Estable)
 * Con promediación automática y diagnóstico
 */

#include <Wire.h>
#include "SparkFun_AS7265X.h"

AS7265X sensor;

#define SDA_PIN 9
#define SCL_PIN 10

// Variables de configuración
const int NUM_SAMPLES = 5;  // Número de lecturas a promediar
float reference_white = 0;  // Calibración blanco

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║   ESP32-S3 - AS7265X (ESTABLE)         ║");
  Serial.println("╚════════════════════════════════════════╝\n");
  
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  
  Serial.println("🔍 Inicializando sensor...");
  
  if (sensor.begin(Wire) == false) {
    Serial.println("❌ ERROR: Sensor no detectado");
    while (1);
  }
  
  Serial.println("✅ Sensor detectado!");
  
  // Configuración optimizada para estabilidad
  sensor.setGain(AS7265X_GAIN_16X);
  sensor.setIntegrationCycles(99);  // Más largo = más estable (280ms)
  sensor.setMeasurementMode(AS7265X_MEASUREMENT_MODE_6CHAN_CONTINUOUS);
  
  // LED apagado inicialmente
  sensor.disableBulb(AS7265x_LED_WHITE);
  sensor.disableBulb(AS7265x_LED_IR);
  sensor.disableIndicator();
  
  Serial.println("\n⚙️  Configuración:");
  Serial.println("   Ganancia: 16X");
  Serial.println("   Integración: 280 ms (estable)");
  Serial.println("   Promediación: 5 lecturas");
  Serial.println();
  
  Serial.println("📊 Comandos:");
  Serial.println("   'n' = NDVI con promediación");
  Serial.println("   'd' = Diagnóstico (ver valores crudos)");
  Serial.println("   'r' = Espectro completo");
  Serial.println("   'c' = Calibrar con papel blanco");
  Serial.println("   'l' = Toggle LED");
  Serial.println("   't' = Test de estabilidad (10 lecturas)");
  Serial.println();
  Serial.println("⚠️  IMPORTANTE:");
  Serial.println("   1. Mantén la hoja a 5-7 cm del sensor");
  Serial.println("   2. Perpendicular (90°)");
  Serial.println("   3. No muevas durante la medición");
  Serial.println("   4. Evita sombras con tu mano");
  Serial.println();
  Serial.println("🚀 Escribe 'c' para calibrar primero\n");
}

void loop() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    Serial.flush();
    
    switch (cmd) {
      case 'n':
      case 'N':
        calculateNDVI_Averaged();
        break;
        
      case 'd':
      case 'D':
        diagnosticReading();
        break;
        
      case 'r':
      case 'R':
        readFullSpectrum();
        break;
        
      case 'c':
      case 'C':
        calibrate();
        break;
        
      case 'l':
      case 'L':
        toggleLED();
        break;
        
      case 't':
      case 'T':
        stabilityTest();
        break;
        
      default:
        Serial.println("❓ Comando no reconocido");
    }
  }
}

// ===== NDVI CON PROMEDIACIÓN =====
void calculateNDVI_Averaged() {
  Serial.println("\n═══════════════════════════════════════");
  Serial.println("🌱 NDVI CON PROMEDIACIÓN (5 LECTURAS)");
  Serial.println("═══════════════════════════════════════");
  Serial.println("\n📋 PROTOCOLO:");
  Serial.println("   1. Coloca la hoja a 5-7 cm del sensor");
  Serial.println("   2. Perpendicular (ángulo 90°)");
  Serial.println("   3. NO muevas hasta que termine");
  Serial.println("\n⏳ Presiona Enter para comenzar...");
  
  while (!Serial.available());
  Serial.read();
  
  Serial.println("\n⏳ Tomando 5 lecturas...");
  
  float red_sum = 0, red_edge_sum = 0, nir_sum = 0;
  float red_values[NUM_SAMPLES];
  float nir_values[NUM_SAMPLES];
  
  for (int i = 0; i < NUM_SAMPLES; i++) {
    Serial.printf("   Lectura %d/%d... ", i+1, NUM_SAMPLES);
    
    sensor.takeMeasurementsWithBulb();
    delay(100);  // Pequeña pausa entre lecturas
    
    float red = sensor.getCalibratedJ();      // 645 nm
    float red_edge = sensor.getCalibratedL(); // 705 nm
    float nir = sensor.getCalibratedR();      // 860 nm
    
    red_sum += red;
    red_edge_sum += red_edge;
    nir_sum += nir;
    
    red_values[i] = red;
    nir_values[i] = nir;
    
    Serial.println("OK");
  }
  
  // Promedios
  float red_avg = red_sum / NUM_SAMPLES;
  float red_edge_avg = red_edge_sum / NUM_SAMPLES;
  float nir_avg = nir_sum / NUM_SAMPLES;
  
  // Calcular desviación estándar (estabilidad)
  float red_std = calculateStdDev(red_values, NUM_SAMPLES, red_avg);
  float nir_std = calculateStdDev(nir_values, NUM_SAMPLES, nir_avg);
  
  // Calcular índices
  float ndvi = (nir_avg - red_avg) / (nir_avg + red_avg);
  float re_ndvi = (nir_avg - red_edge_avg) / (nir_avg + red_edge_avg);
  float chl_index = (nir_avg / red_edge_avg) - 1.0;
  
  Serial.println("\n┌─────────────────────────────────────────┐");
  Serial.println("│  VALORES PROMEDIADOS                    │");
  Serial.println("├─────────────────────────────────────────┤");
  Serial.printf("│  Rojo (645nm):     %8.2f ± %.2f   │\n", red_avg, red_std);
  Serial.printf("│  Red Edge (705nm): %8.2f ± %.2f   │\n", red_edge_avg, 0.0);
  Serial.printf("│  NIR (860nm):      %8.2f ± %.2f   │\n", nir_avg, nir_std);
  Serial.println("└─────────────────────────────────────────┘");
  
  // Chequeo de calidad
  Serial.println("\n📊 CALIDAD DE MEDICIÓN:");
  float stability = (red_std + nir_std) / 2.0;
  
  if (stability < 50) {
    Serial.println("   ✅ EXCELENTE (muy estable)");
  } else if (stability < 100) {
    Serial.println("   ✅ BUENA (estable)");
  } else if (stability < 200) {
    Serial.println("   ⚠️  REGULAR (movimiento detectado)");
  } else {
    Serial.println("   ❌ MALA (mucho ruido/movimiento)");
    Serial.println("   → Repite la medición con más cuidado");
  }
  
  Serial.println("\n┌─────────────────────────────────────────┐");
  Serial.println("│  ÍNDICES CALCULADOS                     │");
  Serial.println("├���────────────────────────────────────────┤");
  Serial.printf("│  NDVI:             %6.3f              │\n", ndvi);
  Serial.printf("│  Red Edge NDVI:    %6.3f              │\n", re_ndvi);
  Serial.printf("│  Chlorophyll Idx:  %6.3f              │\n", chl_index);
  Serial.println("└─────────────────────────────────────────┘");
  
  // Interpretación mejorada
  Serial.println("\n📋 CLASIFICACIÓN:");
  Serial.print("   ");
  
  if (ndvi > 0.6 && chl_index > 0.5) {
    Serial.println("🟢 VEGETACIÓN SALUDABLE (Alta confianza)");
    Serial.println("   → Clorofila activa detectada");
    Serial.println("   → Fotosíntesis en curso");
  } else if (ndvi > 0.4 && chl_index > 0.3) {
    Serial.println("🟡 VEGETACIÓN MODERADA");
    Serial.println("   → Planta viva pero posible estrés");
  } else if (ndvi > 0.2 && chl_index > 0.1) {
    Serial.println("🟠 MATERIA ORGÁNICA");
    Serial.println("   → Hoja marchita o materia en descomposición");
  } else if (ndvi > 0.0) {
    Serial.println("🔴 SUELO/MINERAL CON TRAZAS ORGÁNICAS");
  } else {
    Serial.println("⚫ MATERIAL INORGÁNICO");
    Serial.println("   → Plástico, papel, mineral");
  }
  
  // Advertencias
  if (nir_avg < 100 || red_avg < 50) {
    Serial.println("\n⚠️  ADVERTENCIA: Valores muy bajos");
    Serial.println("   → Intenta encender el LED ('l')");
    Serial.println("   → O acerca más la muestra");
  }
  
  if (nir_avg > 60000 || red_avg > 60000) {
    Serial.println("\n⚠️  ADVERTENCIA: Posible saturación");
    Serial.println("   → Reduce la ganancia");
    Serial.println("   → O aleja la muestra");
  }
  
  Serial.println();
}

// ===== DIAGNÓSTICO (VER VALORES CRUDOS) =====
void diagnosticReading() {
  Serial.println("\n═══════════════════════════════════════");
  Serial.println("🔬 DIAGNÓSTICO DE VALORES CRUDOS");
  Serial.println("═════════════════════════════════════��═\n");
  
  sensor.takeMeasurementsWithBulb();
  
  float red = sensor.getCalibratedJ();
  float red_edge = sensor.getCalibratedL();
  float nir = sensor.getCalibratedR();
  float blue = sensor.getCalibratedC();
  float green = sensor.getCalibratedF();
  
  Serial.println("Valores espectrales:");
  Serial.printf("  Azul (460nm):   %8.2f\n", blue);
  Serial.printf("  Verde (535nm):  %8.2f\n", green);
  Serial.printf("  Rojo (645nm):   %8.2f ⭐\n", red);
  Serial.printf("  Red Edge (705): %8.2f ⭐\n", red_edge);
  Serial.printf("  NIR (860nm):    %8.2f ⭐\n", nir);
  
  Serial.println("\nRatios:");
  Serial.printf("  NIR/Rojo:       %.3f\n", nir/red);
  Serial.printf("  Verde/Rojo:     %.3f\n", green/red);
  
  Serial.println("\nDiagnóstico:");
  
  if (nir < 100 && red < 100) {
    Serial.println("  ❌ Valores MUY BAJOS");
    Serial.println("     → Sensor tapado o sin luz");
    Serial.println("     → Enciende LED con 'l'");
  } else if (nir > 60000 || red > 60000) {
    Serial.println("  ❌ SATURACIÓN detectada");
    Serial.println("     → Reduce ganancia o aleja muestra");
  } else if (nir > red * 2) {
    Serial.println("  ✅ Perfil compatible con VEGETACIÓN");
  } else if (nir < red * 1.5) {
    Serial.println("  ✅ Perfil compatible con MINERAL/INORGÁNICO");
  } else {
    Serial.println("  ⚠️  Perfil ambiguo (zona gris)");
  }
  
  Serial.println();
}

// ===== TEST DE ESTABILIDAD =====
void stabilityTest() {
  Serial.println("\n═══════════════════════════════════════");
  Serial.println("📊 TEST DE ESTABILIDAD (10 LECTURAS)");
  Serial.println("═══════════════════════════════════════");
  Serial.println("\n⚠️  Coloca muestra y NO MUEVAS");
  Serial.println("⏳ Presiona Enter...");
  
  while (!Serial.available());
  Serial.read();
  
  Serial.println("\nLectura   |  Rojo  |  NIR   |  NDVI");
  Serial.println("----------|--------|--------|--------");
  
  float ndvi_values[10];
  
  for (int i = 0; i < 10; i++) {
    sensor.takeMeasurementsWithBulb();
    delay(100);
    
    float red = sensor.getCalibratedJ();
    float nir = sensor.getCalibratedR();
    float ndvi = (nir - red) / (nir + red);
    
    ndvi_values[i] = ndvi;
    
    Serial.printf("    %2d    | %6.1f | %6.1f | %6.3f\n", i+1, red, nir, ndvi);
  }
  
  // Calcular variación
  float ndvi_avg = 0;
  for (int i = 0; i < 10; i++) ndvi_avg += ndvi_values[i];
  ndvi_avg /= 10;
  
  float variance = 0;
  for (int i = 0; i < 10; i++) {
    variance += pow(ndvi_values[i] - ndvi_avg, 2);
  }
  float std_dev = sqrt(variance / 10);
  
  Serial.println("\nResultado:");
  Serial.printf("  NDVI promedio: %.3f\n", ndvi_avg);
  Serial.printf("  Desviación:    %.4f\n", std_dev);
  
  if (std_dev < 0.02) {
    Serial.println("  ✅ MUY ESTABLE (excelente)");
  } else if (std_dev < 0.05) {
    Serial.println("  ✅ ESTABLE (bueno)");
  } else {
    Serial.println("  ⚠️  INESTABLE (revisar setup)");
  }
  
  Serial.println();
}

// ===== CALIBRACIÓN =====
void calibrate() {
  Serial.println("\n══════════════════════════════��════════");
  Serial.println("🎯 CALIBRACIÓN");
  Serial.println("═══════════════════════════════════════");
  Serial.println("\n📝 Coloca papel BLANCO a 5-7 cm");
  Serial.println("⏳ Presiona Enter...");
  
  while (!Serial.available());
  Serial.read();
  
  Serial.println("\n⏳ Calibrando...");
  
  float sum = 0;
  for (int i = 0; i < 3; i++) {
    sensor.takeMeasurementsWithBulb();
    sum += (sensor.getCalibratedC() + sensor.getCalibratedJ() + sensor.getCalibratedR()) / 3.0;
    delay(100);
  }
  
  reference_white = sum / 3.0;
  
  Serial.printf("✅ Calibración OK: %.2f\n", reference_white);
  Serial.println("   (Referencia guardada para futuras mediciones)\n");
}

// ===== TOGGLE LED =====
void toggleLED() {
  static bool led_on = false;
  
  if (led_on) {
    sensor.disableBulb(AS7265x_LED_WHITE);
    Serial.println("💡 LED: APAGADO");
  } else {
    sensor.enableBulb(AS7265x_LED_WHITE);
    sensor.setBulbCurrent(AS7265X_LED_CURRENT_LIMIT_25MA, AS7265x_LED_WHITE);
    Serial.println("💡 LED: ENCENDIDO (25 mA)");
  }
  
  led_on = !led_on;
}

// ===== ESPECTRO COMPLETO =====
void readFullSpectrum() {
  Serial.println("\n📊 Espectro completo (1 lectura)");
  sensor.takeMeasurementsWithBulb();
  
  Serial.println("\nCanales principales:");
  Serial.printf("  410nm: %7.2f  |  560nm: %7.2f  |  705nm: %7.2f\n", 
                sensor.getCalibratedA(), sensor.getCalibratedG(), sensor.getCalibratedL());
  Serial.printf("  460nm: %7.2f  |  610nm: %7.2f  |  860nm: %7.2f\n", 
                sensor.getCalibratedC(), sensor.getCalibratedI(), sensor.getCalibratedR());
  Serial.printf("  535nm: %7.2f  |  645nm: %7.2f  |  940nm: %7.2f\n\n", 
                sensor.getCalibratedF(), sensor.getCalibratedJ(), sensor.getCalibratedT());
}

// ===== CALCULAR DESVIACIÓN ESTÁNDAR =====
float calculateStdDev(float values[], int n, float mean) {
  float variance = 0;
  for (int i = 0; i < n; i++) {
    variance += pow(values[i] - mean, 2);
  }
  return sqrt(variance / n);
}