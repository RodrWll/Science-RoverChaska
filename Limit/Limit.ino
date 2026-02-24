#include <Arduino.h>

// ═══════════════════════════════════════════════════════════════
//  PINES Y CONFIGURACIÓN
// ═══════════════════════════════════════════════════════════════

#define DRILL_LIMIT_PIN 15    // Limit switch taladro
#define PLATFORM_LIMIT_PIN 16 // Limit switch plataforma
#define DEBOUNCE_DELAY_MS 50   // Tiempo mínimo entre detecciones válidas

// ═══════════════════════════════════════════════════════════════
//  VARIABLES GLOBALES PARA ISR
// ═══════════════════════════════════════════════════════════════

// Estado anterior de los pines (para detectar flancos)
volatile bool lastDrillLimitState = false;
volatile bool lastPlatformLimitState = false;

// Timestamp del último evento válido (para debounce)
volatile unsigned long lastDrillLimitTime = 0;
volatile unsigned long lastPlatformLimitTime = 0;

// Flags de eventos detectados
volatile bool drillLimitTriggered = false;
volatile bool platformLimitTriggered = false;

// Contadores (opcional, para debug)
volatile uint32_t drillLimitCount = 0;
volatile uint32_t platformLimitCount = 0;

// ═══════════════════════════════════════════════════════════════
//  ISR - INTERRUPCIONES
// ═══════════════════════════════════════════════════════════════

void IRAM_ATTR isr_drillLimit()
{
    bool currentState = digitalRead(DRILL_LIMIT_PIN);
    unsigned long now = millis();
    
    // Solo procesar flanco LOW → HIGH con debounce
    if (currentState && !lastDrillLimitState && 
        (now - lastDrillLimitTime >= DEBOUNCE_DELAY_MS))
    {
        lastDrillLimitTime = now;
        drillLimitTriggered = true;
        drillLimitCount++;
    }
    
    lastDrillLimitState = currentState;
}

void IRAM_ATTR isr_platformLimit()
{
    bool currentState = digitalRead(PLATFORM_LIMIT_PIN);
    unsigned long now = millis();
    
    // Solo procesar flanco LOW → HIGH con debounce
    if (currentState && !lastPlatformLimitState && 
        (now - lastPlatformLimitTime >= DEBOUNCE_DELAY_MS))
    {
        lastPlatformLimitTime = now;
        platformLimitTriggered = true;
        platformLimitCount++;
    }
    
    lastPlatformLimitState = currentState;
}

// ═══════════════════════════════════════════════════════════════
//  FUNCIONES DE CONFIGURACIÓN
// ═══════════════════════════════════════════════════════════════

void limitSwitches_init()
{
    // Configurar pines como entrada con PULLDOWN
    // (switch conecta a 3.3V cuando se activa)
    pinMode(DRILL_LIMIT_PIN, INPUT_PULLDOWN);
    pinMode(PLATFORM_LIMIT_PIN, INPUT_PULLDOWN);
    
    // Leer estado inicial
    lastDrillLimitState = digitalRead(DRILL_LIMIT_PIN);
    lastPlatformLimitState = digitalRead(PLATFORM_LIMIT_PIN);
    
    // Adjuntar interrupciones en modo CHANGE
    attachInterrupt(digitalPinToInterrupt(DRILL_LIMIT_PIN), 
                    isr_drillLimit, RISING);
    attachInterrupt(digitalPinToInterrupt(PLATFORM_LIMIT_PIN), 
                    isr_platformLimit, RISING);
    
    Serial.println("[LIMIT] Interrupciones configuradas");
    Serial.printf("[LIMIT] Estado inicial: DRILL=%d, PLATFORM=%d\n", 
                  lastDrillLimitState, lastPlatformLimitState);
}

// ═══════════════════════════════════════════════════════════════
//  FUNCIONES DE PROCESAMIENTO (llamar desde loop)
// ═══════════════════════════════════════════════════════════════

void limitSwitches_process()
{
    // Procesar evento del limit switch del taladro
    if (drillLimitTriggered)
    {
        drillLimitTriggered = false; // Limpiar flag
        
        Serial.println("╔════════════════════════════════════════╗");
        Serial.println("║  🔴 DRILL LIMIT SWITCH ACTIVADO       ║");
        Serial.println("╚════════════════════════════════════════╝");
        Serial.printf("[DRILL] Evento #%u a T=%lu ms\n", 
                      drillLimitCount, millis());
        
        // AQUÍ: Agregar lógica de parada/control
        // Ejemplo: drillStepper->forceStopAndNewPosition(0);
    }
    
    // Procesar evento del limit switch de la plataforma
    if (platformLimitTriggered)
    {
        platformLimitTriggered = false; // Limpiar flag
        
        Serial.println("╔════════════════════════════════════════╗");
        Serial.println("║  🔵 PLATFORM LIMIT SWITCH ACTIVADO    ║");
        Serial.println("╚════════════════════════════════════════╝");
        Serial.printf("[PLATFORM] Evento #%u a T=%lu ms\n", 
                      platformLimitCount, millis());
        
        // AQUÍ: Agregar lógica de parada/control
        // Ejemplo: platformStepper->forceStopAndNewPosition(0);
    }
}

// Función para leer estado actual (sin esperar interrupciones)
void limitSwitches_readDirect()
{
    bool drillState = digitalRead(DRILL_LIMIT_PIN);
    bool platformState = digitalRead(PLATFORM_LIMIT_PIN);
    
    Serial.println("─────────────────────────────────");
    Serial.printf("DRILL    : %s\n", drillState ? "PRESIONADO" : "LIBRE");
    Serial.printf("PLATFORM : %s\n", platformState ? "PRESIONADO" : "LIBRE");
    Serial.printf("Eventos  : DRILL=%u, PLATFORM=%u\n", 
                  drillLimitCount, platformLimitCount);
    Serial.println("─────────────────────────────────");
}

// ═══════════════════════════════════════════════════════════════
//  SETUP Y LOOP
// ═══════════════════════════════════════════════════════════════

void setup()
{
    Serial.begin(115200);
    delay(1000);
    
    Serial.println("\n\n╔══════════════════════════════════════════╗");
    Serial.println("║  TEST: LIMIT SWITCHES CON INTERRUPCIONES ║");
    Serial.println("╚══════════════════════════════════════════╝\n");
    
    limitSwitches_init();
    
    Serial.println("\n[READY] Sistema iniciado");
    Serial.println("[INFO] Presiona los switches para probar");
    Serial.println("[INFO] Escribe 's' + ENTER para ver estado\n");
}

void loop()
{
    // Procesar eventos de interrupciones
    limitSwitches_process();
    
    // Leer comandos del Serial Monitor
    if (Serial.available())
    {
        char cmd = Serial.read();
        
        if (cmd == 's' || cmd == 'S')
        {
            limitSwitches_readDirect();
        }
        else if (cmd == 'r' || cmd == 'R')
        {
            // Reset contadores
            drillLimitCount = 0;
            platformLimitCount = 0;
            Serial.println("[RESET] Contadores reiniciados");
        }
    }
    
    delay(10); // 100Hz approx
}
