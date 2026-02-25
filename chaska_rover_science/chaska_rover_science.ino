#include <Arduino.h>
#include <Wire.h>
#include <FastAccelStepper.h>
#include "SparkFun_AS7265X.h"

// ═══════════════════════════════════════════════════════════════
//  SECCIÓN 1: DEFINICIONES, PINES Y CONSTANTES
// ═══════════════════════════════════════════════════════════════

// ===== PINES - STEPPERS =====
#define DRILL_STEP_PIN 5    // Motor 1 STEP
#define DRILL_DIR_PIN 4     // Motor 1 DIR
#define PLATFORM_STEP_PIN 7 // Motor 2 STEP
#define PLATFORM_DIR_PIN 6  // Motor 2 DIR

// ===== PINES - MOTOR DC (BTS7960) =====
#define DRILL_DC_RPWM_PIN 11 // Forward (perforar)
#define DRILL_DC_LPWM_PIN 12 // Reverse (extraer)

// ===== PINES - LIMIT SWITCHES =====
#define DRILL_LIMIT_PIN 15    // Limit switch Motor 1 (DRILL)
#define PLATFORM_LIMIT_PIN 16 // Limit switch Motor 2 (PLATFORM)

// ===== PINES - RS485 (Sensor NPK) =====
#define RS485_TX_PIN 17   // UART2 TX → DI módulo RS485
#define RS485_RX_PIN 18   // UART2 RX ← RO módulo RS485 
#define RS485_DE_RE_PIN 8 // Control flujo DE+RE

// ===== PINES - I2C (AS7265X) =====
#define I2C_SDA_PIN 9
#define I2C_SCL_PIN 10

// ===== CONFIGURACIÓN MECÁNICA - STEPPERS =====
#define STEPS_PER_REV 200                         // Pasos por revolución (full-step)
#define MM_PER_REV 8.0f                           // mm por revolución (tornillo sin fin)
#define STEPS_PER_MM (STEPS_PER_REV / MM_PER_REV) // 25 steps/mm

// ===== LÍMITES Y VELOCIDADES - STEPPERS =====
#define MAX_TRAVEL_DEPTH_MM 160.0f      // Límite máximo DEPTH (16 cm)
#define MAX_TRAVEL_PLATFORM_MM 260.0f   // Límite máximo PLATFORM (26 cm)
#define DEFAULT_SPEED_MM 40.0f // Velocidad por defecto (mm/s)
#define MAX_SPEED_MM 100.0f    // Velocidad máxima (mm/s)
#define MIN_SPEED_MM 1.0f      // Velocidad mínima (mm/s)
#define DEFAULT_ACCEL_MM 200.0f // Aceleración por defecto (mm/s²)
#define HOMING_SPEED_MM 22.5f   // Velocidad de homing (mm/s)
#define HOMING_BACKOFF_MM 20.0f // Retroceso después de tocar limit switch
#define HOMING_RELEASE_MM 7.5f  // Retroceso final para liberar el switch

// ───── VARIABLES GLOBALES (agregar al inicio) ─────
volatile bool lastDepthLimitState = false;
volatile bool lastPlatformLimitState = false;
volatile unsigned long lastDepthLimitTime = 0;
volatile unsigned long lastPlatformLimitTime = 0;
#define DEBOUNCE_DELAY_MS 200  // 200ms entre eventos válidos

// ===== CONFIGURACIÓN PWM - MOTOR DC =====
#define DC_PWM_FREQ 5000    // Frecuencia PWM (Hz)
#define DC_PWM_RESOLUTION 8 // Resolución (8 bits = 0-255)

// ===== CONFIGURACIÓN UART =====
#define SERIAL_BAUD 115200 // USB/UART0
#define NPK_BAUD 9600      // UART2 para sensor NPK

// ===== CONFIGURACIÓN SENSOR AS7265X =====
#define SPECTRO_NUM_SAMPLES 5 // Lecturas para promediación
#define SPECTRO_I2C_CLOCK 400000

// ===== CONFIGURACIÓN SENSOR NPK - MODBUS =====
#define NPK_RESPONSE_TIMEOUT_MS 1000 // Timeout respuesta Modbus
#define NPK_RESPONSE_LENGTH 7        // Bytes esperados en respuesta

// ===== COMANDOS MODBUS NPK =====
const byte NPK_CMD_NITROGEN[] = {0x01, 0x03, 0x00, 0x1E, 0x00, 0x01, 0xE4, 0x0C};
const byte NPK_CMD_PHOSPHORUS[] = {0x01, 0x03, 0x00, 0x1F, 0x00, 0x01, 0xB5, 0xCC};
const byte NPK_CMD_POTASSIUM[] = {0x01, 0x03, 0x00, 0x20, 0x00, 0x01, 0x85, 0xC0};
// ═══════════════════════════════════════════════════════════════
//  SECCIÓN 2: ESTADO GLOBAL Y VARIABLES
// ═══════════════════════════════════════════════════════════════

// ----- Enumeraciones -----
enum MotorDir
{
    DIR_STOPPED = 0,
    DIR_FORWARD = 1, // Perforar / Bajar
    DIR_REVERSE = -1 // Extraer / Subir
};

enum StepperState
{
    STEPPER_IDLE,
    STEPPER_MOVING_ABS,
    STEPPER_MOVING_REL,
    STEPPER_JOGGING,
    STEPPER_HOMING_SEEK,    // Buscando limit switch
    STEPPER_HOMING_BACKOFF, // Retrocediendo del limit switch
    STEPPER_HOMING_FINE     // Aproximación fina al limit switch
};

// ----- Estado del sistema -----
struct SystemState
{
    // --- Motor DC (Taladro) ---
    bool drillDcOn;
    int drillDcPercent; // 0-100
    MotorDir drillDcDir;

    // --- Stepper DRILL (profundidad) ---
    bool depthHomed;
    StepperState depthState;
    float depthSpeed;  // mm/s
    float depthAccel;  // mm/s²
    float depthTarget; // mm (destino actual)
    bool depthWasBusy; // Para detectar fin de movimiento

    // --- Stepper PLATFORM ---
    bool platformHomed;
    StepperState platformState;
    float platformSpeed;  // mm/s
    float platformAccel;  // mm/s²
    float platformTarget; // mm
    bool platformWasBusy;

    // --- Limit Switches ---
    volatile bool depthLimitHit;
    volatile bool platformLimitHit;
    volatile bool depthLimitNeedsStop;    // ISR pide stop; se ejecuta en loop()
    volatile bool platformLimitNeedsStop; // ISR pide stop; se ejecuta en loop()
    bool depthLimitNotified;
    bool platformLimitNotified;

    // --- Sensores (última lectura) ---
    int16_t lastN, lastP, lastK;
    bool npkValid;

    float lastNDVI, lastRE_NDVI, lastCHL;
    bool spectroValid;

    // --- Sistema ---
    bool emergencyStop;
};

// ----- Estructura para datos crudos del espectrómetro (18 canales) -----
struct SpectroRawData
{
    float ch410, ch435, ch460, ch485, ch510, ch535; // VIS (AS72651)
    float ch560, ch585, ch610, ch645, ch680, ch705; // VIS-NIR (AS72652)
    float ch730, ch760, ch810, ch860, ch900, ch940; // NIR (AS72653)
};

SystemState state;

// ----- Objetos de hardware -----
HardwareSerial modbusSerial(2); // UART2 para NPK
FastAccelStepperEngine stepperEngine = FastAccelStepperEngine();
FastAccelStepper *drillStepper = NULL;
FastAccelStepper *platformStepper = NULL;
AS7265X spectroSensor;

// ----- Buffer de recepción UART -----
#define CMD_BUFFER_SIZE 128
char cmdBuffer[CMD_BUFFER_SIZE];
int cmdBufferIdx = 0;

// ----- Conversiones mm ↔ steps -----
long mmToSteps(float mm)
{
    return (long)(mm * STEPS_PER_MM);
}

float stepsToMm(long steps)
{
    return (float)steps / STEPS_PER_MM;
}

// ----- Mapeo porcentaje a PWM -----
int percentToPWM(int percent)
{
    percent = constrain(percent, 0, 100);
    return map(percent, 0, 100, 0, 255);
}
// ═══════════════════════════════════════════════════════════════
//  SECCIÓN 3: PROTOCOLO DE RESPUESTA UART
// ═══════════════════════════════════════════════════════════════

// Todas las respuestas terminan en \r\n
// Formato: RSP:<MODULO>:<ACCION>:OK[:datos]
// Errores: RSP:<MODULO>:<ACCION>:ERROR:<descripcion>
// Eventos: EVT:<MODULO>:<EVENTO>[:datos]

// ----- Enviar respuesta genérica -----
void sendResponse(const char *module, const char *action, const char *status)
{
    Serial.printf("RSP:%s:%s:%s\r\n", module, action, status);
}

// ----- Enviar respuesta con datos string -----
void sendResponseData(const char *module, const char *action, const char *status, const char *data)
{
    Serial.printf("RSP:%s:%s:%s:%s\r\n", module, action, status, data);
}

// ----- Enviar respuesta con dato float -----
void sendResponseFloat(const char *module, const char *action, const char *status, const char *key, float value)
{
    Serial.printf("RSP:%s:%s:%s:%s=%.2f\r\n", module, action, status, key, value);
}

// ----- Enviar respuesta con dato int -----
void sendResponseInt(const char *module, const char *action, const char *status, const char *key, int value)
{
    Serial.printf("RSP:%s:%s:%s:%s=%d\r\n", module, action, status, key, value);
}

// ----- Enviar evento asíncrono -----
void sendEvent(const char *module, const char *event)
{
    Serial.printf("EVT:%s:%s\r\n", module, event);
}

// ----- Enviar evento con datos -----
void sendEventData(const char *module, const char *event, const char *data)
{
    Serial.printf("EVT:%s:%s:%s\r\n", module, event, data);
}

// ----- Enviar error genérico -----
void sendError(const char *module, const char *action, const char *reason)
{
    Serial.printf("RSP:%s:%s:ERROR:%s\r\n", module, action, reason);
}

// ----- Enviar error global (sin módulo) -----
void sendGlobalError(const char *reason)
{
    Serial.printf("RSP:ERROR:%s\r\n", reason);
}

// ----- Inicializar estado del sistema -----
void initSystemState()
{
    // Motor DC
    state.drillDcOn = false;
    state.drillDcPercent = 0;
    state.drillDcDir = DIR_STOPPED;

    // Stepper DRILL
    state.depthHomed = false;
    state.depthState = STEPPER_IDLE;
    state.depthSpeed = DEFAULT_SPEED_MM;
    state.depthAccel = DEFAULT_ACCEL_MM;
    state.depthTarget = 0.0f;
    state.depthWasBusy = false;

    // Stepper PLATFORM
    state.platformHomed = false;
    state.platformState = STEPPER_IDLE;
    state.platformSpeed = DEFAULT_SPEED_MM;
    state.platformAccel = DEFAULT_ACCEL_MM;
    state.platformTarget = 0.0f;
    state.platformWasBusy = false;

    // Limit switches
    state.depthLimitHit = false;
    state.platformLimitHit = false;
    state.depthLimitNeedsStop = false;
    state.platformLimitNeedsStop = false;
    state.depthLimitNotified = false;
    state.platformLimitNotified = false;

    // Sensores
    state.lastN = state.lastP = state.lastK = 0;
    state.npkValid = false;
    state.lastNDVI = 0.0f;
    state.lastRE_NDVI = 0.0f;
    state.lastCHL = 0.0f;
    state.spectroValid = false;

    // Sistema
    state.emergencyStop = false;
}
// ═══════════════════════════════════════════════════════════════
//  SECCIÓN 4: MOTOR DC - TALADRO (BTS7960)
// ═══════════════════════════════════════════════════════════════

void drillDc_init()
{
    ledcAttach(DRILL_DC_RPWM_PIN, DC_PWM_FREQ, DC_PWM_RESOLUTION);
    ledcAttach(DRILL_DC_LPWM_PIN, DC_PWM_FREQ, DC_PWM_RESOLUTION);
    drillDc_off();
}

void drillDc_on(int percent)
{
    percent = constrain(percent, 0, 100);
    int pwm = percentToPWM(percent);

    ledcWrite(DRILL_DC_RPWM_PIN, pwm);
    ledcWrite(DRILL_DC_LPWM_PIN, 0);

    state.drillDcOn = (percent > 0);
    state.drillDcPercent = percent;
    state.drillDcDir = DIR_FORWARD;
}

void drillDc_reverse(int percent)
{
    percent = constrain(percent, 0, 100);
    int pwm = percentToPWM(percent);

    ledcWrite(DRILL_DC_RPWM_PIN, 0);
    ledcWrite(DRILL_DC_LPWM_PIN, pwm);

    state.drillDcOn = (percent > 0);
    state.drillDcPercent = percent;
    state.drillDcDir = DIR_REVERSE;
}

void drillDc_off()
{
    ledcWrite(DRILL_DC_RPWM_PIN, 0);
    ledcWrite(DRILL_DC_LPWM_PIN, 0);

    state.drillDcOn = false;
    state.drillDcPercent = 0;
    state.drillDcDir = DIR_STOPPED;
}

void drillDc_setSpeed(int percent)
{
    percent = constrain(percent, 0, 100);

    if (state.drillDcDir == DIR_FORWARD)
    {
        drillDc_on(percent);
    }
    else if (state.drillDcDir == DIR_REVERSE)
    {
        drillDc_reverse(percent);
    }
    else
    {
        // Motor apagado, solo almacenar velocidad para próximo arranque
        state.drillDcPercent = percent;
    }
}

void drillDc_getStatus(char *buf, size_t bufSize)
{
    const char *dirStr;
    switch (state.drillDcDir)
    {
    case DIR_FORWARD:
        dirStr = "FWD";
        break;
    case DIR_REVERSE:
        dirStr = "REV";
        break;
    default:
        dirStr = "OFF";
        break;
    }

    snprintf(buf, bufSize, "STATE=%s,SPEED=%d,DIR=%s",
             state.drillDcOn ? "ON" : "OFF",
             state.drillDcPercent,
             dirStr);
}
// ═══════════════════════════════════════════════════════════════
//  SECCIÓN 5: STEPPER DRILL (PROFUNDIDAD)
// ═══════════════════════════════════════════════════════════════

void depth_init()
{
    drillStepper = stepperEngine.stepperConnectToPin(DRILL_STEP_PIN);

    if (drillStepper)
    {
        drillStepper->setDirectionPin(DRILL_DIR_PIN);
        drillStepper->setSpeedInHz(mmToSteps(DEFAULT_SPEED_MM));
        drillStepper->setAcceleration(mmToSteps(DEFAULT_ACCEL_MM));

        // drillStepper->setSpeedInHz(1000);
        // drillStepper->setAcceleration(5000);
        drillStepper->setCurrentPosition(0);
    }
}

// ----- Aplicar velocidad y aceleración actuales -----
void depth_applyDynamics()
{
    if (!drillStepper)
        return;
    drillStepper->setSpeedInHz(mmToSteps(state.depthSpeed));
    drillStepper->setAcceleration(mmToSteps(state.depthAccel));
}

// ----- Posición actual en mm -----
// Negamos porque positivo físico = subir; lógicamente 0=TOP, positivo=bajar
float depth_getPos()
{
    if (!drillStepper)
        return 0.0f;
    return -stepsToMm(drillStepper->getCurrentPosition());
}

// ----- Verificar si la posición destino está dentro de los límites -----
bool depth_checkLimits(float targetMm)
{
    return (targetMm >= 0.0f && targetMm <= MAX_TRAVEL_DEPTH_MM);
}

// ----- Movimiento absoluto -----
bool depth_moveAbs(float targetMm)
{
    if (!drillStepper)
        return false;

    if (!state.depthHomed)
    {
        sendError("DEPTH", "ABS", "NOT_HOMED");
        return false;
    }

    if (!depth_checkLimits(targetMm))
    {
        sendError("DEPTH", "ABS", "EXCEEDS_LIMIT");
        return false;
    }

    depth_applyDynamics();
    long targetSteps = mmToSteps(targetMm);
    drillStepper->moveTo(-targetSteps); // Negativo = bajar físicamente

    state.depthTarget = targetMm;
    state.depthState = STEPPER_MOVING_ABS;
    state.depthWasBusy = true;

    return true;
}

// ----- Movimiento relativo -----
bool depth_moveRel(float deltaMm)
{
    if (!drillStepper)
        return false;

    float currentPos = depth_getPos();
    float targetMm = currentPos + deltaMm;

    if (!depth_checkLimits(targetMm))
    {
        sendError("DEPTH", "REL", "EXCEEDS_LIMIT");
        return false;
    }

    depth_applyDynamics();
    long deltaSteps = mmToSteps(deltaMm);
    drillStepper->move(-deltaSteps); // Negativo = bajar físicamente

    state.depthTarget = targetMm;
    state.depthState = STEPPER_MOVING_REL;
    state.depthWasBusy = true;

    return true;
}

// ----- JOG continuo -----
bool depth_jogDown()
{
    if (!drillStepper)
        return false;

    // Limitar jog al máximo recorrido
    depth_applyDynamics();
    long limitSteps = mmToSteps(MAX_TRAVEL_DEPTH_MM);
    drillStepper->moveTo(-limitSteps); // Negativo = bajar físicamente

    state.depthState = STEPPER_JOGGING;
    state.depthWasBusy = true;
    return true;
}

bool depth_jogUp()
{
    if (!drillStepper)
        return false;

    depth_applyDynamics();
    drillStepper->moveTo(0);

    state.depthState = STEPPER_JOGGING;
    state.depthWasBusy = true;
    return true;
}

void depth_jogStop()
{
    if (!drillStepper)
        return;
    drillStepper->forceStop();
    state.depthState = STEPPER_IDLE;
    state.depthWasBusy = false;
}

// ----- Cambiar velocidad -----
void depth_setSpeed(float mmps)
{
    state.depthSpeed = constrain(mmps, MIN_SPEED_MM, MAX_SPEED_MM);
    depth_applyDynamics();
}

// ----- Cambiar aceleración -----
void depth_setAccel(float mmpss)
{
    state.depthAccel = constrain(mmpss, 1.0f, 500.0f);
    depth_applyDynamics();
}

// ----- Set cero actual -----
void depth_zero()
{
    if (!drillStepper)
        return;
    drillStepper->setCurrentPosition(0);
    state.depthTarget = 0.0f;
}

// ----- Detener inmediatamente -----
void depth_forceStop()
{ 
    if (!drillStepper)
        return;
    drillStepper->forceStop();
    state.depthState = STEPPER_IDLE;
    state.depthWasBusy = false;
}

// ----- Iniciar homing (dirección POSITIVA hasta limit switch) -----
void depth_startHoming()
{
    if (!drillStepper)
        return;

    // Velocidad lenta para homing
    drillStepper->setSpeedInHz(mmToSteps(HOMING_SPEED_MM));
    drillStepper->setAcceleration(mmToSteps(DEFAULT_ACCEL_MM));

    // Si el limit switch ya está presionado, retroceder primero
    if (digitalRead(DRILL_LIMIT_PIN) == HIGH)
    {
        state.depthState = STEPPER_HOMING_BACKOFF;
        long backoffSteps = mmToSteps(HOMING_BACKOFF_MM);
        drillStepper->move(-backoffSteps); // Retroceder (negativo)
        Serial.println("Depth homing: switch already pressed, backing off first");
    }
    else
    {
        state.depthState = STEPPER_HOMING_SEEK;
        // Mover en positivo hacia el limit switch (largo recorrido)
        long seekSteps = mmToSteps(MAX_TRAVEL_DEPTH_MM + 20.0f);
        drillStepper->move(seekSteps);
        Serial.println("Depth homing: seeking limit switch");
    }

    state.depthLimitHit = false;
    state.depthWasBusy = true;
}

// ----- Máquina de estados del homing (llamar desde loop) -----
void depth_updateHoming()
{
    if (!drillStepper)
        return;

    switch (state.depthState)
    {
    case STEPPER_HOMING_SEEK:
        // Buscando limit switch en dirección positiva
        if (state.depthLimitHit)
        {
            drillStepper->forceStop();
            delay(50);

            // Retroceder para despegar del switch
            state.depthState = STEPPER_HOMING_BACKOFF;
            state.depthLimitHit = false;
            long backoffSteps = mmToSteps(HOMING_BACKOFF_MM);
            drillStepper->move(-backoffSteps);
        }
        // Si terminó de moverse sin tocar limit → error
        else if (!drillStepper->isRunning() && state.depthWasBusy)
        {
            state.depthState = STEPPER_IDLE;
            state.depthWasBusy = false;
            state.depthHomed = false;
            sendEventData("DEPTH", "HOME", "ERROR:LIMIT_NOT_FOUND");
        }
        break;

    case STEPPER_HOMING_BACKOFF:
        // Retrocediendo del limit switch
        if (!drillStepper->isRunning())
        {
            delay(50);

            // Aproximación fina: avanzar lento hacia limit switch
            state.depthState = STEPPER_HOMING_FINE;
            state.depthLimitHit = false;
            drillStepper->setSpeedInHz(mmToSteps(HOMING_SPEED_MM / 1.15f));
            long fineSteps = mmToSteps(HOMING_BACKOFF_MM + 5.0f);
            drillStepper->move(fineSteps);
        }
        break;

    case STEPPER_HOMING_FINE:
        // Aproximación fina hasta limit switch
        if (state.depthLimitHit)
        {
            drillStepper->forceStop();
            delay(50);

            // Establecer punto de contacto como origen temporal
            drillStepper->setCurrentPosition(0);
            
            // Retroceder para liberar el switch (5mm)
            long releaseSteps = mmToSteps(HOMING_RELEASE_MM);
            drillStepper->setSpeedInHz(mmToSteps(HOMING_SPEED_MM));
            drillStepper->move(-releaseSteps);
            
            // Esperar a que termine el retroceso
            while (drillStepper->isRunning())
            {
                delay(10);
            }
            
            delay(50);
            
            // Ahora establecer la posición liberada como origen (0mm)
            // El origen lógico está 5mm ANTES del switch físico
            drillStepper->setCurrentPosition(0);
            
            state.depthHomed = true;
            state.depthState = STEPPER_IDLE;
            state.depthTarget = 0.0f;
            state.depthWasBusy = false;
            state.depthLimitHit = false;

            // Restaurar velocidad normal
            depth_applyDynamics();

            sendEventData("DEPTH", "HOME", "DONE");
        }
        // Si terminó sin tocar → error
        else if (!drillStepper->isRunning())
        {
            state.depthState = STEPPER_IDLE;
            state.depthWasBusy = false;
            state.depthHomed = false;
            sendEventData("DEPTH", "HOME", "ERROR:LIMIT_NOT_FOUND");
        }
        break;

    default:
        break;
    }
}

// ----- Verificar fin de movimiento (llamar desde loop) -----
void depth_checkMoveDone()
{
    if (!drillStepper)
        return;

    // Si estamos en homing, usar la máquina de estados dedicada
    if (state.depthState == STEPPER_HOMING_SEEK ||
        state.depthState == STEPPER_HOMING_BACKOFF ||
        state.depthState == STEPPER_HOMING_FINE)
    {
        depth_updateHoming();
        return;
    }

    // Detectar transición de "en movimiento" a "detenido"
    bool isRunning = drillStepper->isRunning();

    if (state.depthWasBusy && !isRunning)
    {
        state.depthWasBusy = false;

        if (state.depthState == STEPPER_MOVING_ABS ||
            state.depthState == STEPPER_MOVING_REL)
        {
            char buf[32];
            snprintf(buf, sizeof(buf), "POS=%.2f", depth_getPos());
            sendEventData("DEPTH", "DONE", buf);
        }

        state.depthState = STEPPER_IDLE;
    }
}
// ═══════════════════════════════════════════════════════════════
//  SECCIÓN 6: STEPPER PLATFORM + LIMIT SWITCHES
// ═══════════════════════════════════════════════════════════════

// ───────────────────────────────────────────────────────────────
//  6A: STEPPER PLATFORM
// ───────────────────────────────────────────────────────────────

void platform_init()
{
    platformStepper = stepperEngine.stepperConnectToPin(PLATFORM_STEP_PIN);

    if (platformStepper)
    {
        platformStepper->setDirectionPin(PLATFORM_DIR_PIN);
        platformStepper->setSpeedInHz(mmToSteps(DEFAULT_SPEED_MM));
        platformStepper->setAcceleration(mmToSteps(DEFAULT_ACCEL_MM));
        platformStepper->setCurrentPosition(0);
    }
}

void platform_applyDynamics()
{
    if (!platformStepper)
        return;
    platformStepper->setSpeedInHz(mmToSteps(state.platformSpeed));
    platformStepper->setAcceleration(mmToSteps(state.platformAccel));
}

float platform_getPos()
{
    if (!platformStepper)
        return 0.0f;
    return stepsToMm(platformStepper->getCurrentPosition());
}

bool platform_checkLimits(float targetMm)
{
    return (targetMm >= 0.0f && targetMm <= MAX_TRAVEL_PLATFORM_MM);
}

bool platform_moveAbs(float targetMm)
{
    if (!platformStepper)
        return false;

    if (!state.platformHomed)
    {
        sendError("PLATFORM", "ABS", "NOT_HOMED");
        return false;
    }

    if (!platform_checkLimits(targetMm))
    {
        sendError("PLATFORM", "ABS", "EXCEEDS_LIMIT");
        return false;
    }

    platform_applyDynamics();
    long targetSteps = mmToSteps(targetMm);
    platformStepper->moveTo(targetSteps);

    state.platformTarget = targetMm;
    state.platformState = STEPPER_MOVING_ABS;
    state.platformWasBusy = true;

    return true;
}

bool platform_moveRel(float deltaMm)
{
    if (!platformStepper)
        return false;

    float currentPos = platform_getPos();
    float targetMm = currentPos + deltaMm;

    if (!platform_checkLimits(targetMm))
    {
        sendError("PLATFORM", "REL", "EXCEEDS_LIMIT");
        return false;
    }

    platform_applyDynamics();
    long deltaSteps = mmToSteps(deltaMm);
    platformStepper->move(deltaSteps);

    state.platformTarget = targetMm;
    state.platformState = STEPPER_MOVING_REL;
    state.platformWasBusy = true;

    return true;
}

bool platform_jogDown()
{
    if (!platformStepper)
        return false;

    platform_applyDynamics();
    long limitSteps = mmToSteps(MAX_TRAVEL_PLATFORM_MM);
    platformStepper->moveTo(limitSteps);

    state.platformState = STEPPER_JOGGING;
    state.platformWasBusy = true;
    return true;
}

bool platform_jogUp()
{
    if (!platformStepper)
        return false;

    platform_applyDynamics();
    platformStepper->moveTo(0);

    state.platformState = STEPPER_JOGGING;
    state.platformWasBusy = true;
    return true;
}

void platform_jogStop()
{
    if (!platformStepper)
        return;
    platformStepper->forceStop();
    state.platformState = STEPPER_IDLE;
    state.platformWasBusy = false;
}

void platform_setSpeed(float mmps)
{
    state.platformSpeed = constrain(mmps, MIN_SPEED_MM, MAX_SPEED_MM);
    platform_applyDynamics();
}

void platform_setAccel(float mmpss)
{
    state.platformAccel = constrain(mmpss, 1.0f, 500.0f);
    platform_applyDynamics();
}

void platform_zero()
{
    if (!platformStepper)
        return;
    platformStepper->setCurrentPosition(0);
    state.platformTarget = 0.0f;
}

void platform_forceStop()
{
    if (!platformStepper)
        return;
    platformStepper->forceStop();
    state.platformState = STEPPER_IDLE;
    state.platformWasBusy = false;
}

// ----- Homing: dirección NEGATIVA hasta limit switch -----
void platform_startHoming()
{
    if (!platformStepper)
        return;

    platformStepper->setSpeedInHz(mmToSteps(HOMING_SPEED_MM));
    platformStepper->setAcceleration(mmToSteps(DEFAULT_ACCEL_MM));

    if (digitalRead(PLATFORM_LIMIT_PIN) == HIGH)
    {
        // Ya está sobre el switch, retroceder primero (positivo)
        state.platformState = STEPPER_HOMING_BACKOFF;
        long backoffSteps = mmToSteps(HOMING_BACKOFF_MM);
        platformStepper->move(backoffSteps); // Positivo = alejarse
    }
    else
    {
        state.platformState = STEPPER_HOMING_SEEK;
        // Mover en negativo hacia el limit switch
        long seekSteps = mmToSteps(MAX_TRAVEL_PLATFORM_MM + 20.0f);
        platformStepper->move(-seekSteps);
    }

    state.platformLimitHit = false;
    state.platformWasBusy = true;
}

void platform_updateHoming()
{
    if (!platformStepper)
        return;

    switch (state.platformState)
    {
    case STEPPER_HOMING_SEEK:
        if (state.platformLimitHit)
        {
            platformStepper->forceStop();
            delay(50);

            state.platformState = STEPPER_HOMING_BACKOFF;
            state.platformLimitHit = false;
            // Retroceder en positivo (alejarse del switch)
            long backoffSteps = mmToSteps(HOMING_BACKOFF_MM);
            platformStepper->move(backoffSteps);
        }
        else if (!platformStepper->isRunning() && state.platformWasBusy)
        {
            state.platformState = STEPPER_IDLE;
            state.platformWasBusy = false;
            state.platformHomed = false;
            sendEventData("PLATFORM", "HOME", "ERROR:LIMIT_NOT_FOUND");
        }
        break;

    case STEPPER_HOMING_BACKOFF:
        if (!platformStepper->isRunning())
        {
            delay(50);

            state.platformState = STEPPER_HOMING_FINE;
            state.platformLimitHit = false;
            platformStepper->setSpeedInHz(mmToSteps(HOMING_SPEED_MM / 1.1f));
            // Aproximación fina en negativo
            long fineSteps = mmToSteps(HOMING_BACKOFF_MM + 5.0f);
            platformStepper->move(-fineSteps);
        }
        break;

    case STEPPER_HOMING_FINE:
        if (state.platformLimitHit)
        {
            platformStepper->forceStop();
            delay(50);

            // Establecer punto de contacto como origen temporal
            platformStepper->setCurrentPosition(0);
            
            // Retroceder para liberar el switch (5mm en dirección positiva)
            long releaseSteps = mmToSteps(HOMING_RELEASE_MM);
            platformStepper->setSpeedInHz(mmToSteps(HOMING_SPEED_MM));
            platformStepper->move(releaseSteps);  // Positivo = alejarse del switch
            
            // Esperar a que termine el retroceso
            while (platformStepper->isRunning())
            {
                delay(10);
            }
            
            delay(50);
            
            // Ahora establecer la posición liberada como origen (0mm)
            // El origen lógico está 5mm DESPUÉS del switch físico
            platformStepper->setCurrentPosition(0);
            
            state.platformHomed = true;
            state.platformState = STEPPER_IDLE;
            state.platformTarget = 0.0f;
            state.platformWasBusy = false;
            state.platformLimitHit = false;

            platform_applyDynamics();
            sendEventData("PLATFORM", "HOME", "DONE");
        }
        else if (!platformStepper->isRunning())
        {
            state.platformState = STEPPER_IDLE;
            state.platformWasBusy = false;
            state.platformHomed = false;
            sendEventData("PLATFORM", "HOME", "ERROR:LIMIT_NOT_FOUND");
        }
        break;

    default:
        break;
    }
}

void platform_checkMoveDone()
{
    if (!platformStepper)
        return;

    if (state.platformState == STEPPER_HOMING_SEEK ||
        state.platformState == STEPPER_HOMING_BACKOFF ||
        state.platformState == STEPPER_HOMING_FINE)
    {
        platform_updateHoming();
        return;
    }

    bool isRunning = platformStepper->isRunning();

    if (state.platformWasBusy && !isRunning)
    {
        state.platformWasBusy = false;

        if (state.platformState == STEPPER_MOVING_ABS ||
            state.platformState == STEPPER_MOVING_REL)
        {
            char buf[32];
            snprintf(buf, sizeof(buf), "POS=%.2f", platform_getPos());
            sendEventData("PLATFORM", "DONE", buf);
        }

        state.platformState = STEPPER_IDLE;
    }
}

// ───────────────────────────────────────────────────────────────
//  6B: LIMIT SWITCHES - ISR (INTERRUPCIONES)
// ───────────────────────────────────────────────────────────────

// ISR para limit switch del DRILL (GPIO 15)
// IMPORTANTE: Solo setear flags. NO llamar métodos de librería desde ISR —
// FastAccelStepper no está en IRAM y causa panic si se llama desde aquí.
// El stop real se ejecuta en limitSwitches_checkNotify() desde el loop().
void IRAM_ATTR isr_drillLimit()
{
    bool currentState = digitalRead(DRILL_LIMIT_PIN);
    unsigned long now = millis();
    
    // Solo procesar si:
    // 1. El estado cambió de LOW a HIGH (flanco real)
    // 2. Han pasado al menos DEBOUNCE_DELAY_MS desde último evento
    if (currentState && !lastDepthLimitState && (now - lastDepthLimitTime >= DEBOUNCE_DELAY_MS))
    {
        lastDepthLimitTime = now;
        state.depthLimitHit = true;
        state.depthLimitNeedsStop = (state.depthState != STEPPER_HOMING_SEEK &&
                                      state.depthState != STEPPER_HOMING_BACKOFF &&
                                      state.depthState != STEPPER_HOMING_FINE);
    }
    
    lastDepthLimitState = currentState;
}

void IRAM_ATTR isr_platformLimit()
{
    bool currentState = digitalRead(PLATFORM_LIMIT_PIN);
    unsigned long now = millis();
    
    if (currentState && !lastPlatformLimitState && (now - lastPlatformLimitTime >= DEBOUNCE_DELAY_MS))
    {
        lastPlatformLimitTime = now;
        state.platformLimitHit = true;
        state.platformLimitNeedsStop = (state.platformState != STEPPER_HOMING_SEEK &&
                                         state.platformState != STEPPER_HOMING_BACKOFF &&
                                         state.platformState != STEPPER_HOMING_FINE);
    }
    
    lastPlatformLimitState = currentState;
}


// Inicializar limit switches con interrupciones
void limitSwitches_init()
{
    // NO (normalmente abierto), GND en reposo, 3.3V al contacto
    // Usamos PULLDOWN porque el switch da 3.3V al activarse
    pinMode(DRILL_LIMIT_PIN, INPUT_PULLDOWN);
    pinMode(PLATFORM_LIMIT_PIN, INPUT_PULLDOWN);

    attachInterrupt(digitalPinToInterrupt(DRILL_LIMIT_PIN), isr_drillLimit, RISING);
    attachInterrupt(digitalPinToInterrupt(PLATFORM_LIMIT_PIN), isr_platformLimit, RISING);
}

// Verificar y notificar eventos de limit switches (llamar desde loop)
void limitSwitches_checkNotify()
{
    // DRILL limit switch
    // Stop pedido por ISR — se ejecuta aquí (fuera de ISR) para poder llamar
    // métodos de librería que no están en IRAM
    if (state.depthLimitNeedsStop)
    {
        state.depthLimitNeedsStop = false;
        if (drillStepper)
        {
            drillStepper->forceStopAndNewPosition(drillStepper->getCurrentPosition());
        }
        state.depthState = STEPPER_IDLE;
        state.depthWasBusy = false;
    }

    if (state.depthLimitHit && !state.depthLimitNotified)
    {
        // Solo notificar si NO estamos en homing (el homing maneja su propio evento)
        if (state.depthState != STEPPER_HOMING_SEEK &&
            state.depthState != STEPPER_HOMING_BACKOFF &&
            state.depthState != STEPPER_HOMING_FINE)
        {
            sendEvent("DEPTH", "LIMIT:TRIGGERED");
            state.depthLimitNotified = true;
        }
    }

    // Reset notificación cuando el switch se libera
    if (!state.depthLimitHit && state.depthLimitNotified)
    {
        state.depthLimitNotified = false;
    }

    // Actualizar estado real del pin (el ISR solo detecta flancos)
    if (digitalRead(DRILL_LIMIT_PIN) == LOW)
    {
        state.depthLimitHit = false;
    }

    // PLATFORM limit switch
    if (state.platformLimitNeedsStop)
    {
        state.platformLimitNeedsStop = false;
        if (platformStepper)
        {
            platformStepper->forceStopAndNewPosition(platformStepper->getCurrentPosition());
        }
        state.platformState = STEPPER_IDLE;
        state.platformWasBusy = false;
    }

    if (state.platformLimitHit && !state.platformLimitNotified)
    {
        if (state.platformState != STEPPER_HOMING_SEEK &&
            state.platformState != STEPPER_HOMING_BACKOFF &&
            state.platformState != STEPPER_HOMING_FINE)
        {
            sendEvent("PLATFORM", "LIMIT:TRIGGERED");
            state.platformLimitNotified = true;
        }
    }

    if (!state.platformLimitHit && state.platformLimitNotified)
    {
        state.platformLimitNotified = false;
    }

    if (digitalRead(PLATFORM_LIMIT_PIN) == LOW)
    {
        state.platformLimitHit = false;
    }
}

// ───────────────────────────────────────────────────────────────
//  6C: PARADA DE EMERGENCIA
// ───────────────────────────────────────────────────────────────

void emergencyStop()
{
    // Detener motor DC
    drillDc_off();

    // Detener stepper DRILL
    depth_forceStop();

    // Detener stepper PLATFORM
    platform_forceStop();

    state.emergencyStop = false; // Permitir operación inmediata después
}
// ═══════════════════════════════════════════════════════════════
//  SECCIÓN 7: SENSOR NPK (MODBUS RS485)
// ═══════════════════════════════════════════════════════════════

void npk_init()
{
    modbusSerial.begin(NPK_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
    pinMode(RS485_DE_RE_PIN, OUTPUT);
    digitalWrite(RS485_DE_RE_PIN, LOW); // Modo recepción por defecto
}

// ----- Enviar comando Modbus y leer respuesta -----
// Retorna el valor de 16 bits del registro, o -1 si error
int16_t npk_readRegister(const byte *frame, size_t frameLen)
{
    byte response[NPK_RESPONSE_LENGTH];

    // Limpiar buffer de recepción antes de enviar
    while (modbusSerial.available())
    {
        modbusSerial.read();
    }

    // Modo transmisión
    digitalWrite(RS485_DE_RE_PIN, HIGH);
    delay(10);

    // Enviar trama
    size_t written = modbusSerial.write(frame, frameLen);
    if (written != frameLen)
    {
        digitalWrite(RS485_DE_RE_PIN, LOW);
        return -1;
    }

    // Esperar a que se envíe completamente
    modbusSerial.flush();

    // Modo recepción
    digitalWrite(RS485_DE_RE_PIN, LOW);
    delay(10);

    // Esperar respuesta con timeout
    unsigned long startTime = millis();
    while (modbusSerial.available() < NPK_RESPONSE_LENGTH)
    {
        if (millis() - startTime >= NPK_RESPONSE_TIMEOUT_MS)
        {
            return -1; // Timeout
        }
        delay(5);
    }

    // Leer respuesta
    for (int i = 0; i < NPK_RESPONSE_LENGTH; i++)
    {
        response[i] = modbusSerial.read();
    }

    // Vaciar cualquier byte residual
    while (modbusSerial.available())
    {
        modbusSerial.read();
    }

    // Verificar dirección del esclavo y código de función
    if (response[0] != 0x01 || response[1] != 0x03)
    {
        return -1;
    }

    // Verificar cantidad de bytes de datos
    if (response[2] != 0x02)
    {
        return -1;
    }

    // Verificar CRC-16 Modbus
    uint16_t crcReceived = (response[6] << 8) | response[5]; // Little-endian
    uint16_t crcCalc = npk_calculateCRC(response, 5);
    if (crcReceived != crcCalc)
    {
        return -1;
    }

    // Extraer valor de 16 bits (big-endian en datos Modbus)
    int16_t value = (response[3] << 8) | response[4];
    return value;
}

// ----- CRC-16 Modbus -----
uint16_t npk_calculateCRC(const byte *data, size_t length)
{
    uint16_t crc = 0xFFFF;

    for (size_t i = 0; i < length; i++)
    {
        crc ^= data[i];
        for (int j = 0; j < 8; j++)
        {
            if (crc & 0x0001)
            {
                crc >>= 1;
                crc ^= 0xA001;
            }
            else
            {
                crc >>= 1;
            }
        }
    }

    return crc;
}

// ----- Lecturas individuales con reintentos -----
#define NPK_MAX_RETRIES 3
#define NPK_RETRY_DELAY 100

int16_t npk_readNitrogen()
{
    for (int attempt = 0; attempt < NPK_MAX_RETRIES; attempt++)
    {
        int16_t val = npk_readRegister(NPK_CMD_NITROGEN, sizeof(NPK_CMD_NITROGEN));
        if (val >= 0)
            return val;
        delay(NPK_RETRY_DELAY);
    }
    return -1;
}

int16_t npk_readPhosphorus()
{
    for (int attempt = 0; attempt < NPK_MAX_RETRIES; attempt++)
    {
        int16_t val = npk_readRegister(NPK_CMD_PHOSPHORUS, sizeof(NPK_CMD_PHOSPHORUS));
        if (val >= 0)
            return val;
        delay(NPK_RETRY_DELAY);
    }
    return -1;
}

int16_t npk_readPotassium()
{
    for (int attempt = 0; attempt < NPK_MAX_RETRIES; attempt++)
    {
        int16_t val = npk_readRegister(NPK_CMD_POTASSIUM, sizeof(NPK_CMD_POTASSIUM));
        if (val >= 0)
            return val;
        delay(NPK_RETRY_DELAY);
    }
    return -1;
}

// ----- Lectura completa NPK -----
// Retorna true si al menos N, P y K se leyeron correctamente
bool npk_readAll(int16_t &n, int16_t &p, int16_t &k)
{
    n = npk_readNitrogen();
    delay(50);

    p = npk_readPhosphorus();
    delay(50);

    k = npk_readPotassium();

    bool valid = (n >= 0 && p >= 0 && k >= 0);

    // Actualizar estado global
    state.lastN = n;
    state.lastP = p;
    state.lastK = k;
    state.npkValid = valid;

    return valid;
}

// ----- Formatear respuesta NPK -----
void npk_formatResponse(int16_t n, int16_t p, int16_t k, char *buf, size_t bufSize)
{
    if (n >= 0 && p >= 0 && k >= 0)
    {
        snprintf(buf, bufSize, "N=%d,P=%d,K=%d", n, p, k);
    }
    else
    {
        // Indicar cuáles fallaron
        snprintf(buf, bufSize, "N=%s,P=%s,K=%s",
                 (n >= 0) ? String(n).c_str() : "ERR",
                 (p >= 0) ? String(p).c_str() : "ERR",
                 (k >= 0) ? String(k).c_str() : "ERR");
    }
}
// ═══════════════════════════════════════════════════════════════
//  SECCIÓN 8: SENSOR AS7265X (ESPECTRÓMETRO)
// ═══════════════════════════════════════════════════════════════

bool spectroAvailable = false; // Flag de inicialización exitosa

void spectro_init()
{
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(SPECTRO_I2C_CLOCK);

    if (spectroSensor.begin(Wire))
    {
        spectroAvailable = true;

        // Configuración optimizada para estabilidad
        spectroSensor.setGain(AS7265X_GAIN_16X);
        spectroSensor.setIntegrationCycles(99); // ~280ms por medición
        spectroSensor.setMeasurementMode(AS7265X_MEASUREMENT_MODE_6CHAN_CONTINUOUS);

        // LEDs apagados inicialmente
        spectroSensor.disableBulb(AS7265x_LED_WHITE);
        spectroSensor.disableBulb(AS7265x_LED_IR);
        spectroSensor.disableIndicator();
    }
    else
    {
        spectroAvailable = false;
    }
}

// ----- Desviación estándar -----
float spectro_stdDev(float values[], int n, float mean)
{
    float variance = 0.0f;
    for (int i = 0; i < n; i++)
    {
        float diff = values[i] - mean;
        variance += diff * diff;
    }
    return sqrtf(variance / (float)n);
}

// ----- Lectura NDVI con promediación -----
// Retorna true si la medición fue exitosa
bool spectro_readNDVI(float &ndvi, float &reNdvi, float &chl)
{
    if (!spectroAvailable)
        return false;

    float redSum = 0.0f;
    float redEdgeSum = 0.0f;
    float nirSum = 0.0f;

    for (int i = 0; i < SPECTRO_NUM_SAMPLES; i++)
    {
        spectroSensor.takeMeasurementsWithBulb();
        delay(100);

        float red = spectroSensor.getCalibratedJ();     // 645 nm
        float redEdge = spectroSensor.getCalibratedL(); // 705 nm
        float nir = spectroSensor.getCalibratedR();     // 860 nm

        redSum += red;
        redEdgeSum += redEdge;
        nirSum += nir;
    }

    float redAvg = redSum / (float)SPECTRO_NUM_SAMPLES;
    float redEdgeAvg = redEdgeSum / (float)SPECTRO_NUM_SAMPLES;
    float nirAvg = nirSum / (float)SPECTRO_NUM_SAMPLES;

    // Evitar división por cero
    float nirRedSum = nirAvg + redAvg;
    float nirReSum = nirAvg + redEdgeAvg;

    if (nirRedSum < 0.001f)
        nirRedSum = 0.001f;
    if (nirReSum < 0.001f)
        nirReSum = 0.001f;
    if (redEdgeAvg < 0.001f)
        redEdgeAvg = 0.001f;

    ndvi = (nirAvg - redAvg) / nirRedSum;
    reNdvi = (nirAvg - redEdgeAvg) / nirReSum;
    chl = (nirAvg / redEdgeAvg) - 1.0f;

    // Actualizar estado global
    state.lastNDVI = ndvi;
    state.lastRE_NDVI = reNdvi;
    state.lastCHL = chl;
    state.spectroValid = true;

    return true;
}

// ----- Lectura de datos crudos del espectrómetro (18 canales) -----
bool spectro_readRaw(SpectroRawData &data)
{
    if (!spectroAvailable)
        return false;

    spectroSensor.takeMeasurementsWithBulb();
    delay(100);

    // AS72651 - UV/VIS
    data.ch410 = spectroSensor.getCalibratedA(); // 410 nm
    data.ch435 = spectroSensor.getCalibratedB(); // 435 nm
    data.ch460 = spectroSensor.getCalibratedC(); // 460 nm
    data.ch485 = spectroSensor.getCalibratedD(); // 485 nm
    data.ch510 = spectroSensor.getCalibratedE(); // 510 nm
    data.ch535 = spectroSensor.getCalibratedF(); // 535 nm

    // AS72652 - VIS
    data.ch560 = spectroSensor.getCalibratedG(); // 560 nm
    data.ch585 = spectroSensor.getCalibratedH(); // 585 nm
    data.ch610 = spectroSensor.getCalibratedI(); // 610 nm
    data.ch645 = spectroSensor.getCalibratedJ(); // 645 nm
    data.ch680 = spectroSensor.getCalibratedK(); // 680 nm
    data.ch705 = spectroSensor.getCalibratedL(); // 705 nm

    // AS72653 - NIR
    data.ch730 = spectroSensor.getCalibratedR(); // 860 nm  (R)
    data.ch760 = spectroSensor.getCalibratedS(); // 900 nm  (S)
    data.ch810 = spectroSensor.getCalibratedT(); // 940 nm  (T)
    data.ch860 = spectroSensor.getCalibratedU(); // 730 nm  (U)
    data.ch900 = spectroSensor.getCalibratedV(); // 760 nm  (V)
    data.ch940 = spectroSensor.getCalibratedW(); // 810 nm  (W)

    return true;
}

// ----- Formatear respuesta NDVI -----
void spectro_formatNDVI(float ndvi, float reNdvi, float chl, char *buf, size_t bufSize)
{
    // Usar dtostrf para floats en Arduino
    char sNdvi[10], sRe[10], sChl[10];
    dtostrf(ndvi, 6, 3, sNdvi);
    dtostrf(reNdvi, 6, 3, sRe);
    dtostrf(chl, 6, 3, sChl);

    // Trim espacios de dtostrf
    String strNdvi(sNdvi);
    strNdvi.trim();
    String strRe(sRe);
    strRe.trim();
    String strChl(sChl);
    strChl.trim();

    snprintf(buf, bufSize, "NDVI=%s,RE_NDVI=%s,CHL=%s",
             strNdvi.c_str(), strRe.c_str(), strChl.c_str());
}

// ----- Formatear respuesta RAW -----
void spectro_formatRaw(const SpectroRawData &data, char *buf, size_t bufSize)
{
    snprintf(buf, bufSize,
             "410=%.1f,435=%.1f,460=%.1f,485=%.1f,510=%.1f,535=%.1f,"
             "560=%.1f,585=%.1f,610=%.1f,645=%.1f,680=%.1f,705=%.1f,"
             "730=%.1f,760=%.1f,810=%.1f,860=%.1f,900=%.1f,940=%.1f",
             data.ch410, data.ch435, data.ch460, data.ch485, data.ch510, data.ch535,
             data.ch560, data.ch585, data.ch610, data.ch645, data.ch680, data.ch705,
             data.ch730, data.ch760, data.ch810, data.ch860, data.ch900, data.ch940);
}

// ----- Diagnóstico rápido -----
bool spectro_readDiagnostic(char *buf, size_t bufSize)
{
    if (!spectroAvailable)
        return false;

    spectroSensor.takeMeasurementsWithBulb();
    delay(100);

    float red = spectroSensor.getCalibratedJ(); // 645 nm
    float nir = spectroSensor.getCalibratedR(); // 860 nm
    float grn = spectroSensor.getCalibratedF(); // 535 nm
    float blu = spectroSensor.getCalibratedC(); // 460 nm
    float re = spectroSensor.getCalibratedL();  // 705 nm

    const char *diagnosis;
    if (nir < 100 && red < 100)
    {
        diagnosis = "LOW_SIGNAL";
    }
    else if (nir > 60000 || red > 60000)
    {
        diagnosis = "SATURATED";
    }
    else if (nir > red * 2.0f)
    {
        diagnosis = "VEGETATION";
    }
    else if (nir < red * 1.5f)
    {
        diagnosis = "INORGANIC";
    }
    else
    {
        diagnosis = "AMBIGUOUS";
    }

    snprintf(buf, bufSize,
             "RED=%.1f,NIR=%.1f,GRN=%.1f,BLU=%.1f,RE=%.1f,NIR_RED=%.2f,DIAG=%s",
             red, nir, grn, blu, re, (red > 0.001f) ? nir / red : 0.0f, diagnosis);

    return true;
}
// ═══════════════════════════════════════════════════════════════
//  SECCIÓN 9: PARSER DE COMANDOS UART
// ═══════════════════════════════════════════════════════════════

// Número máximo de tokens al separar por ':'
#define MAX_TOKENS 6

// ----- Separar string por delimitador ':' -----
int tokenize(const String &input, String tokens[], int maxTokens)
{
    int count = 0;
    int start = 0;

    for (int i = 0; i <= (int)input.length() && count < maxTokens; i++)
    {
        if (i == (int)input.length() || input.charAt(i) == ':')
        {
            tokens[count] = input.substring(start, i);
            tokens[count].trim();
            count++;
            start = i + 1;
        }
    }

    return count;
}

// ----- Procesar comando recibido -----
void processCommand(const String &rawCmd)
{
    String cmd = rawCmd;
    cmd.trim();
    cmd.toUpperCase();

    // Debe empezar con "CMD:"
    if (!cmd.startsWith("CMD:"))
    {
        sendGlobalError("INVALID_PREFIX");
        return;
    }

    // Remover "CMD:" y tokenizar el resto
    String body = cmd.substring(4);
    String tokens[MAX_TOKENS];
    int numTokens = tokenize(body, tokens, MAX_TOKENS);

    if (numTokens < 1)
    {
        sendGlobalError("EMPTY_CMD");
        return;
    }

    // ─── Nivel 1: Módulo principal ───
    const String &module = tokens[0];

    if (module == "PING")
    {
        cmd_ping();
    }
    else if (module == "STATUS")
    {
        cmd_status();
    }
    else if (module == "STOP")
    {
        cmd_stop();
    }
    else if (module == "RESET")
    {
        cmd_reset();
    }
    else if (module == "DRILL")
    {
        cmd_drill(tokens, numTokens);
    }
    else if (module == "DEPTH")
    {
        cmd_depth(tokens, numTokens);
    }
    else if (module == "PLATFORM")
    {
        cmd_platform(tokens, numTokens);
    }
    else if (module == "READ")
    {
        cmd_read(tokens, numTokens);
    }
    else
    {
        sendGlobalError("UNKNOWN_CMD");
    }
}

// ═══════════════════════════════════════════════════════════════
//  COMANDOS DE SISTEMA
// ═══════════════════════════════════════════════════════════════

void cmd_ping()
{
    sendResponse("PING", "OK", "PONG");
}

void cmd_stop()
{
    emergencyStop();
    sendResponse("STOP", "ALL", "OK");
}

void cmd_reset()
{
    // Reset de estado, reposicionar a cero lógico
    drillDc_off();
    depth_forceStop();
    platform_forceStop();

    state.depthHomed = false;
    state.platformHomed = false;
    state.emergencyStop = false;
    state.npkValid = false;
    state.spectroValid = false;

    sendResponse("RESET", "ALL", "OK");
}

void cmd_status()
{
    // Construir cadena de estado completa
    char drillBuf[64];
    drillDc_getStatus(drillBuf, sizeof(drillBuf));

    char buf[512];
    snprintf(buf, sizeof(buf),
             "DRILL_DC={%s},"
             "DEPTH_POS=%.2f,DEPTH_HOMED=%s,DEPTH_STATE=%d,"
             "PLAT_POS=%.2f,PLAT_HOMED=%s,PLAT_STATE=%d,"
             "LIMIT_DEPTH=%s,LIMIT_PLAT=%s,"
             "NPK=%s,SPECTRO=%s",
             drillBuf,
             depth_getPos(),
             state.depthHomed ? "YES" : "NO",
             (int)state.depthState,
             platform_getPos(),
             state.platformHomed ? "YES" : "NO",
             (int)state.platformState,
             digitalRead(DRILL_LIMIT_PIN) ? "ON" : "OFF",
             digitalRead(PLATFORM_LIMIT_PIN) ? "ON" : "OFF",
             state.npkValid ? "VALID" : "NONE",
             state.spectroValid ? "VALID" : "NONE");

    sendResponseData("STATUS", "ALL", "OK", buf);
}

// ═══════════════════════════════════════════════════════════════
//  COMANDOS DE TALADRO (MOTOR DC)
// ═══════════════════════════════════════════════════════════════

void cmd_drill(const String tokens[], int numTokens)
{
    if (numTokens < 2)
    {
        sendError("DRILL", "?", "MISSING_ACTION");
        return;
    }

    const String &action = tokens[1];

    if (action == "ON")
    {
        if (numTokens < 3)
        {
            sendError("DRILL", "ON", "MISSING_SPEED");
            return;
        }
        int percent = tokens[2].toInt();
        if (percent < 0 || percent > 100)
        {
            sendError("DRILL", "ON", "PARAM_OUT_OF_RANGE");
            return;
        }
        drillDc_on(percent);
        char buf[16];
        snprintf(buf, sizeof(buf), "%d", percent);
        sendResponseData("DRILL", "ON", "OK", buf);
    }
    else if (action == "REV")
    {
        if (numTokens < 3)
        {
            sendError("DRILL", "REV", "MISSING_SPEED");
            return;
        }
        int percent = tokens[2].toInt();
        if (percent < 0 || percent > 100)
        {
            sendError("DRILL", "REV", "PARAM_OUT_OF_RANGE");
            return;
        }
        drillDc_reverse(percent);
        char buf[16];
        snprintf(buf, sizeof(buf), "%d", percent);
        sendResponseData("DRILL", "REV", "OK", buf);
    }
    else if (action == "OFF")
    {
        drillDc_off();
        sendResponse("DRILL", "OFF", "OK");
    }
    else if (action == "SPEED")
    {
        if (numTokens < 3)
        {
            sendError("DRILL", "SPEED", "MISSING_VALUE");
            return;
        }
        int percent = tokens[2].toInt();
        if (percent < 0 || percent > 100)
        {
            sendError("DRILL", "SPEED", "PARAM_OUT_OF_RANGE");
            return;
        }
        drillDc_setSpeed(percent);
        char buf[16];
        snprintf(buf, sizeof(buf), "%d", percent);
        sendResponseData("DRILL", "SPEED", "OK", buf);
    }
    else if (action == "STATUS")
    {
        char buf[64];
        drillDc_getStatus(buf, sizeof(buf));
        sendResponseData("DRILL", "STATUS", "OK", buf);
    }
    else
    {
        sendError("DRILL", action.c_str(), "UNKNOWN_ACTION");
    }
}

// ═══════════════════════════════════════════════════════════════
//  COMANDOS DE PROFUNDIDAD (STEPPER DRILL)
// ═══════════════════════════════════════════════════════════════

void cmd_depth(const String tokens[], int numTokens)
{
    if (numTokens < 2)
    {
        sendError("DEPTH", "?", "MISSING_ACTION");
        return;
    }

    const String &action = tokens[1];

    if (action == "ABS")
    {
        if (numTokens < 3)
        {
            sendError("DEPTH", "ABS", "MISSING_VALUE");
            return;
        }
        float mm = tokens[2].toFloat();
        if (depth_moveAbs(mm))
        {
            char buf[32];
            snprintf(buf, sizeof(buf), "TARGET=%.2f", mm);
            sendResponseData("DEPTH", "ABS", "OK", buf);
        }
        // Error ya enviado dentro de depth_moveAbs()
    }
    else if (action == "REL")
    {
        if (numTokens < 3)
        {
            sendError("DEPTH", "REL", "MISSING_VALUE");
            return;
        }
        float mm = tokens[2].toFloat();
        if (depth_moveRel(mm))
        {
            char buf[32];
            snprintf(buf, sizeof(buf), "TARGET=%.2f", depth_getPos() + mm);
            sendResponseData("DEPTH", "REL", "OK", buf);
        }
    }
    else if (action == "JOG")
    {
        if (numTokens < 3)
        {
            sendError("DEPTH", "JOG", "MISSING_DIRECTION");
            return;
        }
        const String &dir = tokens[2];
        if (dir == "DOWN")
        {
            depth_jogDown();
            sendResponseData("DEPTH", "JOG", "OK", "DOWN");
        }
        else if (dir == "UP")
        {
            depth_jogUp();
            sendResponseData("DEPTH", "JOG", "OK", "UP");
        }
        else if (dir == "STOP")
        {
            depth_jogStop();
            sendResponseData("DEPTH", "JOG", "OK", "STOP");
        }
        else
        {
            sendError("DEPTH", "JOG", "UNKNOWN_DIRECTION");
        }
    }
    else if (action == "SPEED")
    {
        if (numTokens < 3)
        {
            sendError("DEPTH", "SPEED", "MISSING_VALUE");
            return;
        }
        float v = tokens[2].toFloat();
        if (v < MIN_SPEED_MM || v > MAX_SPEED_MM)
        {
            sendError("DEPTH", "SPEED", "PARAM_OUT_OF_RANGE");
            return;
        }
        depth_setSpeed(v);
        char buf[32];
        snprintf(buf, sizeof(buf), "%.2f", v);
        sendResponseData("DEPTH", "SPEED", "OK", buf);
    }
    else if (action == "ACCEL")
    {
        if (numTokens < 3)
        {
            sendError("DEPTH", "ACCEL", "MISSING_VALUE");
            return;
        }
        float a = tokens[2].toFloat();
        if (a < 1.0f || a > 500.0f)
        {
            sendError("DEPTH", "ACCEL", "PARAM_OUT_OF_RANGE");
            return;
        }
        depth_setAccel(a);
        char buf[32];
        snprintf(buf, sizeof(buf), "%.2f", a);
        sendResponseData("DEPTH", "ACCEL", "OK", buf);
    }
    else if (action == "POS")
    {
        char buf[32];
        snprintf(buf, sizeof(buf), "%.2f", depth_getPos());
        sendResponseData("DEPTH", "POS", "OK", buf);
    }
    else if (action == "HOME")
    {
        depth_startHoming();
        sendResponseData("DEPTH", "HOME", "OK", "STARTED");
    }
    else if (action == "ZERO")
    {
        depth_zero();
        sendResponse("DEPTH", "ZERO", "OK");
    }
    else
    {
        sendError("DEPTH", action.c_str(), "UNKNOWN_ACTION");
    }
}

// ═══════════════════════════════════════════════════════════════
//  COMANDOS DE PLATAFORMA (STEPPER PLATFORM)
// ═══════════════════════════════════════════════════════════════

void cmd_platform(const String tokens[], int numTokens)
{
    if (numTokens < 2)
    {
        sendError("PLATFORM", "?", "MISSING_ACTION");
        return;
    }

    const String &action = tokens[1];

    if (action == "ABS")
    {
        if (numTokens < 3)
        {
            sendError("PLATFORM", "ABS", "MISSING_VALUE");
            return;
        }
        float mm = tokens[2].toFloat();
        if (platform_moveAbs(mm))
        {
            char buf[32];
            snprintf(buf, sizeof(buf), "TARGET=%.2f", mm);
            sendResponseData("PLATFORM", "ABS", "OK", buf);
        }
    }
    else if (action == "REL")
    {
        if (numTokens < 3)
        {
            sendError("PLATFORM", "REL", "MISSING_VALUE");
            return;
        }
        float mm = tokens[2].toFloat();
        if (platform_moveRel(mm))
        {
            char buf[32];
            snprintf(buf, sizeof(buf), "TARGET=%.2f", platform_getPos() + mm);
            sendResponseData("PLATFORM", "REL", "OK", buf);
        }
    }
    else if (action == "JOG")
    {
        if (numTokens < 3)
        {
            sendError("PLATFORM", "JOG", "MISSING_DIRECTION");
            return;
        }
        const String &dir = tokens[2];
        if (dir == "DOWN")
        {
            platform_jogDown();
            sendResponseData("PLATFORM", "JOG", "OK", "DOWN");
        }
        else if (dir == "UP")
        {
            platform_jogUp();
            sendResponseData("PLATFORM", "JOG", "OK", "UP");
        }
        else if (dir == "STOP")
        {
            platform_jogStop();
            sendResponseData("PLATFORM", "JOG", "OK", "STOP");
        }
        else
        {
            sendError("PLATFORM", "JOG", "UNKNOWN_DIRECTION");
        }
    }
    else if (action == "SPEED")
    {
        if (numTokens < 3)
        {
            sendError("PLATFORM", "SPEED", "MISSING_VALUE");
            return;
        }
        float v = tokens[2].toFloat();
        if (v < MIN_SPEED_MM || v > MAX_SPEED_MM)
        {
            sendError("PLATFORM", "SPEED", "PARAM_OUT_OF_RANGE");
            return;
        }
        platform_setSpeed(v);
        char buf[32];
        snprintf(buf, sizeof(buf), "%.2f", v);
        sendResponseData("PLATFORM", "SPEED", "OK", buf);
    }
    else if (action == "ACCEL")
    {
        if (numTokens < 3)
        {
            sendError("PLATFORM", "ACCEL", "MISSING_VALUE");
            return;
        }
        float a = tokens[2].toFloat();
        if (a < 1.0f || a > 500.0f)
        {
            sendError("PLATFORM", "ACCEL", "PARAM_OUT_OF_RANGE");
            return;
        }
        platform_setAccel(a);
        char buf[32];
        snprintf(buf, sizeof(buf), "%.2f", a);
        sendResponseData("PLATFORM", "ACCEL", "OK", buf);
    }
    else if (action == "POS")
    {
        char buf[32];
        snprintf(buf, sizeof(buf), "%.2f", platform_getPos());
        sendResponseData("PLATFORM", "POS", "OK", buf);
    }
    else if (action == "HOME")
    {
        platform_startHoming();
        sendResponseData("PLATFORM", "HOME", "OK", "STARTED");
    }
    else if (action == "ZERO")
    {
        platform_zero();
        sendResponse("PLATFORM", "ZERO", "OK");
    }
    else
    {
        sendError("PLATFORM", action.c_str(), "UNKNOWN_ACTION");
    }
}

// ═══════════════════════════════════════════════════════════════
//  COMANDOS DE LECTURA DE SENSORES
// ═══════════════════════════════════════════════════════════════

void cmd_read(const String tokens[], int numTokens)
{
    if (numTokens < 2)
    {
        sendError("READ", "?", "MISSING_SENSOR");
        return;
    }

    const String &sensor = tokens[1];

    // ─── NPK ───
    if (sensor == "NPK")
    {
        // Sub-comandos opcionales: N, P, K individualmente
        if (numTokens >= 3)
        {
            const String &sub = tokens[2];
            if (sub == "N")
            {
                int16_t val = npk_readNitrogen();
                if (val >= 0)
                {
                    char buf[16];
                    snprintf(buf, sizeof(buf), "N=%d", val);
                    sendResponseData("READ", "NPK:N", "OK", buf);
                }
                else
                {
                    sendError("READ", "NPK:N", "SENSOR_TIMEOUT");
                }
                return;
            }
            else if (sub == "P")
            {
                int16_t val = npk_readPhosphorus();
                if (val >= 0)
                {
                    char buf[16];
                    snprintf(buf, sizeof(buf), "P=%d", val);
                    sendResponseData("READ", "NPK:P", "OK", buf);
                }
                else
                {
                    sendError("READ", "NPK:P", "SENSOR_TIMEOUT");
                }
                return;
            }
            else if (sub == "K")
            {
                int16_t val = npk_readPotassium();
                if (val >= 0)
                {
                    char buf[16];
                    snprintf(buf, sizeof(buf), "K=%d", val);
                    sendResponseData("READ", "NPK:K", "OK", buf);
                }
                else
                {
                    sendError("READ", "NPK:K", "SENSOR_TIMEOUT");
                }
                return;
            }
        }

        // Lectura completa NPK
        int16_t n, p, k;
        bool ok = npk_readAll(n, p, k);
        char buf[64];
        npk_formatResponse(n, p, k, buf, sizeof(buf));

        if (ok)
        {
            sendResponseData("READ", "NPK", "OK", buf);
        }
        else
        {
            sendResponseData("READ", "NPK", "PARTIAL", buf);
        }
    }
    // ─── ESPECTRÓMETRO ───
    else if (sensor == "SPECTRO")
    {
        if (!spectroAvailable)
        {
            sendError("READ", "SPECTRO", "SENSOR_NOT_FOUND");
            return;
        }

        // Sub-comandos: RAW, DIAG
        if (numTokens >= 3)
        {
            const String &sub = tokens[2];

            if (sub == "RAW")
            {
                SpectroRawData raw;
                if (spectro_readRaw(raw))
                {
                    char buf[384];
                    spectro_formatRaw(raw, buf, sizeof(buf));
                    sendResponseData("READ", "SPECTRO:RAW", "OK", buf);
                }
                else
                {
                    sendError("READ", "SPECTRO:RAW", "READ_FAILED");
                }
                return;
            }
            else if (sub == "DIAG")
            {
                char buf[256];
                if (spectro_readDiagnostic(buf, sizeof(buf)))
                {
                    sendResponseData("READ", "SPECTRO:DIAG", "OK", buf);
                }
                else
                {
                    sendError("READ", "SPECTRO:DIAG", "READ_FAILED");
                }
                return;
            }
        }

        // Lectura NDVI por defecto (promediada)
        float ndvi, reNdvi, chl;
        if (spectro_readNDVI(ndvi, reNdvi, chl))
        {
            char buf[96];
            spectro_formatNDVI(ndvi, reNdvi, chl, buf, sizeof(buf));
            sendResponseData("READ", "SPECTRO", "OK", buf);
        }
        else
        {
            sendError("READ", "SPECTRO", "READ_FAILED");
        }
    }
    else
    {
        sendError("READ", sensor.c_str(), "UNKNOWN_SENSOR");
    }
}
// ═══════════════════════════════════════════════════════════════
//  SECCIÓN 10: SETUP
// ═══════════════════════════════════════════════════════════════

void setup()
{
    // ─── UART principal (USB) ───
    Serial.begin(SERIAL_BAUD);
    delay(1000); // Esperar estabilización USB

    Serial.println("\r\n");
    Serial.println("╔══════════════════════════════════════════════╗");
    Serial.println("║     SCIENCE ROVER CHASKA - v1.0              ║");
    Serial.println("║     ESP32-S3 Firmware Integrado              ║");
    Serial.println("╚══════════════════════════════════════════════╝");
    Serial.println();

    // ─── Inicializar estado global ───
    initSystemState();
    Serial.println("[INIT] Estado del sistema inicializado");

    // ─── Motor DC (Taladro) ───
    drillDc_init();
    Serial.printf("[INIT] Motor DC: RPWM=GPIO%d, LPWM=GPIO%d\r\n",
                  DRILL_DC_RPWM_PIN, DRILL_DC_LPWM_PIN);

    // ─── Motor stepper engine ───
    stepperEngine.init();
    Serial.println("[INIT] FastAccelStepper engine iniciado");

    // ─── Stepper DRILL (profundidad) ───
    depth_init();
    if (drillStepper)
    {
        Serial.printf("[INIT] Stepper DRILL: STEP=GPIO%d, DIR=GPIO%d\r\n",
                      DRILL_STEP_PIN, DRILL_DIR_PIN);
    }
    else
    {
        Serial.println("[ERROR] Stepper DRILL: No se pudo conectar");
    }

    // ─── Stepper PLATFORM ───
    platform_init();
    if (platformStepper)
    {
        Serial.printf("[INIT] Stepper PLATFORM: STEP=GPIO%d, DIR=GPIO%d\r\n",
                      PLATFORM_STEP_PIN, PLATFORM_DIR_PIN);
    }
    else
    {
        Serial.println("[ERROR] Stepper PLATFORM: No se pudo conectar");
    }

    // ─── Limit Switches ───
    limitSwitches_init();
    Serial.printf("[INIT] Limit Switches: DRILL=GPIO%d (%s), PLATFORM=GPIO%d (%s)\r\n",
                  DRILL_LIMIT_PIN,
                  digitalRead(DRILL_LIMIT_PIN) ? "ACTIVO" : "libre",
                  PLATFORM_LIMIT_PIN,
                  digitalRead(PLATFORM_LIMIT_PIN) ? "ACTIVO" : "libre");

    // ─── Sensor NPK (Modbus RS485) ───
    npk_init();
    Serial.printf("[INIT] Sensor NPK: TX=GPIO%d, RX=GPIO%d, DE_RE=GPIO%d @ %d bps\r\n",
                  RS485_TX_PIN, RS485_RX_PIN, RS485_DE_RE_PIN, NPK_BAUD);

    // ─── Sensor AS7265X (Espectrómetro) ───
    spectro_init();
    if (spectroAvailable)
    {
        Serial.printf("[INIT] AS7265X: SDA=GPIO%d, SCL=GPIO%d - OK\r\n",
                      I2C_SDA_PIN, I2C_SCL_PIN);
    }
    else
    {
        Serial.printf("[WARN] AS7265X: SDA=GPIO%d, SCL=GPIO%d - NO DETECTADO\r\n",
                      I2C_SDA_PIN, I2C_SCL_PIN);
    }

    // ─── Resumen de configuración ───
    Serial.println();
    Serial.println("┌──────────────────────────────────────────────┐");
    Serial.println("│          CONFIGURACIÓN MECÁNICA              │");
    Serial.println("├──────────────────────────────────────────────┤");
    Serial.printf("│  Steps/rev:       %d                        │\r\n", STEPS_PER_REV);
    Serial.printf("│  mm/rev:          %.1f                       │\r\n", MM_PER_REV);
    Serial.printf("│  Steps/mm:        %.1f                      │\r\n", STEPS_PER_MM);
    Serial.printf("│  Max Depth:       %.0f mm  Platform: %.0f mm│\r\n", MAX_TRAVEL_DEPTH_MM, MAX_TRAVEL_PLATFORM_MM);
    Serial.printf("│  Vel. defecto:    %.1f mm/s                │\r\n", DEFAULT_SPEED_MM);
    Serial.printf("│  Aceleración:     %.1f mm/s²               │\r\n", DEFAULT_ACCEL_MM);
    Serial.printf("│  Vel. homing:     %.1f mm/s                 │\r\n", HOMING_SPEED_MM);
    Serial.println("└──────────────────────────────────────────────┘");
    Serial.println();

    // ─── Homing automático al encender ───
    Serial.println("[HOMING] Iniciando homing automático...");
    Serial.println();

    // Homing DRILL primero (dirección positiva)
    if (drillStepper)
    {
        Serial.println("[HOMING] DRILL: Buscando home (dirección +)...");
        depth_startHoming();

        // Esperar a que termine el homing del DRILL
        unsigned long homingTimeout = millis() + 30000; // 30s timeout
        while (state.depthState == STEPPER_HOMING_SEEK ||
               state.depthState == STEPPER_HOMING_BACKOFF ||
               state.depthState == STEPPER_HOMING_FINE)
        {
            depth_updateHoming();

            if (millis() > homingTimeout)
            {
                depth_forceStop();
                state.depthHomed = false;
                Serial.println("[ERROR] DRILL: Homing timeout (30s)");
                break;
            }

            delay(10);
        }

        if (state.depthHomed)
        {
            Serial.println("[HOMING] DRILL: Home encontrado OK");
        }
    }

    // Homing PLATFORM después (dirección negativa)
    if (platformStepper)
    {
        Serial.println("[HOMING] PLATFORM: Buscando home (dirección -)...");
        platform_startHoming();

        unsigned long homingTimeout = millis() + 30000;
        while (state.platformState == STEPPER_HOMING_SEEK ||
               state.platformState == STEPPER_HOMING_BACKOFF ||
               state.platformState == STEPPER_HOMING_FINE)
        {
            platform_updateHoming();

            if (millis() > homingTimeout)
            {
                platform_forceStop();
                state.platformHomed = false;
                Serial.println("[ERROR] PLATFORM: Homing timeout (30s)");
                break;
            }

            delay(10);
        }

        if (state.platformHomed)
        {
            Serial.println("[HOMING] PLATFORM: Home encontrado OK");
        }
    }

    // ─── Resumen final ───
    Serial.println();
    Serial.println("╔══════════════════════════════════════════════╗");
    Serial.println("║              SISTEMA LISTO                   ║");
    Serial.println("╠══════════════════════════════════════════════╣");
    Serial.printf("║  DRILL stepper:    %s                    ║\r\n",
                  state.depthHomed ? "HOMED OK  " : "NO HOMED  ");
    Serial.printf("║  PLATFORM stepper: %s                    ║\r\n",
                  state.platformHomed ? "HOMED OK  " : "NO HOMED  ");
    Serial.printf("║  Motor DC:         READY                     ║\r\n");
    Serial.printf("║  Sensor NPK:       READY                     ║\r\n");
    Serial.printf("║  Sensor AS7265X:   %s                    ║\r\n",
                  spectroAvailable ? "READY     " : "NO DETECT ");
    Serial.println("╠══════════════════════════════════════════════╣");
    Serial.println("║  Esperando comandos por UART (115200 bps)   ║");
    Serial.println("║  Formato: CMD:<modulo>:<accion>[:<param>]    ║");
    Serial.println("╚══════════════════════════════════════════════╝");
    Serial.println();

    // Enviar evento de sistema listo por protocolo
    sendEvent("SYSTEM", "READY");
}
// ═══════════════════════════════════════════════════════════════
//  SECCIÓN 11: LOOP PRINCIPAL
// ═══════════════════════════════════════════════════════════════

void loop()
{
    // ─────────────────────────────────────────────
    //  1. RECEPCIÓN DE COMANDOS UART
    // ─────────────────────────────────────────────
    // Lectura carácter a carácter para no bloquear el loop
    while (Serial.available())
    {
        char c = Serial.read();

        // Detectar fin de comando (\n o \r)
        if (c == '\n' || c == '\r')
        {
            if (cmdBufferIdx > 0)
            {
                cmdBuffer[cmdBufferIdx] = '\0'; // Terminar string
                String command(cmdBuffer);
                cmdBufferIdx = 0; // Reset buffer

                processCommand(command);
            }
            // Ignorar \r\n vacíos
            continue;
        }

        // Acumular carácter en buffer
        if (cmdBufferIdx < CMD_BUFFER_SIZE - 1)
        {
            cmdBuffer[cmdBufferIdx++] = c;
        }
        else
        {
            // Buffer overflow: descartar y reportar error
            cmdBufferIdx = 0;
            sendGlobalError("CMD_BUFFER_OVERFLOW");
        }
    }

    // ─────────────────────────────────────────────
    //  2. VERIFICAR FIN DE MOVIMIENTO - STEPPERS
    // ─────────────────────────────────────────────
    depth_checkMoveDone();
    platform_checkMoveDone();

    // ─────────────────────────────────────────────
    //  3. VERIFICAR LIMIT SWITCHES (notificaciones)
    // ─────────────────────────────────────────────
    limitSwitches_checkNotify();
}