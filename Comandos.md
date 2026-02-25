# Comandos - SCIENCE ROVER CHASKA v1.0

## Protocolo

- **Formato envío:** `CMD:<modulo>:<accion>[:<param>]`
- **Formato respuesta OK:** `RSP:<MODULO>:<ACCION>:OK[:datos]`
- **Formato respuesta error:** `RSP:<MODULO>:<ACCION>:ERROR:<descripcion>`
- **Formato evento asíncrono:** `EVT:<MODULO>:<EVENTO>[:datos]`
- **Baudrate:** 115200 bps
- **Terminador:** `\r\n`

## Comandos Disponibles

| Categoría | Comando | Parámetros | Descripción |
|-----------|---------|------------|-------------|
| **Sistema** | `CMD:PING` | - | Test de conexión (responde PONG) |
| | `CMD:STATUS` | - | Estado general de todo el sistema |
| | `CMD:STOP` | - | Parada de emergencia (todos los motores) |
| | `CMD:RESET` | - | Reset del sistema (pierde homing) |
| **Taladro (Motor DC)** | `CMD:DRILL:ON:<vel>` | 0-100 (%) | Encender taladro (dirección perforar) |
| | `CMD:DRILL:REV:<vel>` | 0-100 (%) | Reversa (dirección extraer) |
| | `CMD:DRILL:OFF` | - | Apagar taladro |
| | `CMD:DRILL:SPEED:<vel>` | 0-100 (%) | Cambiar velocidad en marcha |
| | `CMD:DRILL:STATUS` | - | Estado actual del taladro |
| **Profundidad (Stepper Drill)** | `CMD:DEPTH:ABS:<mm>` | 0 - 160 mm | Mover a posición absoluta (requiere homing) |
| | `CMD:DEPTH:REL:<mm>` | ±mm | Movimiento relativo desde posición actual |
| | `CMD:DEPTH:JOG:DOWN` | - | Bajar continuo (hasta límite máximo) |
| | `CMD:DEPTH:JOG:UP` | - | Subir continuo (hasta posición 0) |
| | `CMD:DEPTH:JOG:STOP` | - | Detener movimiento JOG |
| | `CMD:DEPTH:SPEED:<vel>` | 1 - 100 mm/s | Configurar velocidad |
| | `CMD:DEPTH:ACCEL:<acc>` | 1 - 500 mm/s² | Configurar aceleración |
| | `CMD:DEPTH:POS` | - | Leer posición actual (mm) |
| | `CMD:DEPTH:HOME` | - | Iniciar secuencia de homing |
| | `CMD:DEPTH:ZERO` | - | Establecer posición actual como cero |
| **Plataforma (Stepper Platform)** | `CMD:PLATFORM:ABS:<mm>` | 0 - 260 mm | Mover a posición absoluta (requiere homing) |
| | `CMD:PLATFORM:REL:<mm>` | ±mm | Movimiento relativo desde posición actual |
| | `CMD:PLATFORM:JOG:DOWN` | - | Bajar continuo (hasta límite máximo) |
| | `CMD:PLATFORM:JOG:UP` | - | Subir continuo (hasta posición 0) |
| | `CMD:PLATFORM:JOG:STOP` | - | Detener movimiento JOG |
| | `CMD:PLATFORM:SPEED:<vel>` | 1 - 100 mm/s | Configurar velocidad |
| | `CMD:PLATFORM:ACCEL:<acc>` | 1 - 500 mm/s² | Configurar aceleración |
| | `CMD:PLATFORM:POS` | - | Leer posición actual (mm) |
| | `CMD:PLATFORM:HOME` | - | Iniciar secuencia de homing |
| | `CMD:PLATFORM:ZERO` | - | Establecer posición actual como cero |
| **Sensores - NPK** | `CMD:READ:NPK` | - | Leer Nitrógeno, Fósforo y Potasio |
| | `CMD:READ:NPK:N` | - | Leer solo Nitrógeno |
| | `CMD:READ:NPK:P` | - | Leer solo Fósforo |
| | `CMD:READ:NPK:K` | - | Leer solo Potasio |
| **Sensores - Espectrómetro** | `CMD:READ:SPECTRO` | - | Leer NDVI, RE_NDVI y CHL (promediado) |
| | `CMD:READ:SPECTRO:RAW` | - | Leer 18 canales crudos (410-940 nm) |
| | `CMD:READ:SPECTRO:DIAG` | - | Diagnóstico rápido (tipo de material) |

## Eventos Asíncronos

| Evento | Descripción |
|--------|-------------|
| `EVT:SYSTEM:READY` | Sistema inicializado y listo |
| `EVT:DEPTH:DONE:POS=<mm>` | Movimiento de profundidad completado |
| `EVT:DEPTH:HOME:DONE` | Homing de profundidad exitoso |
| `EVT:DEPTH:HOME:ERROR:LIMIT_NOT_FOUND` | Homing falló (limit switch no encontrado) |
| `EVT:DEPTH:LIMIT:TRIGGERED` | Limit switch de profundidad activado (fuera de homing) |
| `EVT:PLATFORM:DONE:POS=<mm>` | Movimiento de plataforma completado |
| `EVT:PLATFORM:HOME:DONE` | Homing de plataforma exitoso |
| `EVT:PLATFORM:HOME:ERROR:LIMIT_NOT_FOUND` | Homing falló (limit switch no encontrado) |
| `EVT:PLATFORM:LIMIT:TRIGGERED` | Limit switch de plataforma activado (fuera de homing) |

## Notas

- Los comandos `ABS` de DEPTH y PLATFORM requieren homing previo (`HOME`). Si no se ha hecho homing, responden `ERROR:NOT_HOMED`.
- Los comandos `JOG` no requieren homing.
- El homing se ejecuta automáticamente al encender el sistema.
- `CMD:DEPTH:LIMIT` y `CMD:PLATFORM:LIMIT` aparecen en la documentación anterior pero **no están implementados** en el firmware actual.
- La velocidad por defecto es 40 mm/s con aceleración de 200 mm/s².
- La velocidad de homing es 18.5 mm/s.