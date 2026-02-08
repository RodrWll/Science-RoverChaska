# 🔬 FLUJO OPERACIONAL - SCIENCE MISSION URC 2026

## 📋 Información General

**Competencia:** University Rover Challenge 2026  
**Subsistema:** Science Mission  
**Plataforma:** Jetson Nano + ESP32-S3  
**Framework:** ROS + FreeRTOS  

---

## 📍 FASE 1: LLEGADA Y DOCUMENTACIÓN DEL SITIO

### 1. Navegación al sitio
- Rover navega hacia el sitio seleccionado (dentro de 0.5 km del C2)
- Sistema de navegación autónoma (ROS)

### 2. Documentación fotográfica (Jetson Nano + Cámaras)

#### Imágenes requeridas:
- **PANORAMA 360°**: Capturar múltiples fotos para panorama con indicación cardinal y escala
- **CLOSE-UP**: Foto de alta resolución del sitio de muestreo con escala
- **PERFIL ESTRATIGRÁFICO**: Foto de formación geológica cercana
- **Guardar coordenadas GNSS** con elevación y precisión

#### Datos a registrar:
```json
{
  "sitio": 1,
  "timestamp": "ISO 8601",
  "coordenadas": {
    "latitud": 0.0,
    "longitud": 0.0,
    "elevacion": 0.0,
    "precision": 0.0
  }
}
```

---

## 🔨 FASE 2: RECOLECCIÓN DE MUESTRA (Subsistema ESP32)

### 2.1 Operador inicia desde interfaz:

```
Comando: "INICIAR MUESTREO"
Parámetro: profundidad_objetivo = 10-15 cm
```

### 2.2 Secuencia automática ESP32:

#### **A) POSICIONAMIENTO INICIAL**
```
→ Motor paso a paso 1 (profundidad): mover a posición HOME (limit switch)
→ Motor paso a paso 2 (plataforma): mover a posición HOME (limit switch)
→ Estado: LISTO PARA PERFORAR
```

**Tiempo estimado:** 10-15 segundos

#### **B) PERFORACIÓN**
```
→ Motor DC (taladro) ON
→ Motor paso a paso 1: bajar tornillo de Arquímedes gradualmente
→ Monitorear profundidad (por pasos del motor o encoder)
→ Cuando alcance 10 cm: DETENER
→ Motor DC: REVERSA para extraer con muestra
→ Muestra queda en tornillo de Arquímedes
```

**Tiempo estimado:** 2-3 minutos

**Parámetros críticos:**
- Velocidad de penetración: ajustable según dureza del suelo
- Profundidad objetivo: 10-15 cm (requisito URC)
- Control de torque: detectar obstrucciones

#### **C) TRANSFERENCIA A ANÁLISIS**
```
→ Motor paso a paso 2: bajar plataforma con NPK + microscopio
→ Posicionar plataforma debajo del tornillo
→ Motor DC ON brevemente para depositar muestra en plataforma
→ Estado: MUESTRA LISTA PARA ANÁLISIS
```

**Tiempo estimado:** 20-30 segundos

---

## 🧪 FASE 3: ANÁLISIS ON-BOARD

### 3.1 Análisis con Sensor NPK (ESP32)

**Sensor:** NPK Soil Sensor  
**Interfaz:** UART/RS485  
**Tiempo de lectura:** 5-10 segundos

```python
# ESP32 toma lectura automática
→ Leer sensor NPK
→ Obtener: N (mg/kg), P (mg/kg), K (mg/kg)
→ Enviar datos a Jetson Nano vía Serial/UART
```

**Datos obtenidos:**
- **Nitrógeno (N):** Indicador de materia orgánica
- **Fósforo (P):** Indicador de fertilidad
- **Potasio (K):** Indicador de composición mineral

### 3.2 Análisis Espectroscópico (ESP32)

**Sensor:** AS7265x (18 canales espectrales)  
**Interfaz:** I2C  
**Rango:** 410-940 nm (UV-VIS-NIR)  
**Tiempo de lectura:** 10-15 segundos

```python
# ESP32 lee AS7265x (18 canales: UV, VIS, NIR)
→ Capturar espectro completo (410-940 nm)
→ Detectar firmas de:
   - Clorofila (si hay vida)
   - Materia orgánica
   - Minerales (óxidos de hierro, etc.)
→ Enviar espectro a Jetson Nano
```

**Capacidades de detección:**
- ✅ **DETECCIÓN DE VIDA:** Firmas de clorofila, carotenoides
- ✅ **COMPOSICIÓN MINERAL:** Óxidos, carbonatos
- ✅ **MATERIA ORGÁNICA:** Compuestos orgánicos

### 3.3 Análisis con Microscopio (Jetson Nano)

**Hardware:** Microscopio Digital USB  
**Resolución:** Variable (ajustar según modelo)  
**Magnificación:** 50x-1000x típicamente

```python
# Jetson controla microscopio USB
→ Capturar imágenes de muestra (varias magnificaciones)
→ Buscar:
   - Estructuras celulares
   - Patrones de vida microbiana
   - Características texturales del suelo
   - Cristales minerales
→ Guardar imágenes con timestamp
```

**⏱️ Tiempo total análisis:** ~5-10 minutos

---

## 📦 FASE 4: ALMACENAMIENTO EN CACHE

### 4.1 Requisitos del Cache (según reglas URC)

- ✅ Muestra debe ser ≥ **5 gramos**
- ✅ Profundidad: porción de **10 cm hacia abajo**
- ✅ **Sellado** para prevenir:
  - Contaminación
  - Derrames (no-spill policy)
- ✅ **Removible en <5 minutos** al llegar a C2

### 4.2 Proceso de transferencia

```
→ Motor paso a paso 2: mover plataforma a posición de transferencia
→ (Mecanismo manual o motorizado) transferir muestra a contenedor cache
→ Asegurar sellado del contenedor
→ Estado: CACHE LISTO PARA TRANSPORTE
```

**Diseño del cache:**
- Contenedor hermético
- Fácil apertura para jueces
- Etiquetado con número de sitio
- Integrado con tornillo de Arquímedes

---

## 📊 FASE 5: REGISTRO Y REPORTE

### 5.1 Generación automática de reporte (Jetson Nano)

**Formato:** JSON + PDF  
**Almacenamiento:** Local + backup

```json
{
  "sitio": 1,
  "timestamp": "2026-06-15T14:32:00Z",
  "coordenadas": {
    "lat": 38.4056,
    "lon": -110.7919,
    "elevacion": 1380.5,
    "precision": 2.3
  },
  "imagenes": {
    "panorama": "site1_pano.jpg",
    "closeup": "site1_close.jpg",
    "estratigrafia": "site1_strat.jpg",
    "microscopio": ["site1_micro_1.jpg", "site1_micro_2.jpg"]
  },
  "analisis": {
    "npk": {
      "N": 45,
      "P": 12,
      "K": 230,
      "unidad": "mg/kg"
    },
    "espectro": {
      "clorofila_detect": false,
      "materia_organica": "bajo",
      "firma_mineral": "oxido_hierro",
      "raw_data": [...]
    },
    "microscopio": {
      "estructuras_celulares": false,
      "cristales_minerales": true,
      "descripcion": "Partículas irregulares, oxidación visible"
    },
    "profundidad_muestra": 12.5,
    "masa_estimada": 8.2
  },
  "interpretacion": "Sitio con bajo contenido orgánico, sin evidencia clara de vida. Presencia de óxidos de hierro sugiere condiciones oxidativas. Textura similar a regolito marciano simulado."
}
```

### 5.2 Visualización en interfaz

**Dashboard en tiempo real muestra:**
- ✅ Valores NPK actualizados
- ✅ Gráfica espectral (18 canales)
- ✅ Vista de microscopio en vivo
- ✅ Estado de la secuencia
- ✅ Progreso de profundidad

---

## 🔄 REPETIR PARA SITIO 2

**Requisitos URC:**
- Evaluar **al menos 2 sitios**
- Tomar muestra de **1 sitio mínimo** para el cache
- Tiempo total: **20-30 minutos** por sitio

**Estrategia recomendada:**
1. **Sitio 1:** Análisis completo + cache
2. **Sitio 2:** Análisis completo sin cache (comparación)

---

## 🏁 FASE 6: RETORNO Y ENTREGA

### 6.1 Retorno a estación C2
- Navegación autónoma de regreso
- Cache asegurado en rover
- Datos almacenados localmente

### 6.2 Entrega de cache
- **Tiempo límite:** <5 minutos desde llegada
- Operador extrae cache del rover
- Entrega a jueces físicamente

### 6.3 Discusión con jueces

**El operador debe explicar (incluso si falló la misión):**

#### Aspectos técnicos:
- ✅ Perfil estratigráfico observado
- ✅ Resultados de NPK y espectrómetro
- ✅ Imágenes de microscopio y análisis
- ✅ Método para asegurar profundidad de 10cm
- ✅ Control de contaminación y no-spill

#### Aspectos científicos:
- ✅ Razonamiento de selección de sitios
- ✅ Evidencia (o falta) de agua en perfil geológico
- ✅ Potencial de habitabilidad para vida microbiana
- ✅ Comparación con ambientes terrestres análogos
- ✅ **Aplicabilidad a Marte**

#### Scoring (según reglas URC):
- Exhaustividad de la investigación (panoramas, selección de sitios)
- Calidad del análisis on-board (detección de vida, segunda capacidad)
- Calidad de la muestra retornada (peso, profundidad, sin contaminación)
- Conocimiento científico de astrobiología

---

## 📈 ESTIMACIÓN DE TIEMPOS

| Fase | Actividad | Tiempo Estimado |
|------|-----------|-----------------|
| 1 | Documentación fotográfica | 2-3 min |
| 2 | Recolección de muestra | 3-5 min |
| 3 | Análisis on-board | 5-10 min |
| 4 | Almacenamiento en cache | 1-2 min |
| 5 | Registro y reporte | 1 min (automático) |
| **TOTAL POR SITIO** | | **12-21 min** |
| **2 SITIOS + RETORNO** | | **30-45 min** |

**Tiempo disponible URC:** 20-30 minutos  
**⚠️ Optimización necesaria:** Paralelizar tareas cuando sea posible

---

