| Categoría | Comando |	Parámetros |	Descripción |
|------------|---------|-------------|-------------|
|Sistema |	CMD:PING	-	Test conexión
| |CMD:STATUS |	-	| Estado general |
| | CMD:STOP |	-	| Parada emergencia (todos los motores) |
| | CMD:RESET |	-	| Reset sistema |
|Taladro | CMD:DRILL:ON:<vel> | 0-100 | Encender (perforar) |
| | CMD:DRILL:REV:<vel> | 0-100 | Reversa (extraer) |
| | CMD:DRILL:OFF |	-	| Apagar |
| | CMD:DRILL:SPEED:<vel> | 0-100 | Cambiar velocidad |
| | CMD:DRILL:STATUS |	-	| Estado actual |
|Profundidad | CMD:DEPTH:ABS:<mm> | mm | Posición absoluta |
| | CMD:DEPTH:REL:<mm> | ±mm | Movimiento relativo |
| | CMD:DEPTH:JOG:DOWN |	-	| Bajar continuo |
| | CMD:DEPTH:JOG:UP |	-	| Subir continuo |
| | CMD:DEPTH:JOG:STOP |	-	| Detener JOG |
| | CMD:DEPTH:SPEED:<vel> | mm/s | Velocidad |
| | CMD:DEPTH:ACCEL:<acc> | mm/s² | Aceleración |
| | CMD:DEPTH:POS |	-	| Leer posición |
| | CMD:DEPTH:HOME |	-	| Homing |
| | CMD:DEPTH:ZERO |	-	| Set cero actual |
| | CMD:DEPTH:LIMIT:<mm> | mm | Límite máximo |
|Plataforma | CMD:PLATFORM:ABS:<mm> | mm | Posición absoluta |
| | CMD:PLATFORM:REL:<mm> | ±mm | Movimiento relativo |
| | CMD:PLATFORM:JOG:DOWN |	-	| Bajar continuo |
| | CMD:PLATFORM:JOG:UP |	-	| Subir continuo |
| | CMD:PLATFORM:JOG:STOP |	-	| Detener JOG |
| | CMD:PLATFORM:SPEED:<vel> | mm/s | Velocidad |
| | CMD:PLATFORM:ACCEL:<acc> | mm/s² | Aceleración |
| | CMD:PLATFORM:POS |	-	| Leer posición |
| | CMD:PLATFORM:HOME |	-	| Homing |
| | CMD:PLATFORM:ZERO |	-	| Set cero actual |
| | CMD:PLATFORM:LIMIT:<mm> | mm | Límite máximo |
|Sensores | CMD:READ:NPK |	-	| Leer NPK |
| | CMD:READ:SPECTRO |	-	| Leer espectrómetro |