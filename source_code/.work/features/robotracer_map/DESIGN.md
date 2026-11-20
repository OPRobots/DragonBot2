> Documento legado importado desde `wip/robotracer-map-2026-11-20`. No es el contrato activo; el plan nuevo vive en `ROADMAP.md`.

# ROADMAP — Mapa de Robotracer y persistencia en EEPROM (DragonBot2)

> Estado: **documento vivo**. Marcar `[x]` a medida que se completen las tareas.
> Objetivo: implementar la fase **EXPLORE** de Robotracer para construir un mapa fiable de la
> pista (rectas, curvas, radios y cruces), persistirlo en la flash interna emulando EEPROM y
> poder lanzar **RUN** después de apagar el robot y la SRAM, reutilizando ese mapa.
>
> Referencias: reglamento NTF de Robotracer, `.work/features/odometry/ROADMAP.md`,
> `source_code/src/robotracer.c`, `source_code/src/sensors.c`, `source_code/src/odometry.c`,
> `source_code/src/sram.c`, `source_code/src/eeprom.c` y el patrón de persistencia de
> **ZoroBot3** (`source_code` de ZoroBot3: `eeprom.c`, `eeprom.h`, `floodfill.c`).

> **Decisiones cerradas** (ver §12): D1…D31. Cualquier cambio de alcance debe reflejarse en
> §12 y en las fases afectadas.
>
> **Amend 2026-11-18 — trayectoria densa para suavizado:** además del mapa de sectores se
> persistirá una trayectoria densa `x/y/θ` y una tabla de anclas en las marcas, en un sector
> de flash independiente. Ver §16. Esta ampliación no cambia el mapa de sectores ni el uso
> actual de RUN.

---

## 1. Objetivos y alcance

### 1.1 Objetivo principal

Construir, durante una vuelta de exploración (`SPEED_EXPLORE`), un **mapa por sectores** del
circuito:

- Dónde empieza y termina la vuelta: **START** y **END** (marcas derechas).
- Dónde están las **rectas** y las **curvas** (marcas izquierdas = cambios de curvatura).
- Longitud, dirección y **radio/diámetro** de cada sector.
- Posición de los **cruces** (flag por sector), sin confundirlos con marcas.
- Trayectoria odométrica completa desde START hasta END.
- **Trayectoria densa `x/y/θ`** y anclas en START/END/marcas de sector para el futuro
  algoritmo de suavizado (atajos, zig-zag → recta/curva, reposicionamiento en marcas).

El mapa y la trayectoria densa deben quedar guardados en la **flash interna** (EEPROM emulada)
y sobrevivir a un corte total de alimentación, incluida la SRAM externa. En una sesión
posterior, **RUN** debe cargar el mapa y usarlo para planificar la velocidad por curva, sin
necesidad de volver a explorar. La trayectoria densa queda disponible para el suavizado previo
a las resoluciones.

### 1.2 Alcance de esta primera implementación

Incluido:

- Fase **EXPLORE** completa: lanzamiento, START, sectores, END, frenada, parada y guardado.
- Persistencia del mapa en EEPROM con checksum, versión y huella de calibración.
- Detección robusta de marcas y rechazo de cruces.
- Clasificación STRAIGHT/TURN y estimación de radio/diámetro.
- Registro de eventos y sectores en SRAM para análisis offline.
- Carga del mapa y bloqueo de RUN si no hay mapa válido.
- Herramienta offline de parseo, validación y visualización.
- Persistencia de trayectoria densa (1 cm) y anclas en sector de flash independiente.
- API de guardado/carga/volcado de trayectoria; el volcado **no se conecta aún al menú**.

Fuera de alcance en esta primera fase:

- Ajuste fino de la política de velocidad en RUN (frenada anticipada, `a_lat_max`, etc.).
  Se deja la interfaz preparada y una primera versión simple.
- Media de varios mapeos (fase futura, ver §13).
- Fusión online mapa ↔ odometría, SLAM o corrección absoluta con línea.

### 1.3 Criterios de aceptación globales

- [ ] Un EXPLORE completo produce un mapa con:
  - primer y último sector STRAIGHT,
  - suma de giro ≈ ±3600 ddeg (una vuelta),
  - cierre START→END ≈ `(-1000, 0, 0)` mm dentro de tolerancia,
  - nº de sectores coherente con las marcas izquierdas.
- [ ] El mapa se guarda automáticamente al terminar, con el robot parado.
- [ ] Tras apagar robot y SRAM, el mapa se carga y RUN puede arrancar.
- [ ] Un EXPLORE abortado o inválido no sobrescribe un mapa anterior válido.
- [ ] Los cruces no generan sectores ni START/END falsos.
- [ ] El registro SRAM permite reconstruir y validar el mapa offline.

---

## 2. Hechos de hardware y reglamento

### 2.1 Pista y marcas (NTF Robotracer)

| Elemento | Dato |
|---|---|
| Superficie | negra, línea blanca de **19 mm** |
| Longitud máxima | **60 m** |
| Curvas | arcos de circunferencia, radio mínimo **100 mm** |
| Cambio de curvatura | separación mínima **100 mm** |
| Cruces | 90° ± 5°, con **100 mm de recta** antes y después |
| Marcas START/END | a la **derecha**, separadas **1 m** |
| Marcas de sector/corner | a la **izquierda**, en **cada cambio de curvatura** |
| Tamaño de marca | **19 mm** en el sentido de avance × **40 mm** laterales |
| Distancia de la marca a la línea | ≈ **40 mm** |
| Vueltas | una sola vuelta START→END |

Consecuencias:

- Todas las marcas son **iguales**; el lado (izquierdo/derecho) es la única codificación.
- El tipo STRAIGHT/TURN y el radio **no** vienen codificados en la marca: se deducen de la
  odometría entre marcas.
- La zona de salida/meta es recta y contiene START y END; la vuelta grabada es el circuito
  completo menos el tramo de 1 m entre END y START.

### 2.2 Sensores de marca

Según PCB y netlist, y confirmado por el usuario:

| Índice | Sensor | Lado | Posición |
|---:|---|---|---|
| 0 | `SML1` | izquierda | delantero |
| 1 | `SML2` | izquierda | trasero |
| 2 | `SMR1` | derecha | delantero |
| 3 | `SMR2` | derecha | trasero |

- Separación delantero-trasero ≈ **22 mm**.
- Sensores laterales a ≈ **47 mm** del centro.
- **Adelanto del array de línea** respecto a los sensores de marca delanteros ≈ **120 mm**
  (medido en banco, 2026-11-20). Es la base de la ventana de bloqueo de marcas en cruces
  (§5.4).
- API actual: `is_mark_sensor_left()` = OR de 0/1; `is_mark_sensor_right()` = OR de 2/3.
- Para el mapa se usará el sensor **delantero** como referencia temporal y el trasero como
  validación/confirmación.
- La marca de 19 mm a 4000 mm/s dura ≈ 4,75 ms; a 1 kHz hay 4–5 muestras. El debounce debe
  ser corto.

### 2.3 Sensores de línea

- 24 sensores frontales, array curvado.
- `line_sensors_update_position()` ya calcula `sensors_unfiltered_line_count`, que sirve para
  detectar ensanche por cruce.
- La posición de línea se usa para el control; no se usará para estimar el radio del sector
  (se usará la odometría).
- Durante un cruce se probará a **congelar la posición de línea** para no girar hacia la línea
  transversal.

### 2.4 Odometría, scheduler y logs

- SysTick a 8 kHz, 8 slots → cada tarea a **1 kHz**.
- `odometry_update()` en el slot MPU/BMP, con EKF de 6 estados.
- Convención: `+x` avance, `+y` izquierda, `θ` CCW-positivo.
- Logs actuales en SRAM externa: control y odometría cada **10 mm** (perfil normal).
- El log de odometría ya contiene `pos_x`, `pos_y`, `angle`, `line_offset`, `slip`, etc.
- `sram_log_set_paused(true)` también detiene `odometry_update()` en el SysTick: **no usar
  pause global** para desactivar el registro; usar un gate específico.

### 2.5 EEPROM emulada

- STM32F405 sin EEPROM dedicada.
- Sector flash **11**, base `0x080E0000`, tamaño **128 KB** → configuración + mapa de sectores.
- Sector flash **10**, base `0x080C0000`, tamaño **128 KB** → trayectoria densa + anclas.
- La EEPROM actual de DragonBot2 **no tiene checksum** y guarda `int16_t eeprom_data[]`.
- ZoroBot3 usa checksum aditivo y guarda el laberinto con `eeprom_set_data` + `eeprom_save`.
- **Reserva del sector 10:** decisión D28. Se hará solo con `board_upload.maximum_size =
  786432` en `platformio.ini`, sin linker script propio, por simplicidad. El linker generado
  sigue declarando 1024K; la reserva es **por convención** y se acepta el riesgo porque el
  firmware actual ocupa 70,1 KB. Ver §16.6.

---

## 3. Estado actual del código (as-is)

### 3.1 `robotracer.c`

- `robotracer_start()` hace:
  - rampa de ventilador,
  - activación de corrección de línea solo si `fan_speed > 0`,
  - `reset_encoders()`,
  - `odometry_reset()`,
  - **inicio progresivo bloqueante** de 100 mm a 500 mm/s,
  - salto a `get_kinematics().linear_speed`.
- `robotracer_loop()` está vacío.
- No existe detección de marcas, START/END, sectores, cruces, mapa, parada por END ni
  persistencia.

### 3.2 Problemas detectados que hay que corregir

| # | Problema | Impacto |
|---|---|---|
| P1 | El inicio progresivo es bloqueante y no procesa marcas. Si START está a <10 cm, se pierde. | Alto |
| P2 | La corrección de línea solo se activa si hay ventilador. | Medio |
| P3 | `set_race_started(false)` resetea la odometría; un aborto pierde la pose para el log. | Medio |
| P4 | No hay gate de registro: los logs empiezan antes de START y no se cortan en END. | Alto |
| P5 | No existen getters individuales de los 4 sensores de marca. | Alto |
| P6 | No hay métricas de ensanche de línea ni estado de cruce. | Alto |
| P7 | No hay checksum en EEPROM ni validación de datos. | Alto |
| P8 | `eeprom_save()` borra 128 KB y bloquea ~1–2 s; no se puede llamar desde la ISR ni con el robot moviéndose. | Alto |

### 3.3 Lo que ya sirve

- Odometría EKF a 1 kHz con reset de pose.
- `line_offset` y detección de `slip`.
- Logs SRAM con volcado diferido y ring buffer.
- Menu/RC5 y LEDs de estado.
- Estructura de EEPROM con `eeprom_set_data`/`eeprom_get_data`.
- Calibraciones de sensores, escala de rueda y separación.

---

## 4. Arquitectura objetivo

### 4.1 Reparto de responsabilidades

| Módulo | Responsabilidad |
|---|---|
| `sensors.c/h` | Estado individual de las 4 marcas; contador/span/máscara de sensores de línea activos; detección de cruce con histéresis; congelación opcional de la posición de línea. |
| `robotracer.c/h` | FSM de EXPLORE/RUN, detección de marcas, snapshots, acumuladores de sector, clasificación, mapa live, LEDs de estado. |
| `robotracer_map.c/h` | Structs runtime/persistentes, pack/unpack, validación, save/load/clear EEPROM, huella de calibración, impresión del mapa. |
| `control.c/h` | Gate `set_log_recording(bool)` para control/odometría; no resetear encoders en START. |
| `odometry.c/h` | Opcional: `odometry_set_pose()` para fijar el origen exacto en el flanco de START. |
| `eeprom.c/h` | Checksum global, layout nuevo, load/save del bloque de mapa, backup/restore. |
| `sys_tick.c` | Tick determinista de Robotracer a 1 kHz si se decide integrarlo en el slot CONTROL. |
| `debug.c` | Volcado de los nuevos logs SRAM y del mapa persistido. |
| `tools/parse_robotracer_log.py` | Parseo, tabla de sectores, gráficas, validación de cierre y exportación. |

### 4.2 API propuesta

`robotracer.c/h`:

```c
void robotracer_start(void);
void robotracer_loop(void);
void robotracer_tick(void);          /* 1 kHz, si se integra en SysTick */
bool robotracer_is_explore(void);
```

`robotracer_map.c/h`:

```c
bool robotracer_map_is_valid(void);
const robotracer_map_t *robotracer_map_get(void);
bool robotracer_map_save_from_live(const robotracer_live_map_t *live);
bool robotracer_map_load_from_eeprom(void);
void robotracer_map_clear_eeprom(void);
void robotracer_map_print(void);
```

`control.c/h`:

```c
void set_log_recording(bool enabled);
bool is_log_recording(void);
```

`odometry.c/h` (opcional):

```c
void odometry_set_pose(float x, float y, float theta);
```

`eeprom.c/h`:

```c
#define DATA_INDEX_ROBOTRACER_MAP ...
#define ROBOTRACER_MAP_WORDS ...
#define DATA_CHECKSUM_INDEX ...
#define DATA_TOTAL_WORDS ...
```

### 4.3 Integración temporal

Recomendación: ejecutar la lógica crítica de marcas/mapa a **1 kHz determinista** desde el
slot `SYS_TICK_SLOT_CONTROL`, después de `control_loop()`, para tener odometría y línea frescas:

```
slot 1: update_encoder_readings() + line_sensors_update_position()
slot 2: lsm6dsr_update() + odometry_update()
slot 3: control_loop() + robotracer_tick()
```

`robotracer_loop()` en `main` se reserva para acciones no críticas y, sobre todo, para el
**guardado EEPROM bloqueante** cuando el robot ya está parado.

---

## 5. Lógica funcional

### 5.1 Máquina de estados

```
IDLE
 └─ robotracer_start()
     ├─ FAN            ventilador; robot parado
     ├─ LAUNCH         100 mm a 500 mm/s (no bloqueante)
     ├─ SEEK_START     velocidad del perfil, esperando marca derecha
     ├─ EXPLORE/RUN    desde START hasta END
     │    ├─ marca izquierda → cierra sector y abre el siguiente
     │    └─ marca derecha   → END
     ├─ STOP_DECEL     decelera hasta 500 mm/s
     ├─ STOP_CREEP     100 mm a 500 mm/s
     ├─ STOPPED        parada real
     ├─ SAVE_MAP       guardado EEPROM (solo EXPLORE y si procede)
     ├─ FINISHED       set_race_started(false)
     └─ ERROR/ABORT    timeout, saturación, pérdida de línea
```

Reglas:

- **START** = primera marca válida derecha.
- **END** = siguiente marca válida derecha.
- **Una vuelta**: límite de distancia (`~70 m`) y tiempo (`~180 s`); si END no aparece, parar.
- **EXPLORE** = `menu_run_get_speed() == SPEED_EXPLORE`.
- **RUN** = cualquier otra velocidad; usa mapa cargado.
- En START: `odometry_reset()`, origen del mapa (0,0,0), activar registro, abrir sector 0
  como STRAIGHT.
- En END: cerrar último sector (forzado STRAIGHT), escribir evento END, desactivar registro.
- No se resetean los encoders en START; solo la pose de odometría, para no romper los
  triggers de log ni los deltas de velocidad.
- Si START aparece durante LAUNCH: pasar inmediatamente a la velocidad del perfil (D4).

### 5.2 Inicio progresivo

- 100 mm a **500 mm/s**.
- Si START se detecta antes de completar los 100 mm, se pasa ya a `get_kinematics().linear_speed`.
- Debe ser **no bloqueante** para no perder marcas.
- La corrección de línea se activa siempre al arrancar Robotracer.

### 5.3 Detección de marcas

Algoritmo por lado:

1. Leer los 4 sensores de marca individuales.
2. `mark_left = SML1 || SML2`; `mark_right = SMR1 || SMR2`.
3. Debounce de 2–3 muestras a 1 kHz.
4. Detectar flanco de subida.
5. Holdoff por lado de ~50 mm para no contar dos veces la misma marca.
6. Guardar candidato con:
   - timestamp,
   - pose de odometría,
   - distancia acumulada,
   - máscara de los 4 sensores,
   - estado de cruce,
   - snapshot de acumuladores del sector.
7. Rechazo de cruce (implementado en `robotracer.c`):
   - si `is_line_crossing()` → descartar y desarmar ambos lados;
   - si hay marca bilateral en la misma muestra → descartar y desarmar ambos lados;
   - desde `CROSSING_ENTER` se ignoran las marcas durante
     `RR_CROSSING_MARK_BLANK_MM` = adelanto del array (120 mm) + ancho de línea (20 mm) +
     margen (20 mm) = **160 mm**;
   - una marca desarmada solo se rearma cuando su sensor vuelve a estar libre, de modo que
     tras el cruce el primer evento es siempre un flanco limpio.
8. El sensor delantero da el tiempo del evento; el trasero confirma que la marca es real.
9. La frontera del sector se toma del **snapshot** en el flanco, no de la pose de confirmación.

Pendiente del diseño original (no implementado):

- confirmación diferida de 8–10 ms con candidato;
- ventana bilateral de ±20 mm (ahora se compara en la misma muestra de 1 kHz);
- log `MARK_REJECTED` con motivo y distancia.

Eventos:

- Derecha: START (primera), END (segunda).
- Izquierda: SECTOR_MARK.
- Cruce: CROSSING_ENTER/EXIT (solo para log/flag, no para mapa persistente).
- Rechazos: opcional en debug (`MARK_REJECTED` con motivo).

### 5.4 Cruces

Detección combinada:

- **Coincidencia bilateral**: marcas izquierda y derecha activas en la misma muestra de 1 kHz.
- **Ensanche de línea**: contar sensores activos y span (último índice − primero).
  - Línea normal: ~4–6 sensores.
  - Cruce: ~10–15, repartidos en varios grupos.
  - Umbral inicial: `active_count >= 9` o `span >= 12`.
- **Histéresis**: 2 ciclos para entrar y 5 para salir en `sensors.c` (≈2,5 mm a 500 mm/s).
  Solo se usa para congelar `line_position`; **no** es el margen de las marcas.

Durante el cruce:

- se ignoran marcas laterales,
- se congelan `line_position` (D7) y la posición de línea del control,
- se marca `has_crossing` en el sector,
- se registran enter/exit en SRAM.

#### Ventana de bloqueo de marcas (D30)

El array frontal va **120 mm por delante** de los sensores de marca, así que detecta el cruce
mucho antes de que la línea transversal pase por las marcas. La histéresis de 5 ciclos no
cubre ese desfase: a 500 mm/s son 2,5 mm. Por eso se añade una ventana de distancia anclada
al **flanco de entrada** del cruce:

```
posición del array (encoder), desde ENTER:
  ENTER c0 ─────────── D = 160 mm ──────────────► fin del bloqueo
  marcas ven c0 ────── L = 120 mm ──────────────►
  marcas ven c1 ────── L + W = 140 mm ──────────►
  margen tras el cruce = D − (L + W) = 20 mm
```

- `D = RR_MARK_ARRAY_LEAD_MM (120) + RR_CROSSING_LINE_WIDTH_MM (20) +
  RR_CROSSING_MARK_MARGIN_MM (20) = 160 mm`.
- Mientras dura la ventana, ambos lados se **desarman**. Una marca desarmada solo se rearma
  cuando su sensor vuelve a estar libre.
- La ventana no se reinicia si ya está activa: un ENTER espurio dentro de la ventana no la
  alarga.
- `crossing_now` sigue actuando como suelo: si el cruce dura más de 160 mm, se sigue
  ignorando hasta que el array se normalice.
- No se aplica antes de START (`RR_STATE_LAUNCH`/`SEEK_START`): una cinta de salida ancha
  podría comerse el START. Ahí solo actúa la supresión instantánea.

Coste asumido: en tiempo de marcas la ventana ciega `D − L = 40 mm` **después** del cruce y
`L = 120 mm` **antes**. El lado posterior queda cubierto por la regla de 100 mm de recta tras
el cruce. El anterior no: una frontera de sector a 100 mm antes del cruce caería dentro de la
zona ciega. Si eso ocurre en pista, la alternativa es sustituir la ventana larga por una
ventana bilateral con histéresis (detectar la línea transversal con las marcas, no con el
array), que no ciega marcas normales.

No se guarda una lista de cruces en EEPROM: solo el flag por sector (D17).

### 5.5 Sectores

- Frontera = marca izquierda válida.
- Sector 0: START → primera marca izquierda, forzado **STRAIGHT**.
- Último sector: última marca izquierda → END, forzado **STRAIGHT**.
- Sectores intermedios: clasificación por odometría.

Acumuladores por sector (1 kHz):

- `sum_ds`: longitud recorrida.
- `sum_dtheta`: cambio de rumbo firmado.
- Pose de entrada/salida.
- Cuerda (`chord`) entre entrada y salida.
- `slip_count`.
- Flag de cruce.
- Nº de muestras.

Clasificación:

- `Δθ = sum_dtheta`.
- `R_avg = sum_ds / |Δθ|` si `|Δθ|` es significativo.
- `R_chord = chord / (2·sin(|Δθ|/2))` como comprobación.
- **STRAIGHT** si `|Δθ| < 0.05 rad` o `R_avg > 8000 mm`.
- **TURN** en caso contrario.
- Dirección = signo de `Δθ` (positivo = izquierda).
- Diámetro = `2R` (se deriva; no se persiste).
- Flags de baja confianza si `R_avg` y `R_chord` discrepan, hay slip o faltan muestras.
  (La métrica de ruido lateral se retiró; ver D31 y Fase 10.)

### 5.6 Frenada y parada final

- Al detectar END:
  - congelar mapa y desactivar registro,
  - pasar a `STOP_DECEL`.
- Decelerar hasta **500 mm/s** usando el `break_accel` del perfil (D5).
- Cuando se alcanza la velocidad lenta, recorrer **100 mm**.
- Pasar a velocidad 0 y esperar parada real.
- Límite duro de seguridad: no recorrer más de ~800 mm desde END (debe quedar dentro del
  área de salida/meta de 1 m).
- Tras la parada, guardar mapa si procede.

### 5.7 Abortos

- Pérdida de línea, saturación de motor, timeout de START, timeout de vuelta o parada
  manual:
  - detener robot,
  - no guardar mapa,
  - conservar el mapa anterior,
  - registrar evento ABORT con la última pose cacheada,
  - LEDs de error.

`set_race_started(false)` resetea la odometría; por eso hay que cachear la última pose en el
módulo Robotracer antes de llamarlo.

---

## 6. Modelo de datos

### 6.1 Mapa runtime (RAM)

```c
#define RR_MAX_SECTORS 256

typedef enum {
  RR_SECTOR_INVALID = 0,
  RR_SECTOR_STRAIGHT = 1,
  RR_SECTOR_TURN = 2,
} rr_sector_type_t;

typedef struct {
  uint16_t index;
  uint8_t type;
  int8_t direction;          /* +1 izquierda, -1 derecha, 0 recta */
  uint16_t flags;

  float entry_x, entry_y, entry_theta;
  float exit_x, exit_y, exit_theta;

  float length_mm;
  float heading_change_rad;
  float radius_mm;
  float chord_mm;

  uint32_t entry_distance_mm;
  uint16_t samples;
  uint16_t slip_count;
} rr_sector_t;

typedef struct {
  bool valid;
  uint16_t sector_count;
  float total_length_mm;
  float total_heading_rad;
  float closure_x_mm;
  float closure_y_mm;
  float closure_theta_rad;
  rr_sector_t sectors[RR_MAX_SECTORS];
} robotracer_map_t;
```

Estimación de RAM: ~64 bytes/sector × 256 ≈ **16 KB**. Aceptable; se verificará en el build.

### 6.2 Mapa persistente (EEPROM)

Todos los campos son de 16 bits para encajar en `int16_t eeprom_data[]`.
Unidades:

- longitudes, radios, distancias y cuerdas: **mm**;
- posiciones: **cm**;
- ángulos: **0.1° (ddeg)**.

#### Cabecera

| Campo | Tipo | Unidad | Notas |
|---|---|---|---|
| `magic` | `uint16` | — | p. ej. `0x5252` |
| `version` | `uint16` | — | versión del formato |
| `valid` | `uint16` | — | 1 = mapa utilizable |
| `sector_count` | `uint16` | — | 1…256 |
| `total_length_mm` | `uint16` | mm | máx. 65 535 |
| `total_heading_ddeg` | `int16` | 0.1° | ≈ ±3600 |
| `closure_x_mm` | `int16` | mm | pose final vs START |
| `closure_y_mm` | `int16` | mm | idem |
| `closure_theta_ddeg` | `int16` | 0.1° | idem |
| `start_goal_length_mm` | `uint16` | mm | 1000 |
| `wheel_scale_x100` | `int16` | µm/tick×100 | huella de calibración |
| `wheel_separation_x100` | `int16` | mm×100 | huella de calibración |
| `sample_count` | `uint16` | — | reservado para media futura |
| `flags` | `uint16` | — | cierre válido, incompleto, etc. |

#### Sector persistente

| Campo | Tipo | Unidad |
|---|---|---|
| `length_mm` | `uint16` | mm |
| `entry_distance_mm` | `uint16` | mm |
| `entry_x_cm`, `entry_y_cm` | `int16` | cm |
| `entry_theta_ddeg` | `int16` | 0.1° |
| `exit_x_cm`, `exit_y_cm` | `int16` | cm |
| `exit_theta_ddeg` | `int16` | 0.1° |
| `heading_change_ddeg` | `int16` | 0.1° |
| `radius_mm` | `uint16` | mm; 0 = recta |
| `chord_mm` | `uint16` | mm |
| `reserved0` | `uint16` | reservado (ex `line_rms_mm`, D31) |
| `slip_count` | `uint16` | — |
| `flags` | `uint16` | tipo, dirección, recta forzada, cruce, confianza |
| `reserved` | `uint16` | — |

Tamaño aproximado: 32 bytes/sector × 256 ≈ **8 KB**, más cabecera. Cabe de sobra en 128 KB.

### 6.3 Flags de sector

| Bit | Significado |
|---:|---|
| 0 | TURN (0 = STRAIGHT) |
| 1 | Dirección izquierda |
| 2 | Recta forzada (sector 0 / último) |
| 3 | Cruce dentro del sector |
| 4 | Baja confianza |
| 5 | Slip detectado |
| 6 | `R_avg`/`R_chord` inconsistentes |
| 7 | Muestra insuficiente |
| 8–15 | Reservados |

### 6.4 Logs SRAM (no persistentes)

Nuevos tipos:

- `SRAM_TYPE_ROBOTRACER_EVENT = 0x07`
- `SRAM_TYPE_ROBOTRACER_SECTOR = 0x08`

Evento:

```
timestamp_ms, event, side, sensor_mask, sector_index,
distance_mm, pos_x, pos_y, angle, speed_mm_s
```

Sector:

```
timestamp_ms, index, type, direction, flags, samples, slip_count,
entry_distance_mm, entry_x, entry_y, entry_theta,
exit_x, exit_y, exit_theta, length_mm, heading_change,
radius_mm, chord_mm
```

- Actualizar `sram_log_t`, `sram_expected_payload_size`, `sram_print_logs` y `debug.c`.
- `SRAM_LOG_MAX_PAYLOAD` = 80 bytes; el struct de sector debe caber o reducirse.
- El mapa persistente no depende de estos logs.

> **Nota (amend §16):** la trayectoria densa y sus anclas se guardan aparte, en el sector 10,
> y no forman parte de `robotracer_map_persist_t` ni del checksum de configuración/mapa.

---

## 7. Persistencia en EEPROM

### 7.1 Layout

En `eeprom.h`:

```c
#define DATA_INDEX_ROBOTRACER_MAP (DATA_INDEX_MARK_SENSORS_THR + MARK_SENSORS_DATA_LENGTH)
#define ROBOTRACER_MAP_WORDS      (sizeof(robotracer_map_persist_t) / 2)
#define DATA_LENGTH               (... + ROBOTRACER_MAP_WORDS)
#define DATA_CHECKSUM_INDEX       DATA_LENGTH
#define DATA_TOTAL_WORDS          (DATA_LENGTH + 1)
```

- El bloque de mapa va **después** de las calibraciones actuales: no se mueven los índices
  existentes.
- `DATA_LENGTH` y `DATA_TOTAL_WORDS` se usan en `eeprom_save`, `eeprom_load`, backup y
  restore.
- `static_assert` de tamaño y de que el índice del mapa + tamaño no se solapa con el
  checksum.

### 7.2 Checksum

- Checksum aditivo con complemento a 2, estilo ZoroBot3:

```c
checksum = -Σ(data[0..DATA_LENGTH-1]);
// válido si Σ(data[0..DATA_TOTAL_WORDS-1]) == 0 && !todo_ceros
```

- Se calcula en `eeprom_save()` y se valida en `eeprom_load()`.
- Si falla: warning, no usar datos corruptos.
- Además, el mapa tiene `magic` y `version` para invalidarlo sin perder la configuración.

### 7.3 Guardado

Secuencia:

1. END detectado.
2. Cerrar último sector y congelar mapa live.
3. Desactivar registro de odometría/control.
4. Decelerar, recorrer 100 mm y parar.
5. Validar mapa:
   - `sector_count` 1…256,
   - primer y último sector STRAIGHT,
   - suma de longitudes coherente,
   - `total_heading ≈ ±3600 ddeg`,
   - cierre START→END ≈ `(-1000, 0, 0)` mm,
   - calibración actual compatible.
6. Si es válido y el modo es "guardar":
   - `robotracer_map_pack()` → struct persistente,
   - `eeprom_set_data(DATA_INDEX_ROBOTRACER_MAP, ...)`,
   - `eeprom_save()`,
   - lectura de verificación/checksum,
   - LED/color de confirmación.
7. `set_race_started(false)`.

Condiciones:

- **Solo con el robot parado.**
- **Fuera de la ISR**: `eeprom_save()` bloquea ~1–2 s.
- **Solo si EXPLORE completa y valida**; aborto o fallo no sobrescribe.
- **Solo una escritura por EXPLORE exitoso.**

### 7.4 Carga

En `eeprom_load()`:

1. Leer `DATA_TOTAL_WORDS`.
2. Validar checksum global.
3. Cargar configuración.
4. Llamar a `robotracer_map_load_from_eeprom()`:
   - comprobar `magic`, `version`, `valid`, `sector_count`,
   - comprobar huella de calibración (`wheel_scale`, `wheel_separation`),
   - validar geometría básica,
   - cargar mapa en RAM.
5. Si el mapa no es válido → RUN bloqueado con aviso.

### 7.5 Botón "conservar mapa anterior"

- En el menú de carrera (`MODE_RACE` activo), pulsación corta de **MODE**:
  - **LED de estado encendido** = guardar mapa nuevo (por defecto),
  - **LED de estado apagado** = conservar mapa anterior y no escribir EEPROM.
- El ajuste es de runtime; no se persiste.
- En modo conservar:
  - el EXPLORE se ejecuta y registra en SRAM,
  - no se modifica el mapa persistido ni el mapa cargado en RAM,
  - el RUN posterior usa el mapa anterior.
- El guardado por defecto siempre intenta sobrescribir si el EXPLORE termina bien y valida.

### 7.6 Invalidación

- `version` distinta → mapa inválido; configuración se conserva.
- Huella de calibración distinta → mapa inválido.
- Checksum inválido → configuración y mapa no se usan; warning.
- Nueva pista → lanzar EXPLORE; si termina bien, sobrescribe.
- Acción opcional de borrado/invalidación desde calibración/debug.

### 7.7 Consecuencia del cambio de layout

Al añadir checksum y ampliar `DATA_LENGTH`, la EEPROM antigua no validará. Es esperado:
**borrado/recalibración una vez** tras actualizar el firmware (D16).

---

## 8. RUN

### 8.1 Arranque

- `eeprom_load()` deja el mapa cargado en RAM.
- Si `robotracer_map_is_valid()` es falso:
  - no permitir RUN,
  - aviso LED/rojo,
  - volver al menú.
- EXPLORE no necesita mapa.

### 8.2 Uso del mapa

- En START se resetea la odometría; el mapa ya está en el frame de START.
- Se avanza el índice de sector con las marcas izquierdas.
- Si se pierde una marca, se usa `entry_distance_mm`/`length_mm` como respaldo.
- Velocidad objetivo:
  - recta: velocidad base del perfil RUN;
  - curva: `v_max = sqrt(a_lat_max · R)` con factor de seguridad;
  - frenada anticipada: `d_brake = (v² − v_curva²) / (2 · a_brake)` usando distancias del mapa.
- Una primera versión puede usar solo el radio del sector actual; la anticipación completa
  se afina en una fase posterior.

### 8.3 Fallback

- Si el mapa no coincide (nº de sectores, tipos, marcas de más/menos):
  - usar velocidad base,
  - marcar error de mapa en log/LED,
  - no abortar automáticamente salvo pérdida de línea.

---

## 9. Fases y tareas

### Fase 0 — Documentación y preparación

- [x] F0.1 Crear este ROADMAP con decisiones, arquitectura y plan de pruebas.
- [x] F0.2 Revisar el estado actual de `robotracer.c`, `sensors.c`, `control.c`, `sram.c` y `eeprom.c`.
- [ ] F0.3 Confirmar en banco el mapeo físico de los 4 sensores de marca.
- [ ] F0.4 Medir geometría real: separación delantero-trasero, distancia lateral, offset longitudinal respecto al centro de giro.
      - [x] Adelanto del array de línea respecto a las marcas delanteras: **120 mm** (2026-11-20).
- [ ] F0.5 Anotar en este documento los valores medidos.

**Criterio de aceptación:** valores de hardware confirmados y documentados.

### Fase 1 — EEPROM: checksum y layout ✅ COMPLETADA

- [x] F1.1 Añadir `DATA_CHECKSUM_INDEX` y `DATA_TOTAL_WORDS`.
- [x] F1.2 Implementar checksum aditivo en `eeprom_save()`.
- [x] F1.3 Validar checksum en `eeprom_load()` y warning si falla.
- [x] F1.4 Actualizar `eeprom_backup()`/`eeprom_restore()` con `DATA_TOTAL_WORDS`.
- [x] F1.5 Reservar `DATA_INDEX_ROBOTRACER_MAP` y `ROBOTRACER_MAP_WORDS`.
- [x] F1.6 Añadir `static_assert` de tamaños y solapes.
- [x] F1.7 Documentar la necesidad de limpieza/recalibración inicial.

**Resultado:** `DATA_LENGTH = 4212` palabras, `DATA_TOTAL_WORDS = 4213` (16 852 bytes, 12,9 %
del sector de 128 KB). `eeprom_data` ocupa 8,4 KB de RAM. La build pasa con el layout nuevo.

**Criterio de aceptación:** guardar/leer configuración con checksum; corrupción detectada.

### Fase 2 — Módulo de mapa persistente ✅ IMPLEMENTADA (validación en hardware pendiente)

- [x] F2.1 Crear `robotracer_map.h/c`.
- [x] F2.2 Definir structs runtime y persistente.
- [x] F2.3 Implementar `pack`/`unpack` con redondeo mm/cm/ddeg.
- [x] F2.4 Implementar validación de mapa (sectores, tipos, longitudes, cierre, huella).
- [x] F2.5 Implementar `robotracer_map_save()`.
- [x] F2.6 Implementar `robotracer_map_load_from_eeprom()`.
- [x] F2.7 Implementar `robotracer_map_clear_eeprom()`.
- [x] F2.8 Implementar `robotracer_map_print()`.
- [x] F2.9 Integrar load en `eeprom_load()` sin ciclos de include.

**Resultado:** módulo `robotracer_map.c/h` con mapa runtime de 256 sectores, pack/unpack,
validación geométrica y de cierre, guardado con verificación de flash, carga desde EEPROM,
invalidación y volcado por USART. RAM total: 30 800 bytes (23,5 %). Flash: 59 948 bytes (6,5 %).
La build pasa.

**Criterio de aceptación:** round-trip live → EEPROM → RAM idéntico dentro de la cuantización.

### Fase 3 — Sensores: marcas y cruces ✅ IMPLEMENTADA (ajuste en pista pendiente)

- [x] F3.1 Getters individuales de las 4 marcas y máscara.
- [x] F3.2 Exponer `active_count`, `active_span` y máscara de sensores de línea.
- [x] F3.3 Detección de cruce con histéresis y umbrales.
- [x] F3.4 Congelación opcional de `line_position` durante cruce.
- [x] F3.5 Rechazo de marcas durante el cruce y ventana de bloqueo posterior.
- [ ] F3.6 Test de banco: tarjeta bajo cada marca, cruce de cinta blanca.
- [ ] F3.7 Ajustar debounce, holdoff y umbrales.
- [ ] F3.8 Añadir log `MARK_REJECTED` (motivo y distancia) para afinar la ventana.

**Resultado:** `sensors.c/h` expone estado individual y máscara de `SML1/SML2/SMR1/SMR2`,
`active_count`, `active_span`, máscara de 24 sensores y `is_line_crossing()`. La detección
de cruce usa histéresis (2 ciclos para entrar, 5 para salir) y umbrales iniciales
`count >= 9` o `(count >= 6 && span >= 12)`. En Robotracer se congela `line_position`
durante el cruce; el resto de modos no cambia.

`robotracer.c` rechaza marcas con `crossing_now || bilateral_marks` y, además, desde
`CROSSING_ENTER` mantiene ambos lados desarmados durante **160 mm**
(`RR_CROSSING_MARK_BLANK_MM`, D30). El rearme exige que el sensor se libere, así que no se
acepta un flanco consumido durante el cruce. La ventana no se aplica antes de START.
Estado 2026-11-20: RAM 50 856 B (38,8 %), flash 70 024 B de 786 432 (8,9 %).

**Criterio de aceptación:** marcas detectadas por lado correcto; cruces no generan marcas falsas.

### Fase 4 — FSM de Robotracer ✅ IMPLEMENTADA (prueba en banco pendiente)

- [x] F4.1 Hacer no bloqueante el inicio progresivo.
- [x] F4.2 Activar corrección de línea siempre.
- [x] F4.3 Implementar estados FAN/LAUNCH/SEEK_START/EXPLORE/STOP_DECEL/STOP_CREEP/STOPPED/ERROR.
- [x] F4.4 Detección START/END con debounce y holdoff.
- [x] F4.5 Reset de odometría en START y gate de registro.
- [x] F4.6 Frenada final y parada.
- [x] F4.7 Cachear última pose para abortos.
- [x] F4.8 LEDs de estado por fase.
- [ ] F4.9 Test en banco de START/END y parada a 100 mm.

**Resultado:** `robotracer.c` implementa la FSM completa y `robotracer_tick()` se ejecuta a
1 kHz desde el slot `CONTROL` del SysTick. El inicio progresivo ya no bloquea el `main`.
La detección START/END usa debounce de 2 ciclos y holdoff de 50 mm, e ignora marcas durante
un cruce. En START se resetea la odometría y se activa el registro; en END se desactiva.
La frenada usa `break_accel` hasta 500 mm/s, recorre 100 mm y para. Hay límites de
seguridad de 800 mm desde END, 2 m sin START y 70 m/180 s de vuelta. La última pose se
cachea en cada tick para poder registrar abortos. Build: RAM 30 880 B (23,6 %), flash
61 316 B (6,7 %).

**Nota:** F4.9 requiere banco/pista.

**Criterio de aceptación:** una vuelta START→END, parada dentro del área, sin registrar antes/después.

### Fase 5 — Sectores y mapa live ✅ IMPLEMENTADA (test de radio en pista pendiente)

- [x] F5.1 Acumuladores capturados en el flanco de cada marca (debounce 2 ciclos).
- [x] F5.2 Acumuladores de longitud, rumbo, línea y slip.
- [x] F5.3 Cierre/creación de sectores en la marca izquierda.
- [x] F5.4 Clasificación STRAIGHT/TURN, dirección y radio.
- [x] F5.5 Forzar primer/último sector STRAIGHT.
- [x] F5.6 Flags de calidad.
- [x] F5.7 Validaciones de cierre y ±2π.
- [x] F5.8 Añadir logs SRAM de evento y sector.
- [ ] F5.9 Test con curvas de radio conocido (100, 150, 250, 500 mm).

**Resultado:** `robotracer.c` mantiene un mapa live de hasta 256 sectores. Cada marca izquierda
cierra el sector con la pose actual, calcula longitud, Δθ, radio (`L/|Δθ|`), dirección, cuerda
y flags. El primer y último sector se fuerzan a STRAIGHT. Al detectar END se
valida el mapa (cierre START→END y giro ±2π). Se añadieron logs SRAM de evento y sector,
con impresión CSV en `sram_print_logs`.

**Criterio de aceptación:** mapa con sectores correctos y radios dentro de tolerancia.

### Fase 6 — Persistencia y menú ✅ IMPLEMENTADA (test de corte de alimentación pendiente)

- [x] F6.1 Guardar mapa tras parada si EXPLORE válido.
- [x] F6.2 No guardar si aborto/fallo/validación.
- [x] F6.3 Verificación de lectura tras guardado.
- [x] F6.4 Toggle MODE “guardar / conservar” con LED de estado.
- [x] F6.5 Bloquear RUN sin mapa válido.
- [x] F6.6 Cargar mapa al arrancar y usarlo en RUN.
- [x] F6.7 API de invalidación/borrado (`robotracer_map_clear_eeprom`).
- [ ] F6.8 Test de corte de alimentación con SRAM apagada.

**Resultado:** el guardado se hace en `robotracer_loop()` con el robot ya parado, nunca en la
ISR. Solo se guarda un EXPLORE válido y si el modo “guardar” está activo. El toggle se controla
con una pulsación corta de MODE en modo carrera; el LED de estado indica si se guardará.
RUN queda bloqueado si no hay mapa válido. El mapa se carga en `eeprom_load()` y se usa para
limitar la velocidad en curvas mediante `sqrt(a_lat·R)`.

**Criterio de aceptación:** EXPLORE → apagar todo → arrancar → RUN con mapa.

### Fase 7 — Herramientas y validación en pista ✅ HERRAMIENTAS LISTAS (pista pendiente)

- [x] F7.1 Crear `tools/parse_robotracer_log.py`.
- [x] F7.2 Tabla de sectores y validación del mapa.
- [x] F7.3 Gráfica de trayectoria coloreada por sector.
- [x] F7.4 Validación de cierre y ±2π.
- [x] F7.5 Exportación CSV.
- [ ] F7.6 Pruebas en pista a `SPEED_EXPLORE`.
- [ ] F7.7 Ajuste de umbrales y tolerancias.
- [ ] F7.8 Medir tiempo real de `eeprom_save()` (la RAM con 256 sectores ya está medida).
- [x] F7.9 Documentar resultados en este ROADMAP.

**Resultado:** parser/validador en `tools/parse_robotracer_log.py`, con tabla de eventos,
tabla de sectores, comprobación de giro ±360°, extremos STRAIGHT y cierre START→END, gráfica
opcional y exportación CSV. Probado con un log sintético: `RESULTADO: OK`.

**Criterio de aceptación:** mapa validado offline y RUN estable tras reinicio.

### Fase 8 — Trayectoria densa y anclas para suavizado ✅ IMPLEMENTADA (hardware pendiente)

- [x] F8.1 Definir constantes del sector 10, base y tamaño; reservar por `maximum_size`.
- [x] F8.2 Definir layout persistente: cabecera, tabla de anclas y muestras delta.
- [x] F8.3 Crear `robotracer_trajectory.h/c` con API de save/load/dump/clear.
- [x] F8.4 Añadir `generation` al mapa (cabecera/runtime) y al bloque de trayectoria.
- [x] F8.5 Implementar CRC32 sobre cabecera + anclas + muestras (trailer).
- [x] F8.6 Implementar codificación/decodificación delta:
      `dx/dy` 0.01 mm, `dθ` 1e-4 rad.
- [x] F8.7 Construir la secuencia de poses desde el log SRAM de odometría (10 mm).
- [x] F8.8 Insertar START/END exactos y comprobar que la primera pose está cerca de START.
- [x] F8.9 Construir la tabla de anclas desde eventos START/END/SECTOR:
      `sample_index`, `sector_index`, tipo, pose exacta y distancia.
- [x] F8.10 Guardar en sector 10 en dos pasadas: contar/validar/anclas y escribir+CRC.
- [x] F8.11 Verificar `sram_log_pending() == 0`, drops y solapamiento antes de leer.
- [x] F8.12 Implementar carga de cabecera y validación de magic/version/generation/CRC.
- [x] F8.13 Implementar iterador de muestras y reconstrucción de `x/y/θ`.
- [x] F8.14 Implementar `robotracer_trajectory_dump_csv()` y dump de anclas,
      **sin llamarlo desde `debug.c`**.
- [x] F8.15 Integrar el guardado en `robotracer_loop()` tras el mapa válido.
- [x] F8.16 Commit: trayectoria primero, mapa después; el mapa es el commit marker.
- [x] F8.17 Generación distinta o CRC inválido → trayectoria ignorada; mapa intacto.
- [x] F8.18 Toggle “conservar mapa” conserva también la trayectoria.
- [x] F8.19 Limpiar/invalidar trayectoria junto al mapa.
- [x] F8.20 Añadir pruebas host de delta, CRC, generación y round-trip.
- [ ] F8.21 Prueba en hardware: EXPLORE → apagar → cargar cabecera/anclas/trayectoria.
- [ ] F8.22 Medir tiempo de borrado/escritura del sector 10 (la RAM ya está medida).
- [x] F8.23 Documentar capacidad 1 cm y futura 2–5 cm.

**Resultado:** módulo `robotracer_trajectory.c/h` con:
- sector 10 dedicado;
- cabecera de 52 B, anclas de 24 B, muestras de 6 B y trailer CRC32;
- delta `dx/dy` 0.01 mm y `dθ` 1e-4 rad;
- reconstrucción de poses y anclas;
- guardado desde el log SRAM en dos pasadas;
- validación de `sram_log_pending/dropped/overwrites`;
- generación compartida con el mapa y commit trayectoria→mapa;
- dump CSV implementado pero no cableado a debug.

Build: **RAM 50 856 B (38,8 %)**, **flash 70 024 B de 786 432 (8,9 %)**.
Prueba host: round-trip, CRC, generación, anclas y corrupción → OK. Ver §10.4 y §10.5.

**Criterio de aceptación:** EXPLORE válido guarda mapa + trayectoria + anclas; tras apagar,
la trayectoria se puede reconstruir y sus anclas coinciden con las marcas; RUN no se ve afectado
si la trayectoria falta o está corrupta.

### Fase 9 — Futuro: media de mapeos (aparcada)

- [ ] F9.1 Reservar `sample_count`/`map_id` (ya en cabecera).
- [ ] F9.2 Almacenar varias copias del mapa o estadísticas agregadas.
- [ ] F9.3 Exigir misma secuencia de sectores/tipos.
- [ ] F9.4 Media robusta (mediana/recortada) de longitudes, radios y distancias.
- [ ] F9.5 Corregir cierre/orientación antes de promediar.
- [ ] F9.6 Modo `MAP_AVERAGE` en menú.

**Criterio de aceptación:** mapa promediado de ≥3 exploraciones válidas con menor dispersión.

### Fase 10 — Futuro: calidad de línea (aparcada)

> La métrica `line_rms_mm` se retiró en D31. Reintroducirla solo si se va a usar para tomar
> decisiones; si no, es coste sin beneficio.

- [ ] F10.1 Calcular el RMS lateral del sector contando solo muestras válidas
      (`get_line_sensors_active_count() > 0` y sin cruce).
- [ ] F10.2 Añadir `RR_SECTOR_FLAG_LINE_NOISY` y marcar `LOW_CONFIDENCE` en STRAIGHT
      por encima de un umbral (orientativo: 8 mm).
- [ ] F10.3 Calibrar el umbral comparando con el zig-zag real de la trayectoria densa.
- [ ] F10.4 Reutilizar `reserved0` del sector persistente; si no cupiera, subir
      `RR_MAP_VERSION`.

**Criterio de aceptación:** el flag distingue rectas limpias de rectas con zig-zag, sin falsos
positivos en curvas, cruces ni pérdidas puntuales de línea.

---

## 10. Plan de pruebas

### 10.1 Banco

1. **Sensores de marca**:
   - pasar tarjeta blanca por cada sensor,
   - comprobar índice, lado, delantero/trasero,
   - verificar debounce y máscara.
2. **Cruce**:
   - cinta blanca perpendicular bajo el array,
   - comprobar `active_count/span`, estado de cruce y congelación de línea,
   - verificar que no se emiten marcas laterales,
   - arrastrar el robot a mano y comprobar que una marca real a 100 mm **después** del cruce
     sí se detecta y que no se repite la anterior,
   - comprobar que la ventana de 160 mm no se alarga con un ENTER espurio.
3. **START/END**:
   - marcas de 19×40 mm a ambos lados,
   - comprobar reset de odometría, gate de registro y parada.
4. **Sectores**:
   - marcas izquierdas en recta y curvas,
   - comprobar cierre/creación y tipo.
5. **Radio**:
   - curvas de 100, 150, 250 y 500 mm,
   - comparar `R_avg`, `R_chord` y radio real.

### 10.2 Pista

1. **EXPLORE completo** a 2000 mm/s.
2. **Cierre**: pose final ≈ `(-1000, 0, 0)` mm; suma de giro ≈ ±3600 ddeg.
3. **Sectores**: número coherente con marcas; primer/último STRAIGHT.
4. **Logs**: volcado SRAM y reconstrucción del mapa.
5. **Corte de alimentación**: apagar robot y SRAM, arrancar, comprobar mapa y RUN.
6. **Conservar mapa**: toggle antes de EXPLORE; verificar que no se escribe EEPROM.
7. **Aborto**: interrumpir antes de END; verificar que el mapa anterior se conserva.
8. **Corrupción**: modificar un word; checksum inválido y bloqueo de RUN.
9. **Versión/calibración**: cambiar versión o calibrar ruedas; mapa invalidado.
10. **60 m**: comprobar que logs y mapa caben; medir RAM/flash.

### 10.3 Criterios numéricos iniciales

| Métrica | Valor inicial |
|---|---|
| Error de cierre X | < 200 mm |
| Error de cierre Y | < 200 mm |
| Error de cierre θ | < 10° |
| Suma de giro | ±3600 ddeg ± 15° |
| Error de radio en curva conocida | < 10 % |
| Distancia de parada tras END | ≤ 800 mm |
| Sectores | 1…256 |
| Logs | 10 mm |

Se ajustarán con las primeras pruebas reales.

### 10.4 Resultados de validación (2026-11-18)

**Build de firmware**

```text
RAM:   38.8% (50 856 bytes de 131 072)
Flash:  8.9% (70 024 bytes de 786 432)
SUCCESS
```

Incluye mapa runtime de 256 sectores (~15,4 KB), mapa persistente (~8,2 KB),
buffer de EEPROM (~8,4 KB), anclas de trayectoria (~6,5 KB) y módulo de trayectoria.

**EEPROM / flash**

- `DATA_LENGTH = 4212` palabras.
- `DATA_TOTAL_WORDS = 4213` (16 852 bytes, 12,9 % del sector de 128 KB).
- Checksum aditivo validado en compilación y en carga.
- Sector 10 reservado por convención para trayectoria; `board_upload.maximum_size = 786432`.
- El linker generado sigue declarando 1024K; riesgo aceptado en D29.

**Test host de `robotracer_map`**

Se compiló `robotracer_map.c` en host con stubs de EEPROM/config y se ejecutó un
round-trip pack/unpack/validate con generación:

```text
valid=1 packed=1 out_valid=1 gen=9 sectors=3 len=1628.0
invalid_closure=1
map-test exit=0
```

**Test host de `robotracer_trajectory`**

Se compiló el módulo con flash simulada en host (`mmap` en `0x080C0000`), log SRAM
sintético y eventos START/SECTOR/END:

```text
saved=1
valid7=1 invalid8=1 info=1 poses=12 anchors=3 anchor0=1 last=1
start=(0.0,0.0,0.0000) end=(100.0,20.0,0.4500) interval=10
crc_bad=1
cleared=1 cleared_invalid=1
traj-test exit=0
```

Comprueba: guardado/lectura, 12 poses, 3 anclas, generación, CRC, corrupción
detectada y borrado.

**Test del parser**

Se generó un log sintético con START/END, 3 sectores y odometría. El parser
devolvió:

```text
RESULTADO: OK
```

Comprobaciones: giro total ±360°, primer/último sector STRAIGHT, cierre
START→END `(-1000, 0)` mm y exportación CSV.

**Test host de la lógica de marcas (2026-11-20)**

Se extrajeron literalmente `rr_mark_side_t`, `rr_reset_mark`, `rr_mark_disarm` y
`rr_mark_update` de `robotracer.c` y se reprodujo el gate de `robotracer_tick()` sobre una
pista sintética de 1 mm por ciclo:

```text
ventana desde ENTER=100: hasta 260 mm
eventos: 2 @281 @351
RESULTADO: OK
```

Escenario: ENTER 100–129, ENTER espurio 150–155, marca izquierda espuria 110–125,
bilateral 140–150, marca a caballo del final de la ventana 200–269, marcas reales 280–320
(delantera + trasera) y 350–370.

Comprueba: no hay eventos durante el cruce ni el bilateral, el ENTER espurio no alarga la
ventana, la marca que solapa el final se pierde sin generar evento, el rearme necesita que
el sensor se libere, no se duplica la misma marca (holdoff) y las marcas reales se detectan
una sola vez.

**Pendiente de hardware**

- F0.3/F0.4: confirmar sensores y geometría real.
- F3.6/F3.7: banco de marcas y cruces; ajustar umbrales y la ventana de 160 mm.
- F4.9: START/END reales y parada a 100 mm.
- F5.9: curvas de radio conocido.
- F6.8: corte de alimentación con SRAM apagada.
- F7.6/F7.7: pista a `SPEED_EXPLORE`.
- F7.8: medir tiempo real de `eeprom_save()`.

### 10.5 Pruebas de la trayectoria densa (Fase 8)

**Host**

- [x] Codificar/decodificar una trayectoria sintética y reconstruir las poses.
- [ ] Verificar que los deltas fuera de rango se rechazan.
- [x] Verificar CRC32: un byte alterado invalida la trayectoria.
- [x] Verificar que una `generation` distinta invalida la trayectoria pero no el mapa.
- [x] Verificar la asociación de anclas a `sample_index` con eventos sintéticos.
- [ ] Verificar límites: 16 384 muestras y 272 anclas.

**Hardware**

- [ ] EXPLORE de 60 m a 1 cm: comprobar `pose_count`, `anchor_count` y CRC.
- [ ] Apagar robot y SRAM; arrancar; cargar cabecera y recorrer todas las muestras.
- [ ] Reconstruir `x/y/θ` y comparar con el log SRAM original.
- [ ] Comprobar que las anclas coinciden con START/END y con las marcas de sector.
- [ ] Corromper un byte de la trayectoria y verificar que RUN sigue funcionando.
- [ ] Modo “conservar”: comprobar que no cambia ni mapa ni trayectoria.
- [ ] Medir tiempo de borrado/escritura del sector 10.
- [ ] Comprobar `maximum_size = 786432` y el tamaño real del firmware.

---

## 11. Riesgos y mitigaciones

| Riesgo | Mitigación |
|---|---|
| `eeprom_save()` bloquea ~1–2 s y puede perder control | Guardar solo con robot parado, desde `main`, nunca desde ISR. |
| Marca falsa en cruce | Coincidencia bilateral + ensanche de línea + ventana de 160 mm desde `CROSSING_ENTER` + rearme al liberar el sensor (D30). |
| Marca perdida junto a un cruce | La ventana ciega 40 mm después y 120 mm antes en tiempo de marcas. Si se pierde una frontera previa, valorar la ventana bilateral con histéresis. Log `MARK_REJECTED` pendiente (F3.8). |
| Marca perdida → sector mal clasificado | Flags de calidad, validación de cierre, log de eventos, futuro re-segmentado por curvatura. |
| Deriva de odometría | Validación ±2π y cierre; no promediar mapas malos (fase 8). |
| La línea transversal desvía el control | Congelar `line_position` durante cruce. |
| Mapa obsoleto tras recalibrar | Huella de calibración en cabecera; invalida mapa. |
| EEPROM antigua incompatible | Limpieza/recalibración una vez documentada. |
| 256 sectores consumen RAM | Medir en build; bajar a 192 si hiciera falta. |
| Corte de alimentación durante el guardado | Mismo riesgo que ZoroBot3; no apagar durante el LED de guardado. |
| START colocado después de la marca | Documentar colocación correcta; valorar recuperación automática en fase futura. |

---

## 12. Registro de decisiones

| ID | Decisión |
|---|---|
| D1 | **EXPLORE** = `SPEED_EXPLORE`; **RUN** = `SPEED_NORMAL`, `MEDIUM`, `FAST`, `SUPER`, `HAKI`. |
| D2 | Una sola vuelta START→END; nunca varias vueltas seguidas. |
| D3 | Reset de odometría en START; no se registra antes de START ni después de END. |
| D4 | Inicio progresivo: 100 mm a 500 mm/s; si START aparece antes, pasar ya a la velocidad del perfil. |
| D5 | Frenada final hasta 500 mm/s, 100 mm y parada; se mantiene el `break_accel` del perfil. |
| D6 | START/END en marcas derechas; sectores en marcas izquierdas. |
| D7 | Cruces: rechazo por coincidencia bilateral + ensanche; congelar posición de línea; flag por sector. La ventana de bloqueo de marcas se detalla en D30. |
| D8 | Todas las marcas son iguales; tipo/dirección/radio se deducen de la odometría. |
| D9 | Persistencia en flash interna (EEPROM emulada, sector 11) con checksum aditivo estilo ZoroBot3. |
| D10 | Guardado tras parada; solo EXPLORE completo y validado; aborto/fallo no sobrescribe. |
| D11 | Por defecto EXPLORE sobrescribe; pulsación corta de MODE conserva el mapa anterior y no escribe EEPROM. |
| D12 | RUN bloqueado si no hay mapa válido. |
| D13 | Máximo 256 sectores. |
| D14 | Logs de odometría/control cada 10 mm. |
| D15 | Media de mapeos aparcada a fase 9; se reserva `sample_count`. |
| D16 | Limpieza/recalibración inicial tras cambiar el layout de EEPROM. |
| D17 | No se persiste lista de cruces; solo flag por sector. |
| D18 | La trayectoria densa se guarda en un **sector flash independiente (sector 10)**, separada de configuración/mapa (sector 11). |
| D19 | Densidad por defecto **1 cm (10 mm)**. La cabecera guarda el intervalo, por lo que 2–5 cm se podrán usar sin cambiar el formato. |
| D20 | Muestras en **delta encoding**: `dx/dy` en 0.01 mm (`int16`) y `dθ` en 1e-4 rad (`int16`); 6 bytes/muestra. |
| D21 | Solo se persiste **geometría**: `x`, `y`, `θ`. Sin timestamp ni velocidad por muestra. |
| D22 | La trayectoria se construye reutilizando el **log SRAM de odometría a 10 mm** y se escribe a flash en streaming; no se reserva un buffer grande en RAM. |
| D23 | Integridad de trayectoria con **CRC32 en trailer**, `magic`, `version` y **generation** compartida con el mapa. |
| D24 | Commit: primero trayectoria (sector 10), después mapa (sector 11). El mapa es el commit marker; generación distinta ⇒ trayectoria ignorada. |
| D25 | La trayectoria incluye una **tabla de anclas** en START, END y cada marca de sector aceptada, con pose exacta, índice de muestra, sector y distancia. |
| D26 | El toggle “conservar mapa” conserva también la trayectoria; solo se guarda el par completo si el mapa valida. |
| D27 | No se implementa A/B de trayectoria por ahora; una sola copia en sector 10. |
| D28 | El volcado CSV de trayectoria/anclas se implementa como API, pero **no se conecta a `debug.c`** hasta decidir el formato de volcado. |
| D29 | Reserva del sector 10 solo mediante `board_upload.maximum_size = 786432`; sin linker script propio por simplicidad. Se acepta que el linker generado siga en 1024K. |
| D30 | Marcas en cruces: ventana de bloqueo de **160 mm** desde `CROSSING_ENTER` = adelanto del array (120) + ancho de línea (20) + margen (20). Ambos lados se desarman y solo se rearman al liberarse el sensor. La ventana no se reinicia desde dentro y no se aplica antes de START. |
| D31 | Se retira `line_rms_mm` (cálculo, struct runtime, log y persistencia): no lo usaba ninguna decisión. El hueco persistente se conserva como `reserved0` para no cambiar el layout de EEPROM. La métrica pasa a Fase 10. |

---

## 13. Ideas futuras (aparcadas)

### 13.1 Media de mapeos

- Guardar varias copias del mapa o estadísticas por sector.
- Exigir misma secuencia de sectores/tipos.
- Mediana/recorte por campo.
- Corregir cierre y orientación antes de promediar.
- Modo `MAP_AVERAGE` en menú.

### 13.2 Corrección de mapa con landmarks

- Usar las marcas como anclas absolutas para corregir deriva lateral/angular.
- Requiere caracterizar la geometría marca-línea-sensor.

### 13.3 RUN adaptativo avanzado

- Perfil de velocidad por sector con anticipación de frenada.
- Límite lateral `a_lat_max` calibrado en pista.
- Aprendizaje de tiempos por sector entre intentos.

### 13.4 Recuperación automática de START

- Si la primera marca derecha resulta ser la meta y la siguiente aparece a ~1 m,
  re-anclar en la segunda como START.
- Solo si la colocación inicial no está garantizada.

### 13.5 Mapa de línea completo

- Reconstruir el centerline usando `line_offset` y la geometría del array.
- Requiere calibrar el offset lateral mm/unidad y el adelanto del array.

---

## 14. Referencias

### 14.1 Código

- `source_code/src/robotracer.c`, `include/robotracer.h`
- `source_code/src/control.c`, `include/control.h`
- `source_code/src/sensors.c`, `include/sensors.h`
- `source_code/src/odometry.c`, `include/odometry.h`
- `source_code/src/sram.c`, `include/sram.h`
- `source_code/src/eeprom.c`, `include/eeprom.h`
- `source_code/src/sys_tick.c`, `include/sys_tick.h`
- `source_code/src/menu_run.c`, `include/menu_run.h`
- `source_code/src/calibrations.c`, `include/calibrations.h`
- `source_code/tools/parse_odometry_log.py`
- **Pendiente Fase 8:** `source_code/src/robotracer_trajectory.c`,
  `include/robotracer_trajectory.h`
- **Pendiente Fase 8:** configuración `board_upload.maximum_size = 786432`

### 14.2 ZoroBot3

- Persistencia y checksum: `ZoroBot3/source_code/src/eeprom.c`, `include/eeprom.h`.
- Guardado/carga del laberinto: `ZoroBot3/source_code/src/floodfill.c`
  (`save_maze`, `floodfill_load_maze`, `DATA_INDEX_MAZE`).
- Documentación: `ZoroBot3/docs/11-eeprom.md`.

### 14.3 Reglamento

- NTF Robotrace rules (pista, marcas, cruces, START/END).
- Reglamento Robotracer en español (figuras de marcas y área de salida/meta).

---

## 15. Estado del documento

- **Fecha de creación:** 2026-11-18.
- **Amend 1:** 2026-11-18 — trayectoria densa y anclas (§16). Implementado en Fase 8.
- **Amend 2:** 2026-11-20 — ventana de bloqueo de marcas en cruces (D30, §5.4). Implementado
  en `robotracer.c`; validación de banco pendiente.
- **Amend 3:** 2026-11-20 — se retira `line_rms_mm` (D31); hueco persistente reservado y
  mejora aparcada en Fase 10.
- **Estado:** Fases 1–8 implementadas. Pruebas de banco/pista pendientes (ver §10.4 y §10.5).
- **Siguiente tarea:** validación en hardware: F3.6/F3.7 (marcas y cruces), F8.21/F8.22 y el
  resto de fases.
- **Pendiente de hardware:** sensores, cruces, START/END, radios, trayectoria tras apagado,
  corte de alimentación y medida de tiempo de `eeprom_save()`/sector 10.

---

## 16. Amend — Trayectoria densa y anclas para suavizado

> Estado: **implementado (Fase 8); validación en hardware pendiente**.
> Objetivo: guardar en flash una trayectoria densa `x/y/θ` y un conjunto de anclas en las
> marcas para poder aplicar, antes de las resoluciones, un algoritmo de suavizado de
> trayectoria (atajos en curvas, zig-zag → recta/curva, reposicionamiento en marcas).

### 16.1 Motivación

El mapa por sectores es una descripción **compacta y topológica**:

- dice dónde empieza/acaba cada recta o curva,
- guarda longitud, dirección y radio,
- sirve para RUN y para limitar velocidad.

Pero no conserva la **trayectoria real** con suficiente detalle para:

- recortar curvas,
- convertir una sucesión de pequeños zig-zags en una recta,
- sustituir varios giros por una sola curva,
- fijar el inicio/final de una recta con precisión,
- comparar la línea real con una trayectoria suavizada.

Por eso se añade un bloque de **trayectoria densa** independiente.

### 16.2 Por qué no dentro de los sectores

No se añaden arrays de posiciones dentro de `robotracer_map_persist_t`:

- los sectores tienen longitud irregular;
- una marca perdida rompería la asociación de muestras;
- el suavizado necesita muestras uniformes;
- el struct persistente crecería de forma variable;
- la validación del mapa se volvería más compleja.

Reparto:

| Bloque | Contenido | Uso |
|---|---|---|
| Mapa de sectores (sector 11) | Sectores, tipos, radios, poses de frontera | RUN, topología, velocidad |
| Trayectoria densa (sector 10) | Poses `x/y/θ`, anclas | Suavizado, atajos, reposicionamiento |
| Logs SRAM | Odometría, eventos, sectores | Depuración y fuente para construir la trayectoria |

### 16.3 Formato persistente propuesto

#### Cabecera

| Campo | Tipo | Notas |
|---|---|---|
| `magic` | `uint32` | identifica el bloque |
| `version` | `uint16` | versión del formato |
| `generation` | `uint32` | misma generación que el mapa |
| `sample_interval_mm` | `uint16` | 10 mm por defecto |
| `pose_count` | `uint16` | poses totales, incluidos START/END |
| `anchor_count` | `uint16` | anclas guardadas |
| `start_x_mm`, `start_y_mm` | `int32` | pose absoluta inicial |
| `start_theta` | `int32` | radianes escalados |
| `end_x_mm`, `end_y_mm` | `int32` | pose final |
| `end_theta` | `int32` | radianes escalados |
| `wheel_scale_x100` | `int16` | huella de calibración |
| `wheel_separation_x100` | `int16` | huella de calibración |
| `flags` | `uint32` | log normal/debug, reservado |
| `reserved` | `uint32` | reservado |

#### Trailer

| Campo | Tipo | Notas |
|---|---|---|
| `magic` | `uint32` | `RR_TRAJ_TRAILER_MAGIC` |
| `crc32` | `uint32` | cabecera + anclas + muestras |

El CRC se guarda en un trailer al final del bloque para poder escribir la cabecera
antes de conocer el CRC, sin reescribir flash.

#### Anclas

Cada ancla representa un evento de marca aceptado:

| Campo | Tipo | Notas |
|---|---|---|
| `sample_index` | `uint16` | pose de trayectoria más cercana |
| `sector_index` | `uint16` | sector asociado |
| `type` | `uint8` | START / END / SECTOR |
| `flags` | `uint8` | lado, recta/curva, etc. |
| `x_mm`, `y_mm` | `int32` | pose exacta del evento |
| `theta` | `int32` | radianes escalados |
| `distance_mm` | `uint32` | distancia desde START |

Tamaño: ~24 bytes/ancla. Máximo previsto: `RR_MAX_SECTORS + 2` ≈ 258 anclas
→ **~6,2 KB**.

#### Muestras

| Campo | Tipo | Unidad | Rango útil |
|---|---|---|---|
| `dx` | `int16` | 0.01 mm | ±327,67 mm |
| `dy` | `int16` | 0.01 mm | ±327,67 mm |
| `dtheta` | `int16` | 0.0001 rad | ±3,2767 rad |

- 6 bytes/muestra.
- La primera pose absoluta está en la cabecera.
- Cada muestra es el delta respecto a la pose anterior.
- El tool/suavizado reconstruye `x/y/θ` acumulando.
- Si un delta se sale de rango, la trayectoria se marca inválida.

#### Layout dentro del sector 10

```text
[header: 52 B]
[anchors: anchor_count × 24 B]
[samples: (pose_count - 1) × 6 B]
[padding hasta palabra de 32 bits]
[trailer: magic + crc32]
```

- El CRC32 se calcula sobre cabecera + anclas + muestras; el padding no entra.
- `pose_count` y `anchor_count` limitan la lectura.
- `RR_TRAJ_MAX_SAMPLES` inicial: **16 384** (soporta 60 m a 5 mm).
- `RR_TRAJ_MAX_ANCHORS`: **272** (256 sectores + START/END + margen).
- `RR_TRAJ_HEADER_BYTES = 52`, `ANCHOR_BYTES = 24`, `SAMPLE_BYTES = 6`,
  `TRAILER_BYTES = 8`.

### 16.4 Capacidad y presupuesto

Pista máxima: **60 m**.

| Densidad | Muestras | Muestras (6 B) | + anclas (~6,2 KB) | Total aprox. |
|---|---:|---:|---:|---:|
| 1 cm | 6 000 | 36 KB | 6,2 KB | **~42,3 KB** |
| 2 cm | 3 000 | 18 KB | 6,2 KB | ~24,3 KB |
| 5 cm | 1 200 | 7,2 KB | 6,2 KB | ~13,5 KB |
| 5 mm | 12 000 | 72 KB | 6,2 KB | ~78,3 KB |
| 1 mm | 60 000 | 360 KB | 6,2 KB | no cabe |

Sector 10: **128 KB**. Con 1 cm quedan ~85 KB libres. Con 5 mm quedan ~49 KB libres.
No se reserva A/B por ahora (D27).

#### RAM

La trayectoria **no se carga completa en RAM**:

- se construye en streaming desde el log SRAM de odometría;
- se escribe a flash con un buffer pequeño;
- en carga solo se lee la cabecera;
- las muestras se iteran bajo demanda.

Así no se añaden 36–72 KB de RAM estática. El uso actual es 46,3 KB.

#### SRAM de origen

El log normal ya guarda odometría cada 10 mm entre START y END:

- control ≈ 31 B / 10 mm,
- odometría ≈ 32 B / 10 mm,
- total ≈ 63 B / 10 mm,
- 60 m → ≈ 378 KB + eventos/sectores.

Cabe en los 512 KB de SRAM externa. A 5 mm con el perfil actual no cabría; si se
quisiera 5 mm habría que bajar el control a 20 mm o crear un log dedicado.

### 16.5 Origen de datos y flujo de guardado

1. Al detectar END se congela el mapa y se desactiva el registro.
2. El robot frena y se para.
3. Se espera a que el ring SRAM esté volcado:
   - `sram_log_pending() == 0`;
   - comprobar `sram_log_dropped()` y overflow externo;
   - comprobar que la primera muestra está cerca de START.
4. Primera pasada sobre el log de odometría:
   - contar poses;
   - validar rangos de deltas;
   - comprobar que la primera pose está cerca de START;
   - construir la tabla de anclas desde los eventos START/END/SECTOR;
   - asociar cada ancla a la muestra más cercana por timestamp/distancia.
5. Segunda pasada:
   - borrar el sector 10;
   - escribir cabecera, anclas y muestras delta;
   - calcular el CRC32 mientras se escribe;
   - escribir el trailer con magic + CRC.
6. Verificar lectura/CRC.
7. Guardar el mapa en el sector 11 con la misma `generation`.
8. El mapa es el **commit marker**.

La tabla de anclas se construye con los eventos ya existentes en
`SRAM_TYPE_ROBOTRACER_EVENT`; no se añade un log nuevo. La pose exacta del evento se guarda
en el ancla, aunque la muestra de trayectoria más cercana esté unos milímetros antes/después.

Condiciones:

- solo EXPLORE completo;
- solo mapa válido;
- solo modo “guardar”;
- si el modo es “conservar”, no se guarda ni mapa ni trayectoria;
- si la trayectoria falla, no se guarda el mapa nuevo (se conserva el par anterior).

### 16.6 Reserva de flash y linker

Decisión D29:

- `TRAJECTORY_SECTOR = 10`, base `0x080C0000`, 128 KB.
- `EEPROM_SECTOR = 11`, base `0x080E0000`, 128 KB.
- Reserva solo con `board_upload.maximum_size = 786432` en `platformio.ini`.
- **No se añade linker script propio por ahora.**

Matiz importante: el linker generado sigue declarando `rom LENGTH = 1024K`. Por tanto, la
reserva del sector 10 es **por convención**, no una garantía del linker. El firmware actual
ocupa 70,1 KB, así que el riesgo práctico es bajo. Se acepta la simplicidad y se documenta:

- si el firmware crece cerca de 768 KB, revisar el linker;
- si se hace un `mass erase` con ST-Link, se borran sectores 10 y 11;
- no usar el sector 10 para código ni datos temporales.

### 16.7 Carga, validación y volcado

En arranque:

- se lee solo la cabecera de trayectoria;
- se comprueban `magic`, `version`, `generation` y huella de calibración;
- el CRC completo se valida al usar/volcar la trayectoria.

Si la trayectoria no es válida:

- el mapa sigue siendo válido para RUN;
- el suavizado no está disponible;
- se puede volver a explorar.

API prevista:

```c
bool robotracer_trajectory_save_from_sram(uint32_t generation,
                                          const robotracer_pose_t *start,
                                          const robotracer_pose_t *end,
                                          uint16_t end_sector_index);
bool robotracer_trajectory_load_header(void);
bool robotracer_trajectory_is_valid(uint32_t map_generation);
void robotracer_trajectory_iter_begin(robotracer_trajectory_iter_t *iterator);
bool robotracer_trajectory_iter_next(robotracer_trajectory_iter_t *iterator,
                                     robotracer_pose_t *pose);
void robotracer_trajectory_dump_csv(void);
void robotracer_trajectory_dump_anchors_csv(void);
bool robotracer_trajectory_clear(void);
```

`dump_csv` y `dump_anchors_csv` se implementan, pero **no se llaman desde `debug.c`** hasta
que se decida el formato de volcado (D28).

### 16.8 Uso previsto en el suavizado

La trayectoria cruda y las anclas permiten:

- segmentar por marcas de sector y por tipo STRAIGHT/TURN;
- fijar el inicio/final de rectas;
- evitar que el suavizado corte una curva antes de la marca;
- convertir zig-zags en una recta;
- sustituir varios giros por una sola curva;
- imponer continuidad de posición y rumbo;
- comparar la trayectoria suavizada con la odometría real.

Las anclas son **puntos de control**:

- `sample_index` indica dónde caen en la trayectoria;
- `x/y/θ` da la pose exacta del evento;
- `sector_index` y el mapa dan el tipo (STRAIGHT/TURN) y el radio;
- `distance_mm` permite ordenar y validar.

No se define todavía el algoritmo de suavizado; esta fase solo garantiza los datos.

### 16.9 Riesgos y mitigaciones

| Riesgo | Mitigación |
|---|---|
| Log SRAM incompleto o desbordado | `sram_log_pending()`, drops, primera pose cerca de START; si falla, no guardar trayectoria. |
| Corte de alimentación durante el guardado | CRC32 + `generation` + mapa como commit marker. |
| Mapa y trayectoria de exploraciones distintas | `generation` común; si no coincide, trayectoria ignorada. |
| Calibración cambiada | Huella `wheel_scale`/`wheel_separation`; si no coincide, trayectoria obsoleta. |
| 5 mm no cabe en SRAM con el perfil actual | Mantener 1 cm; 5 mm requiere cambiar el perfil de logs. |
| Sector 10 invadido por firmware | `maximum_size = 786432`; reserva por convención; monitorizar tamaño. |
| Pérdida de trayectoria anterior al fallar el guardado | Aceptado sin A/B; se conserva el mapa anterior, pero la trayectoria puede quedar inválida. |
| Ancla entre dos muestras | Guardar pose exacta del evento + índice de la muestra más cercana. |
| Delta fuera de rango | Marcar trayectoria inválida y no guardar. |

### 16.10 Tareas de implementación

Ver **Fase 8** (§9). Resumen:

- F8.1–F8.2: constantes y layout.
- F8.3–F8.6: módulo, generación, CRC32, delta.
- F8.7–F8.11: construcción desde SRAM y guardado.
- F8.12–F8.14: carga, iterador y dump.
- F8.15–F8.19: integración con el guardado del mapa, toggle y limpieza.
- F8.20–F8.23: pruebas host/hardware y documentación de capacidad.

Criterio de aceptación de la fase:

- EXPLORE válido guarda mapa + trayectoria + anclas;
- tras apagar, la trayectoria se reconstruye;
- las anclas coinciden con las marcas;
- RUN no se ve afectado si la trayectoria falta o está corrupta.

### 16.11 Decisiones cerradas de este amend

Ver D18–D29 en §12. Resumen:

- sector 10 separado;
- 1 cm por defecto, 2–5 cm futuro;
- delta encoding;
- solo geometría;
- reutilización del log SRAM;
- CRC32 + generación + commit;
- anclas en START/END/marcas;
- toggle conserva ambos;
- sin A/B;
- dump implementado pero no cableado;
- reserva solo con `maximum_size`.
