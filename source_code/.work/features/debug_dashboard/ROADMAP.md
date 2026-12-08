---
id: debug_dashboard
title: Dashboard de debug del volcado completo
type: feature
status: closed
created: 2026-12-08
updated: 2026-12-08
owners: [robotaleh]
related: [track_overlays, odometry, pid_tuning]
adr: []
summary: Un único entrypoint que captura/lee el volcado de debug y genera, además del overlay, un dashboard SVG/PNG de todos los bloques.
---
# ROADMAP — Dashboard de debug del volcado completo

## 1. Objetivo

Al ejecutar `python3 tools/robotracer_overlay.py` (serie o `--from-file`), además del
`.txt` filtrado y el `-overlay.svg` actuales, generar un `-dashboard.svg` (y PNG/split
optativos) con las gráficas de **todos** los bloques del volcado de debug —control,
control_debug, odometría, odometría_debug y macroarray, tolerando yaw_step,
robotracer y signal— sin cambios de firmware ni del layout del overlay.

## 2. No-objetivos

- No se toca firmware, EKF, calibración, geometría del array ni las pistas SVG.
- No se cambia el `.txt` filtrado, su formato ni el layout/panel del overlay actual.
- No se cambia `render_plot`/`-plot.svg`: `--plot` sigue siendo opt-in y conserva su
  render.
- No se rompen las APIs de `tools/parse_odometry_log.py` (`parse`,
  `read_capture_meta`, `reset_clip`, `segment_reset_info`, `_header_kind`).
- No hay segundo entrypoint de usuario: solo se extiende `robotracer_overlay.py`.
- No se implementa un visor interactivo, HTML, notebook ni servidor.
- No se persiste el raw por defecto: solo con `--raw`.
- No se implementa F2 en F1: la captura real en pista queda planificada hasta que el
  usuario obtenga un raw real con `--raw`.
- F1b es solo presentación del dashboard: no cambia parser, paneles, decimación,
  `.txt`, overlay, CLI ni firmware.
- F1b elimina el eje secundario de distancia; no se añade un panel de distancia
  (la distancia ya está en Pose XY).
- No se crean ADRs: las decisiones son locales y reversibles.

## 3. Contexto y restricciones

### 3.1 Estado de `main`

- Rama de trabajo: `feat/debug-dashboard`, base `main@83dfa1f`; base para review:
  `main`.
- F1 cerrada: review `pass` ronda 2 (`6ab0176`), docs `d43be0f`. F1b parte de
  `d43be0f` y no reescribe F1.
- Entrypoint actual: `tools/robotracer_overlay.py` (1648 líneas). Filtra el volcado a
  `.txt` + overlay; `OverlayFilter` (`:85-163`) descarta control y conserva solo
  bloques de odometría y comentarios.
- Parser actual: `tools/parse_odometry_log.py` (1230 líneas). `_header_kind`
  (`:106-119`) solo distingue odometría, control y "other"; `parse` (`:136-203`)
  ignora control, macroarray y eventos. `MAX_GAP_MS = 50.0` (`:79`).
- Verificación actual: `tools/verify_overlays.sh` (`host|e2e|all`, `:39-181`) y
  `--self-test`/`--verify-artifacts` del overlay. No hay suite de unit tests.
- Gate: `./tools/gate.sh` (PlatformIO, `tools/gate.sh:1-10`); debe compilar el
  firmware sin cambios.

### 3.2 Formato del volcado de `main`

El menú vuelca, en este orden, `CONTROL`, `CONTROL_DEBUG`, `ODOMETRY`,
`ODOMETRY_DEBUG` y `LOG_MACROARRAY` (`src/debug.c:105-122`). Cada bloque imprime su
cabecera CSV (`src/sram.c:1005`) y después filas numéricas:

| Bloque | Cabecera | Fuente |
|---|---|---|
| control | `t,target_linear_speed,ideal_linear_speed,measured_linear_speed,ideal_angular_speed,measured_angular_speed,line_offset,battery_voltage` | `src/sram.c:886` |
| control_debug | añade `left_measured_linear_speed,right_measured_linear_speed,pwm_left,pwm_right,angular_voltage` | `src/sram.c:902` |
| odometry | `t,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip` | `src/sram.c:919` |
| odometry_debug | `t,left_speed,right_speed,angular_speed,left_mm,right_mm,pos_x,pos_y,angle,linear_speed,encoder_omega,encoder_v,gyro_rate,gyro_bias,slip,dt,line_offset,var_x,var_y,var_theta` | `src/sram.c:934` |
| macroarray | `t,mark0,mark1,mark2,mark3,mark_left,mark_right,phase,mm,battery_mv,thr2,thr3` (el set puede variar: hay capturas de 10 columnas) | `include/sram.h:134-135`, `src/sram.c:949-968` |
| yaw_step | `t,rep,pwm,gyro_rate` | `src/sram.c:977` |

- `main` **no** imprime `# dump,begin` ni `# dump,end`; la captura para por
  `--idle-timeout` o `--timeout` (`robotracer_overlay.py:276-328`). Los marcadores
  `# capture`/`# dump,begin/end`/`# map,begin` son opcionales y deben tolerarse.
- Las capturas reales no siempre traen metadatos ni cabeceras perfectas:
  `evidence/mark-detection/gate-stopped-on-start-mark.log:1` empieza directamente
  por la cabecera de control y su macroarray tiene 10 columnas (`:2115`);
  `gate-thr-half.log:1` tiene una cabecera corrupta. El parser debe clasificar por
  **nombre de campo**, no por posición, y contar las filas descartadas.
- `line_offset` se repite en control, control_debug, odometry y odometry_debug
  (`include/sram.h:61,78,90,112`): hay que elegir una sola fuente por dashboard.
- `line_offset` usa 80 u/sensor, 24 sensores y clip ±920
  (`tools/reconstruct_track_line.py:108-111`).
- `robotracer,<t>,<event>,...` son líneas de evento, no un bloque CSV
  (`tools/analyze_robotracer_map.py:358-365`); START=1, END=2, INTERSECTION=4
  (`:111-113`). `signal` no tiene formato estable en `main`: se tolera e inventaría.

### 3.3 Perfiles y captura real

- `LOG_DEBUG_ENABLED=0` en `main` (`include/config.h:69`): un build normal solo
  emite control ligero, odometría ligera (cada 10 mm) y macroarray. El perfil debug
  (`=1`) emite control completo a 1 kHz y odometría completa cada 5 mm
  (`include/config.h:65-71`).
- F2 exige un raw real con el perfil debug para ejercitar todos los paneles. El
  cambio de `include/config.h:69` es local y temporal: se revierte antes del gate y
  no se commitea. Sin raw real, F2 queda pendiente o con waiver del usuario.
- UART 115200 8N1 (`src/setup.c:56-62`).

### 3.4 Restricciones técnicas

- Linux + Python 3.10+; `matplotlib` Agg es la única dependencia nueva, aceptada
  porque ya se usa en `parse_odometry_log.py:1035-1037`,
  `linear_speed_analyzer.py:591-593` y `line_control_tuner.py:653-655`.
- El dashboard no puede perder `.txt` ni overlay si falla: se generan antes.
- El resumen stdout actual lo consumen `verify_overlays.sh:67-69` y usuarios; los
  campos nuevos se insertan antes de `txt`, sin reordenar `txt`/`overlay`/`plot`
  y dejando `plot` al final.
- Memoria: retener el raw en RAM es aceptable para una captura (1 kHz × 60 s ≈ 60k
  líneas ≈ 6 MB); no se implementa parser en streaming.

## 4. Decisiones

| ID | Decisión | Estado | ADR |
|---|---|---|---|
| D1 | Un solo script de usuario: `tools/robotracer_overlay.py`. Módulos internos nuevos `tools/debug_log.py` y `tools/plot_debug_dashboard.py`. | aceptada | — |
| D2 | Salida por defecto: `.txt` + `-overlay.svg` + `-dashboard.svg`. `--no-dashboard` omite el dashboard; `--split` genera un SVG por panel; `--png` genera PNG; `--raw` guarda el volcado completo; `--plot` sigue opt-in. | aceptada | — |
| D3 | Parser nuevo `tools/debug_log.py`; `tools/parse_odometry_log.py` no se modifica y sigue siendo el parser del overlay. | aceptada | — |
| D4 | La captura retiene el stream completo en memoria; el `.txt` filtrado sigue siendo el input del overlay; el dashboard usa el raw (memoria o el mismo stream leído), nunca el filtrado. | aceptada | — |
| D5 | Un bloque por familia: se prefiere debug sobre light; entre iguales, el de más muestras; si el debug elegido tiene <2 muestras, se usa el light. No se duplican series entre familias. | aceptada | — |
| D6 | `line_offset` único con prioridad control_debug > control > odometry_debug > odometry; la fuente va en la leyenda. | aceptada | — |
| D7 | Decimación automática a ~6000 puntos/serie con min/max por bucket y primero/último preservados; `--split` va a resolución completa; `--max-points N` fuerza el presupuesto (0 = sin límite). | aceptada | — |
| D8 | Un figure con paneles apilados; pose XY independiente y el resto con eje X compartido en segundos; **sin** eje secundario de distancia (D16). Paneles condicionales por datos. | aceptada | — |
| D9 | Presupuesto del dashboard SVG: 20 MiB (`20 * 1024 * 1024`). Si se supera, aviso por stderr con `hint=--split`; no se falla la captura. | aceptada | — |
| D10 | Fallo del dashboard no pierde `.txt`/overlay: error claro, resumen con `dashboard=-` y código de salida 4. | aceptada | — |
| D11 | `matplotlib` se importa de forma lazy; si falta, error claro y código 4 (el overlay sigue siendo usable). | aceptada | — |
| D12 | Sin ADR: decisiones locales de tools, reversibles y sin impacto transversal. | aceptada | — |
| D13 | Tema oscuro: `DARK_BG="#000000"`, `DARK_AXES="#000000"`, `DARK_GRID="#1f2937"`, `DARK_TEXT="#e5e7eb"`, `DARK_MUTED="#9ca3af"`, `DARK_SPINE="#374151"` en figura, axes, textos, rejilla, spines y leyendas; SVG/PNG con `facecolor` oscuro y `transparent=False`; split incluido. | aceptada | — |
| D14 | Cabecera: título `Debug Dashboard: <label> · <YYYY-MM-DD HH:MM:SS>`; inventario compacto ≤3 líneas (`Bloques: ... · Decimación: ...`, `Muestras: ...`), capitalización correcta, banda fija de ~1 in, `top=1-0.95/height` y `hspace=0.32`. | aceptada | — |
| D15 | Leyenda y estadísticas fuera del axes, a la derecha, una columna por panel: swatch + etiqueta + `↓ min ↑ max x̄ media unidad`; stats antes de decimar; `frameon=False`; `pwm` con ambas escalas (PWM y V); no tapa las series. | aceptada | — |
| D16 | Eliminar `_secondary_distance_axis`, `_interp_linear`, el import `bisect` y su llamada; el primer panel temporal queda solo con `t (s)`; la distancia sigue en Pose XY; sin panel nuevo. | aceptada | — |
| D17 | `COLORS` semánticos ajustados al fondo oscuro: target `#cbd5e1`, ideal `#60a5fa`, measured `#fb923c`, ekf `#4ade80`, encoder `#c084fc`, gyro `#f87171`, left/pwm_left `#38bdf8`, right/pwm_right `#fb7185`, battery `#facc15`, line_offset `#fde047`, angular_voltage `#f472b6`, slip `#f87171`, zero/band `#6b7280`; series ≥3:1 y textos ≥4.5:1 sobre `#000000`; START/END visibles. | aceptada | — |

## 5. Contratos

El detalle estable (modelo del parser, reglas de selección, paneles, colores,
decimación, API y matriz de self-tests) vive en [`DESIGN.md`](DESIGN.md). Aquí se
resume lo que el implementer no puede cambiar sin reabrir el contrato.

### 5.1 Ficheros

| Fichero | Acción | Responsabilidad |
|---|---|---|
| `tools/debug_log.py` | nuevo | Parser de todos los bloques, metadatos, inventario, selección por familia y eventos. |
| `tools/plot_debug_dashboard.py` | nuevo; modificado F1b | Figura matplotlib Agg, paneles, decimación, SVG/PNG, `--split`; F1b añade tema oscuro, cabecera, leyendas fuera, sin eje de distancia y self-test H7–H10. |
| `tools/robotracer_overlay.py` | modificado | Retención del raw, flags, nombres, integración, resumen, `--verify-artifacts` y self-test; F1b formatea el título y añade checks de presentación. |
| `tools/fixtures/debug_stream.txt` | nuevo | Fixture raw sintético determinista con los 5 bloques + eventos. |
| `tools/verify_dashboard.sh` | nuevo; modificado F1b | Suite host/e2e, artefactos y evidencia; H5.3 acepta `Other ` en el inventario. |
| `tools/verify_overlays.sh` | modificado | Sus capturas de fixture añaden `--no-dashboard` para seguir esperando 2 `.txt` + 2 overlay; no se tocan sus checks. |
| `evidence/overlays/README.md` | modificado (docs) | Refleja que el dashboard es salida por defecto y los campos nuevos del resumen; no reescribe evidencia. |
| `evidence/dashboard/F1/` | generado | `host.txt`, `e2e.txt`, `gate.txt`, `H4/`, `H5/` y `MANIFEST.md`. |
| `evidence/dashboard/F1b/` | generado | `host.txt`, `regression/host.txt`, `regression/e2e.txt`, `regression/H4/`, `gate.txt` y `MANIFEST.md`. |
| `DESIGN.md` | modificado (docs) | §7 fija el contrato de presentación de F1b y marca lo que sustituye de F1. |
| `tools/parse_odometry_log.py` | intacto | APIs y comportamiento actuales. |
| `tools/plot_odometry_track.py` | intacto | Panel, overlay y plot actuales. |

### 5.2 Parser (`tools/debug_log.py`)

API pública:

```python
parse_stream(lines) -> DebugLog
parse_file(path) -> DebugLog
classify_header(cols) -> str | None
DebugLog.select(family) -> Block | None          # control | odometry
DebugLog.line_offset() -> tuple[Block, str] | None
DebugLog.panels() -> list[str]                   # nombres estables de panel
DebugLog.inventory_lines() -> list[str]
```

- Clasificación por nombre de campo: `control_debug` > `control`;
  `odometry_debug` > `odometry`; `macroarray` si aparece `phase`, `battery_mv`,
  `mark0..3` o `thr2/3`; `yaw_step`; `robotracer` por prefijo de línea; cualquier
  otra cabecera `t,...` es `other` y se inventaría sin panel.
- Filas con aridad distinta o token no numérico: se descarta la fila completa y se
  incrementa `truncated_rows`/`discarded_lines`; nunca se rellena a medias.
- Bloques incompletos/truncados son válidos: se usan sus muestras y se marca
  `terminated=0`; EOF y `# dump,end` cierran el bloque.
- Metadatos `# capture`, `# dump,begin/end`, `# map,begin` (clave=valor) tolerantes
  a prefijos de basura; `#` desconocido es comentario, no descarte.
- `t` se conserva por bloque; el dashboard usa un `t0` global (mínimo de los
  seleccionados) y muestra segundos relativos.
- Selección: un bloque por familia (D5), con `line_offset` único (D6). El
  inventario lista **todos** los bloques, incluidos los no seleccionados.
- `robotracer` produce eventos `(t_ms, event, distance_mm)`; START/END se dibujan si
  existen. `# map,begin,start_distance_mm/end_distance_mm` se interpola a `t` solo
  si no hay evento con timestamp.

### 5.3 Dashboard (`tools/plot_debug_dashboard.py`)

API pública:

```python
build_dashboard(log, out, *, max_points=6000, png=False, split=False,
                split_dir=None, title="", label="") -> DashboardResult
decimate(t, y, max_points) -> list[tuple[float, float]]
```

Paneles estables (nombre de fichero en `--split`), unidades y fuente:

| ID | Título | Unidad | Series | Condición |
|---|---|---|---|---|
| `pose` | Pose XY | mm | `pos_x/pos_y` (EKF), inicio/fin | odometría con pose |
| `linear-speed` | Velocidad lineal | mm/s | target/ideal/measured (control), EKF, `encoder_v` | cualquier serie |
| `wheel-speed` | Velocidad de ruedas | mm/s | left/right de control_debug; si no, left_speed/right_speed de odometry_debug | control_debug u odometry_debug |
| `angular-speed` | Velocidad angular | rad/s | ideal/measured (control), EKF, `encoder_omega`, `gyro_rate`, cero | cualquier serie |
| `line-offset` | Sensor de línea | u (80 u/sensor) | `line_offset` único; bandas ±920 | cualquier `line_offset` |
| `battery` | Batería | V o mV | `battery_voltage` (control) o `battery_mv` (macroarray) | control o macroarray |
| `pwm` | PWM y tensión angular | PWM (0–1049) / V | `pwm_left`, `pwm_right`, `angular_voltage` (eje derecho) | control_debug |
| `slip-gyro` | Slip, gyro y encoder | rad/s | `encoder_omega`, `gyro_rate`, `gyro_bias`; slip como sombra | odometry_debug |
| `heading` | Rumbo | deg | `angle` (EKF) | odometría con angle |

- Un solo figure con paneles apilados; `pose` arriba con aspecto igual y sin eje
  temporal; el resto comparte X en segundos. **Sin** eje secundario de distancia
  (D16): la distancia sigue en Pose XY.
- `svg.fonttype='none'` (texto SVG localizable), PNG a 220 dpi, tema oscuro D13/D17
  con `facecolor` opaco; las mismas funciones para dashboard y split.
- Cabecera D14: título `Debug Dashboard: <label> · <timestamp>` e inventario
  compacto ≤3 líneas. Leyenda/estadísticas D15 fuera del axes, a la derecha:
  `↓ min ↑ max x̄ media` con unidades, calculadas sobre la serie completa (antes de
  decimar).
- Decimación D7 y presupuesto D9; `--split` a resolución completa en
  `<label>-<ts>-panels/<panel>.svg` (y `.png` con `--png`).
- El root `<svg>` lleva atributos machine-readable `data-dashboard`, `data-blocks`,
  `data-selected`, `data-panels`, `data-decimation`, `data-points`, `data-events`,
  `data-theme`, `data-legend`, `data-secondary-axis` y `data-title`; cada panel de
  `--split` lleva `data-panel`, `data-theme`, `data-legend` y `data-title`.
  `--verify-artifacts` los usa para comprobar el set mínimo de paneles por bloque
  seleccionado y la presentación F1b.

### 5.4 Integración y CLI (`tools/robotracer_overlay.py`)

```text
python3 tools/robotracer_overlay.py [--from-file PATH | --port DEV]
    [--baud N] [--track {opr,exotic} | --svg PATH]
    [--output-dir DIR] [--timeout S] [--idle-timeout S]
    [--plot] [--raw] [--no-dashboard] [--split] [--png]
    [--max-points N] [--quiet]
python3 tools/robotracer_overlay.py --self-test
python3 tools/robotracer_overlay.py --verify-artifacts TXT OVERLAY
    [--plot PLOT] [--dashboard DASHBOARD] [--split-dir DIR] [--png] [--min-rows N]
```

- `OverlayFilter` gana `raw: list[str]`; el `.txt` filtrado no cambia.
- Nombres: `<label>-<ts>-dashboard.svg`, `-dashboard.png`, `-raw.txt`,
  `-panels/`. La colisión avanza un segundo y considera **todos** los artefactos
  pedidos. `ts` es `YYYYMMDD-HHMMSS` local.
- Título visible F1b: el entrypoint pasa a `build_dashboard` un
  `title="<label> · <YYYY-MM-DD HH:MM:SS>"` (formateado solo para mostrar); el
  nombre de fichero conserva `YYYYMMDD-HHMMSS`.
- `--from-file` acepta un raw completo o un `.txt` filtrado. Si detecta
  `# capture,source=robotracer_overlay` (o solo odometría sin control/macroarray),
  avisa (`filtered_input`) y genera solo los paneles disponibles de odometría; no
  falla.
- El dashboard usa el raw retenido, no el `.txt`. `--raw` es una copia de
  persistencia; no se relee para el dashboard.
- Resumen stdout: los campos nuevos (`dashboard`, `dashboard_png`, `split`) van
  antes de `txt`; `txt`/`overlay`/`plot` conservan su orden y `plot` sigue siendo el
  último. Así los regex actuales de `verify_overlays.sh:67-69` no cambian:

```text
# overlay,status=ok,track=<label>,stop=<stop>,rows=<n>,quality=<pass|fail>,
dashboard=<ruta|->,dashboard_png=<ruta|->,split=<dir|->,
txt=<ruta>,overlay=<ruta>,plot=<ruta|->
```

- Códigos de salida: 0 ok; 1 self-test/verify; 2 uso/IO/render del overlay; 3
  timeout sin odometría; 4 dashboard no disponible o fallido (`.txt`/overlay
  conservados); 130 Ctrl-C.
- `--max-points N`: entero ≥0, defecto 6000, `0` = resolución completa. Aplica al
  dashboard combinado; `--split` siempre va completo.
- `--png` en captura genera PNG; en `--verify-artifacts` exige que existan. Con
  `--no-dashboard --png` y sin `--split`, error 2 (no hay nada que generar).
- `tools/verify_overlays.sh e2e` añade `--no-dashboard` a sus capturas de fixture:
  sigue validando el overlay con 2 `.txt` + 2 SVG y no reescribe evidencia
  histórica. El self-test del overlay actualiza el conteo `cli.default.count` a
  2 SVG (overlay + dashboard).

### 5.5 Verificación

`--verify-artifacts` conserva los checks actuales. Con `--dashboard` añade:
`dashboard.parse`, `dashboard.no_nan`, `dashboard.attrs`, `dashboard.inventory`,
`dashboard.panels`, `dashboard.units`, `dashboard.decimation`, `dashboard.size`,
`dashboard.events`, `dashboard.png` (si `--png`). F1b añade `dashboard.theme`,
`dashboard.title`, `dashboard.legend` y `dashboard.secondary_axis`; el inventario
espera `Muestras:` y `Decimación:` (D14) y el split valida tema, título, leyenda
y ausencia de distancia por panel. Con `--split-dir` exige que el conjunto de
`<panel>.svg` sea exactamente `data-panels` y valida cada SVG/PNG. `--split-dir`
requiere `--dashboard`; `--png` requiere `--dashboard` o `--split-dir`; si falta
un artefacto, error 2.

`--self-test` cubre: inventario del fixture, debug sobre light, `line_offset`
duplicado, bloques truncados/incompletos, `other`/signal, paneles condicionales,
decimación corta/larga, `--split`, `--png`, `--no-dashboard`, filtrado vs raw,
aislamiento de fallo del dashboard (código 4) y, en F1b, tema/cabecera/leyenda/
sin distancia (H7–H10).

### 5.6 Fixture y evidencia

- `tools/fixtures/debug_stream.txt`: `# capture` + `# dump,begin` + `# map,begin`
  + los 5 bloques con cabeceras reales + `robotracer` START/END + `# dump,end`.
  Incluye `line_offset` en los 4 bloques para probar la prioridad.
- `tools/verify_dashboard.sh [host|e2e|all] [EVIDENCIA [ARTEFACTOS]]`; por defecto
  `evidence/dashboard/F1` y `$EVIDENCIA/H4`. `host` ejecuta H1–H3 y H5; `e2e`
  genera y valida H4; `all` ambos. Escribe logs con secciones `## H1`…`## H5`.
  F1b no añade modo: H7–H10 usan el self-test de `plot_debug_dashboard.py` y H10
  reutiliza `all` en `source_code/evidence/dashboard/F1b/regression/`.
- Evidencia manual (`workspace.py evidence` no cubre `source_code/evidence/`):
  `MANIFEST.md` con `Test | Comando | Commit | MD5 | Resultado | Ficheros`.
  F1b escribe `host.txt`, `regression/` y `gate.txt` bajo
  `source_code/evidence/dashboard/F1b/`.

### 5.7 Presentación F1b (D13–D17)

- **Tema oscuro (D13).** Constantes en `tools/plot_debug_dashboard.py`:
  `DARK_BG="#000000"`, `DARK_AXES="#000000"`, `DARK_GRID="#1f2937"`,
  `DARK_TEXT="#e5e7eb"`, `DARK_MUTED="#9ca3af"`, `DARK_SPINE="#374151"`.
  Se aplican a combinado y split: `facecolor` de figura/axes, títulos, labels,
  ticks, leyendas, rejilla, spines y anotaciones. `_save_svg`/`_save_png` pasan
  `facecolor=fig.get_facecolor()` y `transparent=False`; PNG sin alfa y SVG sin
  fondo blanco. El fondo coincide con las pistas
  (`plot_odometry_track.py:465`, `evidence/overlays/F1d/G11/*-overlay.svg:19`).
- **Cabecera y título (D14).** Título exacto
  `Debug Dashboard: <label> · <YYYY-MM-DD HH:MM:SS>`; `paths.timestamp`
  (`%Y%m%d-%H%M%S`, `robotracer_overlay.py:414`) solo se formatea para mostrar.
  Inventario compacto, máx. 3 líneas:
  `Bloques: Control debug 400 · Odometría debug 399 · ... · Decimación: 6000 pts/serie`
  y `Muestras: N · Rango: a–b s`; `Aviso: ...` si filtrada. Capitalización:
  `Control`, `Control debug`, `Odometría`, `Odometría debug`, `Macroarray`,
  `Yaw step`, `Other`, `Bloques`, `Muestras`, `Rango`, `Decimación`. Banda de
  cabecera fija de ~1.0 in; `top=1-0.95/height`, `hspace=0.32`; sin el
  `max(0.45, ...)` actual (`plot_debug_dashboard.py:709-710`).
- **Leyenda/estadísticas fuera (D15).** Una columna por panel a la derecha del
  axes, alineada con su borde superior: swatch + etiqueta +
  `↓ min ↑ max x̄ media unidad`; stats antes de decimar. `bbox_to_anchor=(1.01,
  1.0)`, `loc="upper left"`, `frameon=False`, `fontsize=6.4`; margen derecho
  `right=0.79` combinado y `0.76` split. `pwm` combina handles del twinx (PWM y
  V); `pose` muestra `x`/`y` y `● inicio`/`■ fin`. Se elimina el texto
  `_draw_stats` dentro del axes (`:317-332`) y `ax.legend(loc="upper right")`
  (`:501-543`).
- **Sin eje de distancia (D16).** Se eliminan `_secondary_distance_axis`
  (`:420-449`), `_interp_linear` (`:395-417`), el import `bisect` y la llamada
  (`:703-704`). El primer panel temporal queda solo con `t (s)`; la distancia
  sigue en `pose` (EKF). No se añade panel de distancia.
- **Colores (D17).** `COLORS` conserva claves semánticas y pasa a: target
  `#cbd5e1`, ideal `#60a5fa`, measured `#fb923c`, ekf `#4ade80`, encoder
  `#c084fc`, gyro `#f87171`, left/pwm_left `#38bdf8`, right/pwm_right `#fb7185`,
  battery `#facc15`, line_offset `#fde047`, angular_voltage `#f472b6`, slip
  `#f87171`, zero/band `#6b7280`. START/END `#4ade80`/`#f87171`. Series ≥3:1
  sobre `#000000`; textos `DARK_TEXT`/`DARK_MUTED` ≥4.5:1; estilos de línea de
  §5.3 intactos.
- **`data-*` y verify.** El root añade `data-theme="dark"`,
  `data-legend="outside"`, `data-secondary-axis="none"` y `data-title`; cada
  panel de split añade `data-theme`, `data-legend` y `data-title`.
  `--verify-artifacts` añade `dashboard.theme`, `dashboard.title`,
  `dashboard.legend` y `dashboard.secondary_axis`; `dashboard.inventory` espera
  `Muestras:` y `dashboard.decimation` `Decimación`; H10 muta esos atributos y
  debe fallar.

## 6. Fases

### Fase 1 — Parser, dashboard e integración host

- **Estado:** cerrada (review pass ronda 2 `6ab0176`, docs `d43be0f`).
- **Objetivo:** implementar los tres módulos, el fixture y la verificación host,
  con el entrypoint único generando el dashboard por defecto y sin cambios de
  firmware ni del overlay actual.
- **Ficheros:** los de §5.1 (salvo `tools/parse_odometry_log.py` y
  `tools/plot_odometry_track.py`, que quedan intactos).
- **Tests de aceptación:**

  | ID | Criterio | Comando | Esperado | Evidencia |
  |---|---|---|---|---|
  | H1 | Parser: bloques, inventario, selección, truncados, `line_offset` | `python3 tools/debug_log.py --self-test` | `debug_log self-test: PASS (N/N)` | `evidence/dashboard/F1/host.txt` |
  | H2 | Dashboard: paneles, unidades, decimación corta/larga, split, PNG, ≤20 MiB | `python3 tools/plot_debug_dashboard.py --self-test` | `plot_debug_dashboard self-test: PASS (N/N)` | `evidence/dashboard/F1/host.txt` |
  | H3 | Entrypoint: raw, flags, nombres, resumen, código 4, verify | `python3 tools/robotracer_overlay.py --self-test` | `robotracer_overlay self-test: PASS (N/N)` | `evidence/dashboard/F1/host.txt` |
  | H4 | E2E fixture: default + `--split --png` + `--no-dashboard` + verify; suite de overlays intacta | `tools/verify_dashboard.sh e2e evidence/dashboard/F1 evidence/dashboard/F1/H4` | `VERIFY: PASS (e2e)`; SVG/PNG parseables, paneles exactos, ≤20 MiB; `verify_overlays.sh e2e` PASS en temporal | `evidence/dashboard/F1/e2e.txt`, `H4/` |
  | H5 | Compatibilidad: `--from-file` filtrado, `--raw`, `--no-dashboard`, overlay intacto | `tools/verify_dashboard.sh host evidence/dashboard/F1` | `VERIFY: PASS (host)`; aviso `filtered_input`, panel set de odometría | `evidence/dashboard/F1/host.txt`, `H5/` |
  | H6 | Gate del proyecto | `./tools/gate.sh` | `SUCCESS` | `evidence/dashboard/F1/gate.txt` |

- **Instrumentación y extracción:** no hay banco en F1. `tools/verify_dashboard.sh`
  guarda la salida de cada comando en `host.txt`/`e2e.txt`, los artefactos en
  `H4/`/`H5/` y el `--verify-artifacts` imprime `VERIFY: PASS`. El `MANIFEST.md`
  anota comando, commit, MD5 del dashboard y resultado.
- **Gate:** `./tools/gate.sh` en verde; el firmware no cambia.
- **Fuera de alcance:** firmware, EKF, panel/overlay, `.txt`, `render_plot`,
  `parse_odometry_log.py`, F2 y los scripts de banco.
- **Riesgos:** ver §8 (decimación/tamaño, solape de ejes, matplotlib, fixture).

### Fase 1b — Presentación oscura, cabecera y leyendas fuera

- **Objetivo:** adaptar el dashboard combinado y `--split` a fondo `#000000`, con
  cabecera compacta, título `Debug Dashboard: <label> · <timestamp>` formateado,
  leyendas/estadísticas fuera del axes y sin eje secundario de distancia; sin
  tocar parser, paneles, decimación, `.txt`/overlay ni firmware.
- **Ficheros:** `tools/plot_debug_dashboard.py` (D13–D17, H7–H10),
  `tools/robotracer_overlay.py` (título formateado, verify/mutaciones),
  `tools/verify_dashboard.sh` (H5.3 `Other `), `DESIGN.md` §7 y
  `source_code/evidence/dashboard/F1b/` (`host.txt`, `regression/`, `MANIFEST.md`).
- **Tests de aceptación:**

  | ID | Criterio | Comando | Esperado | Evidencia |
  |---|---|---|---|---|
  | H7 | Tema oscuro: fondo/axes `#000000`, textos, rejilla/spines, series ≥3:1, PNG/SVG opacos, split igual | `python3 tools/plot_debug_dashboard.py --self-test` | `PASS`; grupo `H7 theme`; fondo `#000000`, sin `#ffffff`, contraste y alfa 1 en PNG | `source_code/evidence/dashboard/F1b/host.txt` |
  | H8 | Cabecera/título: `Debug Dashboard: pista · YYYY-MM-DD HH:MM:SS`, inventario ≤3 líneas, capitalización, sin solape con la primera gráfica | ídem + `python3 tools/robotracer_overlay.py --self-test` | `H8 header`; título/timestamp; `Bloques:`/`Muestras:`/`Decimación:`; hueco ≤0.35 in; `top≥0.93`, `hspace≤0.36` | `source_code/evidence/dashboard/F1b/host.txt` |
  | H9 | Leyendas/estadísticas fuera a la derecha: bbox fuera del axes y dentro de la figura, sin intersección, swatch+`↓/↑/x̄`+unidades, PWM con ambas escalas, sin caja opaca, split igual | `python3 tools/plot_debug_dashboard.py --self-test` | `H9 legend`; `x0≥ax.x1`, `x1≤fig.x1`, intersección 0; 3 entradas en `pwm` | `source_code/evidence/dashboard/F1b/host.txt` |
  | H10 | Sin eje de distancia; paneles, decimación y verify sin regresión | `python3 tools/plot_debug_dashboard.py --self-test && tools/verify_dashboard.sh all evidence/dashboard/F1b/regression` | `H10 layout`; sin `distancia (m)` ni `twiny`; 9 paneles; decimación; `VERIFY: PASS (all)`; `verify_overlays.sh e2e` PASS | `source_code/evidence/dashboard/F1b/regression/` |
  | H11 | Gate del proyecto | `./tools/gate.sh` | `SUCCESS`; firmware sin cambios | `source_code/evidence/dashboard/F1b/gate.txt` |

- **Instrumentación:** no hay banco. El self-test imprime `H7 theme`…`H10 layout`
  y el total; H7–H9 comparten `host.txt`. H10 añade `host`/`e2e` en `regression/`;
  el `MANIFEST.md` anota comando, commit, MD5, resultado y artefactos.
- **Gate / fuera de alcance:** `./tools/gate.sh` en verde (firmware sin cambios);
  no se tocan firmware, parser, paneles, decimación, `.txt`/overlay, CLI, nombres
  de `--split`, panel de distancia, F2 ni ADRs.
- **Riesgos:** ver §8 (leyendas fuera de figura, labels largos, contraste,
  recorte por `subplots_adjust`, split con estética distinta).
- **Estado:** planificada; se implementa antes de F2. No reescribe F1.

### Fase 2 — Captura real en pista (`opr` y `exotic`) — cerrada 2026-12-08

- **Objetivo:** capturar un raw real con `--raw` en cada pista y validar el
  dashboard completo (todos los paneles), `--split` y `--png` con evidencia.
- **Ficheros:**
  - `tools/bench/S1.sh` (OPR), `tools/bench/S2.sh` (exotic).
  - `evidence/dashboard/F2/S2/` (raw + artefactos + `MANIFEST.md`); S1 waived
    sin captura.
- **Tests de aceptación:**

  | ID | Criterio | Comando | Esperado | Evidencia |
  |---|---|---|---|---|
  | S1 | Vuelta real OPR con raw | `tools/bench/S1.sh` | `waived` por el usuario (2026-12-08); sin captura OPR | [HISTORY](HISTORY.md) |
  | S2 | Vuelta real exotic con raw | `tools/bench/S2.sh` | `PASS`; dashboard 9 paneles, `--verify-artifacts --dashboard --split-dir --png` OK; ≤20 MiB; overlay `quality=fail` waiver | `evidence/dashboard/F2/S2/MANIFEST.md` |

- **Instrumentación y extracción:** el script imprime los pasos, lanza
  `robotracer_overlay.py --port /dev/ttyACM0 --baud 115200 --track <pista> --raw
  --png --split`, espera `dump_end` o idle, ejecuta `--verify-artifacts` y escribe
  `MANIFEST.md`; assert de paneles esperados y tamaño.
- **Procedimiento:** en `BENCH.md`, `## Procedimiento` → bench, verificado contra
  `include/debug.h:19`, `src/menu_configs.c:3-11,92-125` y `src/debug.c:105-122`.
- **Gate:** `./tools/gate.sh` con `LOG_DEBUG_ENABLED=0` restaurado.
- **Fuera de alcance:** cambios de firmware, paneles nuevos, multi-vuelta,
  comparación de rendimiento, reescritura de F1.
- **Riesgos:** sin robot/pista → waiver del usuario; build debug no disponible;
  captura truncada por timeout; el firmware no emite `# dump,end`.
- **Estado:** cerrada 2026-12-08 — S2 pass; S1 waiver del usuario; overlay quality waiver.

## 7. Gate

```bash
./tools/gate.sh
```

Debe terminar con `SUCCESS`. No hay suite de unit tests; la verificación host es
`tools/verify_dashboard.sh` y los self-tests de los tres módulos. El firmware no se
modifica en F1 ni en F1b.

## 8. Riesgos y preguntas abiertas

| Riesgo/pregunta | Impacto | Mitigación/plan |
|---|---|---|
| Control a 1 kHz → SVG enorme | Dashboard lento/ilegible | Decimación 6000 pts/serie min/max, presupuesto 20 MiB, aviso con `hint=--split`; H2 lo valida. |
| `line_offset` duplicado | Series solapadas y leyenda ambigua | Prioridad D6, un solo panel y fuente en la leyenda; H1 lo comprueba en los 4 bloques del fixture. |
| Campos/unidades ausentes en el log | Paneles vacíos o conversiones falsas | Paneles condicionales por campo; no se inventan unidades; V/mV se muestra tal cual. |
| `matplotlib` ausente | Dashboard no generado | Import lazy, error claro, código 4; `.txt`/overlay ya escritos. |
| `--from-file` filtrado sin control | Paneles de control imposibles | Detección de `# capture,source=robotracer_overlay`, aviso `filtered_input`, solo paneles de odometría. |
| `# dump,end` ausente en `main` | Bloque abierto al EOF | EOF cierra el bloque; `terminated=0` en inventario; parada por idle/timeout. |
| `parse_odometry_log`/overlay con regresiones | Romper F1d | No se toca el parser; H3+H4 revalidan overlay y `verify_overlays.sh e2e`; no se reescribe evidencia F1d. |
| Cabeceras reales corruptas o macroarray de 10 campos | Pérdida de filas/bloques | Clasificación por nombre, descarte contado, `other` tolerado; fixture + captura real de mark-detection como referencia. |
| Ejes compartidos y `pose` sin tiempo | Layout confuso | `pose` con ejes propios y aspecto igual; el resto `sharex`; sin eje de metros (D16); la distancia queda en Pose XY. |
| Leyendas fuera se salen del SVG o de la figura | Texto recortado o SVG ensanchado | Margen derecho `right=0.79/0.76`, `bbox_inches="tight"` y H9 con bbox dentro de la figura. |
| Labels largos en la columna derecha | Leyenda ilegible o solapada | `fontsize=6.4`, unidades una vez por fila, `…` si excede; H9 mide el bbox. |
| Contraste insuficiente en oscuro | Series/textos ilegibles | D17: series ≥3:1 y textos ≥4.5:1 sobre `#000000`; H7 calcula el contraste. |
| `subplots_adjust`/`tight_layout` recorta cabecera o paneles | Título o primera gráfica cortados | Banda fija de ~1 in, `top=1-0.95/height`, `hspace=0.32`; H8 comprueba bbox y solape. |
| Split con estética distinta al combinado | Dos dashboards incoherentes | Mismas funciones/constantes y H7/H9 sobre `heading`/`pwm` del split. |
| Verify F1 rompe por la capitalización nueva | Falso fallo de H5/verify | `dashboard.inventory` espera `Muestras:`; `dashboard.decimation` `Decimación`; H5.3 acepta `Other `; H10 lo revalida. |
| El dashboard escribe `nan` | Verify falla o SVG inválido | Sin NaN: series partidas por huecos >50 ms; `dashboard.no_nan` en H4. |
| `--split` a resolución completa | Muchos MB por panel | Es opt-in; no tiene presupuesto propio; el combinado sí. |
| Campos nuevos en stdout rompen scripts | `verify_overlays.sh`/usuarios | Se insertan antes de `txt`; `plot` sigue terminal; los regex actuales siguen casando. |
| Memoria del raw retenido | Consumo alto en capturas largas | ~6 MB/min a 1 kHz; aceptable; `--raw` permite persistir y `--from-file` reanalizar. |
| `--png`/`--split` con `--no-dashboard` | CLI ambigua | `--split` funciona solo; `--png` sin dashboard ni split → error 2; documentado. |
| Evidencia grande en git | Repo pesado | F1 solo fixture; F2 guarda raw/artefactos en `evidence/dashboard/F2`; valorar archivo externo si crece. |

## 9. Enlaces

- [`DESIGN.md`](DESIGN.md) — contrato estable del parser, dashboard, integración y
  verificación; §7 fija la presentación F1b.
- [`BENCH.md`](BENCH.md) — tarjeta host (H1–H11) y bench (S1/S2) con procedimiento.
- [`PROGRESS.md`](PROGRESS.md) — estado de F1/F1b/F2.
- [`HISTORY.md`](HISTORY.md) — subfases cerradas y apertura de F1b.
- Código actual: `tools/robotracer_overlay.py`, `tools/parse_odometry_log.py`,
  `tools/plot_odometry_track.py`.
- Firmware: `src/sram.c`, `src/debug.c`, `src/menu_configs.c`, `include/sram.h`,
  `include/config.h`, `include/constants.h`.
- Evidencia de referencia: `evidence/mark-detection/gate-stopped-on-start-mark.log`.
- Feature previa: `.work/features/track_overlays/`.
