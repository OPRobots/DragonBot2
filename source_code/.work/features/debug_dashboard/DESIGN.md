# DESIGN — Dashboard de debug del volcado completo

> Contrato estable de F1 (host) y del parser/dashboard que usa F2. Rama:
> `feat/debug-dashboard` · Base: `main@83dfa1f`. El estado vive en `PROGRESS.md`;
> las pruebas vigentes en `BENCH.md`; la historia cerrada en `HISTORY.md`.
> **F1b:** §7 actualiza la presentación del dashboard y manda sobre §3.2–§3.4 y
> §4.6 donde las contradiga.

## 0. Mapa de la feature

| Módulo | Rol |
|---|---|
| `tools/debug_log.py` | Modelo de bloques, clasificación, metadatos, inventario, selección por familia y eventos. |
| `tools/plot_debug_dashboard.py` | Paneles matplotlib Agg, decimación, SVG/PNG, `--split` y atributos `data-*`. |
| `tools/robotracer_overlay.py` | Retención del raw, CLI, nombres, resumen, `--verify-artifacts` y self-test. |
| `tools/verify_dashboard.sh` | Suite host/e2e y evidencia de F1. |

`tools/parse_odometry_log.py` y `tools/plot_odometry_track.py` no se tocan.

## 1. Parser `tools/debug_log.py`

### 1.1 Modelo

```python
@dataclass
class Block:
    index: int
    kind: str                 # control | control_debug | odometry | odometry_debug |
                              # macroarray | yaw_step | other
    family: str | None        # "control" | "odometry" | None
    header: tuple[str, ...]
    data: dict[str, list[float]]
    header_line: int          # 1-based, incluye lineas en blanco
    terminated: bool          # False si el bloque llega a EOF sin cierre
    truncated_rows: int

@dataclass
class Event:
    t_ms: float
    event: int                # 1 START, 2 END, 4 INTERSECTION
    distance_mm: float | None
    source: str               # "robotracer" | "map"

@dataclass
class DebugLog:
    blocks: list[Block]
    events: list[Event]
    meta: dict[str, dict[str, str]]  # capture, dump_begin, dump_end, map_begin, map_end
    total_lines: int
    comments: int
    metadata_lines: int
    ignored_lines: int
    discarded_lines: int
    has_dump_end: bool
```

`data` contiene solo columnas numéricas parseadas, indexadas por el nombre exacto
de la cabecera. Todas las series de un bloque tienen la misma longitud: una fila
con aridad distinta o un token no numérico se descarta **entera**.

### 1.2 Clasificación (`classify_header`)

Se evalúa en este orden; el primer match gana. El nombre de campo manda, no la
posición (`src/sram.c:886-941`, `include/sram.h:134-135`):

| Orden | Kind | Regla |
|---|---|---|
| 1 | `yaw_step` | `{"rep","pwm","gyro_rate"} ⊆ columnas` |
| 2 | `control_debug` | `{"pwm_left","pwm_right"} ⊆` (el header real añade left/right y `angular_voltage`) |
| 3 | `control` | `{"target_linear_speed","ideal_linear_speed"} ⊆` y sin PWM |
| 4 | `odometry_debug` | `{"left_mm","right_mm","encoder_omega"} ⊆` |
| 5 | `odometry` | `{"pos_x","pos_y","angle"} ⊆` |
| 6 | `macroarray` | `phase`, `battery_mv`, `thr2`, `thr3` o cualquier columna `mark*` |
| 7 | `other` | cabecera `t,...` no reconocida |

- Una línea es cabecera si `cols[0] == "t"` y al menos un token restante **no** es
  numérico. No se exige que todas las columnas sean conocidas.
- `robotracer,` se procesa antes de la cabecera: `parts[1]=t`, `parts[2]=event`,
  `parts[4]=distance_mm` (`tools/analyze_robotracer_map.py:358-365`); una línea
  inválida se ignora y cuenta en `ignored_lines`.
- `signal,` y `mark-raw,` se toleran como líneas no-CSV (`ignored_lines`), nunca
  como bloques. Un `signal` con cabecera `t,...signal...` cae en `other`.
- `other` nunca genera panel; se inventaría con su cabecera y muestras.

### 1.3 Metadatos y tolerancia

- Marcadores reconocidos en cualquier posición de la línea (prefijo de basura
  tolerado, como `_marker_payload` en `parse_odometry_log.py:436-446`):
  `# capture,`, `# dump,begin,`, `# dump,end`, `# map,begin,`, `# map,end`.
  El payload es `clave=valor` separado por comas; los valores se guardan como
  strings (no se fuerzan a float).
- `#` desconocido: comentario (`comments`), no descarte.
- Marcadores repetidos se fusionan; si una clave aparece dos veces gana la última
  (así el `# capture` original de un fichero manda sobre una cabecera sintética).
- Entre `# map,begin` y `# map,end` las líneas `sample,`, `sector,`, `map-info,`
  son datos de mapa: `metadata_lines`, no descartes. Una cabecera `t,` nueva cierra
  la sección de mapa.
- Línea en blanco: no cuenta.
- Línea numérica fuera de un bloque abierto: `ignored_lines`.
- Línea dentro de un bloque abierto con aridad distinta o token no numérico:
  `block.truncated_rows += 1`, `discarded_lines += 1`; el bloque sigue abierto.
- EOF cierra el bloque abierto con `terminated=False`; `# dump,end` o una cabecera
  nueva lo cierran con `terminated=True`.
- No se exige `# dump,begin` ni `# dump,end`: las capturas de `main` no los llevan
  (`evidence/mark-detection/gate-stopped-on-start-mark.log:1`).
- Cabeceras corruptas: si no casan con ningún kind, son `other`; no abortan.
- `t` puede repetirse (1 kHz comparte milisegundos); no se deduplica.

### 1.4 Selección por familia

```python
RANK = {"control": 0, "control_debug": 1, "odometry": 0, "odometry_debug": 1}

def select(family):
    candidates = [b for b in blocks if b.family == family and b.samples() >= 2]
    return max(candidates, key=lambda b: (RANK[b.kind], b.samples(), b.span_ms(), -b.index))
```

- Se prefiere debug sobre light (D5). Entre el mismo kind, el bloque más largo;
  empate: el primero del fichero (`-index`).
- Si el kind rico elegido tuviera <2 muestras, el filtro `samples() >= 2` ya lo
  excluye y se usa el light. El inventario marca `selected=0/1` y `fallback` si
  aplica.
- Los bloques no seleccionados se conservan en el inventario, pero no se dibujan.

### 1.5 `line_offset` único

```python
PRIORITY = ("control_debug", "control", "odometry_debug", "odometry")

def line_offset():
    for kind in PRIORITY:
        block = longest_block(kind, min_samples=2)
        if block and "line_offset" in block.data:
            return block, kind
    return None
```

- Nunca se dibujan dos `line_offset`. La leyenda usa `line_offset (<kind>)`.
- Si solo hay odometría, se usa; si no hay ninguno, el panel no existe.

### 1.6 Eventos START/END

- `robotracer` aporta `t_ms` propio; START/END/INTERSECTION se dibujan en los
  paneles temporales. `data-events=1` si se dibuja START o END.
- Si no hay `robotracer` pero `# map,begin` trae `start_distance_mm` y
  `end_distance_mm`, se interpolan a `t` con la distancia del bloque de odometría
  seleccionado: `0.5*(left_mm+right_mm)` si existe; si no, `mm` del macroarray. Si
  no hay serie de distancia, no se inventan marcadores.
- `source="map"` en el evento; la interpolación es lineal y monótona sobre la
  distancia acumulada.

### 1.7 Inventario

`inventory_lines()` devuelve una línea por bloque, estable y sin ANSI:

```text
# inventory,blocks=5,discarded_lines=0,comments=3,metadata_lines=8,ignored_lines=0,dump_complete=1
# block,index=1,kind=control,family=control,header_line=4,samples=500,fields=8,t0_ms=0,t1_ms=499,terminated=1,truncated=0,selected=0
# block,index=2,kind=control_debug,family=control,header_line=505,samples=5000,fields=13,t0_ms=0,t1_ms=4999,terminated=1,truncated=0,selected=1
# block,index=3,kind=odometry,family=odometry,header_line=5506,samples=500,fields=8,t0_ms=0,t1_ms=4999,terminated=1,truncated=0,selected=0
# block,index=4,kind=odometry_debug,family=odometry,header_line=6007,samples=1000,fields=20,t0_ms=0,t1_ms=4999,terminated=1,truncated=0,selected=1
# block,index=5,kind=macroarray,family=None,header_line=7008,samples=50,fields=12,t0_ms=0,t1_ms=4999,terminated=1,truncated=0,selected=0
# events,robotracer=2,map_start_end=1,start_ms=100,end_ms=4200
```

Los números exactos dependen del fixture; el formato y las claves son contrato.
El dashboard pinta una versión compacta (kind, muestras y rango) y conserva
`data-blocks` con los kinds únicos en orden de fichero.

### 1.8 API y errores

- `parse_stream(lines)` acepta cualquier iterable de `str` (con o sin `\n`).
  `parse_file(path)` es el wrapper con `open(..., errors="replace")`.
- `DebugLog.panels()` devuelve los IDs de panel disponibles según §3.3; debe
  coincidir exactamente con `DashboardResult.panels`.
- `parse_*` no lanza por una línea mala; solo propaga errores de IO.
- `classify_header` devuelve `None` para una línea que no es cabecera.
- No se modifica `tools/parse_odometry_log.py`; sus APIs siguen intactas.

## 2. Fixture `tools/fixtures/debug_stream.txt`

Determinista, versionado y con cabeceras reales de `src/sram.c:886-941`:

- `# capture,source=serial,mode=file,track=exotic,tool_version=1,commit=fixture`
- `# dump,begin,format=1,source=debug_sram,log_debug=1,records=N,dropped=0,flush_ok=1`
- `# map,begin,format=1,version=1,valid=0,start_distance_mm=...,end_distance_mm=...,wheel_separation_centi=12579`
- `control` (8 campos, ~400 filas, 1 kHz), `control_debug` (~400 filas),
  `odometry` (8 campos, ~400 filas), `odometry_debug` (20 campos, ~400 filas),
  `macroarray` (12 campos, ~20 filas).
- 2 líneas `robotracer,` (START y END) con `t` y `distance_mm`.
- `# dump,end,format=1,source=debug_sram`.

Requisitos del fixture:

- `line_offset` presente en los cuatro bloques, con valores distintos por bloque
  para poder comprobar la prioridad.
- Una fila truncada en `odometry_debug` (una columna menos) para probar
  `truncated_rows`; el resto del bloque sigue siendo válido.
- `macroarray` con `battery_mv` y `mm`; `control` con `battery_voltage`.
- Todos los valores finitos; sin `nan`/`inf`. El fixture es corto (<6000
  muestras/serie): la decimación larga se genera en el self-test, no en el fichero.

## 3. Dashboard `tools/plot_debug_dashboard.py`

### 3.1 Backend y salida

- `import matplotlib` y `matplotlib.use("Agg")` de forma lazy dentro de
  `_pyplot()`, después de `import` fallido → `DashboardUnavailable` con mensaje
  `matplotlib no disponible: instala python3-matplotlib`.
- `matplotlib.rcParams["svg.fonttype"] = "none"` antes de crear la figura: el texto
  queda como `<text>` y `--verify-artifacts` puede leerlo.
- SVG: `fig.savefig(out, format="svg", bbox_inches="tight", metadata={"Date": None},
  facecolor=fig.get_facecolor(), transparent=False)`.
- PNG: `fig.savefig(png, dpi=220, bbox_inches="tight",
  facecolor=fig.get_facecolor(), transparent=False)`.
- `numpy` se permite solo como dependencia de matplotlib (sombra de `slip`); no se
  añade otra dependencia.

### 3.2 Figura combinada

- Ancho 16 in. `pose` (si existe) es la primera fila, con 4.6 in de alto,
  `set_aspect("equal", adjustable="datalim")`, sin eje temporal; el alto total es
  la suma de la cabecera y las filas temporales.
- Las filas temporales van después, en el orden de §3.3, con `sharex` entre ellas;
  solo la última muestra etiquetas de `t (s)`. Altura 2.2 in por panel.
- Cabecera: `fig.text` con título `Debug Dashboard: <label> · <timestamp>` e
  inventario compacto de ≤3 líneas (`Bloques:`, `Muestras:`, `Decimación:`); si la
  entrada es filtrada, `Aviso: entrada filtrada (solo odometría)`. Detalle en §7.2.
- Margen superior: banda fija de ~1.0 in; `top=1-0.95/height` y `hspace=0.32`
  (F1b). El texto no debe solapar el primer panel.
- Eje X en segundos relativos: `t0 = min(t[0] de los bloques seleccionados)`;
  `x = (t - t0)/1000`. **Sin** eje secundario de distancia (D16): la distancia
  sigue en Pose XY.

### 3.3 Paneles

Orden de dibujo: `pose`, `linear-speed`, `wheel-speed`, `angular-speed`,
`line-offset`, `battery`, `pwm`, `slip-gyro`, `heading`. Un panel solo existe si
su condición se cumple; `data-panels` lista exactamente los dibujados.

| ID | Condición | Series y etiquetas | Eje Y |
|---|---|---|---|
| `pose` | odometría con `pos_x`,`pos_y` y ≥2 muestras | trayectoria; inicio/fin | `x (mm)`, `y (mm)` |
| `linear-speed` | cualquier serie de velocidad lineal | `target (control)`, `ideal (control)`, `measured (control)`, `EKF (odometry)`, `encoder (odometry_debug)` | `mm/s` |
| `wheel-speed` | control_debug left/right o odometry_debug left/right | `left (<fuente>)`, `right (<fuente>)`; control_debug tiene prioridad | `mm/s` |
| `angular-speed` | cualquier serie angular | `ideal (control)`, `measured (control)`, `EKF (odometry)`, `encoder (odometry_debug)`, `gyro (odometry_debug)`, cero | `rad/s` |
| `line-offset` | `line_offset()` no nulo | `line_offset (<kind>)`, bandas ±920 | `line_offset (u; 80 u/sensor)` |
| `battery` | control `battery_voltage` o macroarray `battery_mv` | `battery (control)` en V o `battery (macroarray)` en mV; prioridad control | `V` o `mV` |
| `pwm` | control_debug con `pwm_left`/`pwm_right` | `pwm_left`, `pwm_right` (eje izq.), `angular_voltage` (eje der.) | `PWM` / `V` |
| `slip-gyro` | odometry_debug con `gyro_rate`, `encoder_omega` o `gyro_bias` | `gyro (odometry_debug)`, `encoder (odometry_debug)`, `gyro_bias (odometry_debug)`; `slip>0.5` como sombra | `rad/s` |
| `heading` | odometría con `angle` | `angle (odometry)` | `deg` |

Notas de implementación:

- `linear-speed` incluye `encoder_v` solo desde odometry_debug; `EKF` desde
  cualquier odometría (`linear_speed`).
- `angular-speed` dibuja una línea cero gris punteada; no fija límites.
- `line-offset` anota `24 sensores · 80 u/sensor · clip ±920`; las bandas son
  `axhline(±920)`.
- `battery` no convierte unidades: V se muestra en V y mV en mV; si hay control y
  macroarray, gana control.
- `pwm` usa `twinx` para `angular_voltage`; `MOTORS_MAX_PWM=1049`
  (`include/constants.h:15`) se anota como referencia, pero los PWM son signed y
  no se recortan.
- `slip-gyro` sombrea los tramos con `slip > 0.5`; si solo hay `slip` (odometría
  light) no hay panel (no hay serie temporal que dibujar).
- `heading` dibuja `angle` tal cual (grados del log), sin desenvolver.
- `pose` usa marcadores de inicio (círculo) y fin (cuadrado); si hay eventos,
  escribe `START`/`END` junto a los puntos correspondientes.
- Los eventos START/END se dibujan como líneas verticales en todos los paneles
  temporales; las etiquetas `START`/`END` solo en el primero para no repetir.
- F1b no cambia el set de paneles; elimina el eje secundario de distancia y
  actualiza la presentación (§7).

### 3.4 Estadísticas, unidades y colores

- Para cada serie se calculan `min`, `max` y media sobre la serie **completa**
  (antes de decimar). F1b los muestra en la leyenda exterior:
  `<label>  ↓ <min>  ↑ <max>  x̄ <media> <unidad>` con 3–4 decimales según unidad
  (`mm/s` 1 decimal, `rad/s` 2, `V` 2, `PWM` 0, `deg` 1, `line_offset` 0).
- Si una serie no tiene valores finitos, no se dibuja ni se anota.
- Colores semánticos fijos, iguales en combinado y split (F1b, D17):

| Clave | Color | Uso |
|---|---|---|
| `target` | `#cbd5e1` | target lineal |
| `ideal` | `#60a5fa` | ideal lineal/angular |
| `measured` | `#fb923c` | medida de control |
| `ekf` | `#4ade80` | EKF/odometría |
| `encoder` | `#c084fc` | encoder |
| `gyro` | `#f87171` | gyro |
| `left` | `#38bdf8` | rueda izquierda |
| `right` | `#fb7185` | rueda derecha |
| `battery` | `#facc15` | batería |
| `line_offset` | `#fde047` | offset de línea |
| `pwm_left` | `#38bdf8` | PWM izquierdo |
| `pwm_right` | `#fb7185` | PWM derecho |
| `angular_voltage` | `#f472b6` | tensión angular |
| `slip` | `#f87171` | sombra de slip |
| `zero`/`band` | `#6b7280` | cero y bandas |

- Estilos: target `--`, ideal `-`, measured `-`, EKF `-` (algo más gruesa),
  encoder `--`, gyro `-`, `gyro_bias` `:`, izquierda/derecha `-`, bandas `--`.
- F1b: leyenda/estadísticas **fuera** del axes, a la derecha (`frameon=False`),
  `fontsize=6.4`; el axes conserva las unidades del eje. Detalle en §7.3.

### 3.5 Decimación

```python
def decimate(t, y, max_points):
    n = len(t)
    if max_points <= 0 or n <= max_points:
        return list(zip(t, y))
    buckets = max(1, max_points // 2)
    out = [(t[0], y[0])]
    for b in range(buckets):
        lo = 1 + (n - 2) * b // buckets
        hi = 1 + (n - 2) * (b + 1) // buckets
        if hi <= lo:
            continue
        i_min = min(range(lo, hi), key=lambda i: y[i])
        i_max = max(range(lo, hi), key=lambda i: y[i])
        for i in sorted({i_min, i_max}):
            out.append((t[i], y[i]))
    out.append((t[-1], y[-1]))
    return out
```

- `max_points` es por serie, no total. Salida ≤ `max_points + 2` (primero/último).
- `max_points=0` o `n <= max_points`: todos los puntos, `data-decimation="none"`.
- Los extremos (min/max) se preservan; la media anotada es la de la serie completa.
- Huecos: tras decimar, se parte la línea donde `t[i] - t[i-1] > 50 ms`
  (`MAX_GAP_MS` de `parse_odometry_log.py:79`). Se dibuja cada tramo por separado;
  **no se insertan NaN**.
- `--split` usa `max_points=0` (resolución completa). `--max-points N` fuerza el
  presupuesto del combinado; `N=0` lo desactiva.

### 3.6 Nombres de split

- Directorio: `<label>-<ts>-panels/` (el `stem` del dashboard sin `-dashboard`).
- Ficheros: `<panel>.svg` y, con `--png`, `<panel>.png`, con los IDs de §3.3.
- Un panel por figura independiente (`figsize=(14, 3.2)` temporal; `(7, 7)` pose),
  con el mismo `_plot_*` que el combinado para conservar colores, escalas,
  leyendas y estadísticas.
- `--split` no se ve afectado por `--max-points`: siempre resolución completa.
- La colisión de nombres la resuelve `pick_names` antes de crear el directorio.

### 3.7 Atributos `data-*` y presupuesto

Tras `savefig`, se inyectan atributos en el primer `<svg ...>` (texto, ASCII):

```text
data-dashboard="1"
data-blocks="control,control_debug,odometry,odometry_debug,macroarray"
data-selected="control_debug,odometry_debug"
data-panels="pose,linear-speed,wheel-speed,angular-speed,line-offset,battery,pwm,slip-gyro,heading"
data-decimation="6000"        # o "none"
data-points="6000"            # máximo de puntos dibujados por serie
data-events="1"               # 0 si no hay START/END
data-theme="dark"
data-legend="outside"
data-secondary-axis="none"
data-title="Debug Dashboard: exotic · 2026-12-08 11:45:00"
```

Cada SVG de `--split` lleva `data-panel="<id>"`, `data-points="<n>"`,
`data-theme="dark"`, `data-legend="outside"` y `data-title`.

Presupuesto: `DASHBOARD_MAX_BYTES = 20 * 1024 * 1024`. Tras escribir el combinado,
si `size >` límite:

- `DashboardResult.warning = "size=... > limit=..."`.
- El entrypoint imprime en stderr
  `# dashboard,warn=size,bytes=<n>,limit=20971520,hint=--split`.
- No se falla la captura. H2 exige que el dashboard largo de 50k muestras quede por
  debajo del límite con el presupuesto por defecto.

### 3.8 API

```python
PANEL_ORDER = ("pose", "linear-speed", "wheel-speed", "angular-speed",
               "line-offset", "battery", "pwm", "slip-gyro", "heading")
PANEL_TITLES = {...}
DEFAULT_MAX_POINTS = 6000
DASHBOARD_MAX_BYTES = 20 * 1024 * 1024
PNG_DPI = 220

@dataclass
class DashboardResult:
    path: Path | None
    png: Path | None
    split_dir: Path | None
    panels: tuple[str, ...]
    blocks: tuple[str, ...]
    points: int
    decimation: int | None
    events: bool
    size: int
    warning: str | None

def build_dashboard(log, out, *, max_points=DEFAULT_MAX_POINTS, png=False,
                    split=False, split_dir=None, title="", label="") -> DashboardResult
```

`out` puede ser `None` cuando `--no-dashboard`: en ese caso solo se generan los
paneles (`split=True` obligatorio) y `result.path=None`. `build_dashboard` lanza
`DashboardUnavailable` (matplotlib), `ValueError` (sin paneles representables) u
`OSError` (escritura); el entrypoint las traduce a §4.5.

## 4. Integración en `tools/robotracer_overlay.py`

### 4.1 Raw retenido

- `OverlayFilter` gana `self.raw: list[str]`.
- En `feed`, antes de cualquier decisión, si la línea no está vacía se añade
  `line.rstrip("\r\n")` a `raw` (se conservan comentarios, bloques no-odometría y
  basura). Las líneas en blanco no se guardan.
- El `.txt` filtrado sigue saliendo de `overlay.kept` y `filtered_text` sin cambios.
- El dashboard consume `overlay.raw` en memoria. `--raw` es una copia de
  persistencia: no se relee para dibujar.
- `--from-file` llena `raw` con todas las líneas del fichero; el filtro sigue
  produciendo el `.txt` actual.

### 4.2 Nombres

```python
@dataclass(frozen=True)
class ArtifactPaths:
    timestamp: str
    txt: Path
    overlay: Path
    plot: Path | None
    raw: Path | None
    dashboard: Path | None
    dashboard_png: Path | None
    panels_dir: Path | None

pick_names(output_dir, label, now, *, with_plot=False, with_raw=False,
           with_dashboard=True, with_png=False, with_split=False) -> ArtifactPaths
```

- `txt` = `<label>-<ts>.txt`; `overlay` = `<label>-<ts>-overlay.svg`;
  `plot` = `<label>-<ts>-plot.svg`; `raw` = `<label>-<ts>-raw.txt`;
  `dashboard` = `<label>-<ts>-dashboard.svg`;
  `dashboard_png` = `<label>-<ts>-dashboard.png`;
  `panels_dir` = `<label>-<ts>-panels`.
- `with_plot` conserva el comportamiento actual (solo se reserva si se pide).
- La colisión avanza `ts` un segundo mientras exista **cualquiera** de los
  artefactos pedidos (incluido el directorio de paneles).
- `--split` sin dashboard: `dashboard=None`, `panels_dir` reservado.

### 4.3 CLI

Flags nuevos: `--raw`, `--no-dashboard`, `--split`, `--png`, `--max-points N`.
`--plot` no cambia. `--png` es un flag en captura y en verify (mismo nombre, modo
distinto, como `--plot`).

Reglas:

- `--no-dashboard` omite el SVG combinado; `--split` sigue generando paneles.
- `--png` con `--no-dashboard` y sin `--split` → error 2 (no hay nada que generar).
- `--max-points` entero `>= 0`; negativo → error 2; `0` = resolución completa.
- `--split` implica paneles a resolución completa aunque `--max-points` sea >0.
- `--raw` no cambia el filtro ni el `.txt`; solo escribe `<stem>-raw.txt`.

### 4.4 Secuencia y aislamiento de fallos

Orden en `_run`:

1. Captura (serie o fichero) y comprobación de `rows > 0` actual.
2. `pick_names` con los flags pedidos.
3. `atomic_write(txt, filtered_text(...))` (obligatorio; fallo → 2).
4. `--raw`: `atomic_write(raw, "\n".join(overlay.raw) + "\n")`, sin cabecera
   sintética: es una copia fiel del stream (sin líneas en blanco). Si falla: aviso,
   se conserva lo escrito y se sigue (código 4).
5. `render_artifacts(...)` del overlay actual (obligatorio; fallo → 2).
6. Si `not --no-dashboard` o `--split`: `debug_log.parse_stream(overlay.raw)` y
   `plot_debug_dashboard.build_dashboard(...)` con `out=None` si `--no-dashboard`.
   `title` es `<label> · <YYYY-MM-DD HH:MM:SS>` (se formatea `paths.timestamp`
   solo para mostrar; el fichero conserva `YYYYMMDD-HHMMSS`). La entrada es
   filtrada si `meta["capture"].get("source") ==
   "robotracer_overlay"` **o** si hay odometría pero ningún bloque de control ni
   macroarray (fallback para `.txt` antiguos sin cabecera). En ese caso imprime
   `# dashboard,warn=filtered_input,panels=<n>` y continúa.
7. Resumen stdout.

Un fallo del dashboard (matplotlib, sin paneles, IO) no borra `.txt`/overlay: se
imprime `# dashboard,status=error,reason=<...>` y se devuelve 4. Si el combinado se
escribió pero falló un panel, se conserva el combinado; el resumen refleja lo que
existe en disco.

### 4.5 Resumen y códigos de salida

Formato final (los campos `txt`/`overlay`/`plot` conservan su orden y `plot` sigue
siendo el último, para no romper los regex de `tools/verify_overlays.sh:67-69`):

```text
# overlay,status=ok,track=<label>,stop=<stop>,rows=<n>,quality=<pass|fail>,dashboard=<ruta|->,dashboard_png=<ruta|->,split=<dir|->,txt=<ruta>,overlay=<ruta>,plot=<ruta|->
```

- `dashboard=-` si `--no-dashboard` o si falló; `dashboard_png=-` si no se pidió o
  no se escribió; `split=-` si no se pidió o falló.
- `--raw` no añade campo: la ruta se deriva del `stem` del `.txt`
  (`<stem>-raw.txt`) y `verify_dashboard.sh` la comprueba por convención.
- Códigos: 0 ok; 1 self-test/verify; 2 uso/IO/render del overlay; 3 timeout/ vacío
  sin odometría; 4 dashboard no disponible/fallido (artefactos previos
  conservados); 130 Ctrl-C.

### 4.6 `--verify-artifacts`

Firma compatible (nuevos argumentos keyword-only):

```python
verify_artifacts(txt, overlay_path, plot_path, min_rows, report=True, *,
                 dashboard=None, split_dir=None, png=False)
```

Checks nuevos (los actuales no cambian):

| Check | Assert |
|---|---|
| `dashboard.parse` | XML parseable y raíz `svg` |
| `dashboard.no_nan` | `_has_nan` falso |
| `dashboard.attrs` | `data-dashboard=1`, `data-panels` no vacío y ⊆ `PANEL_ORDER`, `data-blocks` no vacío, `data-selected` no vacío, `data-decimation`, `data-points` numérico; F1b: `data-theme=dark`, `data-legend=outside`, `data-secondary-axis=none`, `data-title` no vacío |
| `dashboard.inventory` | cada kind de `data-blocks` aparece con su etiqueta capitalizada (`Control debug`, `Odometría debug`, `Macroarray`…); `Muestras:` presente |
| `dashboard.panels` | cada panel de `data-panels` tiene su título de `PANEL_TITLES` en `<text>`; el set mínimo garantizado por `data-selected` está presente: control → `linear-speed`; control_debug → `pwm`; odometry → `pose`+`heading`; odometry_debug → `slip-gyro`; hay al menos un `t (s)` salvo que solo exista `pose` |
| `dashboard.units` | `mm/s` (lineal/ruedas), `rad/s` (angular/slip), `line_offset` + `80 u/sensor`, `V` o `mV` (batería), `PWM`+`V` (pwm), `deg` (rumbo), `mm` (pose) |
| `dashboard.decimation` | texto con `Decimación`; si `data-decimation != none`, `data-points <= N + 2` |
| `dashboard.theme` | F1b: `data-theme=dark`, fondo `#000000` en el SVG y ningún fondo `#ffffff` |
| `dashboard.title` | F1b: `data-title` y primer `<text>` empiezan por `Debug Dashboard: `, con ` · ` y timestamp `YYYY-MM-DD HH:MM:SS` |
| `dashboard.legend` | F1b: `data-legend=outside`; hay `↓`, `↑`, `x̄` en `<text>`; no quedan `min=`/`media=` dentro del axes |
| `dashboard.secondary_axis` | F1b: `data-secondary-axis=none` y no hay `distancia (m)` en `<text>` |
| `dashboard.events` | si `data-events=1`, textos `START` y `END` |
| `dashboard.size` | `st_size <= 20*1024*1024` |
| `dashboard.png` | con `--png`: existe `<dashboard>.png`, magic `\x89PNG\r\n\x1a\n`, tamaño > 0 |
| `split.dir` | con `--split-dir`: existe; `{stem de *.svg}` == `set(data-panels)` |
| `split.svg` | cada uno parsea, `data-panel` coincide, título del panel, `t (s)` (pose: `x (mm)`), sin `nan`; F1b: `data-theme=dark`, `data-legend=outside`, `data-title` y sin `distancia (m)` |
| `split.png` | con `--png`: cada `<panel>.png` existe con magic PNG |

Reglas CLI:

- `--split-dir` requiere `--dashboard` (necesita `data-panels`); si no → error 2.
- `--png` requiere `--dashboard` o `--split-dir`; si no → error 2.
- `--dashboard`/`--split-dir` inexistentes → error 2.
- `--min-rows` sigue aplicando al `.txt`.
- El informe `VERIFY: PASS (...)` mantiene el formato; se añaden checks al contador.

### 4.7 Self-test

`tools/debug_log.py --self-test`:

1. Fixture: 5 bloques, kinds/familias/muestras/campos/rangos; `discarded=0`.
2. `select("control")` = control_debug y `select("odometry")` = odometry_debug.
3. `line_offset()` = control_debug; sin control, odometry_debug; solo light,
   odometry.
4. Fila truncada → `truncated_rows=1`, `discarded_lines=1`; el bloque sigue válido.
5. Bloque cortado a EOF → `terminated=False`; sus muestras se usan.
6. Dos bloques del mismo kind → gana el largo.
7. Marcador con prefijo (`Sensor 1# dump,begin,...`) y `# capture` fusionado.
8. `t,foo,bar` → `other`, inventariado, sin panel, sin excepción.
9. `parse_stream(texto.splitlines())` == `parse_file(tmp)` en contadores.
10. `signal,`/`mark-raw,` ignorados sin descartes.

`tools/plot_debug_dashboard.py --self-test`:

1. Fixture → SVG; 9 paneles exactos en `data-panels` y en el orden de §3.3.
2. `data-blocks`, `data-selected`, `data-decimation`, `data-points`, `data-events`,
   `data-theme`, `data-legend`, `data-secondary-axis` y `data-title` presentes y
   coherentes.
3. Títulos/unidades/etiquetas de los 9 paneles; `±920` y `80 u/sensor`; pose en mm;
   `↓`, `↑`, `x̄` por serie con unidades.
4. Decimación corta: `data-decimation=none` y todos los puntos.
5. Decimación larga (50k muestras generadas en memoria): cada serie ≤6000+2,
   `data-points` coherente, un pico sintético se conserva, SVG ≤20 MiB.
6. Split: 9 SVGs con nombres exactos, `data-panel`, resolución completa; PNG con
   magic si `png=True`.
7. PNG combinado con `png=True` sin split; no hay `-panels/`.
8. Solo un bloque `other`/sin series → `ValueError` de "sin paneles".
9. Hueco de 5 s → varias líneas por serie y ningún `nan`.
10. Dos ejecuciones producen el mismo `data-panels` y no incluyen `Date:`.
11. H7: fondo/axes `#000000`, textos/rejilla/spines oscuros, contraste ≥3:1 en
    series y ≥4.5:1 en textos, PNG opaco (alfa 1) y split igual.
12. H8: título `Debug Dashboard: … · YYYY-MM-DD HH:MM:SS`, inventario ≤3 líneas,
    `Bloques:`/`Muestras:`/`Decimación:` capitalizados, hueco con la primera axes
    ≤0.35 in y sin solape; `top≥0.93`/`hspace≤0.36`.
13. H9: leyendas fuera (`x0≥ax.x1`, `x1≤fig.x1`, intersección 0), `frameon=False`,
    `↓/↑/x̄` con unidades, `pwm` con PWM y V; split igual.
14. H10: sin `distancia (m)` ni `twiny`, `data-secondary-axis=none`; los checks
    F1 de paneles/decimación/huecos/split siguen verdes.

`tools/robotracer_overlay.py --self-test` (se conservan los checks actuales):

1. `overlay.raw` contiene la cabecera de control; el `.txt` filtrado no.
2. Default: `.txt` + overlay + dashboard; resumen con `dashboard=`,
   `dashboard_png=-`, `split=-`. El check histórico `cli.default.count` pasa a
   esperar 2 SVG (overlay + dashboard) y 0 PNG.
3. `--raw`: `<stem>-raw.txt` contiene control y macroarray; `.txt` no.
4. `--split --png`: dashboard + 9 paneles SVG/PNG; resumen `split=<dir>`,
   `dashboard_png=<ruta>`.
5. `--no-dashboard`: sin dashboard/paneles; resumen `dashboard=-`; `.txt`/overlay
   presentes.
6. `--from-file` sobre un `.txt` generado por el propio overlay: aviso
   `filtered_input` y paneles solo de odometría; rc 0.
7. `--from-file` raw: paneles completos.
8. Fallo simulado de `build_dashboard` → rc 4, `.txt`/overlay existen,
   `# dashboard,status=error`, `dashboard=-`.
9. `--verify-artifacts --dashboard` acepta el generado y rechaza mutaciones
   (sin `data-panels`, `nan`, título cambiado, `data-selected` sin su panel
   obligatorio; F1b: sin `data-theme`, `data-legend=inside`, `data-secondary-axis`
   con distancia o `data-title` sin prefijo).
10. `--verify-artifacts --split-dir` rechaza un panel ausente; `--png` exige PNG.
11. `--max-points 500` sobre un raw largo: `data-points <= 502`.
12. `--png --no-dashboard` sin `--split` → rc 2.
13. El dashboard generado por el entrypoint lleva el título
    `Debug Dashboard: exotic · YYYY-MM-DD HH:MM:SS` y el inventario F1b.

## 5. `tools/verify_dashboard.sh` y evidencia

```text
tools/verify_dashboard.sh [host|e2e|all] [EVIDENCIA [ARTEFACTOS]]
```

- Default: `EVIDENCIA=evidence/dashboard/F1`, `ARTEFACTOS=$EVIDENCIA/H4`.
- `host`: H1 (`debug_log`), H2 (`plot_debug_dashboard`), H3 (`robotracer_overlay`)
  y H5 (compatibilidad); escribe `host.txt` con líneas `## H1`…`## H5`.
- `e2e`: H4; genera `H4/default`, `H4/split`, `H4/nodash` con el fixture y valida
  con `--verify-artifacts`; además ejecuta
  `tools/verify_overlays.sh e2e <tmp>/overlays <tmp>/overlays/G` para comprobar que
  la suite de overlays sigue verde con `--no-dashboard`; escribe `e2e.txt`.
- `all`: host + e2e.
- No reescribe `evidence/overlays/F1d/` ni ejecuta `verify_overlays.sh` con sus
  defaults; H5 usa un directorio temporal para el `.txt` filtrado.
- H5 pasos:
  1. `--from-file tools/fixtures/debug_stream.txt --output-dir <tmp>` → genera un
     `.txt` filtrado.
  2. `--from-file <tmp>/<label>-<ts>.txt` → aviso `filtered_input`, dashboard con
     paneles de odometría (pose, linear-speed, wheel-speed, angular-speed,
     line-offset, slip-gyro, heading), verify PASS.
  3. `--from-file tools/fixtures/overlay_stream.txt` (fixture antiguo) → rc 0 y
     paneles lógicos; su bloque de control no estándar se inventaría como `other`.
  4. `--no-dashboard` → sin dashboard, `.txt`/overlay, resumen con los campos
     antiguos intactos.
  5. `--raw` → el raw contiene control; el `.txt` no.
- Evidencia: `host.txt`, `e2e.txt`, `gate.txt`, `H4/`, `H5/` y `MANIFEST.md` con
  `Test | Comando | Commit | MD5 | Resultado | Ficheros`. Es manual:
  `workspace.py evidence` no cubre `source_code/evidence/`
  (mismo criterio que `evidence/overlays/README.md`).

## 6. Orden de implementación

1. `debug_log.py` + fixture + H1.
2. `plot_debug_dashboard.py` + H2.
3. `robotracer_overlay.py` (raw, nombres, CLI, resumen, verify) + H3.
4. `verify_dashboard.sh` + H4/H5 + evidencia.
5. `./tools/gate.sh` + H6 + `MANIFEST.md`.
6. F1b (D13–D17): tema/cabecera/leyenda/sin distancia + self-test H7–H10;
   `robotracer_overlay.py` (título y verify) y gate H11.
7. F2: S1/S2 tras un raw real con `--raw`.

## 7. F1b — Presentación oscura y leyendas fuera

> Sustituye la presentación de §3.2–§3.4 y los checks de §4.6. El estado de F1b
> vive en `PROGRESS.md`; las pruebas en `BENCH.md` (H7–H11).

### 7.1 Tema (D13)

Constantes en `tools/plot_debug_dashboard.py`, junto a `COLORS`:

```python
DARK_BG = "#000000"       # figura y axes, igual que las pistas
DARK_AXES = "#000000"
DARK_GRID = "#1f2937"     # rejilla tenue
DARK_TEXT = "#e5e7eb"     # títulos, ticks, etiquetas
DARK_MUTED = "#9ca3af"    # notas y anotaciones
DARK_SPINE = "#374151"    # bordes del axes
```

- Aplicar a **combinado y split**: `fig.patch`/`ax.set_facecolor`, títulos,
  labels, ticks, leyendas, rejilla, spines, `axhline` de cero/bandas y anotaciones
  (`inicio`/`fin`, `START`/`END`, `MOTORS_MAX_PWM`, bandas).
- `_save_svg`/`_save_png` pasan `facecolor=fig.get_facecolor()` y
  `transparent=False`; PNG sin alfa y SVG sin `<path style="fill: #ffffff">`.
- `svg.fonttype="none"` y PNG 220 dpi no cambian.
- El fondo `#000000` coincide con las pistas (`plot_odometry_track.py:465` y
  `evidence/overlays/F1d/G11/*-overlay.svg:19`); los SVG de pista usan
  `overlay-background` negro.

### 7.2 Cabecera y título (D14)

- Título exacto: `Debug Dashboard: <label> · <YYYY-MM-DD HH:MM:SS>`.
  `ArtifactPaths.timestamp` sigue siendo `YYYYMMDD-HHMMSS`
  (`robotracer_overlay.py:414`), pero el entrypoint pasa a `build_dashboard`
  `title="<label> · <YYYY-MM-DD HH:MM:SS>"`; `_display_title` antepone
  `Debug Dashboard: ` si falta y evita duplicarlo.
- Inventario compacto, máximo 3 líneas:
  1. `Bloques: Control debug 400 · Odometría debug 399 · Control 400 · Odometría 400 · Macroarray 20 · Decimación: 6000 pts/serie`
  2. `Muestras: 1619 · Rango: 0.00–7.98 s`
  3. `Aviso: entrada filtrada (solo odometría)` si aplica.
  Si la línea 1 no cabe, se trunca con `…`/`+N`; nunca más de 3 líneas.
- Capitalización: `Control`, `Control debug`, `Odometría`, `Odometría debug`,
  `Macroarray`, `Yaw step`, `Other`, `Bloques`, `Muestras`, `Rango`, `Decimación`.
- Banda de cabecera fija (~1.0 in desde el borde superior): título a 0.18 in,
  líneas a 0.36/0.52 in, primera axes a 0.95 in (`top=1-0.95/height`).
  `hspace=0.32`; se elimina `max(0.45, 1.0 - (0.10 + 0.012*n))`
  (`plot_debug_dashboard.py:709-710`).
- Split: título `Debug Dashboard: <label> · <ts> · <Panel>`; sin inventario, con
  la misma banda y tema.

### 7.3 Leyenda y estadísticas fuera (D15)

- Cada panel tiene una columna de información a la derecha del axes, alineada con
  su borde superior. Se dibuja con `ax.legend(..., bbox_to_anchor=(1.01, 1.0),
  loc="upper left", borderaxespad=0, frameon=False, fontsize=6.4,
  handlelength=1.4, handletextpad=0.4, labelspacing=0.25)`.
- Cada entrada: swatch del color + etiqueta + `↓ <min>  ↑ <max>  x̄ <media>` +
  unidad (`mm/s`, `rad/s`, `V`, `mV`, `PWM`, `deg`, `u`). Formato de valores:
  `_format_value` (1 decimal mm/s, 2 rad/s/V, 0 PWM/mV/line_offset, 1 deg).
- Stats sobre la serie completa, antes de decimar; si no hay valores finitos no
  hay entrada.
- `pwm`: combinar handles de `ax` y `twinx` en una sola leyenda (PWM y V).
  `pose`: entrada `EKF (odometry)` + `x`/`y` con `↓/↑/x̄` en mm + `● inicio`/
  `■ fin`.
- Sin caja opaca: `frameon=False`; si se usa fondo, `DARK_BG` con alpha ≤0.35.
- Márgenes: `right=0.79` combinado y `0.76` split (pose split `0.82`); el bbox
  de la leyenda debe quedar dentro de la figura y no intersectar el axes. Se
  elimina `_draw_stats` dentro del axes (`:317-332`) y los `ax.legend` dentro
  (`:501-543`).

### 7.4 Sin eje de distancia (D16)

- Eliminar `_secondary_distance_axis` (`:420-449`), `_interp_linear`
  (`:395-417`), el import `bisect` si queda sin uso y la llamada
  (`:703-704`).
- El primer panel temporal queda solo con `t (s)`; no hay `distancia (m)` ni
  `twiny` (el `twinx` de `pwm` se conserva).
- La distancia sigue en `pose` (EKF); no se añade panel de distancia.
- Quitar de tests/datos cualquier expectativa de etiquetas `1.79/4.75/…`.

### 7.5 Colores de series (D17)

`COLORS` conserva las claves semánticas y cambia los hex:

| Clave | Hex | Uso |
|---|---|---|
| `target` | `#cbd5e1` | target lineal |
| `ideal` | `#60a5fa` | ideal lineal/angular |
| `measured` | `#fb923c` | medida de control |
| `ekf` | `#4ade80` | EKF/odometría |
| `encoder` | `#c084fc` | encoder |
| `gyro` | `#f87171` | gyro |
| `left` | `#38bdf8` | rueda izquierda |
| `right` | `#fb7185` | rueda derecha |
| `battery` | `#facc15` | batería |
| `line_offset` | `#fde047` | offset de línea |
| `pwm_left` | `#38bdf8` | PWM izquierdo |
| `pwm_right` | `#fb7185` | PWM derecho |
| `angular_voltage` | `#f472b6` | tensión angular |
| `slip` | `#f87171` | sombra de slip |
| `zero`/`band` | `#6b7280` | cero y bandas |

- Series ≥3:1 sobre `#000000`; textos `DARK_TEXT`/`DARK_MUTED` ≥4.5:1. Los
  estilos de línea (`--`, `-`, `:`, grosores) no cambian.
- START `#4ade80` y END `#f87171`, líneas punteadas y etiquetas visibles.
- El self-test de huecos deja de buscar `#22c55e` fijo: usa `COLORS["ekf"]`.

### 7.6 Verify y self-test F1b

- `data-*` nuevos: `data-theme="dark"`, `data-legend="outside"`,
  `data-secondary-axis="none"`, `data-title` en el root; cada split añade
  `data-theme`, `data-legend` y `data-title`.
- `--verify-artifacts`: `dashboard.attrs` exige los atributos nuevos;
  `dashboard.inventory` espera etiquetas capitalizadas y `Muestras:`;
  `dashboard.decimation` espera `Decimación`; nuevos `dashboard.theme`,
  `dashboard.title`, `dashboard.legend`, `dashboard.secondary_axis`; `split.svg`
  repite tema/título/leyenda/sin distancia.
- Mutaciones que deben fallar: quitar `data-theme`, cambiar
  `data-legend="inside"`, poner `data-secondary-axis="distance"`, quitar el
  prefijo `Debug Dashboard:`, o dejar `distancia (m)` en el SVG.
- `tools/verify_dashboard.sh` no cambia de flujo; H5.3 pasa de `grep "other:"` a
  `grep "Other "` (D14). H7–H10 usan el self-test; H10 reutiliza `all` en
  `evidence/dashboard/F1b/regression`; H11 es el gate.
