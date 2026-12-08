# DESIGN — Overlays SVG de odometría sobre las pistas

> Contrato estable de F1 (host/offline) y F1b (panel/fondo). El contrato vigente
> de F1d vive en `ROADMAP.md` §5.11; F1c quedó cerrada en §5.10. Rama:
> `feat/track-overlays` · Base: `main@5b2d9b20ec31`.

## 1. Fuente del port y tools

La fuente es `feat/line_loop_2000` @ `6357953fc124` (más nueva que
`feat/robotracer_map`). Allí están las 7 tools y los 3 SVG:

- `tools/parse_odometry_log.py`, `compare_track_svg.py`, `track_config.py`,
  `track_import.py`, `analyze_robotracer_map.py`, `reconstruct_track_line.py`,
  `plot_odometry_track.py`.
- `.work/features/robotracer_map/robotracer-track-exotic-team.svg` (activa),
  `robotracer-track-opr.svg` (legada) y `robotracer-track.svg` (alias simbólico).

`track_config.py:31-34` fija `TRACK_DIR` y los tres nombres; `compare_track_svg.py:69-75`
fija su `DEFAULT_SVG` a la pista OPR. El `parse_odometry_log.py` de `main` es una
versión antigua: no exporta `read_capture_meta`, `reset_clip` ni
`segment_reset_info`, que `reconstruct_track_line.py:91-97` importa. Por eso se
porta el parser actual, no se parchea el viejo.

Copiar desde la rama manteniendo el contenido y los algoritmos; solo se cambian
las rutas de pista indicadas en D2:

| Origen `feat/line_loop_2000` | Destino en `main` | Nota |
|---|---|---|
| `tools/parse_odometry_log.py` | `tools/parse_odometry_log.py` | Reemplaza el viejo; conserva `--csv/--no-plot/--assert-f20b` y exporta `read_capture_meta`, `reset_clip`, `segment_reset_info`. |
| `tools/compare_track_svg.py` | `tools/compare_track_svg.py` | Cargador OPR y comparador; actualizar `DEFAULT_SVG`. |
| `tools/track_config.py` | `tools/track_config.py` | Perfiles y rutas; actualizar `TRACK_DIR`. |
| `tools/track_import.py` | `tools/track_import.py` | Importador exotic y `load_track_auto`. |
| `tools/analyze_robotracer_map.py` | `tools/analyze_robotracer_map.py` | `plot_odometry_track` lo importa (`:64`). |
| `tools/reconstruct_track_line.py` | `tools/reconstruct_track_line.py` | Geometría y métricas. |
| `tools/plot_odometry_track.py` | `tools/plot_odometry_track.py` | `build_run` y render de overlay/plot. |

No se portan scripts auxiliares de la rama (`capture_*`, `bench.sh`, `verify.sh`,
`plot_robotracer_map.py`, etc.): no forman parte de F1.

## 2. Assets de pista

Crear:

- `.work/features/track_overlays/tracks/robotracer-track-exotic-team.svg`
- `.work/features/track_overlays/tracks/robotracer-track-opr.svg`
- `.work/features/track_overlays/tracks/robotracer-track.svg` → symlink relativo
  a `robotracer-track-opr.svg` (modo `120000`; **no** copiarlo como fichero de
  texto, o `track_config._selftest` falla).

Cambios de ruta exactos:

- `track_config.py:31`:
  `TRACK_DIR = ROOT / ".work" / "features" / "track_overlays" / "tracks"`.
- `compare_track_svg.py:69-75`: `DEFAULT_SVG` apunta a
  `.work/features/track_overlays/tracks/robotracer-track-opr.svg`.

No se edita el contenido de los SVG.

## 3. Firmware, formato y marcadores

- UART a **115200 8N1** (`src/setup.c:56-61`).
- `DEBUG_SRAM = 1` (`include/debug.h:19`); el menú de configuración tiene
  `MODE_DEBUG = 1` y 9 valores (`src/menu_configs.c:3-11`); el valor 1 dispara el
  volcado (`src/debug.c:105-122`).
- En `feat/line_loop_2000` el volcado va enmarcado por
  `# dump,begin,...` (`src/debug.c:300`) y `# dump,end,...` (`src/debug.c:307`).
  En `main` no existen esos marcadores; el launcher debe parar por inactividad o
  timeout.
- Cabeceras de odometría: ligera
  `t,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip`
  (`src/sram.c:1139`) y completa con `left_mm/right_mm/...` (`src/sram.c:1154`).
  El volcado imprime además control, macroarray, eventos y señal; el filtro se
  queda solo con los bloques de odometría y los comentarios de procedencia.
- `read_capture_meta` lee `# capture`, `# dump,begin/end` y `# map,begin`
  (clave=valor). Conservar esos comentarios permite que `prepare_capture` use
  `map_end_pose` cuando exista.

## 4. Geometría y pistas (no se reinventan)

- Array de 24 sensores, centro 111,600 mm, radio 60 mm, semiángulo 51,35°,
  índice 0 a la izquierda, centro detrás, 80 unidades por sensor y clip a 920:
  `reconstruct_track_line.py:107-118`.
- `ArrayGeometry` y `reconstruct_line` ya implementan la geometría:
  `reconstruct_track_line.py:149-173` y `:365-382`.
- `plot_odometry_track.build_run` (`:162`) carga la captura y calcula pose/línea;
  `trajectories` (`:291`) dibuja sólida la línea y discontinua la pose;
  `overlay_fragment`/`render_overlay` (`:406`, `:440`) y `render_plot` (`:497`)
  escriben los dos SVG.
- Perfiles: `track_config.profile` detecta `opr` (`Sketch_w...`) y `exotic`
  (`MODELSKETCH_VISIBLE` + `path54`); `track_import.load_track_auto` elige el
  cargador correcto. La pista activa por defecto es `exotic`.

## 5. CLI de `tools/robotracer_overlay.py` (F1)

```text
python3 tools/robotracer_overlay.py [--from-file PATH | --port DEV]
    [--baud N] [--track {opr,exotic} | --svg PATH]
    [--output-dir DIR] [--timeout S] [--idle-timeout S]
python3 tools/robotracer_overlay.py --self-test
python3 tools/robotracer_overlay.py --verify-artifacts TXT OVERLAY PLOT [--min-rows N]
```

| Opción | Defecto | Contrato |
|---|---|---|
| `--port` | `/dev/ttyACM0` | Puerto serie; `--from-file` es la alternativa offline. |
| `--baud` | `115200` | Soportados 9600/19200/38400/57600/115200; otro valor → error 2. |
| `--track` | `exotic` | `opr` → `track_config.LEGACY_SVG`; `exotic` → `ACTIVE_SVG`. |
| `--svg` | — | Ruta explícita; excluyente con `--track`. El label sale de `profile()` (`opr`/`exotic`) o `custom` si es `unknown`. |
| `--from-file` | — | Lee un volcado ya grabado y aplica el mismo filtro; excluyente con `--port`. |
| `--output-dir` | `source_code/evidence/overlays` | Se crea si falta; rutas relativas al cwd. |
| `--timeout` | `180.0` | Segundos totales desde abrir el puerto. |
| `--idle-timeout` | `5.0` | Segundos sin bytes **tras empezar a grabar**; en `main` sustituye a `# dump,end`. |
| `--self-test` | — | Modo offline; no abre puerto ni escribe evidencia. |
| `--verify-artifacts` | — | Valida un `.txt` y los SVG ya generados; `--min-rows` (defecto 2) fija el mínimo de filas. |

`--track` y `--svg` se declaran en un grupo mutuamente excluyente; si no se pasa
ninguno, se resuelve `exotic`. `ROBOTRACER_TRACK_SVG` no altera este entrypoint:
la selección es explícita.

## 6. Ingesta y filtro

El filtro es una máquina de estados pura y testeable sin puerto:

- **Espera:** al conectar, se guardan solo líneas `#` en un pre-roll acotado
  (200 líneas). No se escribe fichero.
- **Inicio:** `# dump,begin` inicia la grabación y limpia el pre-roll (se queda
  con el propio marcador). Si no hay marcador (firmware de `main`), la primera
  cabecera de odometría inicia la grabación y vuelca el pre-roll.
- **Cabeceras:** una línea cuyo primer campo es `t` se clasifica con la misma
  regla que `parse_odometry_log._header_kind`: `pos_x/pos_y/angle` → odometría;
  `ideal_linear_speed` u otra → se descarta y se cierra el bloque.
- **Filas:** solo se conservan filas del bloque de odometría con el mismo número
  de columnas que su cabecera y todos los campos numéricos. Las filas de control
  y de otros bloques se descartan.
- **Comentarios:** se conservan todas las líneas `#` una vez grabando, incluidos
  `# capture`, `# map,begin/end`, `# dump,end` y los marcadores mezclados con
  texto de un `printf` (se busca el marcador en cualquier posición).
- **Parada:** `# dump,end` corta de inmediato; si no llega, `--idle-timeout` sin
  bytes desde el último dato; `--timeout` global siempre. Con datos capturados
  se finaliza y se escribe; sin ninguna fila de odometría se sale con error 3.
- **Fichero:** `--from-file` procesa hasta `# dump,end` o EOF, sin idle/timeout.

El `.txt` empieza con una línea de procedencia:

```text
# capture,source=robotracer_overlay,mode=serial|file,track=<label>,tool_version=1
```

Seguida de las líneas filtradas. La escritura del `.txt` es atómica (temporal +
`os.replace`). El `.txt` no contiene el volcado crudo ni las filas de control.

## 7. Salidas y nombres (F1)

Para un label `<pista>` y un instante local `YYYYMMDD-HHMMSS`, se escriben:

- `<pista>-<YYYYMMDD-HHMMSS>.txt` — datos filtrados.
- `<pista>-<YYYYMMDD-HHMMSS>-overlay.svg` — SVG real de la pista + trayectorias.
- `<pista>-<YYYYMMDD-HHMMSS>-plot.svg` — lienzo limpio + trayectorias.

Si cualquiera de los tres nombres ya existe, se avanza el reloj un segundo y se
recalcula el juego completo (no se usa sufijo `-2`). El timestamp es el de
finalización de la captura/fichero, en hora local. El resumen final por stdout es
machine-readable:

```text
# overlay,status=ok,track=exotic,stop=dump_end,rows=361,txt=...,overlay=...,plot=...
```

Los errores y el progreso van por stderr. Códigos: `0` éxito, `1` self-test o
verificación fallida, `2` uso/IO/render, `3` timeout sin odometría. `Ctrl-C`
finaliza lo capturado si hay datos y sale `130`.

F1c cambia el defecto a `.txt` + overlay y hace `--plot` opt-in; el nombre y el
`.txt` no cambian (ver `ROADMAP.md` §5.10).

## 8. Render (F1)

`robotracer_overlay.py` reutiliza el pipeline portado, sin duplicar geometría:

1. `svg = ACTIVE_SVG | LEGACY_SVG | --svg`; `track = load_track_auto(svg)`.
2. `run = build_run(txt, track, ArrayGeometry(), line_frame=False, label=label)`.
3. `fragment = overlay_fragment(track, [run], pose=True, line_frame=False, title)`.
4. `render_overlay(svg, fragment, overlay_path, extra_points=run.line + run.pose)`.
5. `render_plot(track, [run], pose=True, line_frame=False, title, plot_path)`.

`pose=True` garantiza la pose discontinua además de la línea sólida. El título
incluye pista, timestamp y la leyenda "pose discontinua / línea reconstruida".
No se usa `matplotlib` ni `numpy`. F1c sustituye el contenido del panel y hace
opcional el paso 5; `render_plot` no se rediseña.

## 9. Verificación y fixture (F1)

- `--self-test`: fixture sintético en memoria (control + dos bloques de
  odometría + marcadores), filtro, nombres/colisión, selección de pista,
  end-to-end para `exotic` y `opr`, y rechazo de artefactos manipulados. No toca
  puerto ni `evidence/`.
- `--verify-artifacts TXT OVERLAY PLOT`: `parse()` debe encontrar un bloque de
  odometría con `pos_x/pos_y/angle/line_offset` y ≥ `--min-rows`; el `.txt` no
  debe contener ninguna línea que empiece por `t,target_linear_speed`;
  el overlay debe parsear, conservar el SVG base (al menos un `<path>` fuera del
  grupo), tener `id="f43e-overlay"` y exactamente dos `<polyline>` dentro del
  grupo (una con `stroke-dasharray`, otra sin); el plot
  debe parsear, tener `START`/`END` y exactamente tres `<polyline>` (centro,
  línea sólida y pose discontinua). Se rechaza `nan` en los SVG. Imprime
  `VERIFY: PASS (...)`.
- `tools/verify_overlays.sh host|e2e|all` orquesta las pruebas y escribe logs en
  `evidence/overlays/F1/`. `host` ejecuta el self-test del overlay, los self-tests
  de `track_config`, `track_import`, `reconstruct_track_line`,
  `plot_odometry_track`, `compare_track_svg` y `analyze_robotracer_map`, y el
  parser sobre el fixture. `e2e` genera los dos juegos de artefactos con
  `--from-file tools/fixtures/overlay_stream.txt` y los valida con
  `--verify-artifacts`.

Fixture versionado: `tools/fixtures/overlay_stream.txt`. Contiene `# capture`,
`# dump,begin`, un bloque de control (que debe desaparecer), un bloque de
odometría corto y otro de ~361 filas con un círculo de 9,42 m que empieza en
`(0,0)` con `angle=0`, y `# dump,end`. El círculo queda dentro de
0,5–1,5 vueltas de ambas pistas para que `analyze()` no rechace la ventana.

## 10. Evidencia F1

- `evidence/overlays/README.md`: nombres, directorio por defecto, subdirectorios
  por fase/test y retención (conservar la última captura por pista + MANIFEST;
  archivar el resto fuera del checkout).
- `evidence/overlays/F1/MANIFEST.md`: tabla `Test | Comando | Commit | MD5 |
  Resultado | Ficheros` con H1–H5. `workspace.py evidence` gestiona
  `.work/features/<slug>/evidence`, no esta ruta, así que el manifiesto es manual
  (mismo formato que `evidence/mark-detection/MANIFEST.md`).
- `evidence/overlays/F2/S1/` y `S2/` — **no aplica (waived, 2026-12-08)**: sin
  `MANIFEST.md`, `run.txt` ni captura nueva.

## 11. F1b — panel y fondo del overlay (cerrada)

Solo afecta al overlay de `tools/robotracer_overlay.py`; el CLI y la salida por
defecto de `plot_odometry_track.py` no cambian.

**Constantes y tipos** (`plot_odometry_track.py`): `PANEL_MARGIN_MM = 120.0`,
`PANEL_WIDTH_MM = 1900.0`; `PanelLayout(x, y, width, viewbox)` con
`viewbox=(x0,y0,x1,y1)` original, `title_origin=(x+20,y+46)` y
`legend_origin=(x+20,y+60)`.

**Helpers**: `read_viewbox(svg_text) -> (x0,y0,x1,y1)` (primer `viewBox` raíz;
`ValueError` si falta); `detect_background_color(svg_text, fallback="#000000")`
(primer `<rect>` con `fill:#...` en `style` o atributo, ignora `fill:none` y
`url(...)`, minúsculas o fallback); `panel_layout(viewbox, points,
margin=PANEL_MARGIN_MM)` (`x=max(x1, max x de points)+margin`, `y=y0+40`,
`width=PANEL_WIDTH_MM`).

**Firmas opcionales**:

```python
overlay_fragment(track, runs, pose, line_frame, title, panel=None)
render_overlay(track_svg, fragment, out, extra_points=(), *,
               background=None, panel=None, viewbox=None)
```

- `viewbox` sustituye al `viewBox` raíz; `panel=None` y `background=None`
  conservan el comportamiento actual.
- Con `panel`, `f43e-overlay` solo lleva marcas, START/END, trayectorias y
  DERIVED; un grupo hermano `id="f43e-panel"` con `data-x="<x>"` y
  `data-viewbox="<x0> <y0> <x1> <y1>"` lleva título, leyenda de métricas,
  muestras de línea sólida/discontinua y barra de escala. Sin `<polyline>`.
- `render_overlay`: con `extra_points` o `panel`, une original + `extra_points` +
  rectángulo del panel, aplica `pad=80`, reescribe `viewBox`/`width`/`height` y
  inserta el fondo (`"auto"` detecta) **tras `<svg>` raíz** (puede ocupar varias
  líneas), antes del contenido base, cubriendo el `viewBox` final.
- `render_artifacts` usa `viewbox=read_viewbox(svg)`,
  `panel=panel_layout(viewbox, run.line + run.pose)`, `background="auto"` y pasa
  `panel` a `overlay_fragment`/`render_overlay`; `render_plot` no cambia.
  `plot_odometry_track.main` sigue sin `panel`/`background`.

**`--verify-artifacts`** añade:

| Check | Assert |
|---|---|
| `overlay.panel` | exactamente un `id="f43e-panel"` con `data-x` y `data-viewbox` parseables |
| `overlay.panel_right` | `data-x > x1` del `data-viewbox` original |
| `overlay.panel_margin` | `data-x >= max(x1, max x de las 2 polylines) + 120 - 0.2` |
| `overlay.panel_key` | panel sin `<polyline>`; ≥1 `<line stroke-dasharray>` y texto con "solida"/"discontinua" |
| `overlay.background` | exactamente un `rect.overlay-background` |
| `overlay.background_covers` | `x,y,width,height` == `viewBox` final (±0.2) |
| `overlay.background_color` | `fill` == primer `<rect>` no-background con `fill:#...` (fallback `#000000`) |
| `overlay.background_first` | el fondo aparece antes de `f43e-overlay` y del primer `<path>` |

Se conservan `overlay.group`, `overlay.base_svg`, `overlay.polylines` (2 dentro
de `f43e-overlay`, 1 discontinua) y `plot.*` (3 polilíneas, START/END). Los
self-tests cubren el camino legacy, el panel y el fondo; G1/G2 los ejecutan.

**Script y evidencia**

`tools/verify_overlays.sh [host|e2e|all] [EVIDENCIA [ARTEFACTOS]]`: por defecto
`evidence/overlays/F1` y `$EVIDENCIA/H3` (no toca F1); F1b usa
`tools/verify_overlays.sh all evidence/overlays/F1b evidence/overlays/F1b/G3`.
`evidence/overlays/F1b/`: `host.txt` (G1/G2), `e2e.txt` + `G3/` (G3), `gate.txt`
(G4) y `MANIFEST.md` manual.
