---
id: track_overlays
title: Overlays SVG de odometría sobre las pistas
type: feature
status: closed
created: 2026-12-08
updated: 2026-12-08
owners: [robotaleh]
related: [robotracer_map, odometry]
adr: []
summary: Ingesta serie del log de odometría y overlays SVG sobre las pistas opr/exotic.
---

# ROADMAP — Overlays SVG de odometría sobre las pistas

## 1. Objetivo

Al ejecutar `python3 tools/robotracer_overlay.py` (o con `--from-file`), capturar y
filtrar el volcado SRAM de odometría y escribir en `source_code/evidence/overlays/`
un `.txt` filtrado y un SVG de overlay sobre el SVG real de la pista con **la pose
del eje (odometría)** y **la línea reconstruida por el array de 24 sensores**, para
la pista `exotic` (defecto) u `opr`, sin dependencias externas obligatorias y sin
cambios de firmware.

F1b dejó la información en un panel a la derecha y pintó el lienzo con el fondo de
la pista. F1c corrigió la presentación tras la prueba con robot: panel estrecho y
alto por secciones con iconos, salida por defecto `.txt` + `-overlay.svg`
(`--plot` opt-in) y feedback de captura por stderr (`--quiet`). F1d corrige el
panel tras el segundo feedback: título simple, muestras con los colores reales,
SVG base atenuado y sección CALIDAD con un tick por criterio. El plot no se
rediseña y la captura/filtro/nombres no cambian.

## 2. No-objetivos

- No se toca firmware, `calibration`, EKF, geometría del array ni las pistas SVG.
- No se hace merge, rebase ni cherry-pick de ramas: se copian ficheros.
- No se instala `pyserial`, `numpy` ni `matplotlib`; el carril serie usa
  `termios`/`select` de la stdlib.
- No hay soporte Windows/macOS: el ingest serie es Linux (`termios`).
- No se guarda el volcado crudo completo: el `.txt` es el filtro de odometría.
- No hay gestión multi-vuelta ni multi-sesión: un volcado por ejecución.
- No se implementa el banco real en F1/F1c/F1d; F2 queda diferida y sin evidencia
  real no hay `pass`.
- F1c no rediseña `render_plot`: con `--plot` conserva el render actual; tampoco
  cambia captura, filtro, formato del `.txt` ni nombres de artefactos.
- F1c no reescribe la evidencia F1/F1b ni adelanta F2; S1/S2 siguen diferidos.
- F1d tampoco toca `render_plot`, la captura, el filtro, los nombres ni el `.txt`;
  no reescribe la evidencia F1c ni adelanta F2.
- F1d no cambia el cálculo de métricas ni `metrics["d33_pass"]` en
  `reconstruct_track_line.py`: el veredicto de 4 criterios es solo del panel.
- No se archivan ni comprimen capturas antiguas automáticamente.

## 3. Contexto y restricciones

### 3.1 Estado de `main`

- Base de la rama: `main` @ `5b2d9b20ec31`.
- En `main` solo existe `source_code/tools/parse_odometry_log.py`; no hay tools de
  overlay ni SVG de pista versionados.
- Gate del proyecto: `./tools/gate.sh` (PlatformIO, sin suite de unit tests).
- El firmware de `main` **no** imprime `# dump,begin` ni `# dump,end`; el dump se
  dispara desde el menú (`include/debug.h:19`, `src/debug.c:105-122`).

### 3.2 Fuente, geometría y contrato F1/F1b

La fuente del port es `feat/line_loop_2000` @ `6357953fc124`; el detalle de tools,
rutas, firmware, formato, geometría, CLI, filtro, salidas y verificación de F1, y
el panel/fondo de F1b, vive en [`DESIGN.md`](DESIGN.md) §1–11. F1, F1b y F1c
están cerradas: F1d no reabre sus contratos salvo lo indicado en §5.11.

### 3.3 Feedback de la prueba con robot (F1b → F1c)

- El panel es una fila horizontal: `_metrics_legend` (`plot_odometry_track.py:264-275`)
  concatena etiqueta, `d_theta`, `error_end`, `scale` y D33; `_panel_fragment`
  (`:504-536`) apila título, leyenda y escala sin secciones; `PANEL_WIDTH_MM=1900`
  (`:105`) deja mucho ancho y poco alto.
- `render_artifacts` (`robotracer_overlay.py:349-378`) siempre llama `render_plot`;
  `pick_names` (`:298-311`) reserva los tres nombres; el resumen (`:1023-1026`)
  siempre incluye `plot=`.
- `_serial_loop` (`:214-263`) no emite progreso; solo hay errores y estados
  vacío/interrumpido en `_run` (`:997-1011`). `--verify-artifacts` exige tres rutas
  (`:952-957`, `:963-976`).
- `--from-file` comparte `OverlayFilter` y `render_artifacts`, así que el feedback
  y el opt-in se prueban offline con el fixture.

### 3.4 Feedback de F1c → F1d

- El subtítulo de cabecera repite la leyenda de TRAZAS; las muestras de TRAZAS
  son blancas y no usan el color real de la traza; el SVG base no se atenúa.
- `CIERRE D33` repite `scale`/`error_end` que ya están en METRICAS y mezcla leyenda
  dual PASS/FAIL, veredicto y umbrales; al separar METRICAS/CALIDAD no debe haber
  valores duplicados. El panel queda justo de alto.
- `--verify-artifacts` valida iconos/veredicto D33, no la coherencia de CALIDAD
  ni la atenuación; el self-test no cubre PASS/mixto/sin opacidad.

## 4. Decisiones

| ID | Decisión | Estado | ADR |
|---|---|---|---|
| D1 | Portar desde `feat/line_loop_2000` @ `6357953fc124`, no desde `feat/robotracer_map`. | aceptada | — |
| D2 | Los SVG viven en `.work/features/track_overlays/tracks/`; se actualizan solo las dos constantes de ruta (`track_config.py:31`, `compare_track_svg.py:69-75`). Se preserva `robotracer-track.svg` como symlink. | aceptada | — |
| D3 | Un único entrypoint `tools/robotracer_overlay.py`; serie con `termios`/`select`; `--from-file` para offline; sin dependencias externas. | aceptada | — |
| D4 | El `.txt` guardado es el **filtro**: comentarios de procedencia + bloques de odometría; se descartan control, macroarray, eventos y señal. | aceptada | — |
| D5 | Parada: `# dump,end` > `--idle-timeout` de inactividad serie (tras empezar a grabar) > `--timeout` global. En fichero, fin de fichero. | aceptada | — |
| D6 | Nombre `<pista>-<YYYYMMDD-HHMMSS>` con reloj local; si colisiona, se avanza un segundo. `--track` y `--svg` son excluyentes; por defecto `exotic`. | aceptada | — |
| D7 | Siempre se dibujan las dos trayectorias en overlay y plot: línea reconstruida sólida y pose del eje discontinua. | aceptada | — |
| D8 | Evidencia en `evidence/overlays/F1/`, `F1b/`, `F1c/`, `F1d/` y `F2/S1/` + `S2/`; salida por defecto plana en `evidence/overlays/`. | aceptada | — |
| D9 | Sin cambios de firmware, geometría, EKF ni calibración; el gate solo compila lo existente. | aceptada | — |
| D10 | Linux + Python 3.10+; sin soporte Windows/macOS. | aceptada | — |
| D11 | La información del overlay va a un panel a la derecha (`id="f43e-panel"`, `data-x`, `data-viewbox`); empieza en `max(viewBox x1, max x de las trayectorias) + 120`. `f43e-overlay` queda solo con marcas, START/END, trayectorias y DERIVED. | aceptada | — |
| D12 | El overlay pinta `<rect class="overlay-background">` con el color del primer `<rect>` con `fill:#...` del SVG base (fallback `#000000`), insertado tras `<svg>` raíz y cubriendo el `viewBox` final. | aceptada | — |
| D13 | Solo `robotracer_overlay.py` activa panel y fondo; `plot_odometry_track.py` conserva su salida por defecto y gana parámetros opcionales. El plot no cambia. | aceptada | — |
| D14 | Panel F1c: columna estrecha (≈900 mm) y alta, por secciones verticales (cabecera, Trazas, Métricas, Cierre D33, pie) con iconos SVG inline; usa el alto disponible, no una fila horizontal. | aceptada | — |
| D15 | Salida por defecto: `.txt` + `-overlay.svg`; `--plot` opt-in genera además `-plot.svg` con el render actual. `--verify-artifacts TXT OVERLAY [--plot PLOT]` hace opcional el plot. | aceptada | — |
| D16 | Feedback de captura por stderr (`# overlay,status=...`) con heartbeat; `--quiet` lo silencia. El stdout machine-readable conserva su formato (solo cambia el valor de `plot`). | aceptada | — |
| D17 | `CALIDAD` sustituye `CIERRE D33`: 4 filas con icono, etiqueta, valor, umbral, descripción y tick verde/X roja; `data-d33` resume los 4 criterios (incluye ajuste línea/pose) como resumen oculto, sin línea `D33 PASS/FAIL` visible ni nota. | aceptada | — |
| D18 | TRAZAS usa `run.color` para línea y pose; tercera muestra blanca con el circuito original atenuado. El SVG base se atenúa al 55 % con `<style id="f43e-track-opacity">` y selectores de trazo blanco; no se atenúan fondo ni capas nuevas. | aceptada | — |
| D19 | Cabecera del panel solo con pista + timestamp; `MÉTRICAS` = d_theta, muestras, longitud y residual; `CALIDAD` = escala, error END, marcas iniciales y `ajuste línea/pose`, sin duplicar valores. | aceptada | — |

No hay decisión transversal que justifique un ADR.

## 5. Contratos

### Contrato F1/F1b (5.1–5.8)

Movido a [`DESIGN.md`](DESIGN.md) §1–10 (fuente, assets, firmware, geometría, CLI,
ingesta, salidas, render, verificación y fixture). F1c/F1d no los cambian salvo lo
indicado en §5.10/§5.11.

### 5.9 F1b — panel y fondo (cerrada)

Panel `f43e-panel` y fondo `overlay-background`; constantes, helpers, firmas y
checks en [`DESIGN.md`](DESIGN.md) §11. F1d conserva el fondo, su orden y las 2
polylines de `f43e-overlay`; sustituye el contenido del panel.

### 5.10 F1c — panel vertical, salida mínima y feedback (cerrada)

> Histórico: F1d sustituye el panel en §5.11; las constantes de 1120 mm y las
> secciones `CIERRE D33` ya no son el contrato vigente.

Solo cambia `tools/plot_odometry_track.py` (panel) y `tools/robotracer_overlay.py`
(CLI, render, progreso y verify); `render_plot` y el plot actual no se rediseñan.

**Panel (D14)**

Constantes nuevas en `plot_odometry_track.py`:

```python
PANEL_WIDTH_MM = 900.0
PANEL_PAD_MM = 32.0
PANEL_MIN_HEIGHT_MM = 1120.0
PANEL_TITLE_SIZE = 32.0
PANEL_SECTION_SIZE = 24.0
PANEL_LABEL_SIZE = 22.0
PANEL_VALUE_SIZE = 24.0
PANEL_NOTE_SIZE = 16.0
PANEL_TRACE_ROW_MM = 70.0
PANEL_METRIC_ROW_MM = 92.0
```

`PanelLayout` gana `height` (por defecto `0.0` para no romper llamadas legacy) y
`bounds()` devuelve `(x, y, x + width, y + height)`; con `height=0` usa
`viewbox[3] - y` (compatibilidad F1b). `panel_layout(viewbox, points,
margin=PANEL_MARGIN_MM)` mantiene `x = max(x1, max x de points) + margin` y
`y = y0 + 40`, con `width=PANEL_WIDTH_MM` y
`height=max(viewbox[3] - y, PANEL_MIN_HEIGHT_MM)`.

`_panel_fragment` deja de ser una fila y apila, de arriba abajo:

1. **Cabecera:** `title.partition(" | ")`; la primera parte (pista + timestamp) a
   `PANEL_TITLE_SIZE`, `Overlay odometria` a `PANEL_SECTION_SIZE` y el resto a
   `PANEL_NOTE_SIZE`. El `title` que recibe `render_plot` no cambia.
2. **Trazas:** rótulo `TRAZAS`; fila con `<line class="f43e-key-solid">` + texto
   `Linea reconstruida` + nota `array de 24 sensores`; fila con
   `<line class="f43e-key-dashed" stroke-dasharray="...">` + texto
   `Pose odometria` + nota `pose del eje`.
3. **Métricas:** rótulo `METRICAS`; 6 filas de `PANEL_METRIC_ROW_MM`, cada una
   con icono, etiqueta, valor y nota corta:

   | Etiqueta | Valor | Nota | Icono |
   |---|---|---|---|
   | `d_theta` | `%+.1f deg` | `giro residual en meta` | `f43e-icon-arrow` |
   | `error_end` | `%.1f mm` | `residuo al punto de meta` | `f43e-icon-flag` |
   | `scale` | `%.4f` o `-` | `escala de la linea` | `f43e-icon-ruler` |
   | `muestras` | `line_samples` | `puntos de la linea` | `f43e-icon-dots` |
   | `longitud` | `line_arc_length_mm` o `line_length_mm` en m | `arco reconstruido` | `f43e-icon-line` |
   | `residual` | `line_residual_mean_mm` en mm | `error medio a la pista` | `f43e-icon-wave` |

4. **Cierre D33:** rótulo `CIERRE D33`; iconos `f43e-icon-check` y
   `f43e-icon-cross` como leyenda PASS/FAIL, veredicto activo
   (`PASS`/`FAIL` según `run.metrics["d33_pass"]`) y nota corta con los umbrales
   (`scale <= 1.04`, `error_end <= 500 mm`, marcas iniciales).
5. **Pie:** barra de escala de 500 mm (`scale_bar`) y leyenda breve
   `fondo: pista | trazos: odometria`, ancladas al fondo del panel.

Los iconos son `<path>`, `<line>` o `<circle>` inline con clase `f43e-icon-*`; no
se usan imágenes externas ni `<polyline>` dentro del panel. El grupo
`id="f43e-panel"` añade `data-width="<width>"` y `data-height="<height>"`, y
conserva `data-x`/`data-viewbox`. `render_overlay` sigue expandiendo el `viewBox`
con `panel.bounds()` y el fondo cubre el resultado.

**Salida (D15)**

```text
python3 tools/robotracer_overlay.py [--from-file PATH | --port DEV]
    [--baud N] [--track {opr,exotic} | --svg PATH]
    [--output-dir DIR] [--timeout S] [--idle-timeout S] [--plot] [--quiet]
python3 tools/robotracer_overlay.py --self-test
python3 tools/robotracer_overlay.py --verify-artifacts TXT OVERLAY [--plot PLOT] [--min-rows N]
```

- `--plot` es `nargs="?"`, `const=True`, defecto `False`. En captura, sin valor
  genera el `-plot.svg` por defecto; con valor → error 2. En
  `--verify-artifacts`, el valor es la ruta del plot.
- Por defecto se escriben solo `.txt` + `-overlay.svg`; `pick_names(...,
  with_plot=False)` no reserva el nombre del plot y la colisión solo mira los
  ficheros que se van a escribir. Nombres y `.txt` no cambian.
- `render_artifacts(..., plot_path: Optional[Path])` omite `render_plot` si es
  `None`; con `--plot` lo llama igual que hoy.
- Resumen stdout: `plot=-` si no se pidió; `plot=<ruta>` si se generó. El resto
  de campos y el formato no cambian.
- `--verify-artifacts` pasa a `nargs=2`; `--plot` es opcional. Sin plot se
  omiten los checks `plot.*`; con plot se ejecutan los actuales (3 polylines,
  START/END, sin `nan`). Si falta un artefacto requerido → error 2.

**Feedback (D16)**

Mensajes de estado por stderr, silenciables con `--quiet` (los errores no se
silencian):

```text
# overlay,status=opening,port=/dev/ttyACM0,baud=115200
# overlay,status=waiting
# overlay,status=reading,file=<ruta>
# overlay,status=receiving,lines=<n>,bytes=<n>,rows=<n>
# overlay,status=captured,stop=<stop>,lines=<n>,bytes=<n>,rows=<n>
# overlay,status=rendering
# overlay,status=done
```

`OverlayFilter` gana contadores `lines` (líneas no vacías) y `bytes` (bytes
recibidos); `rows` sigue siendo filas de odometría. `Progress` emite `receiving`
cada `PROGRESS_INTERVAL_S=2.0` segundos o `PROGRESS_LINES=500` líneas, solo si
los contadores cambiaron, y `captured`/`rendering`/`done` en las transiciones.
`capture_serial` emite `opening` antes de abrir y `waiting` al configurar;
`capture_file` emite `reading`. `Ctrl-C` y los códigos de salida no cambian.

**Verify y self-test**

| Check | Assert |
|---|---|
| `overlay.panel` | 1 grupo `f43e-panel` con `data-x`, `data-viewbox`, `data-width`, `data-height` parseables |
| `overlay.panel_right` | `data-x > x1` del `data-viewbox` original |
| `overlay.panel_narrow` | `0 < data-width <= 1000`; `max(x, x1, x2, cx)` del panel <= `data-x + data-width` (±0.2) |
| `overlay.panel_tall` | `data-height >= data-width` |
| `overlay.panel_sections` | textos `TRAZAS`, `METRICAS`, `CIERRE D33` con `y` creciente dentro del panel |
| `overlay.panel_labels` | textos `Linea reconstruida`, `array de 24 sensores`, `Pose odometria`, `pose del eje`, `d_theta`, `error_end`, `scale`, `muestras`, `longitud`, `residual` |
| `overlay.panel_icons` | ≥1 `f43e-key-solid`, ≥1 `f43e-key-dashed`, ≥1 `f43e-icon-check`, ≥1 `f43e-icon-cross`, ≥1 `f43e-icon-arrow`; 0 `<polyline>` |
| `overlay.panel_d33` | texto `CIERRE D33` y `PASS` o `FAIL` |

Se conservan `overlay.group`, `overlay.base_svg`, `overlay.polylines` (2, una
discontinua), `overlay.one_dashed`, los 4 checks de fondo y `plot.*` cuando hay
plot. El self-test cubre: panel estrecho/alto, textos descriptivos, iconos,
render por defecto sin plot (`plot=-`), `--plot` opt-in con verify, y `--quiet`
sin salida de progreso.

`tools/verify_overlays.sh host|e2e|all [EVIDENCIA [ARTEFACTOS]]` pasa a usar por
defecto `evidence/overlays/F1c` y `$EVIDENCIA/G7` (no toca F1/F1b). `e2e` genera
solo `.txt` + overlay para `exotic` y `opr`, valida con
`--verify-artifacts TXT OVERLAY --min-rows 100` y prueba `--plot` una vez en un
`mktemp -d`, validando con `--plot`; el temporal se borra. Evidencia F1c:
`host.txt` (G5/G6), `e2e.txt` + `G7/` (G7), `gate.txt` (G8) y `MANIFEST.md`.

### 5.11 F1d — calidad, trazas y panel

Solo cambian `tools/plot_odometry_track.py` (panel y estilo del base),
`tools/robotracer_overlay.py` (verify y self-test) y `tools/verify_overlays.sh`
(defaults F1d). `render_plot`, la captura, el filtro, los nombres y el `.txt` no
cambian; `render_artifacts` conserva el `title` completo para el plot.

**Constantes** (`plot_odometry_track.py:104-116`): `PANEL_WIDTH_MM = 900.0`,
`PANEL_PAD_MM = 48.0`, `PANEL_MIN_HEIGHT_MM = 1520.0`,
`PANEL_SECTION_GAP_MM = 64.0`, `PANEL_TRACE_ROW_MM = 70.0`,
`PANEL_METRIC_ROW_MM = 92.0`, `PANEL_QUALITY_ROW_MM = 92.0`,
`TRACK_BASE_OPACITY = 0.55` y `TRACK_OPACITY_STYLE_ID = "f43e-track-opacity"`.
`panel_layout` mantiene `height=max(viewbox[3] - y, PANEL_MIN_HEIGHT_MM)`; el
`viewBox` y el fondo se expanden con `panel.bounds()` (`:874-905`). Cada sección
añade `PANEL_SECTION_GAP_MM` antes de su título y 16 mm después; el panel no
lleva nota de umbral, resumen visible ni pie de texto (solo la barra de escala). El resumen stdout añade `quality=pass|fail` de `data-d33`; el resto no cambia.

**Cabecera.** `_panel_fragment` (`:571-774`) pinta solo
`title.partition(" | ")[0]` (pista + timestamp) a `PANEL_TITLE_SIZE`; elimina
`Overlay odometria` y la nota `rest`. El `title` de `render_artifacts`
(`robotracer_overlay.py:442-445`) no cambia.

**TRAZAS (3 filas).** `trace_color = runs[0].color` si hay run; si no,
`FALLBACK_COLORS[0]`. Las muestras son `<line>` con atributos `stroke` y
`stroke-opacity`, nunca `style`, para que el CSS del base no las atenúe:

| Clase | Estilo | Etiqueta | Nota |
|---|---|---|---|
| `f43e-key-solid` | sólida, `trace_color`, `stroke-width=6` | `Línea reconstruida` | `array de 24 sensores` |
| `f43e-key-dashed` | `dasharray="18 13.5"`, `trace_color`, `stroke-width=4` | `Pose odometría` | `pose del eje` |
| `f43e-key-base` | blanca `#ffffff`, `stroke-opacity=0.55`, `stroke-width=6` | `Circuito original` | `fondo de la pista atenuado` |

**MÉTRICAS (4 filas).** Sin duplicar CALIDAD:

| Etiqueta | Valor | Nota | Icono |
|---|---|---|---|
| `d_theta` | `%+.1f deg` | `giro residual en meta` | `f43e-icon-arrow` |
| `muestras` | `line_samples` | `puntos de la línea` | `f43e-icon-dots` |
| `longitud` | `line_arc_length_mm` o `line_length_mm` en m | `arco reconstruido` | `f43e-icon-line` |
| `residual` | `line_residual_mean_mm` en mm | `error medio a la pista` | `f43e-icon-wave` |

**CALIDAD (4 filas).** Sustituye `CIERRE D33`; no hay leyenda dual PASS/FAIL. Cada
fila lleva icono, etiqueta, valor, umbral, descripción y tick verde
`f43e-quality-pass` o X roja `f43e-quality-fail` en el extremo derecho:

| Etiqueta | Valor | Umbral | Descripción | Icono | Pasa si |
|---|---|---|---|---|---|
| `escala` | `scale` `%.4f` o `-` | `<= 1.04` | `escala de la línea` | `f43e-icon-ruler` | `scale <= 1.04` |
| `error END` | `error_end_mm` `%.1f mm` | `<= 500 mm` | `residuo al punto de meta` | `f43e-icon-flag` | `error_end_mm <= 500` |
| `marcas iniciales` | peor `first_marks[*].line_error_mm` en mm | `<= 150 mm` | `peor de las 3 primeras` | `f43e-icon-dots` | lista no vacía y peor `<= 150` |
| `ajuste línea/pose` | `%.1f / %.1f mm` o `-` | `L < P` | `L=línea · P=pose · debe ser L < P` | `f43e-icon-line` | ambos y `L < P` |

Los umbrales son del contrato (`reconstruct_track_line.py:100-102`), no de lo
observado. En `ajuste línea/pose`, `L` y `P` son `line_residual_mean_mm` y
`pose_residual_mean_mm`. Valor en `x + 300`; umbral a la derecha antes del tick;
descripción debajo de la etiqueta; tick en
`x + width - PANEL_PAD_MM - 22`. El tick/cross usa
`class="f43e-icon-check f43e-quality-pass"` o
`class="f43e-icon-cross f43e-quality-fail"`; verde `#22c55e`, rojo `#ef4444`.
`data-d33` (`:584-590`) es `pass` solo si pasan los 4 criterios;
`metrics["d33_pass"]` (3 criterios) no decide el panel. `data-d33` es el resumen
oculto: no se pinta `D33 PASS/FAIL` ni la nota `verde: dentro de umbral`.
El valor de cada fila de MÉTRICAS/CALIDAD es un `<text>` con `data-width`
estimado (`len(texto) * font_size * 0.6`); `overlay.panel_no_overlap` exige
`x + data-width <= threshold_x - 4` (umbral en `x+600`, tick en el borde).

**Atenuación del SVG base.** `render_overlay` inserta una vez, tras el fondo y
antes del contenido base (sin fondo, tras `<svg>`):

```html
<style id="f43e-track-opacity">path[style*="stroke:#ffffff"],
path[style*="stroke:#efefef"], path[style*="stroke:#fff"] { opacity: 0.55; }</style>
```

No atenúa el fondo (`rect.overlay-background` no es `path`) ni las capas nuevas
(atributos, no `style`); `render_plot` no lo recibe.

**`--verify-artifacts`** (sustituye `overlay.panel_icons` y `overlay.panel_d33`):

| Check | Assert |
|---|---|
| `overlay.panel`, `panel_right`, `panel_margin`, `panel_narrow`, `panel_tall` | sin cambios |
| `overlay.panel_sections` | `TRAZAS`, `MÉTRICAS`, `CALIDAD` con `y` creciente dentro del panel; sin `CIERRE D33` |
| `overlay.panel_labels` | `Línea reconstruida`, `array de 24 sensores`, `Pose odometría`, `pose del eje`, `Circuito original`, `fondo de la pista atenuado`, `d_theta`, `muestras`, `longitud`, `residual` |
| `overlay.panel_quality` | 4 elementos `f43e-quality-pass`/`f43e-quality-fail`; textos `CALIDAD`, `escala`, `error END`, `marcas iniciales`, `ajuste línea/pose` y `L=línea · P=pose · debe ser L < P`; sin resumen visible |
| `overlay.panel_quality_verdict` | `data-d33=pass` solo con 4 `quality-pass`; `fail` con 1+ `quality-fail`; sin exigir texto visible |
| `overlay.panel_no_overlap` | valor de MÉTRICAS/CALIDAD con `data-width`; `x + data-width <= threshold_x - 4` (CALIDAD) o borde del panel (MÉTRICAS) |
| `overlay.track_opacity` | 1 `<style id="f43e-track-opacity">`; texto sin espacios con los 3 selectores y `opacity:0.55` |

Se conservan `overlay.group`, `base_svg`, `polylines` (2, 1 discontinua),
`one_dashed`, los 4 de fondo y `plot.*` con plot.

**Self-test.** `plot_odometry_track._selftest` prueba cabecera simple, las 3
muestras (color real + blanca atenuada), CALIDAD con métricas sintéticas todo
PASS y mixtas (una falla), y que no aparecen `D33 PASS/FAIL`,
`verde: dentro de umbral` ni `fondo: pista`; `data-d33` sigue coherente con los
ticks, las secciones tienen gap y el peor caso `999.9 / 999.9 mm` no solapa el
umbral.
`robotracer_overlay._selftest` parte del overlay del fixture y comprueba: (a)
mutado a 4 PASS → verify PASS; (b) 3 PASS + 1 FAIL → verify PASS; (c) sin
`<style>` o con `opacity: 0.9` → verify FAIL por `overlay.track_opacity`.

`tools/verify_overlays.sh` usa `evidence/overlays/F1d` y `$EVIDENCIA/G11` por
defecto. Evidencia F1d: `host.txt` (G9/G10), `e2e.txt` + `G11/` (G11),
`gate.txt` (G12) y `MANIFEST.md`.

## 6. Fases

### Fase 1 — Host toolchain (overlay offline)

- **Estado:** cerrada 2026-12-08 (`pass` en `de35f0d`; docs `0506dc5`).
- **Resultado:** 7 tools + 2 SVG + alias, `robotracer_overlay.py`, fixture y
  evidencia F1 (H1–H5); detalle en `HISTORY.md`.

### Fase 1b — Panel y fondo del overlay

- **Estado:** cerrada 2026-12-08 (`pass` en `bb14e28`; docs `d0e7408`).
- **Resultado:** panel `f43e-panel`, fondo `overlay-background`, 8 checks nuevos y
  evidencia F1b (G1–G4); detalle en `HISTORY.md` y `DESIGN.md` §11.

### Fase 1c — Panel vertical, salida mínima y feedback

- **Estado:** cerrada 2026-12-08 (`pass` en `d20ebbc`; docs `93a1ceb`).
- **Resultado:** panel vertical con secciones e iconos, `--plot` opt-in,
  `Progress`/contadores y checks de panel; evidencia F1c (G5–G8); detalle en
  `HISTORY.md` y §5.10.

### Fase 1d — Calidad, trazas y panel

- **Objetivo:** sustituir `CIERRE D33` por `CALIDAD` con 4 filas y tick por
  criterio, usar el color real de la traza y una muestra blanca del circuito
  original, atenuar el SVG base al 55 %, dejar la cabecera en pista + timestamp y
  separar MÉTRICAS (4) de CALIDAD (4).
- **Ficheros:**
  - `tools/plot_odometry_track.py` (constantes, cabecera, TRAZAS/MÉTRICAS/CALIDAD,
    `render_overlay` con el style; `render_plot` intacto).
  - `tools/robotracer_overlay.py` (`--verify-artifacts` y self-test; CLI y
    `render_artifacts` sin cambios).
  - `tools/verify_overlays.sh` (defaults F1d y G11).
  - `evidence/overlays/F1d/` (generado), `evidence/overlays/README.md`.
- **Tests de aceptación:**

  | ID | Criterio | Comando | Esperado | Evidencia |
  |---|---|---|---|---|
  | G9 | Self-test F1d | `python3 tools/robotracer_overlay.py --self-test` | `PASS`; PASS/mixto/sin opacidad | `evidence/overlays/F1d/host.txt` |
  | G10 | Host suite | `tools/verify_overlays.sh host evidence/overlays/F1d` | `VERIFY: PASS (host)` | `evidence/overlays/F1d/host.txt` |
  | G11 | E2E fixture, ambas pistas | `tools/verify_overlays.sh e2e evidence/overlays/F1d evidence/overlays/F1d/G11` | 2 `.txt` + 2 overlay; `--plot` temporal; `VERIFY: PASS (e2e)` | `evidence/overlays/F1d/e2e.txt`, `G11/` |
  | G12 | Gate | `./tools/gate.sh` | `SUCCESS` | `evidence/overlays/F1d/gate.txt` |

- **Gate:** `./tools/gate.sh` en verde; el firmware no cambia.
- **Fuera de alcance:** `render_plot`/`-plot.svg`; captura, filtro, nombres, `.txt`
  y formato de stdout; reescritura de evidencia F1/F1b/F1c; firmware, geometría,
  métricas de `reconstruct_track_line.py` y F2 (S1/S2 siguen diferidos).
- **Riesgos:** selector CSS que no case por espacios en `style`; atenuar el fondo
  o las capas nuevas; panel a 1320 mm aún corto; 4 filas de CALIDAD con valores
  ausentes; veredicto `data-d33` incoherente con los ticks; style ausente en
  overlays antiguos; default del script que reescriba F1c.

### Fase 2 — Captura real en banco (`opr` y `exotic`)

- **Estado:** cerrada por waiver del usuario (2026-12-08); S1/S2 no ejecutados; captura/filtro sin cambios.
- **Objetivo:** capturar una vuelta real por pista y generar `.txt` + overlay (y plot si se pide) legibles.
- **Ficheros:**
  - `tools/bench/S1.sh` (OPR), `tools/bench/S2.sh` (exotic).
  - `evidence/overlays/F2/S1/` y `S2/` (captura + `MANIFEST.md`).
- **Tests de aceptación:**

  | ID | Criterio | Comando | Esperado | Evidencia |
  |---|---|---|---|---|
  | S1 | Una vuelta real en OPR | `tools/bench/S1.sh` | `PASS`; `.txt` + overlay; `--verify-artifacts --min-rows 100` | `evidence/overlays/F2/S1/MANIFEST.md` |
  | S2 | Una vuelta real en exotic | `tools/bench/S2.sh` | ídem | `evidence/overlays/F2/S2/MANIFEST.md` |

- **Procedimiento:** en `BENCH.md` (`## Procedimiento`); menú real `include/debug.h:19`, `src/menu_configs.c:3-11` y `src/debug.c:105-122`.
- **Gate:** `./tools/gate.sh` (sin cambios de firmware).
- **Fuera de alcance:** analizar fidelidad D33, repetir vueltas, comparar
  velocidades, cambiar firmware para añadir marcadores.
- **Riesgos:** no hay robot/pista → `pendiente`/waiver del usuario; captura
  truncada por timeout; firmware con o sin `# dump,end`; permisos del puerto.
- **Waiver:** 2026-12-08; sin S1/S2 ni `tools/bench/*.sh`. Validación offline de
  `exotic-20261208-020559.txt` (1043 filas) con el verify F1d; captura/filtro/nombres sin cambios desde F1.

## 7. Gate

```bash
./tools/gate.sh
```

Debe terminar con `SUCCESS`. No hay suite de unit tests; la verificación host es
`tools/verify_overlays.sh`. Banco S1/S2 **no aplica (waived, 2026-12-08)**: sin scripts `tools/bench`.

## 8. Riesgos y preguntas abiertas

| Riesgo/pregunta | Impacto | Mitigación/plan |
|---|---|---|
| `pyserial` no está instalado | No hay ingest serie | `termios`/`select` de stdlib; `--from-file` para offline. |
| El firmware de `main` no emite `# dump,end` | Parada tardía o corte | Idle de 5 s tras empezar a grabar + `--timeout`; el marcador es opcional. |
| Nombres con reloj local | Colisiones/cambio de zona | Se avanza un segundo si existe; documentado en README. |
| `evidence/overlays/` crece | Repo pesado | Subdirectorios por fase/test, README y MANIFEST; conservar la última por pista. |
| Alias `robotracer-track.svg` copiado como fichero | `track_config --self-test` falla | Preservar symlink relativo (`120000`). |
| Rutas de pista sin actualizar | `DEFAULT_SVG` roto | Cambiar solo `track_config.py:31` y `compare_track_svg.py:69-75`. |
| Parser viejo de `main` | `reconstruct_track_line` no importa | Reemplazar por el de la rama. |
| Buffer serie a 115200 | Pérdida de filas | `select` + lecturas de 4096 B; F2 valida una vuelta real. |
| Captura parcial (<0,5 vuelta) | `analyze()` la rechaza y no hay overlay | F2 son vueltas completas; el `.txt` se conserva para diagnóstico. |
| Permisos de `/dev/ttyACM0` | No abre el puerto | Error claro con el puerto; el usuario ajusta `dialout`. |
| `workspace.py evidence` no cubre `source_code/evidence/` | Manifiesto no generado | MANIFEST manual con el formato existente. |
| Panel F1c/F1d más alto que el `viewBox` | Contenido fuera del fondo | `PANEL_MIN_HEIGHT_MM` y `render_overlay` expanden el `viewBox`; G11 valida. |
| Texto largo a 900 mm | Etiqueta cortada | Etiquetas cortas, notas a `PANEL_NOTE_SIZE` y `data-width <= 1000`. |
| Iconos como `<polyline>` | Rompe el check de panel | Usar `<path>`/`<line>`/`<circle>` con clase `f43e-icon-*`. |
| `--plot` con/sin valor | Ambigüedad CLI | `nargs="?"`, `const=True`; valor solo en verify; self-test cubre ambos. |
| `--quiet` silencia errores | Fallo invisible | `--quiet` solo afecta a `# overlay,status=...`; errores siguen en stderr. |
| Default del script apunta a F1c | Reescribe evidencia histórica | Default F1d; F1/F1b/F1c se regeneran solo desde su commit. |
| Plot activado con `--plot` | Regresión del render actual | `render_plot` intacto; G11 valida 3 polylines y START/END. |
| Selector CSS no casa | SVG base sin atenuar | Selectores literales de D18; G9 comprueba el style y el self-test sin opacidad debe fallar. |
| Atenuar fondo o capas nuevas | Mapeo ilegible | El style solo apunta a `path[style*="stroke:..."]`; fondo y capas nuevas usan atributos. |
| 4 filas de CALIDAD sin datos | Valores `-` y falsos FAIL | `_panel_value` tolera `None`; el criterio falla y `data-d33` lo refleja. |
| `data-d33` incoherente con los ticks | Verify no detecta el error | `overlay.panel_quality_verdict` deriva el veredicto de los 4 ticks y cruza el resumen. |
| Verify nuevo sobre F1c | F1c histórico falla | F1d regenera en `F1d/`; F1c no se revalida con HEAD. |

## 9. Enlaces

- [`DESIGN.md`](DESIGN.md) — contrato estable F1/F1b.
- `PROGRESS.md` — estado de F1d/F2.
- `HISTORY.md` — F1/F1b/F1c cerradas; apertura de F1d.
- `BENCH.md` — tarjeta host y banco, con procedimiento.
- `PHASES.md` — índice generado.
- Fuente del port: `feat/line_loop_2000` @ `6357953fc124`.
- Evidencia: `source_code/evidence/overlays/` (`F1/`, `F1b/`, `F1c/`, `F1d/`).
