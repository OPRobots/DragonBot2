# DESIGN — Dashboard de mapa Robotracer (RTMAP)

> Contrato estable de F1 (host) y base de F2. Rama: `feat/rtmap-dashboard` ·
> Base: `main@7f7bb53`. El estado vive en `PROGRESS.md`, las pruebas en
> `BENCH.md`, la historia cerrada en `HISTORY.md` y el resumen vinculante en
> `ROADMAP.md`. No se toca firmware ni `tools/parse_odometry_log.py`.

## 0. Mapa de la feature

| Módulo | Rol |
|---|---|
| `tools/debug_log.py` | `RtMap`, parsing de `RTMAP`/`RT_SECTOR`/`RT_POINT`, coherencia, `DebugLog.rtmap`, `panels()`/`inventory_lines()`. |
| `tools/plot_debug_dashboard.py` | Sección `MAPA ROBOTRACER (RTMAP)`, 3 paneles (mapa, perfil y tabla), split, atributos `data-rtmap-*`. |
| `tools/robotracer_overlay.py` | Filtro (RT fuera de `.txt`, dentro de `raw`), aviso de filtrado, `verify_artifacts` condicional, self-tests. |
| `tools/fixtures/rtmap_stream.txt` | Fixture raw sintético determinista con RTMAP válido. |
| `tools/verify_dashboard.sh` | Modo `rtmap` (R4) y H adaptados a RTMAP condicional. |
| `tools/bench/_dashboard_bench.sh` | Expectativa base+RTMAP (9/12) con barómetro opcional (14/17), `--require-rtmap`, `--feature-label`, `--from-file`. |

Intactos: `tools/parse_odometry_log.py`, `tools/plot_odometry_track.py`,
`tools/fixtures/debug_stream.txt`, `src/`, `include/`.

## 1. Parser `tools/debug_log.py`

### 1.1 Modelo

```python
RT_SECTOR_FLAG_TURN = 0x0001
RT_SECTOR_FLAG_LEFT = 0x0002
RT_SECTOR_FLAG_RIGHT = 0x0004
RT_SECTOR_FLAG_FORCED_STRAIGHT = 0x0008

RTMAP_PANELS = (
    "rtmap-map",
    "rtmap-profile",
    "rtmap-sectors-table",
)

@dataclass
class RtMap:
    valid: bool = False
    header_present: bool = False
    header: dict[str, int | float | str] = field(default_factory=dict)
    sectors: list[dict[str, int | str]] = field(default_factory=list)
    points: list[dict[str, int | float]] = field(default_factory=list)
    terminated: bool = False
    sector_header_present: bool = False
    point_header_present: bool = False
    orphan_rows: int = 0
    truncated_rows: int = 0
    warnings: list[str] = field(default_factory=list)

    def has_data(self) -> bool:
        return bool(self.sectors or self.points)

@dataclass
class DebugLog:
    ...
    rtmap: RtMap = field(default_factory=RtMap)
```

- `header`: tokens `clave=valor` de la línea `(?:# )?RTMAP ...`. `valid` entero
  0/1; `gen`, `interval_mm`, `samples`, `sectors`, `length_mm`, `heading_mrad`,
  `wheel_scale_x100`, `wheel_sep_x100` enteros (si el token es decimal con
  punto se conserva float, pero el firmware imprime enteros); `flags` entero
  parseado en base 16 si empieza por `0x`/`0X` o en base 10 si no.
  `flags_hex` se guarda como `f"0x{flags:04X}"`. Claves desconocidas se guardan
  como string.
- `sectors`: una fila `RT_SECTOR` válida → dict con claves de la cabecera
  `# RT_SECTOR` (o las canónicas si la cabecera es la estándar):
  `idx`, `entry_mm`, `length_mm`, `entry_x_cm`, `entry_y_cm`,
  `entry_theta_ddeg`, `exit_x_cm`, `exit_y_cm`, `exit_theta_ddeg`,
  `heading_ddeg`, `radius_mm`, `chord_mm`, `samples`, `slip_count`, `flags`
  (entero) y `flags_hex` (`"0x%04X"`). Todos los campos numéricos son enteros
  en el firmware; se convierten con `int(token, 16)` para `flags` y `int(token)`
  para el resto (se tolera `+`/espacios).
- `points`: fila `RT_POINT` válida → dict `idx` (int), `x_mm`, `y_mm`,
  `theta_deg`, `omega_rads` (float). No hay campo `t`.
- `header_present=True` en `RTMAP valid=1` y en `RTMAP valid=0`; `valid=True`
  solo con `valid=1`.
- `RTMAP valid=0`: `valid=False`, `header={"valid": 0}`, `terminated=True`, sin
  sectores/puntos. Las filas posteriores sin cabecera de sector/punto son
  huérfanas.

### 1.2 Parseo y tolerancia

Orden dentro de `parse_stream`:

1. Marcadores `# capture,`, `# dump,begin,`, `# dump,end`, `# map,begin,`,
   `# map,end` (sin cambios).
2. Sección RT: línea `RTMAP`/`# RTMAP` (`valid=`), cabeceras `# RT_SECTOR,` y
   `# RT_POINT,`, y filas `RT_SECTOR,`/`RT_POINT,`.
3. `robotracer,`, `signal,`, `mark-raw,` y comentarios `#` (los `# RT_*` ya se
   consumieron en el paso 2).
4. Cabeceras `t,...` y filas de bloque actuales (`current`).

- `_sanitize_line` añade a `_SANITIZE_PREFIXES` (antes del fallback `t,`):
  `# RTMAP `, `RTMAP `, `# RT_SECTOR,`, `RT_SECTOR,`, `# RT_POINT,`,
  `RT_POINT,`. Así se recorta basura binaria/`U+FFFD`/prefijos raros antes de
  `# RTMAP`, como ya ocurre con `t,`.
- Cualquier línea RT reconocida (cabecera o fila) cierra el bloque abierto si
  existe: `current.terminated = True; current = None`. Las líneas RT nunca se
  pasan a `classify_header` ni a `_numeric_suffixes`, nunca incrementan
  `current.truncated_rows` y nunca crean un `Block`.
- Cabeceras RT:
  - `RT_SECTOR`: las columnas se toman del texto tras `# RT_SECTOR,` (limpiando
    espacios). Se registra `sector_header_present=True`.
  - `RT_POINT`: análogo con `# RT_POINT,`; `point_header_present=True`.
- Filas RT:
  - Se separan por `,`; si la cabecera correspondiente no se ha visto →
    `rtmap.orphan_rows += 1`, `log.ignored_lines += 1`; no se añade.
  - Aridad distinta o token no convertible → `rtmap.truncated_rows += 1`,
    `log.discarded_lines += 1`; se descarta la fila entera.
  - Las filas RT consumidas correctamente no incrementan `comments`,
    `metadata_lines`, `ignored_lines` ni `discarded_lines`.
- Límite de RTMAP: `# dump,end`, una cabecera `t,...` o una nueva línea
  `RTMAP` cierran la sección (`terminated=True`). Si el stream termina en EOF
  dentro de RTMAP válido, `terminated=False` (mismo criterio que `Block`); si
  `valid=0`, `terminated=True`.
- No se deduplican índices; se conserva el orden de fichero.

### 1.3 Coherencia y avisos

Códigos estables en `rtmap.warnings` (sin duplicados, orden de comprobación):

| Código | Condición |
|---|---|
| `samples_mismatch` | `header.samples != len(points)` |
| `sectors_mismatch` | `header.sectors != len(sectors)` |
| `length_mismatch` | `header.length_mm != sum(s.length_mm)` |
| `heading_mismatch` | `abs(header.heading_mrad - round(sum(s.heading_ddeg) * pi / 1.8)) > 1` |
| `missing_sector_header` | `header.sectors > 0` y no se vio `# RT_SECTOR` |
| `missing_point_header` | `header.samples > 0` y no se vio `# RT_POINT` |
| `invalid_header` | algún campo numérico conocido de la cabecera no es numérico (p. ej. `length_mm=abc`) |
| `orphan_rows` | `orphan_rows > 0` |
| `truncated_rows` | `truncated_rows > 0` |

`sum(heading_ddeg) * pi / 1.8` convierte de décimas de grado a miliradianes
(`ddeg / 10 * pi/180 * 1000`). Los avisos no bloquean ni eliminan paneles.

### 1.4 Paneles e inventario

- `PANEL_ORDER` conserva los paneles actuales y añade al final
  `RTMAP_PANELS` en el orden: `rtmap-map`, `rtmap-profile`,
  `rtmap-sectors-table`.
- `DebugLog.panels()` añade `rtmap-map` y `rtmap-profile` si `rtmap.valid` y hay
  puntos o sectores; añade `rtmap-sectors-table` solo si `rtmap.sectors` no está
  vacío. `RTMAP valid=0`, `empty` (header válido sin filas) o `absent` (sin línea
  RTMAP) no añaden paneles.
- `inventory_lines()` añade una línea `# rtmap,...` solo si
  `rtmap.header_present`:
  - válido: `# rtmap,valid=1,header_present=1,terminated=<0|1>,gen=N,
    sectors=Y,expected_sectors=H,points=X,expected_points=S,length_mm=L,
    length_sum_mm=LS,heading_mrad=Hm,heading_sum_mrad=HS,flags=0x....,
    orphans=O,truncated=T,warnings=<csv|->`
  - inválido: `# rtmap,valid=0,header_present=1,terminated=1,warnings=-`
  - `warnings` es la lista csv de códigos o `-`.
- Las capturas sin RTMAP no ganan línea ni cambios en inventario.

## 2. Dashboard `tools/plot_debug_dashboard.py`

### 2.1 Resumen de cabecera

- `_header` mantiene el límite de 3 líneas y el formato actual; si hay RTMAP
  añade/sustituye la línea de resumen compacta:
  - `valid`: `RTMAP: valid=1 · gen={gen} · {len(points)} pts ·
    {len(sectors)} sectores · {length_mm/1000:.2f} m · rumbo
    {heading_mrad/1000*180/pi:.2f}° · Δ {length_mm - sum_len} mm · flags
    0x{flags:04X} · wheel_scale/sep={wheel_scale_x100}/{wheel_sep_x100}`.
    Si `warnings`: ` · Avisos: {codigo1},{codigo2}`.
  - `invalid`: `RTMAP: valid=0`.
  - `empty`: `RTMAP: valid=1 · sin datos`.
  - `absent`: sin línea RTMAP.
- Si coincide con el aviso de entrada filtrada, los avisos se unen en la misma
  línea con ` · ` para no superar 3 líneas. Los tests H8 de cabecera siguen
  pasando (`header.lines <= 3`, `top>=0.93`, `hspace<=0.36`).

### 2.2 Tipos, unidades y colores

```python
sector_type(flags):
    if flags & 0x0008: return "RECTA FORZADA"
    if flags & 0x0001 and flags & 0x0002: return "IZQUIERDA"
    if flags & 0x0001 and flags & 0x0004: return "DERECHA"
    return "RECTA"
```

- Colores nuevos en `COLORS` (contraste ≥3:1 sobre `#000000`):
  `rtmap_straight="#60a5fa"`, `rtmap_left="#4ade80"`,
  `rtmap_right="#fb923c"`, `rtmap_forced="#c084fc"`,
  `rtmap_point="#38bdf8"`, `rtmap_path="#cbd5e1"`,
  `rtmap_omega="#fb923c"`, `rtmap_theta="#60a5fa"`,
  `rtmap_boundary="#6b7280"`, `rtmap_length="#60a5fa"`
  (se pueden reutilizar claves equivalentes de D17 si el contraste se mantiene;
  el self-test comprueba todas las claves de `COLORS` excepto `zero`/`band`).
- Conversiones: `entry/exit_x/y_cm * 10` → mm; `*_ddeg / 10` → °;
  `mean_omega_crads / 100` → rad/s; `RT_POINT` tal cual (mm, °, rad/s);
  `distancia_m = idx * interval_mm / 1000`.
- Tema oscuro y leyendas fuera reutilizan `_style_axes`, `_outside_legend`,
  `_stats_label`, `DARK_*` y `_save_svg`/`_save_png` (SVG/PNG opacos).

### 2.3 Paneles

| Panel | Título (`PANEL_TITLES`) | Datos / ejes | Notas |
|---|---|---|---|
| `rtmap-map` | `Mapa XY RTMAP` | `x (mm)`, `y (mm)`, aspecto `equal` | Path `RT_POINT`; sectores coloreados por tipo; marcas entrada/salida; etiqueta `idx` en punto medio; `● inicio`/`■ fin`; fallback a segmentos `entry→exit` (mm) si no hay puntos; leyenda outside con swatches y conteos por tipo + inicio/fin. |
| `rtmap-profile` | `Perfil RTMAP (omega/theta)` | X `distancia (m)`; izquierda `omega (rad/s)`; derecha `theta (deg)` | `omega_rads` y `theta_deg` vs `idx*interval_mm/1000`; línea de cero; verticales discontinuas en `entry_mm/1000` y fin del último sector; leyenda/stats outside. |
| `rtmap-sectors-table` | `Sectores RTMAP: tabla` | columnas `#`, `Tipo`, `Entrada (m)`, `L (mm)`, `R (mm)`, `Δθ (°)`, `ω̄ (rad/s)`, `Slip`, `Muestras` | `ax.axis("off")`; fondo oscuro; texto `DARK_TEXT`/`DARK_MUTED`; tipo coloreado; sin solapes; combinado máx. 64 filas + `… N más`; split completo; leyenda outside de tipos. |

- **Mapa:** sectores con rango de puntos válido (`start_idx =
  round(entry_mm / interval_mm)`, `end_idx = min(start_idx + samples,
  len(points) - 1)`, `0 <= start_idx < end_idx`) se dibujan con la polilínea de
  `RT_POINT` de ese rango en su color de tipo; si el rango no es válido se dibuja
  el segmento recto `entry→exit` en mm. Entrada/salida se marcan siempre con las
  coordenadas `entry_*_cm`/`exit_*_cm` ×10; la etiqueta `idx` va en el punto medio
  del tramo dibujado. Si `points` tiene <2, el path se sustituye por los
  segmentos de sectores y `inicio`/`fin` usan el primer entry y el último exit.
  Decimación en combinado: stride uniforme preservando primero y último, con
  `state["decimated"]=True`; en split `max_points=0`.
- **Perfil:** usa `RT_POINT` si existen; si no hay puntos pero hay sectores,
  usa `entry_mm`/`mean_omega_crads`/`entry_theta_ddeg` como serie de respaldo
  (`omega (rad/s)` y `theta (deg)` con leyenda/stats). Sin datos no hay panel; los
  stats se calculan antes de decimar. `state["points"]` refleja los puntos
  dibujados; `data-points` del split usa la resolución completa.
- **Tabla:** `RTMAP_TABLE_MAX_ROWS = 64`. Filas ordenadas por `idx`/orden de
  fichero; `Entrada (m)` con 2 decimales, `L`/`R` enteros, `Δθ` con 1 decimal
  firmado, `ω̄` con 2 decimales firmado, `Slip`/`Muestras` enteros. Si
  `len(sectors) > 64`, el combinado muestra las primeras 64 y una fila/nota
  `… {len(sectors) - 64} más`; el split muestra todas. Sin sectores muestra
  `sin sectores`.
- **Combinado:** los paneles existentes (`pose`, temporales) se calculan igual
  que hoy; después se añade la sección con el texto visible exacto
  `MAPA ROBOTRACER (RTMAP)` y, debajo, las filas `rtmap-map` (~4.6 in),
  `rtmap-profile` (~2.8 in) y `rtmap-sectors-table` (altura dinámica
  `max(1.2, 0.55 + 0.14 * filas_mostradas)` in). Los paneles RTMAP no comparten X temporal con los
  paneles temporales; la sección ocupa el final del figure y ajusta la altura
  total. Sin paneles RTMAP no se dibuja título de sección ni cambian alturas.
- **Split:** `_panel_figure` despacha los 3 paneles con los mismos datos a
  resolución completa; nombres `rtmap-map.svg`, `rtmap-profile.svg` y
  `rtmap-sectors-table.svg` (PNG por panel solo con `--png-split`; `--png`
  genera únicamente el PNG del dashboard combinado).
  `data-title` conserva el prefijo `Debug Dashboard: ... · <título de panel>`;
  cada panel lleva `data-panel`, `data-theme="dark"`, `data-legend="outside"`,
  `data-secondary-axis="none"`, `data-points`.

### 2.4 Atributos `data-*`

Root del dashboard combinado (además de los actuales):

| Atributo | Valor |
|---|---|
| `data-rtmap` | `valid` (válido con datos), `invalid` (valid=0), `empty` (válido sin filas), `absent` (sin línea RTMAP) |
| `data-rtmap-points` | `str(len(points))` |
| `data-rtmap-sectors` | `str(len(sectors))` |
| `data-rtmap-panels` | csv de paneles `rtmap-*` presentes o `-` |
| `data-rtmap-warnings` | csv de códigos de `rtmap.warnings` o `-` |
| `data-rtmap-table-rows` | filas de sectores renderizadas en la tabla combinada (0 si no hay tabla) |

Los dashboards nuevos siempre escriben `data-rtmap`; los históricos sin el
atributo se tratan como `absent` en verificación.

## 3. Integración `tools/robotracer_overlay.py`

- **Filtro:** `OverlayFilter.feed` registra primero la línea en `raw` (como hoy);
  después, si la línea limpia empieza por `RTMAP`/`# RTMAP`, `# RT_SECTOR,`/
  `RT_SECTOR,`, `# RT_POINT,`/`RT_POINT,`, se ignora para `kept`/`pre_roll`. El
  `.txt` filtrado no contiene RTMAP; `--raw` sí lo persiste.
- **Dashboard:** sigue parseando `overlay.raw` (captura serial, `--from-file` raw
  o filtrado). Para `--from-file` filtrado sin RTMAP (`looks_filtered()` y
  `rtmap` sin datos) se imprime por stderr
  `# dashboard,warn=rtmap_absent,reason=filtered_input`; no se añade sección y no
  cambia el código de salida.
- **CLI:** `--raw`, `--split`, `--png`, `--max-points`, `--no-dashboard`,
  `--quiet` mantienen su semántica; `--split`/`--png` incluyen los 3 paneles
  RTMAP solo si `data-rtmap=valid`. `--png` genera solo el PNG del dashboard
  combinado y se rechaza con `--no-dashboard`; `--png-split` (opt-in con
  `--split`) genera/y exige también los PNG por panel y se admite con
  `--no-dashboard --split --png-split` (paneles SVG+PNG sin combinado). El
  progreso de render se emite por stderr como
  `# dashboard,stage=combined`, `# dashboard,stage=split,panel=N/total,name=...`
  y `# dashboard,stage=done` (`--quiet` lo silencia). El resumen stdout
  (`# overlay,status=ok,...`) queda idéntico (mismos campos y orden).
- **Nombres:** sin cambios (`<label>-<ts>-dashboard.svg`, `-panels/`, etc.).
- **`verify_artifacts`:**
  - Mantiene los checks actuales y su orden; para `data-rtmap` ausente o no
    `valid` no añade checks nuevos (mismo conteo que antes).
  - `dashboard.attrs` valida `data-rtmap` en `{valid,invalid,empty,absent}` si
    está presente; si no es `valid`, exige que `data-panels` no contenga
    `rtmap-*`; si es `valid`, exige coherencia básica de `data-rtmap-panels`
  (con `sectors=0` solo `rtmap-map`/`rtmap-profile`).
  - Con `data-rtmap=valid` añade, en este orden: `rtmap.status` (atributos,
    puntos/sectores numéricos, warnings csv/`-`, table-rows int),
    `rtmap.summary` (tokens `RTMAP: valid=1`, `gen=`, `pts`, `sectores`, `m`,
    `°`, `Δ`, `flags 0x`, `wheel_scale/sep=`; `Avisos:` si warnings),
    `rtmap.panels` (los 3 `rtmap-*` en `data-panels`; texto
    `MAPA ROBOTRACER (RTMAP)` y títulos de los 3 paneles; si `split_dir`, los 3
    SVG y PNG de split solo con `--png-split`), `rtmap.map` (`x (mm)`, `y (mm)`, `inicio`, `fin`,
    al menos un tipo), `rtmap.profile` (`distancia (m)`, `omega (rad/s)`,
    `theta (deg)`), `rtmap.sectors_table` (cabeceras `Tipo`, `Entrada (m)`, `L (mm)`,
    `R (mm)`, `Δθ (°)`, `ω̄ (rad/s)`, `Slip`, `Muestras`; cap `…` y `más` en
    combinado si `data-rtmap-sectors > 64` y `data-rtmap-table-rows == 64`; sin
    nota de cap en split), `rtmap.warnings` (si warnings no vacío aparece
    `Avisos:`; si `-` no exige), `rtmap.no_nan` y `rtmap.size` (combinado ≤20
    MiB; SVG de split rtmap presentes; PNG de split solo se exige con
    `--png-split`). Con `--png`, `dashboard.png` exige el PNG combinado y no
    exige 17 PNG de split; el split siempre exige un SVG por panel.
  - En split, los paneles rtmap validan tema/título/atributos y sus etiquetas
    propias; `rtmap-sectors-table` no exige `↓/↑` (solo
    `data-legend="outside"` y leyenda de tipos). El resto mantiene la lógica
    actual (`t (s)` para temporales, `x (mm)` para pose).

## 4. Fixture y self-tests

### 4.1 Fixture `tools/fixtures/rtmap_stream.txt`

- `# capture,source=serial,mode=file,track=exotic,tool_version=1,commit=fixture-rtmap`
  + `# dump,begin,...` + `control_debug` (≥120 filas, 13 columnas) +
  `odometry_debug` (≥120 filas, 20 columnas) + RTMAP + `# dump,end,...`.
- `# RTMAP valid=1 gen=7 interval_mm=10 samples=120 sectors=6 length_mm=1200
  heading_mrad=3142 wheel_scale_x100=1550 wheel_sep_x100=12579 flags=0x0001`
  (valores de wheel ajustables, documentados en el fixture).
- 6 sectores (cada uno 200 mm, 20 muestras, entrada acumulada 0/200/400/600/800/
  1000): `RECTA` (`flags 0x0000`, heading 0), `IZQUIERDA` (`0x0003`, +900),
  `DERECHA` (`0x0005`, -900), `IZQUIERDA` (`0x0003`, +900), `RECTA FORZADA`
  (`0x0008`, 0), `IZQUIERDA` (`0x0003`, +900); suma heading 1800 ddeg →
  `heading_mrad=3142`; suma longitudes 1200; coordenadas cm y puntos XY/theta/
  omega sintéticos coherentes, primer y último punto distintos.
- 120 filas `RT_POINT` (`idx` 0..119) sin `t`, con `omega_rads` variable y
  `theta_deg`; `# dump,end` cierra RTMAP (`terminated=True`).
- `tools/fixtures/debug_stream.txt` se conserva sin cambios como caso sin RTMAP.

### 4.2 Matriz de self-tests

| Módulo | Casos nuevos obligatorios |
|---|---|
| `debug_log.py` | Fixture válido: header/campos/flags hex, 6 sectores, 120 puntos, paneles al final, inventario `# rtmap`; `RTMAP valid=0` sin paneles; ausente sin cambios; truncado (faltan filas/aridad mala); `samples`/`sectors`/`length`/`heading` mismatch → warnings; filas huérfanas; hex mayúsculas/minúsculas; prefijo binario en `# RTMAP` y filas; RTMAP tras `macroarray` abierto no contamina `current` (muestras/truncados intactos); `parse_file` == `parse_stream`. |
| `plot_debug_dashboard.py` | Fixture: 12 paneles (9 actuales + 3 rtmap) al final, sección `MAPA ROBOTRACER (RTMAP)`, `data-rtmap=valid`, summary, mapa/profile/tabla; `RTMAP valid=0` sin paneles; sin RTMAP: 9 paneles exactos, `data-rtmap=absent`; fallback sin puntos con `theta (deg)`/`omega (rad/s)`; solo puntos (`sectors=0`) con 2 paneles rtmap; cabecera corrupta (`length_mm=abc`) sin excepción con `invalid_header`; RTMAP+barómetro 17 paneles; cap 64 + `… 6 más` y split 70; split 12 SVG sin PNG por defecto y `--png-split` opt-in (solo puntos); tema/contraste/leyendas; sin `nan`; ≤20 MiB; decimación combinada y completa en split; progreso `# dashboard,stage=...`. |
| `robotracer_overlay.py` | Captura `--from-file` fixture RTMAP: dashboard con 3 paneles, `--raw` conserva RT, `.txt` no contiene RT; reanálisis filtrado: `filtered_input` + `rtmap_absent`; sin RTMAP: 9 paneles y mismo conteo; `--split --png` 12 SVG de split + PNG combinado (sin PNG por panel); `--png-split` y verificación opt-in; `--no-dashboard --split --png-split` (9 SVG+9 PNG sin combinado); verify PASS en fallback sin puntos, solo puntos y RTMAP+barómetro (17 paneles); mutaciones `rtmap_*` rechazadas. |

## 5. Evidencia y procedimiento

- F1: `source_code/evidence/dashboard/rtmap/F1/{MANIFEST.md,R1..R6/}`; cada
  `R<ID>/MANIFEST.md` con `Test | Comando | Commit | MD5 | Resultado | Ficheros`.
- F2: `source_code/evidence/dashboard/rtmap/F2/S2/` (S2 `pass`; S1 `waived` 2026-12-15, sin manifiesto).
- `tools/verify_dashboard.sh rtmap [EVIDENCIA [ARTEFACTOS]]` escribe
  `rtmap.txt` en `EVIDENCIA` (por defecto `source_code/evidence/dashboard/rtmap/F1/R4`) y
  artefactos en `ARTEFACTOS`; `host|e2e|all` conservan su comportamiento para
  `debug_stream.txt`.
- `_dashboard_bench.sh` añade `--require-rtmap` (falla si
  `data-rtmap != valid`), `--feature-label` (título del `MANIFEST`) y
  `--from-file PATH` (revalida un raw existente sin puerto ni config, con
  `--track`, `--split --png`, verify y `MANIFEST`/`run.txt`); la expectativa base
  es el subconjunto base+RTMAP (9/12 paneles y split SVG) y permite los 5
  paneles de barómetro opcionales (14/17 con debug). El stderr del render se
  muestra en consola (tee) y se guarda en `run.txt`; `--png` no exige PNG de
  split. F2 cerrada 2026-12-15: S2 `pass` revalidada desde
  `exotic-20261215-164454-raw.txt` (17 paneles, 17 SVG, sin barras/step);
  overlay `quality=fail` aceptado por el usuario como waiver (odometría sin
  afinar, arranque/parada START/END), igual que en `debug_dashboard`; S1
  `waived` por el usuario sin manifiesto. Review final `pass-with-findings`
  (`reviews/2026-12-15-final.md`) con findings cerrados: R2–R4 F1 anotados
  como snapshots `0af6539` (no reescritos) y run.txt S2 regenerado en limpio.
  El procedimiento físico de S1/S2 está en `BENCH.md` y verificado contra
  `src/menu_configs.c:4,58-69,98-132`, `include/debug.h:19`,
  `src/debug.c:287-295`, `src/robotracer.c:84-90` y `src/main.c:38`.
