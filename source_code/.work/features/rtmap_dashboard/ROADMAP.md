---
id: rtmap_dashboard
title: Dashboard de mapa Robotracer (RTMAP)
type: feature
status: closed
created: 2026-12-15
updated: 2026-12-15
owners: [robotaleh]
related: [robotracer_map, debug_dashboard]
adr: []
summary: Integra la sección RTMAP (mapa XY, perfil y sectores) en el dashboard de debug existente sin tocar firmware ni el overlay.
---

# ROADMAP — Dashboard de mapa Robotracer (RTMAP)

## 1. Objetivo

Al ejecutar `python3 tools/robotracer_overlay.py` sobre un volcado que contenga
`RTMAP valid=1`, el dashboard combinado y `--split` añaden al final la sección
`MAPA ROBOTRACER (RTMAP)` con mapa XY, perfil y tabla de sectores,
mientras que las capturas sin RTMAP o con `RTMAP valid=0` conservan exactamente
sus paneles y evidencia actuales.

## 2. No-objetivos

- No se toca firmware (`src/`, `include/`): `DEBUG_SRAM` ya llama a
  `rt_map_print()` (`src/debug.c:287-295`) y `DEBUG_TYPE_ROBOTRACER_MAP` también
  (`src/debug.c:329-333`).
- El entrypoint único sigue siendo `tools/robotracer_overlay.py`; en F2 se añaden
  `--png-split` (opt-in) y `--from-file` en el banco, sin cambiar el resumen stdout.
- No se toca `tools/parse_odometry_log.py`, `tools/plot_odometry_track.py`, el
  `-overlay.svg` ni `-plot.svg`.
- El mapa XY RTMAP es independiente de la pista SVG de `--track`; no se
  superpone sobre el overlay ni sobre la pista.
- Se retiró `rtmap-sectors-bars` (barras/step) por decisión del usuario
  (2026-12-15): el set RTMAP vigente es mapa, perfil y tabla.
- No se reescriben paneles, decimación, tema, cabecera ni evidencia histórica de
  `debug_dashboard`/`track_overlays`; RTMAP es estrictamente condicional.
- No hay visor interactivo, HTML, notebook, servidor ni parser en streaming.
- F2 se cerró 2026-12-15 con S2 `pass` (exotic) y S1 `waived` (usuario); no se
  crean ADRs (decisiones locales y reversibles).

## 3. Contexto y restricciones

### 3.1 Estado y rama

- Rama de trabajo: `feat/rtmap-dashboard`, creada por el implementer desde
  `main@7f7bb53`; base para review: `main`.
- Gate del proyecto: `./tools/gate.sh` (PlatformIO). No hay suite de unit tests;
  la verificación host son los self-tests y `tools/verify_dashboard.sh`.
- F1 se validó con fixture sintético; F2 usó el primer raw real S2 (exotic,
  `RTMAP valid=1`), revalidado desde el raw. S1 (OPR) quedó waived por el usuario.

### 3.2 Salida `RTMAP` del firmware

`src/robotracer_map.c:303-336` imprime, después de los bloques SRAM:

- `RTMAP valid=0` (sin `#`) si no hay mapa válido (`:304-307`), y termina.
- `# RTMAP valid=1 gen=... interval_mm=... samples=... sectors=... length_mm=...
  heading_mrad=... wheel_scale_x100=... wheel_sep_x100=... flags=0x....`
  (`:309-313`).
- Cabecera `# RT_SECTOR,idx,entry_mm,length_mm,entry_x_cm,entry_y_cm,
  entry_theta_ddeg,exit_x_cm,exit_y_cm,exit_theta_ddeg,heading_ddeg,radius_mm,
  chord_mm,samples,slip_count,flags,mean_omega_crads` (`:314`) y filas
  `RT_SECTOR,...` sin `#` (`:315-324`).
- Cabecera `# RT_POINT,idx,x_mm,y_mm,theta_deg,omega_rads` (`:325`) y filas
  `RT_POINT,...` sin `#` (`:326-335`).

Unidades y límites: `flags` de cabecera en hex (`0x%04X`); `flags` de sector en
hex con `TURN=0x1`, `LEFT=0x2`, `RIGHT=0x4`, `FORCED_STRAIGHT=0x8`
(`include/robotracer_map.h:23-28`); `*_cm` en cm, `*_ddeg` en 0,1° (dividir por
10 para grados), `mean_omega_crads` en 0,01 rad/s (dividir por 100),
`theta_deg` ya en grados y `omega_rads` ya en rad/s
(`src/robotracer_map.c:156-165`, `include/robotracer_map.h:44-67`);
`RT_MAP_MAX_SAMPLES=10000`, `RT_MAP_MAX_SECTORS=256`
(`include/robotracer_map.h:21-22`). `rt_map_print()` no imprime `# dump,end` en
`main`: la captura termina por idle/timeout.

### 3.3 Herramientas actuales

- Parser: `tools/debug_log.py` (`PANEL_ORDER` `:66-81`, `DebugLog.panels()`
  `:188-292`, `inventory_lines()` `:295-345`, `parse_stream()` `:529-629`,
  saneado `:471-496`). No reconoce `RTMAP`/`RT_SECTOR`/`RT_POINT`; una línea
  `RT_SECTOR,...` dentro de un bloque abierto caería en `current`/descartada.
- Dashboard: `tools/plot_debug_dashboard.py` ya tiene paneles condicionales
  (`pose`, temporales, barómetro), tema oscuro D13–D17 (`:50-118`), cabecera
  ≤3 líneas (`:702-746`), leyendas/estadísticas fuera (`:420-454`), split
  (`:987-1018`) y atributos `data-*` (`:967-982`). Fixture actual
  `tools/fixtures/debug_stream.txt` no tiene RTMAP.
- Entrypoint: `tools/robotracer_overlay.py`; `OverlayFilter.raw` (`:89-169`)
  conserva todo el stream para el dashboard y `--raw`; `--from-file` filtrado
  avisa `filtered_input` (`:2447-2451`); `--split --png` y
  `--verify-artifacts` (`:563-1254`, checks dashboard `:1050-1242`).
- Verificación/banco: `tools/verify_dashboard.sh` (`host|e2e|all`),
  `tools/bench/_dashboard_bench.sh` + `S1.sh`/`S2.sh` (esperan 9/14 paneles base
  y 12/17 con RTMAP; split SVG).

### 3.4 Restricciones

- Linux + Python 3.10+; `matplotlib` Agg se importa de forma lazy; si falta, se
  conserva `.txt`/overlay y el dashboard devuelve código 4.
- Tema oscuro (`#000000`) y leyendas/estadísticas fuera del axes, igual que el
  dashboard actual; contraste de series ≥3:1 y textos ≥4.5:1 sobre `#000000`.
- Presupuesto del SVG combinado: 20 MiB (`DASHBOARD_MAX_BYTES`,
  `tools/plot_debug_dashboard.py:40`); aviso por stderr con `hint=--split`; no
  se falla la captura por tamaño.
- `--split` va a resolución completa (sin límite de puntos ni de filas de tabla);
  `--max-points` (defecto 6000, `0` = completo) solo afecta al combinado.
- No se rompe el parsing de bloques SRAM actual ni el `.txt` filtrado; las
  líneas RT no son un bloque `t,...` y no deben entrar en `current`.

## 4. Decisiones

| ID | Decisión | Estado | ADR |
|---|---|---|---|
| D1 | Un solo entrypoint `tools/robotracer_overlay.py`; en F2 se añaden `--png-split` (opt-in) y `--from-file` en `_dashboard_bench.sh`. El dashboard parsea RTMAP del raw retenido en memoria (captura) o del fichero de entrada (`--from-file`); `--raw` ya persiste todo el stream. El `.txt` filtrado no contiene RTMAP: `OverlayFilter` descarta las líneas RT de `kept`, no de `raw`. Con `--from-file` filtrado sin RTMAP se avisa por stderr `# dashboard,warn=rtmap_absent,reason=filtered_input` y no se añade la sección; no falla ni cambia el resumen stdout (`# dashboard,stage=...` va por stderr). | aceptada | — |
| D2 | Sección `MAPA ROBOTRACER (RTMAP)` al final del dashboard combinado, después de todos los paneles actuales; en `--split` añade exactamente `rtmap-map`, `rtmap-profile` y `rtmap-sectors-table` (SVG con nombres estables; PNG por panel solo con `--png-split`). `rtmap-sectors-bars` se retiró en F2 (2026-12-15). Los paneles actuales no cambian. | aceptada | — |
| D3 | El mapa XY RTMAP es independiente de la pista SVG (`--track`/`--svg`), con aspecto igual (`equal`); no se superpone al overlay. | aceptada | — |
| D4 | Se muestran mapa, perfil y tabla de sectores; la vista de barras/step (`rtmap-sectors-bars`) se retiró por decisión del usuario (2026-12-15) y `RTMAP_PANELS` queda con 3 paneles. | aceptada | — |
| D5 | RTMAP es condicional: sin RTMAP no aparecen paneles ni sección y `--verify-artifacts` conserva el mismo conjunto de checks; `RTMAP valid=0` no añade paneles. `data-rtmap` vale `valid`, `invalid`, `empty` o `absent`; el verificador acepta SVGs históricos sin el atributo como `absent`. | aceptada | — |
| D6 | Modelo `RtMap` en `tools/debug_log.py` (`DebugLog.rtmap`), sin tocar `tools/parse_odometry_log.py`. Las líneas RT se procesan antes de comentarios/bloques: nunca crean un `Block` ni entran en `current`; al aparecer la primera línea RT se cierra el bloque abierto (`terminated=True`). Se toleran prefijos binarios/basura, cabeceras `# RT_*`, filas sin `#`, hex en `flags` y filas huérfanas/truncadas. | aceptada | — |
| D7 | Conversiones: `entry/exit_x/y_cm * 10` → mm; `entry/exit_theta_ddeg` y `heading_ddeg / 10` → grados; `mean_omega_crads / 100` → rad/s; `RT_POINT` se usa tal cual (x/y mm, theta deg, omega rad/s); el perfil usa `x = idx * interval_mm / 1000` (m). | aceptada | — |
| D8 | Tipo de sector por prioridad de flags: `FORCED_STRAIGHT (0x8)` → `RECTA FORZADA`; `TURN (0x1) + LEFT (0x2)` → `IZQUIERDA`; `TURN (0x1) + RIGHT (0x4)` → `DERECHA`; resto → `RECTA`. Los bits desconocidos se conservan en el modelo; la paleta de tipos usa colores D17 con contraste ≥3:1 sobre `#000000`. | aceptada | — |
| D9 | Coherencia solo como avisos (códigos en `RtMap.warnings`): `samples` vs filas de puntos, `sectors` vs filas de sectores, `length_mm` vs suma de longitudes, `heading_mrad` vs suma de `heading_ddeg` convertida a mrad, cabeceras ausentes, huérfanas y truncadas. Se muestran en cabecera/inventario y `data-rtmap-warnings`; no ocultan paneles ni fallan la captura. | aceptada | — |
| D10 | Decimación: `rtmap-map` y `rtmap-profile` respetan `--max-points` en el combinado (preservando primero/último); `--split` va completo. La tabla combinada muestra como máximo 64 filas con nota `… N más`; en `--split` es completa. Se mantiene el presupuesto de 20 MiB y el aviso `hint=--split`. | aceptada | — |
| D11 | Tema oscuro D13–D17 y leyendas/estadísticas fuera del axes en los tres paneles. La tabla del split se exime de los glifos `↓/↑` pero mantiene `data-legend="outside"` y leyenda de tipos. | aceptada | — |
| D12 | Atributos root `data-rtmap`, `data-rtmap-points`, `data-rtmap-sectors`, `data-rtmap-panels`, `data-rtmap-warnings` y `data-rtmap-table-rows`; cada panel de split conserva `data-panel`, `data-theme`, `data-legend`, `data-secondary-axis`, `data-title`, `data-points`. `--verify-artifacts` añade checks `rtmap.*` solo cuando `data-rtmap=valid` y exige los 3 paneles; mutaciones deben fallar. | aceptada | — |
| D13 | F1 se valida en host con `tools/fixtures/rtmap_stream.txt` (RTMAP válido con recta/izquierda/derecha/forzada, puntos, flags hex, inicio/fin) y self-tests con `RTMAP valid=0`, ausencia, truncado/coherencia y hex. F2 exige el primer raw real con RTMAP (S1/S2; si no se captura, waiver del usuario) y no se abre hasta F1. | aceptada | — |
| D14 | Sin ADR: todas las decisiones son locales a `tools/`, reversibles y no cambian firmware ni contratos externos. | aceptada | — |

## 5. Contratos

El detalle estable (modelo completo, reglas de parseo, layout, colores, matriz de
self-tests y `data-*`) vive en [`DESIGN.md`](DESIGN.md). Resumen vinculante:

### 5.1 Ficheros

| Fichero | Acción | Responsabilidad |
|---|---|---|
| `tools/debug_log.py` | modificado | `RtMap`, parsing RTMAP/RT_SECTOR/RT_POINT, avisos de coherencia, `DebugLog.rtmap`, `panels()`/`inventory_lines()`, saneado y self-tests. |
| `tools/plot_debug_dashboard.py` | modificado | Resumen RTMAP, paneles `rtmap-*` (combinado y split), tabla con cap, decimación, atributos `data-rtmap-*`, tema/leyendas y self-tests. |
| `tools/robotracer_overlay.py` | modificado | `OverlayFilter` descarta RT de `kept`; aviso `rtmap_absent` para filtrado; `verify_artifacts` con `rtmap.*` condicionales y mutaciones; self-tests. Sin cambios de resumen; `--png-split` opt-in en F2. |
| `tools/fixtures/rtmap_stream.txt` | nuevo | Fixture raw sintético determinista con bloques SRAM compatibles + `RTMAP` válido (6 sectores de los 4 tipos, 120 puntos, flags hex, inicio/fin). |
| `tools/verify_dashboard.sh` | modificado | Modo `rtmap` (R4) y H1–H5 adaptados a RTMAP condicional; modos `host|e2e|all` siguen válidos. |
| `tools/bench/_dashboard_bench.sh` | modificado | Exige el subconjunto base+RTMAP y permite barómetro opcional (9/12 sin debug; 14/17 con debug); opciones `--require-rtmap`, `--feature-label` y `--from-file PATH` (revalidación offline); `S1.sh`/`S2.sh` siguen siendo los comandos. |
| `source_code/evidence/dashboard/rtmap/F1/` | generado | `MANIFEST.md`, `R1`…`R6` con `MANIFEST.md`, logs, artefactos y gate. |
| `source_code/evidence/dashboard/rtmap/F2/` | generado | `S2` con raw real, artefactos de 17 paneles (3 RTMAP, sin barras/step), `run.txt` y `MANIFEST.md`; S1 waived sin manifiesto. |
| `tools/parse_odometry_log.py`, `tools/plot_odometry_track.py` | intactos | Parser del overlay y render de pista actuales. |
| `src/`, `include/`, `tools/fixtures/debug_stream.txt` | intactos | Firmware y fixture histórico sin RTMAP. |

### 5.2 Parser (`tools/debug_log.py`)

```python
@dataclass
class RtMap:
    valid: bool
    header_present: bool
    header: dict[str, int | float | str]   # flags/flags_hex parseados de hex
    sectors: list[dict[str, int | str]]    # flags int + flags_hex "0x%04X"
    points: list[dict[str, int | float]]   # idx, x_mm, y_mm, theta_deg, omega_rads
    terminated: bool
    sector_header_present: bool
    point_header_present: bool
    orphan_rows: int
    truncated_rows: int
    warnings: list[str]                    # códigos D9
    def has_data(self) -> bool: ...        # bool(sectors or points)

DebugLog.rtmap: RtMap
DebugLog.panels() -> list[str]             # rtmap-* al final, condicional
DebugLog.inventory_lines() -> list[str]    # añade línea # rtmap,... si hay header
```

- `valid` es `True` solo con `RTMAP valid=1`; `header_present` es `True` también
  con `RTMAP valid=0`; `RTMAP valid=0` deja `valid=False`, `terminated=True`, sin
  sectores/puntos y sin paneles.
- `header` guarda `gen`, `interval_mm`, `samples`, `sectors`, `length_mm`,
  `heading_mrad`, `wheel_scale_x100`, `wheel_sep_x100`, `flags` y
  `flags_hex`; los enteros se convierten y `flags` acepta `0x`/hex.
- `sectors`: dicts con los campos de la cabecera `# RT_SECTOR` convertidos a
  entero (`entry_mm`, `length_mm`, `*_cm`, `*_ddeg`, `radius_mm`, `chord_mm`,
  `samples`, `slip_count`, `flags` entero y `flags_hex` mayúsculas estable);
  `points`: `idx` entero y `x_mm`, `y_mm`, `theta_deg`, `omega_rads` float.
- Cabeceras `# RT_SECTOR,...`/`# RT_POINT,...`; filas `RT_SECTOR,...`/
  `RT_POINT,...` sin `#`. Fila sin cabecera previa → `orphan_rows++` e
  `ignored_lines++`; aridad incorrecta o token no numérico (salvo `flags` hex)
  → `truncated_rows++` y `discarded_lines++`; nunca se rellena a medias.
- `terminated=True` al cerrar por `# dump,end`, nueva cabecera `t,...` o nuevo
  `RTMAP`; `False` si llega a EOF siendo la última sección (como `Block`);
  `RTMAP valid=0` es una salida completa (`terminated=True`).
- Coherencia D9: `samples != len(points)` → `samples_mismatch`; `sectors !=
  len(sectors)` → `sectors_mismatch`; `length_mm != sum(length_mm)` →
  `length_mismatch`; `abs(heading_mrad - round(sum(heading_ddeg) * pi / 1.8)) >
  1` → `heading_mismatch`; `missing_sector_header`, `missing_point_header`,
  `orphan_rows`, `truncated_rows` cuando aplique.
- `panels()` añade `rtmap-map`, `rtmap-profile` y `rtmap-sectors-table` al final
  solo si `rtmap.valid and rtmap.has_data()` (la tabla solo con sectores).
- `inventory_lines()` añade `# rtmap,valid=...,header_present=...,terminated=...,
  sectors=...,expected_sectors=...,points=...,expected_points=...,length_mm=...,
  length_sum_mm=...,heading_mrad=...,heading_sum_mrad=...,flags=0x....,
  orphans=...,truncated=...,warnings=...` cuando `header_present`; las capturas
  sin RTMAP no ganan línea.
- `RT_*` nunca alimenta `current`: al detectar la primera línea RT se cierra el
  bloque abierto (`current.terminated=True; current=None`). El saneado previo
  añade los prefijos RT a `_SANITIZE_PREFIXES` para tolerar basura binaria.

### 5.3 Dashboard (`tools/plot_debug_dashboard.py`)

- Firma de `build_dashboard(...)` añade en F2 `png_split` y `progress` (opt-in; por defecto sin cambios).
- Resumen de cabecera:
  - válido: `RTMAP: valid=1 · gen=N · X pts · Y sectores · L m · rumbo D° ·
    Δ K mm · flags 0x.... · wheel_scale/sep=A/B`, y si hay avisos
    ` · Avisos: codigo1,codigo2`; `L = length_mm/1000`, `D = heading_mrad/1000 ·
    180/pi`, `K = length_mm - sum(sector.length_mm)`; se mantiene el límite de
    3 líneas de cabecera.
  - inválido: `RTMAP: valid=0`; vacío: `RTMAP: valid=1 · sin datos`; ausente: no
    se añade línea ni sección.
- Paneles (orden estable al final; títulos en `PANEL_TITLES`):
  - `rtmap-map` (`Mapa XY RTMAP`): XY de `RT_POINT` (mm, aspecto igual, inicio
    `●`/fin `■`); sectores coloreados por tipo (`RECTA`, `IZQUIERDA`, `DERECHA`,
    `RECTA FORZADA`), marcas de entrada/salida y etiqueta de `idx` en el punto
    medio; si no hay puntos, fallback a segmentos `entry→exit` de los sectores
    (cm×10 mm). Decimación con `--max-points` en combinado, completa en split.
    Leyenda outside con swatches, conteos por tipo e inicio/fin.
  - `rtmap-profile` (`Perfil RTMAP (omega/theta)`): `omega_rads` (rad/s) y
    `theta_deg` (deg) contra `distancia (m) = idx * interval_mm / 1000`, twinx o
    dos ejes de un panel, línea de cero y verticales en fronteras de sector
    (`entry_mm/1000` y fin del último); leyenda/stats fuera; decimación combinada.
  - `rtmap-sectors-table` (`Sectores RTMAP: tabla`): columnas `#`, `Tipo`,
    `Entrada (m)`, `L (mm)`, `R (mm)`, `Δθ (°)`, `ω̄ (rad/s)`, `Slip`,
    `Muestras`; fondo oscuro, texto legible sin solapes; combinado máximo 64
    filas con nota `… N más`, split completo; leyenda outside de tipos.
- Sección combinada: texto `MAPA ROBOTRACER (RTMAP)` antes de los tres paneles,
  al final del figure, después de los paneles actuales; alturas propias
  (mapa ~4.6 in, perfil ~2.8 in, tabla dinámica según filas) y sin
  compartir eje temporal con los paneles temporales actuales.
- Atributos root: `data-rtmap=valid|invalid|empty|absent`,
  `data-rtmap-points`, `data-rtmap-sectors`, `data-rtmap-panels` (csv o `-`),
  `data-rtmap-warnings` (csv de códigos o `-`) y `data-rtmap-table-rows` (filas
  renderizadas en la tabla combinada). Los paneles de split mantienen sus
  atributos y nombres `rtmap-map.svg`, `rtmap-profile.svg` y
  `rtmap-sectors-table.svg` (PNG por panel solo con `--png-split`; `--png` solo
  combinado).

### 5.4 Verificación y banco

- `--verify-artifacts` conserva los checks actuales y su orden para capturas sin
  RTMAP; acepta como `absent` los dashboards históricos sin `data-rtmap`.
  `dashboard.attrs` comprueba consistencia de `data-rtmap-*` si existe.
- Con `data-rtmap=valid` añade checks condicionales: `rtmap.status`,
  `rtmap.summary`, `rtmap.panels` (exige los 3 paneles en `data-panels` y en
  `--split-dir`, título de sección y títulos de panel), `rtmap.map`,
  `rtmap.profile`, `rtmap.sectors_table` (cabeceras, nota
  de cap si `sectors > 64`), `rtmap.warnings` (coherencia con texto/atributo),
  `rtmap.no_nan` y `rtmap.size` (≤20 MiB); mutar atributos/paneles/tabla debe
  hacer fallar la verificación.
- Split: los paneles RTMAP validan tema/título/etiquetas propias; la tabla se
  exime de `↓/↑` pero exige `data-legend="outside"` y cabeceras.
- `tools/verify_dashboard.sh` añade modo `rtmap` (R4) con fixture
  `tools/fixtures/rtmap_stream.txt`; `host|e2e|all` siguen probando el fixture
  sin RTMAP (9 paneles exactos, `data-rtmap=absent`, `verify_overlays.sh e2e`
  intacto) y el caso filtrado avisa `rtmap_absent`.
- `tools/bench/_dashboard_bench.sh`: exige el subconjunto base+RTMAP y permite
  barómetro opcional (9/12 sin debug, 14/17 con debug); `--require-rtmap` exige
  `data-rtmap=valid`.
- Evidencia manual en `source_code/evidence/dashboard/rtmap/F1/` (R1–R6, formato
  `Test | Comando | Commit | MD5 | Resultado | Ficheros`) y `.../F2/S2/` (S2 pass;
  S1 waived sin manifiesto).
  El detalle operativo de las pruebas vive en [`BENCH.md`](BENCH.md).

## 6. Fases

### Fase 1 — Parser, dashboard e integración RTMAP (host)

- **Objetivo:** implementar el parser `RtMap`, los paneles RTMAP en
  combinado/split, la integración condicional en el entrypoint y la verificación
  host con fixture sintético, sin tocar firmware ni el overlay actual.
- **Ficheros:** `tools/debug_log.py`, `tools/plot_debug_dashboard.py`,
  `tools/robotracer_overlay.py`, `tools/fixtures/rtmap_stream.txt`,
  `tools/verify_dashboard.sh`, `tools/bench/_dashboard_bench.sh`,
  `source_code/evidence/dashboard/rtmap/F1/`.
- **Tests de aceptación:**

  | ID | Criterio | Comando | Esperado | Evidencia |
  |---|---|---|---|---|
  | R1 | Parser RTMAP: modelo, válido/`valid=0`/ausente, hex, truncado, coherencia, huérfanas, prefijos binarios, RTMAP tras bloques SRAM | `python3 tools/debug_log.py --self-test` | `debug_log self-test: PASS (N/N)` | `source_code/evidence/dashboard/rtmap/F1/R1/MANIFEST.md` |
  | R2 | Dashboard: 3 paneles RTMAP al final, resumen, mapa/profile/tabla, fallback sin puntos, cap 64 y split completo, sin RTMAP intacto, tema/leyendas, ≤20 MiB | `python3 tools/plot_debug_dashboard.py --self-test` | `plot_debug_dashboard self-test: PASS (N/N)` | `source_code/evidence/dashboard/rtmap/F1/R2/MANIFEST.md` |
  | R3 | Entrypoint/verify: fixture raw, `--from-file` filtrado con aviso, `--raw`, `--split --png`, checks `rtmap.*`, mutaciones, resumen sin cambios | `python3 tools/robotracer_overlay.py --self-test` | `robotracer_overlay self-test: PASS (N/N)` | `source_code/evidence/dashboard/rtmap/F1/R3/MANIFEST.md` |
  | R4 | E2E fixture RTMAP: default + `--split --png` + verify; 3 SVG `rtmap-*`, resumen/avisos, ≤20 MiB | `tools/verify_dashboard.sh rtmap evidence/dashboard/rtmap/F1/R4 evidence/dashboard/rtmap/F1/R4/artifacts` | `VERIFY: PASS (rtmap)`; `VERIFY: PASS` con checks `rtmap.*`; 12 SVG en split + PNG combinado (sin PNG por panel) | `source_code/evidence/dashboard/rtmap/F1/R4/MANIFEST.md` |
  | R5 | Regresión sin RTMAP: fixture `debug_stream.txt`, `--from-file` filtrado, `--raw`, `--no-dashboard`, overlay y `verify_overlays.sh e2e` intactos, paneles actuales exactos | `tools/verify_dashboard.sh all evidence/dashboard/rtmap/F1/R5` | `VERIFY: PASS (all)`; `data-rtmap=absent`; 9 paneles; `filtered_input`/`rtmap_absent`; overlay suite PASS | `source_code/evidence/dashboard/rtmap/F1/R5/MANIFEST.md` |
  | R6 | Gate del proyecto | `./tools/gate.sh` | `SUCCESS`; firmware sin cambios | `source_code/evidence/dashboard/rtmap/F1/R6/MANIFEST.md` |

- **Instrumentación y extracción:** no hay banco en F1. Cada comando se ejecuta
  desde `source_code` y su salida se guarda en
  `source_code/evidence/dashboard/rtmap/F1/<ID>/run.txt` (R4: `rtmap.txt` +
  `artifacts/`; R5: `host.txt`/`e2e.txt`/`H4/`/`H5/`; R6: `gate.txt`). R2–R4
  son snapshots de `0af6539` con `rtmap-sectors-bars` (13 paneles/13 PNG) no
  reescritos; el set final F2 es table-only (12/17 paneles, 12/17 SVG, 0 PNG de
  split salvo `--png-split`), con regeneración desde `0af6539` anotada en
  `BENCH.md`. El
  `MANIFEST.md` de cada test anota comando, commit, MD5 y resultado. R4 usa
  `data-rtmap=valid`, 3 paneles `rtmap-*`, `data-rtmap-points=120`,
  `data-rtmap-sectors=6`; R5 comprueba que sin RTMAP no cambian paneles/checks.
- **Gate:** `./tools/gate.sh` en verde; el firmware no se modifica.
- **Fuera de alcance:** firmware, `parse_odometry_log.py`,
  `plot_odometry_track.py`, overlay/plot actuales, pistas SVG, retirar una vista,
  captura real F2, ADRs.
- **Riesgos:** ver §8 (tamaño, tabla, hex, bloques SRAM, `RT_POINT` sin `t`,
  compatibilidad sin RTMAP).

### Fase 2 — Primer raw real con RTMAP

- **Objetivo:** capturar el primer raw real con `RTMAP valid=1` (volcado
  `DEBUG_SRAM` con mapa Robotracer válido en EEPROM) y validar dashboard
  combinado + `--split --png` + `--verify-artifacts`, o registrar waiver
  explícito del usuario si no hay robot/captura.
- **Ficheros:**
  - `source_code/evidence/dashboard/rtmap/F2/S2/` (raw, txt, overlay, dashboard,
    PNG combinado, panels SVG, `run.txt`, `MANIFEST.md`); S1 waived sin manifiesto.
  - `tools/bench/_dashboard_bench.sh` con `--require-rtmap`, `--feature-label` y
    `--from-file`; `S1.sh`/`S2.sh` son los comandos.
- **Tests de aceptación:**

  | ID | Criterio | Comando | Esperado | Evidencia |
  |---|---|---|---|---|
  | S1 | Primera vuelta real OPR con `DEBUG_SRAM` y RTMAP válido | `tools/bench/S1.sh --require-rtmap --feature-label rtmap_dashboard --output evidence/dashboard/rtmap/F2/S1` | `waived` por el usuario (2026-12-15); sin captura OPR ni manifiesto S1 | [HISTORY](HISTORY.md) |
  | S2 | Primera vuelta real exotic con `DEBUG_SRAM` y RTMAP válido | `tools/bench/S2.sh --from-file evidence/dashboard/rtmap/F2/S2/exotic-20261215-164454-raw.txt --require-rtmap --feature-label rtmap_dashboard --output evidence/dashboard/rtmap/F2/S2` | `PASS`; `data-rtmap=valid` (921 pts, 26 sectores); 17 paneles; 17 SVG en split; PNG combinado; `--verify-artifacts --png` PASS (50 checks); ≤20 MiB | `source_code/evidence/dashboard/rtmap/F2/S2/MANIFEST.md` |

- **Instrumentación y extracción:** `_dashboard_bench.sh` imprime pasos, lanza
  `robotracer_overlay.py --raw --png --split`, ejecuta `--verify-artifacts
  --dashboard --split-dir --png`, comprueba `data-rtmap=valid` y paneles/tamaño
  y escribe `run.txt` + `MANIFEST.md`; `--from-file` revalida un raw sin robot ni
  config y el progreso `# dashboard,stage=...` sale por stderr (tee en consola y
  `run.txt`). Usa `LOG_DEBUG_ENABLED=1` local y temporal para el perfil debug
  completo (revertir antes del gate). El procedimiento
  físico mínimo está en [`BENCH.md`](BENCH.md) `## Procedimiento` y citado contra
  `src/menu_configs.c:4,58-69,98-132`, `include/debug.h:19`,
  `src/debug.c:287-295`, `src/robotracer.c:84-90` y `src/main.c:38`.
- **Gate:** `./tools/gate.sh` con `LOG_DEBUG_ENABLED=0` restaurado; firmware sin
  cambios.
- **Fuera de alcance:** cambios de firmware (incluido `heading_mismatch`),
  paneles nuevos, restaurar barras/step, multi-vuelta, comparación de rendimiento,
  reescritura de F1/F1b/F2 de `debug_dashboard`.
- **Riesgos:** sin robot/pista/mapa válido → waiver; captura truncada por
  timeout; dump sin `RTMAP` (`valid=0`); mapa desalineado respecto a entrada/salida
  de sectores; tamaño del SVG con 10k puntos/256 sectores.
- **Estado:** cerrada 2026-12-15 — S2 `pass` (exotic, 17 paneles con tabla y sin
  barras/step); S1 `waived` por el usuario; F2 cerrada. Review final
  `reviews/2026-12-15-final.md` (`pass-with-findings`) con findings cerrados
  antes del merge; waiver de overlay `quality=fail` aceptado por el usuario
  (odometría sin afinar, arranque/parada START/END) como en `debug_dashboard`.

## 7. Gate

```bash
./tools/gate.sh
```

Debe terminar con `SUCCESS`. No hay suite de unit tests; la verificación host es
`tools/verify_dashboard.sh` y los self-tests de los tres módulos. El firmware no
se modifica.

## 8. Riesgos y preguntas abiertas

| Riesgo/pregunta | Impacto | Mitigación/plan |
|---|---|---|
| 10k puntos / 256 sectores → SVG/tabla enormes | Dashboard lento o >20 MiB | Decimación `--max-points` en combinado, tabla cap 64 con `… N más`, presupuesto 20 MiB y aviso `hint=--split`; split opt-in a resolución completa; R2/R4 validan tamaño y cap. |
| Tabla larga (hasta 256 filas) en combinado | Ilegible o solapa | Cap 64 filas + nota `… N más`, altura dinámica, texto oscuro legible; split completo; self-test con >64 sectores. |
| `RTMAP valid=0` | Podría añadir paneles vacíos o romper verify | No añade paneles/sección; `data-rtmap=invalid`; resumen `RTMAP: valid=0`; checks `rtmap.*` solo con `valid`; self-test explícito. |
| `flags` en hex (`0x%04X`, mayúsculas/minúsculas) | Error de parseo o tipo mal clasificado | Parser acepta hex (`int(token, 16)`) y conserva `flags` int + `flags_hex`; mapa de tipos D8; fixture y self-tests con hex. |
| RTMAP después de bloques SRAM (`macroarray` abierto) | Filas RT caen en `current` o se descartan | Procesar RT antes de bloques, cerrar `current` al empezar RT, test de macroarray con RTMAP después; nunca alimentar `current`. |
| `RT_POINT` sin `t` | Series temporales/NaN o decimación rota | No usar paneles temporales para RT; perfil usa `idx * interval_mm`; mapa XY propio; self-tests sin NaN y con 10k puntos sintéticos. |
| Desalineación `entry/exit` de sectores vs trayectoria `RT_POINT` | Mapa confuso | Path y sectores se dibujan con sus propias fuentes; fallback a `entry/exit` si no hay puntos; no se afirma coincidencia exacta; F2 revisa a ojo. |
| Capturas sin RTMAP rompen su evidencia/checks | Regresión F1/F1b/F2 | RTMAP condicional; `data-rtmap=absent`; fixtures históricos intactos; mismo set de paneles/checks; R5 ejecuta `verify_dashboard.sh all` y `verify_overlays.sh e2e`. |
| Avisos de coherencia o cabecera >3 líneas | Ruido visual o romper H8 | Avisos como códigos compactos en una sola línea de resumen; cabecera ≤3 líneas; detalle en inventario/atributo; self-tests de cabecera. |
| `.txt` filtrado conserva cabeceras `# RTMAP`/`# RT_SECTOR` | Relectura filtrada cree tener RTMAP | `OverlayFilter` descarta líneas RT de `kept`; `raw` las conserva; aviso `rtmap_absent` al reanalizar filtrado; R4/R5 lo comprueban. |
| Se toca firmware o el overlay/plot existente | Regresión no deseada | F1 host-only y sin tocar `src/`/`include/`/`parse_odometry_log.py`/`plot_odometry_track.py`; gate R6 y diff de firmware vacío. |
| `heading_mrad` del firmware no coincide con la suma convertida | Aviso de coherencia en el raw real | Confirmado bug de firmware aparte: escala 10x en cabecera (`src/robotracer_map.c:198`); no se corrige en esta rama, se documenta en `F2/S2/MANIFEST.md` y no se oculta. |

## 9. Enlaces

- [`DESIGN.md`](DESIGN.md) — contrato estable del parser, dashboard, integración y
  verificación.
- [`BENCH.md`](BENCH.md) — tarjeta host R1–R6 y bench S1/S2 con procedimiento.
- [`PROGRESS.md`](PROGRESS.md) — estado de la feature.
- [`HISTORY.md`](HISTORY.md) — apertura y subfases cerradas.
- Reviews: [`reviews/2026-12-15-F1.md`](reviews/2026-12-15-F1.md) y
  [`reviews/2026-12-15-final.md`](reviews/2026-12-15-final.md).
- Código: `tools/debug_log.py`, `tools/plot_debug_dashboard.py`,
  `tools/robotracer_overlay.py`, `tools/verify_dashboard.sh`,
  `tools/bench/_dashboard_bench.sh`.
- Firmware: `src/robotracer_map.c`, `src/debug.c`, `include/robotracer_map.h`,
  `src/robotracer.c`, `src/menu_configs.c`.
- Features relacionadas: `.work/features/robotracer_map/`,
  `.work/features/debug_dashboard/`.
