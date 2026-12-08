# Evidencia — overlays de odometría

Capturas filtradas y SVG generados por `source_code/tools/robotracer_overlay.py`.
El `.txt` guardado es el **filtro** (comentarios de procedencia + bloques de
odometría); el volcado crudo no se versiona.

## Nombres y directorio

- Directorio por defecto: `source_code/evidence/overlays/` (`--output-dir`).
- Por defecto se escriben **tres** ficheros por captura con
  `<pista>-<YYYYMMDD-HHMMSS>`:
  - `<pista>-<YYYYMMDD-HHMMSS>.txt` — odometría filtrada.
  - `<pista>-<YYYYMMDD-HHMMSS>-overlay.svg` — pista real + trayectorias.
  - `<pista>-<YYYYMMDD-HHMMSS>-dashboard.svg` — dashboard de todos los bloques
    (`tools/plot_debug_dashboard.py`; ver `source_code/evidence/dashboard/`).
- Con `--plot` se añade `<pista>-<YYYYMMDD-HHMMSS>-plot.svg` (lienzo limpio).
  Sin `--plot`, el resumen imprime `plot=-` y el nombre del plot no se reserva.
- `--no-dashboard` omite el dashboard y deja solo `.txt` + overlay. `--split`
  añade `<pista>-<YYYYMMDD-HHMMSS>-panels/` (un SVG por panel); `--png` añade
  `-dashboard.png` y los PNG de `--split`; `--raw` guarda el volcado completo en
  `<pista>-<YYYYMMDD-HHMMSS>-raw.txt`; `--max-points N` limita el combinado.
- `<pista>` es `opr`, `exotic` o `custom` (`--svg` con perfil desconocido).
- El timestamp es local y se avanza un segundo si colisiona alguno de los
  ficheros que se van a escribir (no se usa sufijo `-2`).
- `overlay` y `plot` dibujan siempre dos trayectorias: línea reconstruida
  sólida y pose del eje discontinua.
- El `overlay` (F1d) deja la información en un panel vertical `id="f43e-panel"`
  a la derecha, con cabecera simple, `TRAZAS` (3 muestras: línea, pose y
  circuito original), `MÉTRICAS` (4) y `CALIDAD` (4 criterios con tick verde/X
  roja y `data-d33` como resumen oculto, sin texto `D33 PASS/FAIL` visible). Pinta todo el lienzo con
  `<rect class="overlay-background">` del color de la pista (`#000000` en
  opr/exotic) y atenúa el trazo blanco del SVG base con
  `<style id="f43e-track-opacity">` al 55 %. El `plot` no cambia.
- El resumen stdout añade `quality=pass|fail`, derivado de `data-d33` (los 4
  criterios de CALIDAD), para que panel y resumen no se contradigan. Antes de
  `txt` inserta `dashboard=<ruta|->,dashboard_png=<ruta|->,split=<dir|->`;
  `txt`/`overlay`/`plot` conservan su orden y `plot` sigue siendo el último.
  Un fallo del dashboard deja `.txt`/overlay escritos, imprime
  `# dashboard,status=error,...` y sale con código 4.

## Feedback

`robotracer_overlay.py` escribe por stderr `opening`, `waiting`, `reading`,
`receiving` (heartbeat cada 2 s / 500 líneas si cambian los contadores),
`captured`, `rendering` y `done`, con el formato `# overlay,status=...`.
`--quiet` silencia ese progreso; los errores siguen saliendo por stderr.

## Subdirectorios

- `F1/` — toolchain host/offline: `host.txt` (H1/H2), `e2e.txt` + `H3/`
  (H3/H4), `gate.txt` (H5) y `MANIFEST.md` (histórico, cerrado).
- `F1b/` — panel horizontal y fondo: `host.txt` (G1/G2), `e2e.txt` + `G3/`
  (G3), `gate.txt` (G4) y `MANIFEST.md` (histórico).
- `F1c/` — panel vertical, salida mínima y feedback: `host.txt` (G5/G6),
  `e2e.txt` + `G7/` (G7, solo txt+overlay), `gate.txt` (G8) y `MANIFEST.md`
  (histórico).
- `F1d/` — calidad, trazas y panel: `host.txt` (G9/G10), `e2e.txt` + `G11/`
  (G11, solo txt+overlay), `gate.txt` (G12) y `MANIFEST.md`.
- `F2/S1/` y `F2/S2/` — **no aplica (waived, 2026-12-08)**: sin captura nueva ni scripts `tools/bench`.

## Retención

Conservar la última captura por pista y su `MANIFEST.md`. El resto se archiva
fuera del checkout; el SHA/archivo se anota en el manifiesto. La evidencia
histórica no se reescribe.

## Regeneración y MD5

`tools/verify_overlays.sh [host|e2e|all] [EVIDENCIA [ARTEFACTOS]]` **reescribe**
`host.txt`, `e2e.txt` y borra/regenera `ARTEFACTOS` (por defecto `F1d/G11`);
los timestamps, rutas y MD5 cambian. Cada `MANIFEST.md` es un **snapshot**: tras
cada regeneración hay que refrescar sus MD5 (y el commit de referencia). No
asumir que los MD5 del manifiesto siguen vigentes.

El default del script es `evidence/overlays/F1d`. Para pruebas, usar siempre un
directorio temporal o el directorio de la fase vigente.

## Regenerar F1d

```bash
cd source_code
tools/verify_overlays.sh host evidence/overlays/F1d
tools/verify_overlays.sh e2e evidence/overlays/F1d evidence/overlays/F1d/G11
./tools/gate.sh -t clean && ./tools/gate.sh | tee evidence/overlays/F1d/gate.txt
```

## F1c histórico

`F1c` se reproduce desde `30128ec`/`d20ebbc`; el verify de HEAD añade checks
F1d y no debe ejecutarse sobre `evidence/overlays/F1c/`. Para pruebas, usar un
worktree temporal y un directorio temporal, como en F1.

## F1b histórico

`F1b` se reproduce desde `287491c`/`f7f3f4d`; el verify de HEAD añade checks
F1c y no debe ejecutarse sobre `evidence/overlays/F1b/`. Para pruebas, usar un
worktree temporal y un directorio temporal, como en F1.

## Regenerar F1b (histórico, desde su commit)

```bash
git worktree add /tmp/f1b-f7f3f4d f7f3f4d
cd /tmp/f1b-f7f3f4d/source_code
tools/verify_overlays.sh host /tmp/f1b-evidence
tools/verify_overlays.sh e2e /tmp/f1b-evidence /tmp/f1b-evidence/G3
./tools/gate.sh -t clean && ./tools/gate.sh | tee /tmp/f1b-evidence/gate.txt
```

Al terminar, `git worktree remove /tmp/f1b-f7f3f4d`.

## F1 histórico — no revalidar con HEAD

`evidence/overlays/F1/` es el **snapshot de `0506dc5`** (sin panel/fondo). El
`--verify-artifacts` de HEAD exige panel/fondo y **falla** sobre ese snapshot;
además `tools/verify_overlays.sh all` reescribiría `F1/` con el código actual.
No ejecutar el verify de HEAD sobre `evidence/overlays/F1/`. Para reproducir F1
desde su commit, usar un checkout/worktree temporal y un directorio temporal
para la evidencia:

```bash
git worktree add /tmp/f1-0506dc5 0506dc5
cd /tmp/f1-0506dc5/source_code
tools/verify_overlays.sh all /tmp/f1-evidence /tmp/f1-evidence/H3
./tools/gate.sh -t clean && ./tools/gate.sh | tee /tmp/f1-evidence/gate.txt
```

Al terminar, `git worktree remove /tmp/f1-0506dc5`. F1 no se regenera en el
checkout de la rama.

La evidencia F1/F1b es sintética (`tools/fixtures/overlay_stream.txt`): valida el
pipeline, no la fidelidad de una vuelta real. Eso es F2.
