# HISTORY — Dashboard de debug del volcado completo

Resumen append-only de las subfases cerradas. No repite el contrato ni el banco
vigente: enlaza reviews, commits y evidencia. El detalle completo sigue en el
historial git.

## 2026-12-08 — Apertura

- Creados `ROADMAP.md`, `PROGRESS.md`, `BENCH.md` y `DESIGN.md`.
- Contrato congelado: parser `debug_log.py`, dashboard `plot_debug_dashboard.py`,
  integración en `robotracer_overlay.py` y verify; F2 planificada.
- Banco vigente: `BENCH.md`; estado: `PROGRESS.md`.

## 2026-12-08 — F1 implementación host (pendiente review)

- `tools/debug_log.py`, `tools/plot_debug_dashboard.py`, integración en
  `tools/robotracer_overlay.py`, fixture `debug_stream.txt` y
  `tools/verify_dashboard.sh`.
- H1–H5 en verde y `./tools/gate.sh` `SUCCESS`; evidencia en
  `source_code/evidence/dashboard/F1/` (`host.txt`, `e2e.txt`, `H4/`, `H5/`,
  `gate.txt`, `MANIFEST.md`).
- `tools/verify_overlays.sh e2e` sigue verde con `--no-dashboard` en temporal.
- Commit de fase: `3987cd8`; review F1 pendiente.

## 2026-12-08 — F1 remediación review (pendiente re-review)

- Review F1 `verdict: fail` con 5 findings (huecos, runbook S1/S2, eje de
  metros, orden de `control_debug` en el fixture, unidades débiles).
- Huecos: `_segments` usa `MAX_GAP_S`; H2 renderiza un hueco de 5 s y exige ≥2
  trazos. Eje de metros interpolado; fixture con el orden real de
  `src/sram.c:902`; `dashboard.units` solo mira `<text>`.
- Runbook S1/S2 reordenado: power cycle → captura esperando → pista → MODE
  largo → LED verde (`src/debug.c:112`) → idle/timeout → verify.
- Evidencia F1 regenerada (host `f5855ad…`, e2e `6e2b07b…`, gate `46fd788…`).
- Commits: `df380e7` (findings) y `66e1ba9` (asserts exactos); re-review pendiente.

## 2026-12-08 — F1 cerrada (review pass `6ab0176`)

- Re-review ronda 2 `pass` con head `6ebccf4`: los 5 findings quedan cerrados
  (huecos, runbook S1/S2, eje de metros, fixture `control_debug`, unidades).
- Commits de F1: `3987cd8` (fase), `df380e7` (findings), `66e1ba9` (unidades),
  `6ebccf4` (MD5 evidencia) y `6ab0176` (review pass).
- Evidencia `source_code/evidence/dashboard/F1/` (`host.txt`, `e2e.txt`, `H4/`,
  `H5/`, `gate.txt`, `MANIFEST.md`); gate `SUCCESS` (7220/58792).
- F1 cerrada; F2 (S1/S2) sigue planificada hasta un raw real con `--raw`.

## 2026-12-08 — F1b abierta (planificación, sin código)

- Feedback de presentación del dashboard F1: tema oscuro `#000000`, cabecera
  compacta, título `Debug Dashboard: <label> · <YYYY-MM-DD HH:MM:SS>`, leyendas y
  estadísticas fuera del axes a la derecha, y eliminación del eje secundario de
  distancia (`_secondary_distance_axis`).
- Contrato D13–D17 en `ROADMAP.md` §4/§5.7 y `DESIGN.md` §7; H7–H11 en
  `BENCH.md`; evidencia futura en `source_code/evidence/dashboard/F1b/`.
- Sin cambios de código: F1b queda planificada; F2 sigue diferida.

## 2026-12-08 — F1b implementación (pendiente review)

- Tema oscuro D13 en combinado y split (`DARK_*`, `facecolor`, `transparent=False`,
  PNG RGB sin alfa); paleta D17.
- Título/cabecera D14 (`Debug Dashboard: <label> · <ts>`, inventario ≤3 líneas,
  banda de 0.95 in, `hspace=0.32`) y leyendas/estadísticas fuera D15
  (`bbox_to_anchor=(1.01,1.0)`, `frameon=False`, `↓/↑/x̄` con unidades).
- Sin eje de distancia D16; `data-theme`, `data-legend`, `data-secondary-axis` y
  `data-title` en root y split; verify con `dashboard.theme/title/legend/
  secondary_axis` y mutaciones.
- F1b: self-test `153/153`, overlay `122/122`, host/e2e en
  `evidence/dashboard/F1b/regression/` PASS; gate `SUCCESS` (7220/58792).
- Evidencia `source_code/evidence/dashboard/F1b/` (`host.txt`, `regression/`,
  `gate.txt`, `MANIFEST.md`). Commit de fase: `1bad1ae`; review F1b pendiente.

## 2026-12-08 — F1b cerrada (review pass `998e98e`)

- Review F1b `pass` (`998e98e`, head `aea5e8f`): H7–H11 evidenciados, sin
  regresiones en parser, paneles, decimación, `.txt`/overlay, F1d ni firmware.
- Commits: `1bad1ae` (fase), `9f2f2ef` (registro), `aea5e8f` (gate con config de
  producción), `998e98e` (review pass).
- Low aceptado: la línea `Bloques:` del inventario no se trunca con >~30 bloques
  `other`; el fixture (5 bloques) y el raw real (2) caben. Edge fuera del volcado
  habitual; se anota para F2 si apareciera.
- Demo real regenerada en `/tmp/opencode/f1b-demo` desde el `-raw.txt` existente
  con el código F1b: 9 paneles, tema oscuro, leyendas fuera, sin `distancia (m)`,
  sin solape ni `nan`; queda fuera del repo. La captura sin trackear
  `evidence/overlays/exotic-20261208-141328*` es pre-F1b y no se commitea;
  regenerarla antes de F2.
- Gate con `LOG_DEBUG_ENABLED 0` de producción: `SUCCESS` (7220/58792).
- F1b cerrada; F2 sigue planificada.

## 2026-12-08 — F2 apertura (scripts de banco, sin robot)

- `tools/bench/S1.sh` (opr) y `S2.sh` (exotic) con lógica común en
  `tools/bench/_dashboard_bench.sh`: `--dry-run`, `--port`, `--output`,
  `--timeout`, `--idle-timeout` y `--allow-config`.
- Los scripts exigen `LOG_DEBUG_ENABLED 1` sin modificar `include/config.h`,
  capturan `--raw --png --split`, ejecutan `--verify-artifacts --dashboard
  --split-dir --png` y escriben `run.txt` + `MANIFEST.md`; si fallan, salen ≠0 y
  conservan la captura.
- `--dry-run` de S1/S2 verificado y `bash -n` de los tres scripts; no se abrió
  puerto ni se ejecutó robot.
- Eliminada la captura pre-F1b sin trackear `evidence/overlays/exotic-20261208-141328*`;
  la demo F1b válida queda en `/tmp/opencode/f1b-demo` (fuera del repo).
- `S1/S2` quedan `listo`; falta la captura real en pista y el gate con
  `LOG_DEBUG_ENABLED 0`. Commit: pendiente.

## 2026-12-08 — F2 parser tolerante y S2 revalidado

- `tools/debug_log.py` sanea caracteres de control/`U+FFFD`, recorta desde `t,` o
  marcadores conocidos y tolera prefijos basura en filas de datos; self-test
  `30/30` con cabecera y fila precedidas de bytes binarios.
- S2 revalidado **sin recapturar** desde `exotic-20261208-203700-raw.txt`:
  `control_debug` 5233 + `odometry_debug` 1976, 9 paneles (`battery`/`pwm`
  incluidos), `VERIFY: PASS (42 checks)`, 1 116 989 B, sin `nan` ni
  `distancia (m)`.
- Waiver: se acepta el `quality=fail` del overlay (odometría sin afinar y
  arranque/parada en START/END); el criterio S2 del dashboard pasa con 9 paneles.
- Evidencia S2: nuevos artefactos `...205105-*` y `run-revalidado.txt`; se
  conservan el `run.txt` original y los `...203700-*` (7 paneles) como históricos.
- Commits: `a40550b` (scripts F2) y `21b2447` (parser + revalidación). S1
  sigue pendiente; gate F2 con config 0: `SUCCESS` (7220/58792).

## 2026-12-08 — F2 cerrada (S2 pass, S1 waiver)

- **S2 pass:** raw `exotic-20261208-203700-raw.txt` revalidado con el parser
  corregido; 9 paneles (`battery`/`pwm` incluidos), 1976 filas, `VERIFY: PASS
  (42 checks)`, dashboard 1 116 989 B (<20 MiB), sin `nan` ni `distancia (m)`.
  Límite aceptado: el raw solo trae `control_debug`/`odometry_debug` (sin
  light/macroarray); los 5 bloques se validan por fixture (H1–H5).
- **Overlay S2:** `quality=fail` aceptado como waiver del usuario (odometría sin
  afinar y arranque/parada en START/END); el criterio S2 del dashboard pasa.
- **S1 waived:** el usuario acepta el waiver de S1 (opr) el 2026-12-08 sin
  captura OPR; no hay `MANIFEST.md` de S1 y el waiver queda documentado en
  `BENCH.md`/este HISTORY.
- Gate F2 con `LOG_DEBUG_ENABLED 0`: `SUCCESS` (7220/58792),
  `evidence/dashboard/F2/gate.txt`.
- Commits: `a40550b` (scripts F2), `21b2447` (parser + revalidación S2),
  `bb7860f` (registro). Feature cerrada; pendiente review final y merge.

<!-- Añade una sección por subfase cerrada:
## YYYY-MM-DD — F1
- Objetivo y resultado.
- Build/commit, gate/verify y banco.
- Review y findings abiertos/waivers.
-->
