---
feature: odometry-reliability
phase: F2-G
phase_name: f2g-d21-start-offset
branch: feat/odometry-reliability
base_branch: main
base: 26edea9
status: "Consolidación final 2026-12-20: baseline resblend_all + slip_fast + LPF1 LIGHT + D21 START -47 mm; D21-HOST/D21-GATE PASS tras limpieza; review D21 pass (3 low cerrados); pendiente captura nueva en pista; validation_pass=false/closure_pass=false, D11/O3/F3/F2-B/F2-C/F2-E/F2-E2/D26-29 sin PASS"
commit: consolidación docs pre-squash (sin SHA)
updated: 2026-12-20
---
# PROGRESS — Fiabilidad de odometría/EKF en pista exotic

## Estado actual
- Rama `feat/odometry-reliability` (base `main@26edea9`) consolidada para squash final; sin SHAs intermedios en docs.
- Baseline productivo final: `resblend_all` (rampa 0.30/1.30 sobre residual EMA τ=10 ms), `slip_fast`, LPF1 LIGHT, consumidores F2-A con bias, defaults 69.490/125.640, EEPROM 125.64 intacta, `LOG_DEBUG_ENABLED=0`.
- D21: `odometry_set_pose(-47,0,0)` tras `odometry_reset()` en `robotracer_start_map()`; `# map,begin` con `frame=start_mark/start_x_mm=-47.00`; tools auto-detectan offset 0 en capturas nuevas, 47 legacy y override explícito; sin doble offset.
- Mejor baseline medido P (`resblend_all` @120,75 análisis debug temporal, no EEPROM): heading medio −29,27°, rango 10,15°, END medio 197,47 mm, ratio 0,9922, marcas 23/24, consistencia RMS/p95/max 42,47/89,50/151,70 mm; D11 0/3 FAIL honesto. 120,75 no persistido; 116,88 diagnóstico, no física.

## Hecho
- F0–F2-G ejecutadas: F0/F1/F2-A host y baseline; F2-B con LPF1 LIGHT/slip_fast/resblend_all y D17–D23 diagnósticos; F2-C/D25 O11/O12 FAIL; D26 `inconclusive`/L1 `a_aliasing`; D27/D28/D29 FAIL pre-registrados y revertidos/no integrados; D21 implementada y revisada.
- Limpieza final: firmware solo producción+D8/D21+`EKF_INPUT_DEBUG`/`sram_flush_pending` (eliminados D26–D29/gyro_bench/gyro_acq/snapshots/override); tools vigentes reconstruct/plot/overlay/fidelity/consistency/compare/debug parser/replay/host tests/`A1`/`B1–B3`/`_odometry_bench.sh`/`verify_odometry_reliability.sh`; eliminados tools experimentales/forenses/wrappers y evidencia histórica.
- Gate final tras limpieza: `SUCCESS` sin warnings, `LOG_DEBUG_ENABLED=0`, ELF MD5 `cfcfb79359ef23fb70dafbfbad784e32`, BIN `31222d4ec8bbb8bb61c6e9f2203992b8`, RAM 95676/131072 B, Flash 70996/786432 B.
- D21-HOST `VERIFY: PASS (host)` (config 69.490/125.640, `odometry_pose_test`, self-tests tools); D21-GATE `SUCCESS`; review D21 `pass` con 3 findings `low` cerrados.
- Remediación review final 2026-12-20 (`pass-with-findings`): defaults de `verify_odometry_reliability.sh`/`bench/{A1,B1,B2,B3}.sh` a `/tmp/opencode/odometry-reliability-*`; docstring `reconstruct_track_line.py` sin evidencia eliminada; flags `--start-anchor-offset-mm`/`--no-start-anchor-offset` en `track_consistency.py` (self-test 18/18). Verify host default y con argumento PASS; bench dry-run OK; firmware/evidencia sin cambios (`LOG_DEBUG_ENABLED=0`).

## Pendiente / siguiente
- Validación D21 en pista con captura nueva (no autorizada/ejecutada aquí; sin robot); comprobar `frame=start_mark`/offset 0 sin doble corrección.
- Decisión del usuario sobre persistir 120,75 (hoy solo análisis; EEPROM 125.64 intacta) y sobre umbrales D7/D11 en tensión tras medir; no relajar en silencio.
- Evidencia final creada en `../../../evidence/odometry-reliability/FINAL.md` y `../../../evidence/odometry-reliability/D21/` (`MANIFEST.md`, `ANALYSIS.md`, `host.txt`, `gate.txt`, `md5.txt`); incluida en el commit de consolidación; reviewer: review final en `reviews/`.
- F3 sin iniciar: `validation_pass=false`/`closure_pass=false`; D11/O3/F3/F2-B/F2-C/F2-E/F2-E2/D26–D29 siguen FAIL o sin PASS.

## Bloqueos / avisos
- Sin robot/pista/EEPROM/merge/push; sin waiver; sin `MANIFEST.md` el resultado es `pending`/`blocked`, nunca `pass`.
- No inventar PASS ni reabrir descartes sin decisión explícita del usuario.

## Enlaces
- `ROADMAP.md` · `BENCH.md` · `HISTORY.md` · [reviews/INDEX.md](reviews/INDEX.md) · [FINAL](../../../evidence/odometry-reliability/FINAL.md) · [D21](../../../evidence/odometry-reliability/D21/MANIFEST.md).
