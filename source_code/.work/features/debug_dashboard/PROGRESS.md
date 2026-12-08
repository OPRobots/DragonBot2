---
feature: debug_dashboard
phase: F2
phase_name: "Captura real en pista (opr y exotic)"
branch: feat/debug-dashboard
base_branch: main
base: 83dfa1f
status: feature cerrada (F1/F1b pass; F2 S2 pass, S1 waiver); pendiente merge
updated: 2026-12-08
---

# PROGRESS — Dashboard de debug del volcado completo

## Ficha

- **Qué:** F2 captura un raw real con `--raw` en `opr` y `exotic`, y valida el
  dashboard F1b completo (9 paneles, `--split`, `--png`, ≤20 MiB) con evidencia
  en `source_code/evidence/dashboard/F2/`.
- **Hecho cuando:** S1/S2 `PASS`; `--verify-artifacts --dashboard --split-dir
  --png` OK; `MANIFEST.md` por pista; gate con `LOG_DEBUG_ENABLED 0`.
- **No incluye:** firmware, EKF, paneles nuevos, multi-vuelta, comparación de
  rendimiento ni reescritura de F1/F1b.

## Hecho

- [x] F1 y F1b cerradas (`pass` `6ab0176`/`998e98e`); evidencia en `evidence/dashboard/F1{,b}/`.
- [x] `tools/bench/S1.sh` (opr) y `S2.sh` (exotic): `--dry-run`, `--port`,
  `--output`, `--timeout`, `--idle-timeout`, `--allow-config`; comprueban
  `LOG_DEBUG_ENABLED 1` sin tocar firmware y no abren puerto en dry-run.
- [x] Captura `--raw --png --split`, verify completo (9 paneles con pwm,
  wheel-speed y slip-gyro), tamaño ≤20 MiB, `run.txt` + `MANIFEST.md`; si falla,
  sale ≠0 y conserva la captura.
- [x] `--dry-run` de S1/S2 y `bash -n`; captura pre-F1b eliminada; demo F1b en
  `/tmp/opencode/f1b-demo`.
- [x] Parser tolera prefijos binarios (`debug_log` 30/30); S2 revalidado sin
  recapturar: 9 paneles, `VERIFY: PASS (42 checks)`, 1.12 MB.
- [x] F2 S2 `pass`: dashboard 9 paneles; overlay `quality=fail` aceptado como
  waiver (odometría sin afinar y arranque/parada en START/END).
- [x] F2 S1 `waived` por el usuario (2026-12-08) sin captura OPR; motivo en `HISTORY.md`.

## Evidencia

- F1/F1b: `source_code/evidence/dashboard/F1/` y `F1b/`.
- F2: S2 en `source_code/evidence/dashboard/F2/S2/`; S1 waived sin captura
  (documentado en `HISTORY.md`).

## Siguiente

1. Merge/squash a `main` (confirmado por el usuario).
2. Review final: `reviews/2026-12-08-final.md` (`pass-with-findings`; findings cerrados).

## Bloqueos

- Ninguno. S1 waiver aceptado; el merge queda pendiente de confirmación.

## Enlaces

- Contrato: `ROADMAP.md` §6 (F2); detalle: `DESIGN.md`.
- Banco vigente: `BENCH.md` (H1–H11, S1/S2).
- Historia cerrada: `HISTORY.md`.
