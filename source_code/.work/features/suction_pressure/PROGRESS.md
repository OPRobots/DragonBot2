---
feature: suction_pressure
phase: F3
phase_name: sweep-curves
branch: feat/suction_pressure
base_branch: main
base: 6cbd4b2617d9a304f18e9932956c0b75e204310d
status: closed
updated: 2026-12-10
commit: 89fc06e
---

# PROGRESS — Presión de succión (BMP280)

## Ficha

- **Qué:** diagnóstico relativo de succión con BMP280 (ΔP, hPa, mmH2O y gramos
  con A_eff), demo 9, cero 10 y barrido 11; sin control.
- **Hecho cuando:** F1/F2/F3 cerradas, P3-scale PASS y review final sin
  findings D15 abiertos.
- **No incluye:** SRAM, EEPROM, control, >20 % o F4.

## Hecho

- [x] **F1**: driver, normal mode, raw 20 Hz, demo 9 y `BMP OFF`; P1 3416,7
  counts; review `pass` (`reviews/2026-12-10-F1.md`).
- [x] **F2**: compensación integer, cero de demo, ΔP/unidades; P2 A/B 716,19/
  709,30 Pa, off 0,94/1,54 Pa, g A_eff 272,62/270,00; review `pass`
  (`reviews/2026-12-10-F2.md`).
- [x] **F3**: barrido 0/5/10/15/20 % (modo 11), curvas PNG/CSV y P3 autónomo;
  niveles 1,09/132,76/388,96/640,37/916,84 Pa; σ(0,2 s)=0,84; g(20)=349,00;
  review `pass-with-findings` (`reviews/2026-12-10-F3.md`).
- [x] **P3-scale**: pull 349 g reales vs 357,605254 g nominales (ratio 0,975936,
  2,4 %); `A_eff=37,3296 cm²`. D15 `eb11210` (firmware A_eff); fix `89fc06e`.
- [x] **Review final**: `pass-with-findings`; findings D15 cerrados en `89fc06e`
  (`reviews/2026-12-10-final.md`). Gate `SUCCESS`; self-tests 111/111, 9/9 y
  15/15; 91 compilaciones.
- [x] **Cierre docs**: `docs(suction_pressure): cierre de feature`; head de
  rama registrado en el handoff. Sin merge/push ni borrado de rama.

## Evidencia

- F1: [MANIFEST](../../../evidence/pressure/F1/MANIFEST.md), P1.
- F2: [MANIFEST](../../../evidence/pressure/F2/MANIFEST.md), P2.
- F3: [MANIFEST](../../../evidence/pressure/F3/MANIFEST.md), P3, `scale.txt`.

## Siguiente

Ninguno en la feature. Queda el squash/merge a `main` cuando el usuario lo pida.

## Bloqueos

Ninguno. F4 no abierta.

## Enlaces

- Contrato: `ROADMAP.md`; banco: `BENCH.md`; historia: `HISTORY.md`.
- Reviews: F1/F2/F3 y final en `reviews/`.
- Commits: base `6cbd4b2`; F1 `8986fca`; F2 `188df20`; F3 `3789280`;
  P3 `833c14d`; P3-scale `61dd168`; D15 `eb11210`; fix `89fc06e`.
