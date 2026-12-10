# HISTORY — Presión de succión (BMP280)

Resumen append-only de las subfases cerradas. No repite el contrato ni el banco
vigente: enlaza reviews, commits y evidencia. El detalle completo sigue en el
historial git.

## 2026-12-10 — Apertura

- Creado `ROADMAP.md`, `PROGRESS.md`, `BENCH.md` y `HISTORY.md` en
  `feat/suction_pressure`, base `main@6cbd4b2617d9a304f18e9932956c0b75e204310d`.
- Banco vigente: `BENCH.md`; estado: `PROGRESS.md`.

## 2026-12-10 — F1 (driver BMP280 raw y demo)

- Objetivo: init/cal/CFG del BMP280, lectura raw a 20 Hz en el slot batería,
  demo 9 (2 s `fan=0`, 8 s `fan=20`) y `BMP OFF`, sin compensación ni baseline.
- Firmware `8986fca`; P1 `5396081`; remediación `8bc84a1`; runbook `0192389`;
  re-review `7d6c6a5`. Gate `SUCCESS`, self-test `PASS (33/33)`.
- P1 PASS: `|Δadc_p|` 3416,7 counts (σ OFF 3,56; 5 s offline +3406,1), SPI
  14,8 µs, update 15,2 µs; compensación offline confirma +728 Pa de succión.
- Review `reviews/2026-12-10-F1.md`: `verdict: pass` (2 rondas). Residual
  declarado: ejercicio físico del encoder (10 mm); emulado en F1.
- Evidencia: `evidence/pressure/F1/` (gate, host, P1, P1-runbook).

## 2026-12-10 — F2 (compensación, cero de demo y unidades)

- Objetivo: compensación integer, `P_demo0` de 2 s, ΔP/hPa/mmH2O y gramos;
  modo 10 de re-cero manual.
- P2 PASS: A/B ΔP_on 716,19/709,30 Pa; off 0,94/1,54 Pa (σ 0,83/0,82);
  g con A_eff 272,62/270,00; deriva informativa −0,88/−1,18 Pa/s.
- Review `reviews/2026-12-10-F2.md`: `verdict: pass`. Firmware `188df20`.

## 2026-12-10 — F3 (barrido 0–20 %, curvas y P3)

- Objetivo: modo 11 con 0/5/10/15/20 %, 10 s/nivel, `P_demo0`, `BMP STEP`,
  PNG/CSV y P3 autónomo.
- P3 PASS: ΔP 1,09/132,76/388,96/640,37/916,84 Pa; σ(0,2 s)=0,84 Pa (8 s 1,30
  informativa); n=156; monotonía/20≥5/unidades/timing OK; g(20)=349,00 con A_eff.
- Review `reviews/2026-12-10-F3.md`: `verdict: pass-with-findings`; P3
  `833c14d`, P3-scale `61dd168`.

## 2026-12-10 — P3-scale (báscula/pull) y D15

- Pull 349 g reales vs 357,605254 g nominales del barómetro; ratio 0,975936
  (2,4 %); `A_eff=37,3296 cm²`; `A_nom=38,25` referencia geométrica.
- D15 `eb11210`: firmware usa A_eff en gramos; 20 %≈349 g (no 357,6), ΔP/hPa/
  mmH2O sin cambios. Fix del assert de gramos `89fc06e`.

## 2026-12-10 — Cierre

- Review final `reviews/2026-12-10-final.md`: `pass-with-findings`; findings
  D15 cerrados en `89fc06e`; sin findings abiertos.
- Feature cerrada; P1/P2/P3/P3-scale PASS. Sin merge, push ni borrado de rama;
  squash/merge pendiente de decisión del usuario.

<!-- Añade una sección por subfase cerrada:
## YYYY-MM-DD — F1
- Objetivo y resultado.
- Build/commit, gate/verify y banco.
- Review y findings abiertos/waivers.
-->
