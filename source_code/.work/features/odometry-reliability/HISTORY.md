# HISTORY — Fiabilidad de odometría/EKF en pista exotic (consolidado)

> Rama `feat/odometry-reliability` (base `main@26edea9`). Historia cerrada y condensada el 2026-12-20 para el squash final; sin SHAs intermedios.
> Reviews históricas detalladas retiradas; veredicto aquí y review final pendiente del reviewer en `reviews/`.
> `validation_pass=false` y `closure_pass=false` en todo el histórico: ningún hito declara PASS F3/D11.

## F0 — Preparación y medición (2026-12-17)
- Tools host de fidelidad/consistencia/RTMAP/replay del EKF real con stubs, defaults D5 (`69.490`/`125.640`, `LOG_DEBUG_ENABLED=0`), marcadores `# dump,begin`/`# map,begin`/`# dump,end` y bench común. H1–H5 y G0 PASS; review inicial `fail` y re-review `pass` con findings cerrados; EKF/mapa/calibración intactos.

## F1 — Baseline 3 vueltas exotic (2026-12-17)
- B1–B3/A1 capturaron y analizaron 3 vueltas START→END (`exotic`, 2000 mm/s, fan 20 %, una LiPo/vuelta); ratios 0,9651/0,9822/0,9814, heading −12,69/−22,68/−16,15°, END 1783/160/310 mm, marcas 10/19/18; G1 PASS. Review `pass-with-findings` (B1 con replay divergente; `flush_ok`/bloques sin validar); 3 findings derivados a F2-A (D12) como tooling host.

## F2-A — Fidelidad de rate/rumbo e integración
- Replay con substeps ~1 ms y puerta O0 PASS; O1/D11 FAIL honesto; LPF1 LIGHT/STRONG aislados en plato FAIL y revertidos; consumidores de giro con bias corregidos (`src/control.c:116`, `src/sensors.c:493`). D11 sigue FAIL.

## F2-B — LPF1 LIGHT base, `slip_fast` y experimentos D17–D25
- LPF1 LIGHT (~140 Hz) como capa base (D13) y `slip_fast` con histéresis (D14); O3 original y remediación FAIL sin tunear; O4 sensibilidad 125,64/120,75 PASS; O5/G2-B PASS técnico.
- D17 E1–E3 (LIGHT+`slip_fast`) diagnóstico, peor estado (~−59,7°/554 mm media) con repetibilidad alta; D18 L1–L3 LIGHT-only no corrige sesgo y pierde repetibilidad; D19 S1–S3 override debug 120,75 sin EEPROM: −38,99°/317 mm medios, mejora real; D11 FAIL en 3/3, `validation_pass=false`.
- D20 marco START 47 mm por defecto en pose+línea; F2-B2/O6 FAIL estricto y revertido; O8 `resblend_all` (rampa 0,30/1,30 sobre residual EMA τ=10 ms) PASS técnico solo @120,75; G2-B2b PASS.
- D22 P1–P3 con `resblend_all` @120,75 (override debug temporal, sin EEPROM): mejor baseline medido; heading medio −29,27° (rango 10,15°), END medio 197,47 mm, ratio 0,9922, marcas 23/24, consistencia RMS/p95/max 42,47/89,50/151,70 mm; D11 0/3 FAIL honesto. D23 Q1–Q3 @116,88: sesgo medio −13,64° pero END +84 mm, peor marcas/RTMAP/consistencia; no confirmado ni persistido; 116,88 diagnóstico, no física (120,75 física vs EEPROM 125,64).
- D24/F2-B3: `resblend_inst` FAIL pre-registrado y revertido a `resblend_all`; O10/G2-B3 PASS. D25/F2-C: arco/punto medio FAIL y `line_offset` detector FAIL `no_usable_signal`; O13/G2-C PASS técnico; sin candidato/fusión.
- Review consolidada F2-B `pass`: O3/D11 siguen FAIL; no autoriza EEPROM, merge ni cierre.

## F2-D/D26 — Diagnóstico de adquisición FIFO/ODR (2026-12-19)
- Solo instrumentación debug de alta tasa FIFO/ODR3332 + accelerometer, sin tocar producción. P0/P20/L1 válidas 3/3; L1 `a_aliasing` (28 bursts), P20 sin bursts; agregado pre-registrado `inconclusive`; sin candidato ni PASS D26/F2-C/F3. Producción `LOG_DEBUG_ENABLED=0` intacta.

## F2-E/D27 y F2-E2/D28 — Adquisición anti-alias (2026-12-19)
- D27 ODR3332+FIFO+box 1 kHz: host/gate/debug tech PASS, cribado offline FAIL pre-registrado (`candidate_burst_energy_ratio=0,9154`, `candidate_vs_aa1k=3,6051`), revertido; bloque B no ejecutado.
- D28 anti-alias real IIR Butterworth 400 Hz sobre FIFO: test host PASS, cribado offline FAIL pre-registrado (`0,9821`; 1 burst nuevo), revertido y cerrado sin pista; bloque B no ejecutado. Sin PASS D27/D28/F2-E/F2-E2/F3/D11.

## F2-F/D29 — Suavizado offline single-lap (2026-12-19)
- Pre-registro congelado antes de resultados; optimizador offline con `line_offset` + anclas/eventos, SVG solo evaluación, una vuelta por captura.
- Host/gate PASS; cribado offline FAIL pre-registrado: empeora heading (p. ej. 29,27→110,44°), escala (0,9432→1,1386) y marcas (23→19) pese a bajar algo p95 de línea; no se integra ni se tunearon parámetros.

## F2-G/D21 — START físico −47 mm (2026-12-20)
- `odometry_set_pose(x,y,theta)` fija solo pose sin tocar bias/covarianza/filtros; `robotracer_start_map()` hace `odometry_reset()` + `odometry_set_pose(-47,0,0)` antes de `rt_map_begin()`/1.ª muestra RTMAP; `# map,begin` añade `frame=start_mark,start_x_mm=-47.00,start_y_mm=0.00,start_theta_deg=0.00`; `rt_map_*` sin cambios.
- Tools resuelven offset 0 con `frame=start_mark`/`start_x≈-47`, 47 legacy en capturas antiguas y override explícito, sin doble offset; propagación a métricas/JSON/overlays/consistencia/`_odometry_bench.sh`.
- Tests host deterministas `odometry_pose_test` (pose/RTMAP/source checks) y self-tests tools; D21-HOST `VERIFY: PASS (host)`; D21-GATE `SUCCESS`; review `pass` con 3 findings `low` cerrados. `validation_pass=false`; sin robot/pista/EEPROM; captura nueva en pista pendiente.

## Limpieza y cierre documental (2026-12-20)
- Rama consolidada para squash (~155 commits históricos): firmware conserva producción + D8/D21 + `EKF_INPUT_DEBUG`/`sram_flush_pending`; eliminados instrumentación D26–D29, `gyro_bench`, `gyro_acq`, snapshots y override de separación. Tools vigentes: reconstruct/plot/overlay/fidelity/consistency/compare/debug parser/replay/host tests/`A1`/`B1–B3`/`_odometry_bench.sh`/`verify_odometry_reliability.sh`; eliminados tools experimentales/forenses, wrappers de campañas descartadas y evidencia histórica.
- Gate final tras limpieza: `SUCCESS` sin warnings, `LOG_DEBUG_ENABLED=0`, ELF MD5 `cfcfb79359ef23fb70dafbfbad784e32`, BIN `31222d4ec8bbb8bb61c6e9f2203992b8`, RAM 95676/131072 B, Flash 70996/786432 B. Evidencia final en `evidence/odometry-reliability/FINAL.md` y `D21/{MANIFEST.md,ANALYSIS.md,host.txt,gate.txt,md5.txt}`; review final pendiente del reviewer.
- Descartados con evidencia y sin reabrir sin decisión: LPF1 STRONG, LIGHT aislado, 116,88 como calibración, rampas/fusiones, arco/punto medio, `line_offset` detector, FIFO/ODR3332/box/anti-alias IIR400 (D27/D28), suavizado offline (D29), forenses mecánica/ticks/vídeo/IMU externa.
- Estado honesto final: `validation_pass=false`, `closure_pass=false`; D11 (±10°, dθ ±5°, END≤250 mm, ratio ±3 %) y O3/F3/F2-B/F2-C/F2-E/F2-E2/D26–D29 siguen FAIL o sin PASS; sin robot/EEPROM/merge/push.

## Evidencia y enlaces vigentes
- Evidencia final: [FINAL](../../../evidence/odometry-reliability/FINAL.md) · [D21/MANIFEST](../../../evidence/odometry-reliability/D21/MANIFEST.md).
- Estado y contratos: `ROADMAP.md`, `PROGRESS.md`, `BENCH.md`, `reviews/INDEX.md`.
