# FINAL — Fiabilidad de odometría/EKF en pista exotic

> Rama `feat/odometry-reliability` · Base `main@26edea9` · Árbol consolidado pre-squash · 2026-12-20.
> Evidencia vigente de la consolidación final. El histórico detallado (F0/F1/F2,
> capturas y reviews intermedias) se retiró en la limpieza; el veredicto
> condensado vive en `.work/features/odometry-reliability/HISTORY.md`.
> `validation_pass=false` · `closure_pass=false`: ningún hito declara PASS F3/D11.

## 1. Resultado en una frase

La rama entrega un baseline productivo medido y honesto —`resblend_all` +
`slip_fast` + LPF1 LIGHT + consumidores de giro con bias + D21 START −47 mm—,
con gate final `SUCCESS` y verificación host `VERIFY: PASS (host)`, pero **sin
PASS de validación en pista**: D11/O3/F3 y los cribados D24–D29 quedan FAIL o
sin PASS, la EEPROM sigue en 125,64 mm y D21 no tiene captura nueva en pista.

## 2. Baseline productivo final

- Firmware de producción: EKF 6 estados `[x,y,θ,v,ω,b_g]`, Q/R globales
  intactos, LPF1 hardware LIGHT (~140 Hz), detector `slip_fast` con histéresis,
  fusión suave `resblend_all` (rampa 0.30/1.30 sobre residual EMA τ=10 ms) y
  consumidores de giro con bias corregidos (`src/control.c`, `src/sensors.c`).
- Defaults `MICROMETERS_PER_TICK 69.490` y `WHEELS_SEPARATION 125.640`;
  EEPROM 125,64 mm intacta y no tocada; `LOG_DEBUG_ENABLED=0`.
- D21 implementada: `odometry_set_pose(-47,0,0)` tras `odometry_reset()` en
  `robotracer_start_map()`, primera muestra RTMAP en x=−47 mm y `# map,begin`
  con `frame=start_mark,start_x_mm=-47.00`; tools auto-detectan offset 0 en
  capturas nuevas, 47 legacy y override explícito sin doble offset.
- Limpieza de cierre: retirados instrumentación D26–D29, `gyro_bench`,
  `gyro_acq`, snapshots y override de separación; tools vigentes
  reconstruct/plot/overlay/fidelity/consistency/compare/debug parser/replay,
  tests host y bench `A1`/`B1–B3`/`_odometry_bench.sh`.

## 3. Baseline histórico F1 (B1–B3, 3 vueltas START→END)

| Vuelta | Ratio | Heading total | END (mm) | Marcas |
|---|---|---|---|---|
| B1 | 0,9651 | −12,69° | 1783 | 10/24 |
| B2 | 0,9822 | −22,68° | 160 | 19/24 |
| B3 | 0,9814 | −16,15° | 310 | 18/24 |

Criterio D11 (±10° heading, dθ ±5°, END≤250 mm, ratio ±3 %): **FAIL en 3/3**.
A1 y G1 PASS de captura/análisis; el replay F1 divergía y se corrigió en F2-A
(substeps ~1 ms, puerta O0 PASS).

## 4. Experimentos de firmware y override (solo análisis, sin EEPROM)

| ID | Configuración | Resultado medido | Veredicto |
|---|---|---|---|
| F2-A/O3 | LPF1 LIGHT/STRONG aislados en plato | FAIL y revertidos; consumidores con bias corregidos | FAIL aislado |
| D17 (E1–E3) | LIGHT + `slip_fast` | Peor estado: media ~−59,7° / 554 mm, repetibilidad alta | diagnóstico |
| D18 (L1–L3) | LIGHT-only | No corrige sesgo y pierde repetibilidad | diagnóstico |
| D19 (S1–S3) | Override debug 120,75 mm (sin EEPROM) | −38,99° / 317 mm medios; mejora real | diagnóstico, D11 FAIL 3/3 |
| D22 (P1–P3) | `resblend_all` @120,75 (override debug temporal) | Heading medio −29,27° (rango 10,15°), END medio 197,47 mm, ratio 0,9922, marcas 23/24, consistencia RMS/p95/max 42,47/89,50/151,70 mm | **mejor baseline medido**; D11 FAIL 0/3 |
| D23 (Q1–Q3) | `resblend_all` @116,88 (override debug temporal) | Sesgo medio −13,64° pero END +84 mm, peor marcas/RTMAP/consistencia | no confirmado ni persistido |

Claves honestas: 120,75 mm es la separación física usada como override de
análisis en build debug (no está en EEPROM); 125,64 mm es la configurada en
EEPROM y permanece; 116,88 mm es un valor efectivo/diagnóstico, no física ni
criterio. Ningún resultado de D22/D23 se persiste en firmware ni EEPROM.

## 5. Descartes con veredicto FAIL (evidencia registrada, no reabrir sin decisión)

- **D20/F2-B2**: marco START 47 mm por defecto y O6 FAIL estricto revertido;
  `resblend_all` (rampa 0.30/1.30) se mantiene como base final. D20 se conserva
  como base de offset legacy/D21.
- **D24/F2-B3**: `resblend_inst` FAIL pre-registrado y revertido a
  `resblend_all`; sin iterar ni tunear.
- **D25/F2-C**: arco/punto medio FAIL y `line_offset` detector FAIL
  (`no_usable_signal`); host/gate PASS técnico, sin candidato ni fusión.
- **D26/F2-D**: instrumentación debug FIFO/ODR3332 + accelerometer; P0/P20/L1
  válidas 3/3, L1 `a_aliasing` (28 bursts), P20 sin bursts; agregado
  pre-registrado `inconclusive`; sin PASS.
- **D27/F2-E**: adquisición ODR3332+FIFO+box 1 kHz; cribado offline FAIL
  pre-registrado (`candidate_burst_energy_ratio=0,9154`,
  `candidate_vs_aa1k=3,6051`), revertido; bloque B no ejecutado.
- **D28/F2-E2**: anti-alias real IIR Butterworth 400 Hz sobre FIFO; test host
  PASS, cribado offline FAIL pre-registrado (`0,9821`, 1 burst nuevo),
  revertido y cerrado sin pista.
- **D29/F2-F**: suavizado/optimización offline single-lap con `line_offset` +
  anclas; FAIL pre-registrado (empeora heading 29,27→110,44°, escala
  0,9432→1,1386, marcas 23→19 pese a bajar algo p95 de línea); no integrado,
  sin tunear parámetros.

## 6. D21 — START físico −47 mm (implementada, host/gate PASS)

- Contrato: `odometry_set_pose` fija solo pose (sin tocar bias, covarianza,
  filtros ni dt); `robotracer_start_map()` hace `odometry_reset()` +
  `odometry_set_pose(-47,0,0)` antes de `rt_map_begin()`/primera muestra;
  `# map,begin` añade `frame=start_mark,start_x_mm=-47.00,start_y_mm=0.00,
  start_theta_deg=0.00`; `rt_map_*` sin cambios.
- Tools: auto-detección 0 (`frame=start_mark`/`start_x≈-47`), 47 legacy y
  override explícito; sin doble offset (ver `D21/ANALYSIS.md`).
- Verificación: `D21/host.txt` (`VERIFY: PASS (host)`) y `D21/gate.txt`
  (`SUCCESS`, `LOG_DEBUG_ENABLED=0`) con SHA-256 en `D21/MANIFEST.md`.
- Review D21 `pass` con 3 findings `low` cerrados. **Pendiente**: captura nueva
  en pista que confirme `frame=start_mark` y offset 0; no hay PASS D21 en pista.

## 7. Gate y verificación host finales

- Gate (`./tools/gate.sh`): `SUCCESS`, sin warnings, `LOG_DEBUG_ENABLED=0`,
  ELF MD5 `cfcfb79359ef23fb70dafbfbad784e32`, BIN MD5
  `31222d4ec8bbb8bb61c6e9f2203992b8`, RAM 95676/131072 B, Flash 70996/786432 B.
- Host (`tools/verify_odometry_reliability.sh host evidence/odometry-reliability/D21`):
  `VERIFY: PASS (host)`; `odometry_pose_test` 12/12 + 5/5 + source checks,
  `reconstruct_track_line` 66/66, `track_fidelity` 19/19,
  `compare_rtmap_svg` 13/13, `plot_odometry_track` 86/86,
  `robotracer_overlay` 159/159 (self-test) / 25–50 checks por caso.
- Salidas literales: `D21/host.txt`, `D21/gate.txt`, `D21/md5.txt`.

## 8. Limitaciones y estado honesto

- **Sin PASS de validación ni cierre**: D11 (±10°, dθ ±5°, END≤250 mm, ratio
  ±3 %) es FAIL en F1 y D22/Q; O3, F2-B, F2-C, F2-E, F2-E2 y F3 están FAIL o
  sin PASS. `validation_pass=false`, `closure_pass=false`.
- **Sin captura D21 en pista**: el offset físico −47 mm solo está verificado
  en host/gate; falta una vuelta nueva con `frame=start_mark` y offset 0.
- **Una sola vuelta por captura**: las campañas D17–D23 son n=3 por
  configuración; no hay validación multivuelta ni loop closure multietapa.
- **Separación**: EEPROM/config 125,64 mm intacta; 120,75 mm solo override de
  análisis; 116,88 mm solo diagnóstico. Cualquier cambio exige decisión
  explícita del usuario.
- **Sin robot/EEPROM/merge/push** en esta consolidación. La review final de la
  feature queda pendiente del reviewer (`reviews/INDEX.md`).
