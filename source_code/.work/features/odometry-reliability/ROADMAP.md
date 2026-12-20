---
id: odometry-reliability
title: Fiabilidad de odometría/EKF en pista exotic
type: feature
status: active
created: 2026-12-17
updated: 2026-12-20
owners: [robotaleh]
related: [odometry, track_overlays, robotracer_map, rtmap_dashboard]
adr: [ADR-0001, ADR-0002, ADR-0004]
summary: Reduce el error de línea reconstruida, pose y RTMAP frente al SVG de la pista exotic con herramientas host, instrumentación de captura y mejoras de odometría/EKF elegidas a partir de un baseline de 3 vueltas; estado final con LPF1 LIGHT + slip_fast + resblend_all y D21 START −47 mm, pendiente de validación en pista.
---

# ROADMAP — Fiabilidad de odometría/EKF en pista exotic

## 1. Objetivo y alcance real final

Al cerrar F3, tres vueltas nuevas START→END en `exotic` (2000 mm/s, fan 20 %,
`LOG_DEBUG_ENABLED=1` local revertido a `0` antes del gate, una vuelta por
carga de LiPo, misma marca física de START, firmware congelado con D21) deben
validar la mejora frente al baseline histórico B1–B3 (F1) con línea
reconstruida, pose (lever
del array de 111,6 mm contabilizado) y RTMAP medidos frente al SVG. Los
umbrales de referencia siguen siendo D7/D11 —escala primaria
`abs(1-line_independent_length_mm/lap_mm) <= 0.03`, cierre primario
`error_end_line_mm <= 250 mm`, rumbo `abs(total_heading_error_deg) <= 10°`
frente a `+720°`, `abs(d_theta_deg) <= 5°` diagnóstico, 24/24 marcas y 24/24
sectores RTMAP a 150 mm, y consistencia F3 RMS<=50 / p95<=80 / max<=150 mm—;
cualquier umbral de cierre en tensión queda **a confirmar con el usuario tras
medir** (D14), sin relajar D7/D11 en silencio ni declarar PASS inventado.

**Estado real de la rama (2026-12-20):** baseline productivo final =
`resblend_all` (rampa 0.30/1.30 sobre `slip_fast_residual` EMA τ=10 ms) +
`slip_fast` + LPF1 LIGHT + consumidores F2-A con bias + D21 START −47 mm;
defaults 69.490/125.640 y EEPROM 125.64 intacta; `LOG_DEBUG_ENABLED=0`;
gate final tras limpieza `SUCCESS` sin warnings, ELF MD5
`cfcfb79359ef23fb70dafbfbad784e32`, BIN
`31222d4ec8bbb8bb61c6e9f2203992b8`, RAM 95676/131072 B, Flash 70996/786432 B.
D21 quedó implementada y verificada host/gate con review `pass` (3 findings
`low` cerrados), pero **sin validación en pista con captura nueva**. Se
mantiene `validation_pass=false` y `closure_pass=false`: D11 y
O3/F3/F2-B/F2-C/F2-E/F2-E2/D26–D29 siguen FAIL o sin PASS; no hay robot,
EEPROM, merge ni push.

## 2. No-objetivos

- No se hace merge, rebase ni cherry-pick de ramas antiguas: solo referencia
  conceptual; el firmware vive en `main`.
- No se cambia `src/robotracer_map.c`, el mapeo de sectores/cruces ni el
  formato RTMAP; la mejora RTMAP es indirecta por la odometría.
- No se cambia la geometría del array (111,6 mm, 24 sensores, radio 60 mm),
  las pistas SVG, las marcas ni la convención de signos del ADR-0001.
- No se toca PID, estrategia de velocidad ni control; campaña a 2000 mm/s y
  fan 20 % (`SPEED_EXPLORE`).
- No se añaden dependencias Python; el replay host usa `cc` y stubs locales.
- No se crean ADRs nuevos: decisiones locales y reversibles; aplican ADR-0001,
  ADR-0002 y ADR-0004.
- No se reactiva LPF1 STRONG ni se repite LIGHT aislado en plato salvo petición
  explícita (D13); LIGHT es capa base y se valida junto al resto en F3.
- No se cambia EEPROM, calibración ni geometría: 125,64 mm configurados frente
  a ~120,75 mm físicos y ~116,88 mm efectivo/diagnóstico (D15). 120,75 no se
  persiste; 116,88 no es física ni criterio. Cualquier cambio EEPROM requiere
  decisión explícita del usuario.
- Vídeo ≥240 fps, PWM y corriente son opcionales/diagnóstico, no bloqueantes
  de F3 (D16).
- No se reabren sin decisión explícita los candidatos descartados con
  evidencia: LPF1 STRONG, LIGHT aislado, 116,88, rampas/fusiones, arco/punto
  medio, `line_offset` detector, FIFO/ODR3332/box/anti-alias IIR400
  (D27/D28), suavizado offline (D29) ni los forenses mecánica/ticks/vídeo/IMU
  externa.
- Sin multivuelta/loop closure multi-lap, sin fusión absoluta con línea/mapa
  (ADR-0004) y sin cambios de Q/R globales, bias/ZUPT base, control o
  calibración durante los cribados.

## 3. Contexto, baseline y resultados

### 3.1 Repo, pista y geometría

- Base `main@26edea9`, rama `feat/odometry-reliability`, `base_branch: main`.
  La rama se consolida para squash final (~155 commits históricos); no se
  referencian SHAs intermedios. Gate `./tools/gate.sh` (PlatformIO, sin suite
  de unit tests); la verificación host es
  `tools/verify_odometry_reliability.sh host`.
- Pista activa: [robotracer-track-exotic-team.svg](../track_overlays/tracks/robotracer-track-exotic-team.svg)
  (`track_config.ACTIVE_SVG`). Una vuelta START→END tiene giro neto **±720°**
  (winding 2); START y END están a 500 mm sobre la misma recta y la vuelta
  útil es el arco largo. La pose del EKF es la del eje; el array está
  111,600 mm por delante (`ARRAY_CENTER_MM`).
- Evidencia vigente acordada: `evidence/odometry-reliability/FINAL.md` y
  `evidence/odometry-reliability/D21/{MANIFEST.md,ANALYSIS.md,host.txt,gate.txt,md5.txt}`
  (creada en la consolidación). El resto de evidencia histórica se elimina en
  la limpieza.

### 3.2 Baseline productivo final y D21

- **Firmware de producción:** EKF de 6 estados `[x,y,θ,v,ω,b_g]` en
  `src/odometry.c` (Q/R globales `src/odometry.c:45-57` intactos), LPF1
  hardware LIGHT (~140 Hz, `src/lsm6dsr.c:144-156`), detector histéresis
  `slip_fast` (`src/odometry.c:487-519`) y fusión suave `resblend_all`:
  `w=clamp((|r_f|-0.30)/(1.30-0.30),0,1)` sobre EMA τ=10 ms
  (`src/odometry.c:107-124,521-528,589-598`); consumidores de giro con bias
  corregido (`src/control.c:116`, `src/sensors.c:493`); defaults
  `MICROMETERS_PER_TICK 69.490` y `WHEELS_SEPARATION 125.640`
  (`include/config.h:24-25`), EEPROM 125.64 intacta y `LOG_DEBUG_ENABLED=0`
  (`include/config.h:69`).
- **D21 (implementada 2026-12-20):** `void odometry_set_pose(float x_mm,
  float y_mm, float theta_rad)` (`include/odometry.h:34`,
  `src/odometry.c:471`) fija solo `X[S_X],X[S_Y],X[S_TH]`, sin tocar bias,
  covarianza, filtros ni dt; `odometry_reset()` genérico y callers intactos.
  `robotracer_start_map()` (`src/robotracer.c:70-85`) hace
  `odometry_reset()` + `odometry_set_pose(-47.0f,0.0f,0.0f)` antes de
  `rt_map_begin()`/primera muestra RTMAP; `rt_map_*` sin cambios.
  `# map,begin` (`src/robotracer.c:201-213`) declara
  `frame=start_mark,start_x_mm=-47.00,start_y_mm=0.00,start_theta_deg=0.00`.
  Tools resuelven el offset en `resolve_start_anchor_offset`
  (`tools/reconstruct_track_line.py:164-202`): override explícito manda;
  `frame=start_mark` o `start_x≈-47,start_y≈0` → 0; captura antigua/sin
  metadatos → 47 `legacy_default`; sin doble offset.
- **Captura e instrumentación viva:** `# dump,begin`/`# dump,end` con
  `sram_flush_pending()` y bloque `EKF_INPUT_DEBUG` bajo `LOG_DEBUG_ENABLED=1`
  (`src/debug.c:290-316`, `include/sram.h:53,277`); `records=0` es defecto
  conocido y no criterio de validez.
- **Verificación D21:** D21-HOST `VERIFY: PASS (host)` y D21-GATE `SUCCESS`
  tras limpieza (MD5/RAM/Flash arriba), review `pass` con 3 findings `low`
  cerrados; `validation_pass=false`; pendiente captura nueva en pista.

### 3.3 Resultados medidos y descartes

| ID/fase | Estado y resultado honesto |
|---|---|
| F1 B1–B3 | Baseline ratios 0,9651/0,9822/0,9814; heading −12,69/−22,68/−16,15°; END 1783/160/310 mm; marcas 10/19/18; D11 FAIL. |
| F2-A / O3 | O0 fidelidad PASS; O1/D11 FAIL; LPF1 LIGHT/STRONG aislados en plato FAIL y revertidos; consumidores con bias corregidos. |
| D17 E / D18 L / D19 S | E peor (~−59,7°/554 mm); LIGHT-only L sin repetibilidad; S @120,75 diagnóstico −38,99°/317 mm; `validation_pass=false`. |
| D22 P | `resblend_all` @120,75 (override debug temporal de análisis, no EEPROM): mejor estado medido; heading medio −29,27°, rango 10,15°, END medio 197,47 mm, ratio 0,9922, marcas 23/24, consistencia RMS/p95/max 42,47/89,50/151,70 mm; D11 0/3 FAIL honesto. |
| D23 Q @116,88 | Baja el sesgo medio (−13,64°) pero empeora END (+84 mm), marcas/RTMAP/consistencia y no se confirma ni persiste; 116,88 diagnóstico, no física; 120,75 física ~120,75 vs EEPROM 125,64. |
| F2-B3/D24 | `resblend_inst` FAIL pre-registrado y revertido a `resblend_all`; sin iterar/tunear. |
| F2-C/D25 | Arco/punto medio FAIL y `line_offset` detector FAIL `no_usable_signal`; host/gate PASS técnico; sin candidato. |
| F2-D/D26 | P0/P20/L1 válidas 3/3; L1 `a_aliasing` (28 bursts); P20 sin bursts; agregado pre-registrado `inconclusive`; sin PASS D26. |
| F2-E/D27 | ODR3332+FIFO+box FAIL pre-registrado y revertido (`candidate_burst_energy_ratio=0,9154`); bloque B no ejecutado. |
| F2-E2/D28 | Anti-alias IIR400 FAIL pre-registrado y revertido (`0,9821`; 1 burst nuevo); cerrada sin pista. |
| F2-F/D29 | Suavizado offline single-lap FAIL pre-registrado/no integrado: empeora heading, escala y marcas pese a bajar algo p95 de línea. |

## 4. Decisiones (D1–D29)

| ID | Decisión condensada | Estado |
|---|---|---|
| D1 | Base `main@26edea9`, rama `feat/odometry-reliability`; sin merge/port de firmware antiguo. | aceptada |
| D2 | Alcance odometría/EKF + logging; sectores/cruces fuera; evaluar línea, pose y RTMAP frente al SVG. | aceptada |
| D3 | Pista `exotic`; winding 2, rumbo objetivo ±720° ±10°; START/END 500 mm en recta; arco largo; `d_theta` envuelto diagnóstico. | aceptada |
| D4 | Pose = eje; array +111,6 mm; evaluar pose con lever (`pose + Rot(theta)·(111,6,0)`); `error_end_line_mm` primario y `error_end_pose_frame_mm` diagnóstico. | aceptada |
| D5 | Defaults `MICROMETERS_PER_TICK 69.490` y `WHEELS_SEPARATION 125.640`; EEPROM sigue siendo override; no tocar calibración. | aceptada |
| D6 | Protocolo congelado: 3 vueltas START→END, una LiPo/vuelta, 2000 mm/s fan 20 %, `LOG_DEBUG_ENABLED=1` local revertido a 0, mismo START/binario/MD5, calibración registrada, sin tuning entre vueltas. | aceptada |
| D7 | Métricas/umbrales: ratio `line_independent_length_mm/lap_mm` ±3 %; `error_end_line_mm<=250`; heading total ±10° frente a +720°; 24/24 marcas y sectores a 150 mm; cierres RTMAP diagnósticos; consistencia F3 50/80/150 mm. | aceptada |
| D8 | Marcadores `# dump,begin`/`# dump,end`, metadatos `# map,begin` y `records` no fiable/no criterio; validez por marcadores, `log_debug=1`, `dropped=0`, `flush_ok` y bloques. | aceptada |
| D9 | Replay offline con `src/odometry.c` real en host y substeps ~1 ms; puerta O0 `pose_rms_mm<=50` y `abs(heading_error_deg)<=5°` en B1–B3 antes de A/B. | aceptada |
| D10 | Sin ADR nuevo; respetar ADR-0001, ADR-0002 y ADR-0004. | aceptada |
| D11 | F2-A: umbrales `abs(total_heading_error)<=10°`, `abs(d_theta)<=5°`, END<=250 mm y ratio ±3 % en B1–B3; nunca relajar en silencio; D11 sigue FAIL. | aceptada/FAIL |
| D12 | Findings F1 resueltos en F2-A: replay con substeps/O0, `validate_metadata` con `flush_ok`/bloques y `_odometry_bench.sh --self-test` en la suite host. | cerrada |
| D13 | LPF1 LIGHT (~140 Hz) base; STRONG descartado; FAIL aislado en plato no se maquilla; no retest aislado salvo petición. | aceptada |
| D14 | F2-B1 `slip_fast` (histéresis + fallback/mezcla local, sin Q/R globales); assert intermedio F2-B; F3 valida de verdad; umbrales de cierre a confirmar tras medir. | aceptada |
| D15 | Separación: física ~120,75 mm, config/EEPROM 125,64 mm, ~116,9 efectivo del estudio; no cambiar EEPROM/calibración; 116,88 solo diagnóstico. | aceptada |
| D16 | Evidencia F3 = 3 capturas nuevas + overlays/métricas; vídeo/PWM/corriente opcionales/no bloqueantes. | aceptada |
| D17 | Experimento diagnóstico E1–E3 en pista (LIGHT+F2-B1): PASS captura/comparación, `validation_pass=false`, D11 FAIL. | ejecutado |
| D18 | Experimento LIGHT-only L1–L3: no corrige sesgo y pierde repetibilidad; volver a E; diagnóstico sin PASS. | ejecutado |
| D19 | Override temporal 120,75 mm en build debug (sin EEPROM) S1–S3: mejora real y repetibilidad aceptable; D11 3/3 FAIL; diagnóstico. | ejecutado |
| D20 | Marco START 47 mm por defecto en pose+línea; flags de override; F2-B2 `resblend_all` (O6 FAIL estricto, revertido). | aceptada |
| D21 | START físico −47 mm en firmware (`odometry_set_pose`, `robotracer_start_map`, metadatos `frame=start_mark`) y auto-detección 0/47 legacy/override en tools; sin doble offset. | implementada, host/gate PASS |
| D22 | P1–P3 `resblend_all` @120,75 (override debug temporal sin EEPROM): mejor estado medido; D11 0/3 FAIL; diagnóstico. | ejecutado |
| D23 | Q1–Q3 @116,88 (override debug temporal sin EEPROM): menor sesgo medio, peor END/marcas/RTMAP/consistencia; no confirmado ni persistido. | ejecutado |
| D24 | F2-B3 `resblend_inst` FAIL pre-registrado; revertido a `resblend_all`; sin iterar/tunear. | ejecutado/FAIL |
| D25 | F2-C: C1 arco/punto medio FAIL; C2 `e_line` FAIL `no_usable_signal`; sin candidato ni fusión. | ejecutado/FAIL |
| D26 | F2-D instrumentación debug FIFO/ODR3332 + accel: P0/P20/L1 válidas; L1 `a_aliasing`; agregado `inconclusive`; sin candidato. | ejecutado, sin PASS |
| D27 | F2-E adquisición ODR3332+FIFO+box 1 kHz FAIL pre-registrado; revertida; bloque B no ejecutado. | ejecutado/FAIL |
| D28 | F2-E2 anti-alias real IIR400 sobre FIFO FAIL pre-registrado; revertida; cerrada sin pista. | ejecutado/FAIL |
| D29 | F2-F suavizado/optimización offline single-lap con línea+anclas FAIL pre-registrado; empeora heading/escala/marcas; no integrado. | ejecutado/FAIL |

## 5. Contratos vivos

### 5.1 Firmware, captura e instrumentación

- `include/config.h:24-25`: `MICROMETERS_PER_TICK 69.490`,
  `WHEELS_SEPARATION 125.640`; `:69` `LOG_DEBUG_ENABLED 0` en el árbol.
  `src/config.c:70-80` conserva la carga de EEPROM (`wheel_sep_x100=12564`);
  no se toca calibración.
- `include/odometry.h`/`src/odometry.c`: API `odometry_set_pose`
  (`include/odometry.h:34`, `src/odometry.c:471`), `odometry_reset()` con
  bias/covarianza preservados (`:444`), `slip_fast`/`resblend_all` y Q/R
  globales sin cambios (`:45-57,107-124,487-528,589-598`).
- `src/robotracer.c`: `ROBOTRACER_START_X_MM (-47.0f)` (`:9-15`),
  `robotracer_start_map()` reset+set_pose antes de `rt_map_begin()`/primera
  muestra (`:70-85`), metadatos `# map,begin` con
  `frame=start_mark,start_x_mm=-47.00,start_y_mm=0.00,start_theta_deg=0.00`
  (`:201-213`). `src/robotracer_map.c` sin cambios.
- `src/debug.c:290-316`: volcado `DEBUG_SRAM` con
  `sram_flush_pending()`, `# dump,begin`, `robotracer_print_lap_metadata()`,
  bloques (incluido `EKF_INPUT_DEBUG` bajo `LOG_DEBUG_ENABLED`) y
  `# dump,end`; `src/sram.h:53,277` conserva `SRAM_TYPE_EKF_INPUT_DEBUG` y
  `sram_flush_pending()`. Sin instrumentación D26–D29, `gyro_bench`, `gyro_acq`,
  snapshots ni override de separación en el firmware final.
- Formato de captura vigente:

```text
# dump,begin,format=1,source=debug_sram,log_debug=<0|1>,records=<n>,dropped=<n>,flush_ok=<0|1>,wheel_scale_x100=6949,wheel_sep_x100=12564
# map,begin,format=1,source=robotracer,valid=1,frame=start_mark,start_distance_mm=<n>,end_distance_mm=<n>,start_x_mm=-47.00,start_y_mm=0.00,start_theta_deg=0.00,end_x_mm=<n>,end_y_mm=<n>,wheel_scale_centi=6949,wheel_separation_centi=12564
... bloques SRAM ... rt_map_print() ...
# dump,end,format=1,source=debug_sram
```

  Validez: `# dump,begin`/`# map,begin`/`# dump,end`, `log_debug=1`,
  `dropped=0`, `flush_ok=1`, bloques presentes y ventana START→END sin huecos;
  capturas antiguas sin `frame` mantienen `start_x_mm=0` y offset 47 legacy en
  tools. `records=0` no es criterio.
- `src/lsm6dsr.c:144-156`: LPF1 LIGHT (`CTRL4_C=0x02`, `CTRL6_C=0x02`) sobre
  ODR 833 Hz; sin filtros software ni accel en producción.

### 5.2 Tools vigentes y verificación

- Tools host vigentes: `tools/reconstruct_track_line.py`,
  `parse_odometry_log.py`, `plot_odometry_track.py`, `robotracer_overlay.py`,
  `track_fidelity.py`, `track_consistency.py`, `compare_rtmap_svg.py`,
  `compare_track_svg.py`, `track_import.py`, `track_config.py`,
  `debug_log.py`, `plot_debug_dashboard.py`, `ekf_replay.py` y
  `tools/host_ekf/`.
- Tests host vigentes: `tools/odometry_pose_test.py` + `tools/host_pose/`
  (pose/RTMAP/metadatos D21), `tools/crossing_bias_test.py` +
  `tools/host_crossing/`, y `tools/verify_odometry_reliability.sh host
  [EVIDENCIA]`, que comprueba defaults, parseo legacy/D21, `flush_ok`, bloques,
  self-tests y regresiones (`LOG_DEBUG_ENABLED=0`).
- Bench vigente: `tools/bench/_odometry_bench.sh` (común `--dry-run`,
  `--from-file`, `--output`, `--firmware`, `--start-mark`, validación
  metadatos/calibración/voltajes/MD5/raw y `MANIFEST.md`) con wrappers
  `A1.sh` y `B1.sh`–`B3.sh` (F1); self-test cubre D21
  (`map_start_pose_neg47`/`start_offset_zero`) y legacy 47. Captura real con
  `python3 tools/robotracer_overlay.py --raw --no-dashboard --track exotic
  --output-dir DIR`.
- Resolución de offset en tools (D21): `resolve_start_anchor_offset` y
  `metadata_start_frame` (`tools/reconstruct_track_line.py:151-202`), con
  precedencia override explícito > `frame=start_mark`/`start_x≈-47` (0) >
  legacy 47; propagada a métricas/JSON/overlays/consistencia
  (`reconstruct_track_line`, `track_fidelity`, `compare_rtmap_svg`,
  `plot_odometry_track`, `robotracer_overlay`, `track_consistency`,
  `_odometry_bench.sh`). Flags `--start-anchor-offset-mm` y
  `--no-start-anchor-offset`.
- Herramientas experimentales/forenses y wrappers de campañas descartadas
  eliminados en la limpieza; no se referencian como vigentes ni se enlaza su
  evidencia.
- Regla de evidencia: sin `MANIFEST.md` el resultado es `pending`/`blocked`,
  nunca `pass`; un waiver solo lo concede el usuario. Evidencia vigente:
  `evidence/odometry-reliability/FINAL.md` y `D21/`.

## 6. Fases históricas y F3/futuro

| Fase | Resumen/veredicto |
|---|---|
| F0 | Tools host de fidelidad/consistencia/RTMAP/replay, marcadores `# dump/# map`, defaults D5 y bench; H1–H5/G0 PASS; review inicial con findings corregidos y cierre `pass`. |
| F1 | Baseline B1–B3/A1 y diagnóstico; captura/análisis PASS; review `pass-with-findings` con 3 findings derivados a F2-A (D12). |
| F2-A/F2-B | F2-A O0 PASS y D11 FAIL; LPF1 LIGHT base, `slip_fast` y `resblend_all`; D17–D23 diagnósticos; D24/D25 FAIL/revertidos; review consolidada F2-B `pass` sin PASS de validación. |
| F2-C/D25 | Cribado offline de arco/punto medio y `line_offset`; ambos FAIL; host/gate PASS técnico. |
| F2-D/D26 | Instrumentación debug de adquisición; P0/P20/L1 válidas, L1 `a_aliasing`, agregado `inconclusive`; sin candidato. |
| F2-E/D27 | Adquisición ODR3332+FIFO+box; FAIL pre-registrado y revertido; sin pista. |
| F2-E2/D28 | Anti-alias IIR400; FAIL pre-registrado, revertido y cerrado sin pista. |
| F2-F/D29 | Suavizado offline single-lap; FAIL pre-registrado, no integrado. |
| F2-G/D21 | START físico −47 mm en firmware/metadatos y tools; host/gate PASS tras limpieza; review `pass` (3 low cerrados); pendiente validación en pista. |
| Limpieza | Rama consolidada para squash: firmware producción+D8/D21, tools vigentes y evidencia final FINAL/D21; resto de instrumentación/evidencia histórica eliminado. |

**F3/futuro (no iniciado; sin PASS):** falta la validación real en pista con
captura nueva que incluya D21 (`frame=start_mark`, offset 0 detectado sin doble
corrección) y, si se autoriza, la campaña de 3 vueltas con firmware congelado y
protocolo D6; se crearán/definirán en ese momento los wrappers y la evidencia
de F3 (no existen todavía enlaces ni `MANIFEST` de F3). Criterios pendientes:
D7/D11 literales y decisión del usuario sobre 120,75 (no persistida en EEPROM)
y sobre cualquier umbral en tensión; D21-HOST/D21-GATE no sustituyen la
captura en pista ni declaran PASS F3/D11/F2-B.

## 7. Gate

```bash
./tools/gate.sh
```

Debe terminar `SUCCESS` con `LOG_DEBUG_ENABLED=0` (`include/config.h:69`), sin
warnings; registra `RAM:` (<131072 B) y `Flash:`. Verificación host:
`tools/verify_odometry_reliability.sh host evidence/odometry-reliability/D21`.
No hay suite de unit tests.

## 8. Riesgos y preguntas abiertas

- **D21 pendiente de pista:** sin captura nueva no se sabe si el marco físico
  −47 mejora END/marcas/RTMAP en condiciones reales; no aplicar doble offset y
  conservar legacy 47 para capturas viejas.
- **120,75 no persistido:** mejor baseline medido en análisis; cambiar EEPROM/
  calibración exige decisión explícita; 116,88 es diagnóstico y no física.
- **D11/D7 en tensión:** F1/B1–B3 y P/D22 no cumplen D11; F3 debe reportar
  literalmente y esperar decisión del usuario sin relajar umbrales.
- **Instrumentación/captura:** sin `# dump,end`, `flush_ok=0`, `dropped>0` o
  ventana incompleta no hay captura válida; sin `MANIFEST.md` no hay `pass`.
- **Alcance:** no mezclar F3 con nuevos candidatos de firmware, EEPROM o
  sectores RTMAP; `validation_pass=false`/`closure_pass=false` hasta review
  final y decisión usuario.

## 9. Enlaces

- [`PROGRESS.md`](PROGRESS.md) · [`BENCH.md`](BENCH.md) · [`HISTORY.md`](HISTORY.md) · [`reviews/INDEX.md`](reviews/INDEX.md)
- Evidencia vigente: [`FINAL.md`](../../../evidence/odometry-reliability/FINAL.md) · [`D21/MANIFEST.md`](../../../evidence/odometry-reliability/D21/MANIFEST.md)
- ADRs: [`ADR-0001`](../../adr/ADR-0001-signs-and-axes.md), [`ADR-0002`](../../adr/ADR-0002-ekf-as-primary-estimator.md), [`ADR-0004`](../../adr/ADR-0004-no-magnetometer-no-absolute-fusion.md)
- Features relacionadas: [`odometry/ROADMAP.md`](../odometry/ROADMAP.md), [`track_overlays/DESIGN.md`](../track_overlays/DESIGN.md), [`rtmap_dashboard/ROADMAP.md`](../rtmap_dashboard/ROADMAP.md)
