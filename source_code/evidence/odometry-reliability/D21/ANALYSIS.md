# D21 — START físico −47 mm: análisis de verificación

> Rama `feat/odometry-reliability` · Base `main@26edea9` · 2026-12-20.

## Contrato D21

- `odometry_set_pose(-47.0f, 0.0f, 0.0f)` se ejecuta tras `odometry_reset()` en
  `robotracer_start_map()`, antes de `rt_map_begin()` y de la primera muestra
  RTMAP. Solo fija `X[S_X],X[S_Y],X[S_TH]`; bias, covarianza, filtros y dt
  quedan intactos.
- `# map,begin` añade `frame=start_mark,start_x_mm=-47.00,start_y_mm=0.00,
  start_theta_deg=0.00`; `rt_map_*` no cambia.
- Auto-detección en tools (`resolve_start_anchor_offset`): override explícito
  manda; `frame=start_mark` o `start_x≈-47,start_y≈0` → offset 0; captura
  antigua/sin metadatos → offset 47 legacy; nunca se aplica doble offset.

## Tests host (D21-HOST — `host.txt`)

- `tools/odometry_pose_test.py`: 12/12 pose/reset + 5/5 RTMAP + source checks
  (`robotracer.start_map_order`, `start_pose_constants`, `metadata_frame`,
  reset genérico en linefollower/dragrace/control, call sites). PASS.
- `tools/reconstruct_track_line.py --self-test`: 66/66. PASS.
- `tools/track_fidelity.py --self-test`: 19/19. PASS.
- `tools/compare_rtmap_svg.py --self-test`: 13/13. PASS.
- `tools/plot_odometry_track.py --self-test`: 86/86. PASS.
- `tools/robotracer_overlay.py --self-test`: 159/159 (25–50 checks/caso). PASS.
- `tools/bench/_odometry_bench.sh --self-test`: PASS (D21 `map_start_pose_neg47`
  / `start_offset_zero` + legacy 47).
- Resto de la suite host (`ekf_replay` 31/31, `track_import` 21/21,
  `compare_track_svg` 27, `debug_log` 58/58, `crossing_bias_host` 6/6,
  `plot_debug_dashboard` 194/194, `parse_odometry_log` fixture): PASS.

Resultado: `VERIFY: PASS (host)` con `LOG_DEBUG_ENABLED=0`, defaults
`69.490`/`125.640` y EEPROM 125.64 sin tocar.

## Gate (D21-GATE — `gate.txt`)

`./tools/gate.sh` → `SUCCESS` sin warnings, `LOG_DEBUG_ENABLED=0`, ELF MD5
`cfcfb79359ef23fb70dafbfbad784e32`, BIN MD5
`31222d4ec8bbb8bb61c6e9f2203992b8`, RAM 95676/131072 B, Flash
70996/786432 B (`md5.txt`).

## Pendiente y límites

- **Sin captura en pista**: D21 no tiene aún vuelta nueva que confirme
  `frame=start_mark` y offset 0 aplicado sin doble corrección.
- D21-HOST/D21-GATE no sustituyen la validación en pista ni declaran PASS
  D11/F3/F2-B (`validation_pass=false`, `closure_pass=false`).
- Sin robot, sin EEPROM, sin merge/push en esta verificación.
