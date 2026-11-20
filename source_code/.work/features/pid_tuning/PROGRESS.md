---
feature: pid_tuning
phase: F4
branch: ""
base_branch: main
base: ""
status: active
updated: 2026-11-20
---

# PROGRESS — Tuning del control

## Fase actual

F4 — extensión por velocidad (escalado). F1–F3 cerradas; F0 sigue parcial y F4.2 es opcional.

## Hecho (con evidencia)

- Parte A (velocidad lineal): S0–S3 completadas; el lazo se dejó como estaba.
- Parte B: F0.1/F0.2/F0.6 hechos (log de control, modo T1, script `tools/line_control_tuner.py`).
- F1–F3 completadas: identificación del actuador, barrido `kp`/`kd` y validación en pista (`e_RMS` 275 → 157).
- F4.1 completada: ganancias por estrategia en `kinematics.c` (`kpi_normal`…`kpi_haki`).
- Migración desde la raíz legacy a `.work/features/pid_tuning` (2026-11-20). Evidencia movida a `evidence/`.
- Gate baseline en `main` antes de la migración:

```text
$ ~/.platformio/penv/bin/pio run
Linking .pio/build/custom_STM32F405RGT6/firmware.elf
RAM:   [=         ]   5.5% (used 7176 bytes from 131072 bytes)
Flash: [=         ]   6.3% (used 57700 bytes from 917504 bytes)
========================= [SUCCESS] Took 1.11 seconds =========================
```

## Siguiente

1. Decidir si se implementan F0.3 (T3, offset lateral) y F0.5 (anti-windup + saturación).
2. F4.2 opcional: ganancias adaptativas según velocidad.
3. Finetuning por velocidad y validación en pista de las ganancias escaladas.

## Bloqueos

- F0.3/F0.5 y F4.2 son opcionales; no bloquean el cierre, pero requieren decisión.
- La validación final de las ganancias por velocidad requiere pista.

## Decisiones cambiadas

- Sin cambios de código. Se mantienen D1–D6 del ROADMAP.

## Notas

- ROADMAP: `ROADMAP.md`.
- Evidencia: `evidence/`.
- Relacionada: `../odometry/ROADMAP.md`.
- Gate del proyecto: `pio run` desde `source_code` (en esta máquina, `~/.platformio/penv/bin/pio run`).
