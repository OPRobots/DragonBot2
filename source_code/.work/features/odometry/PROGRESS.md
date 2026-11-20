---
feature: odometry
phase: F4
branch: ""
base_branch: main
base: ""
status: active
updated: 2026-11-20
---

# PROGRESS — Odometría fiable

## Fase actual

F4 — calibración y validación. Fases 0–3 cerradas; F4.3 y F4.6 siguen pendientes de pista.

## Hecho (con evidencia)

- F0–F3 completadas según el ROADMAP §7: convención de signos, encapsulación en `odometry.c`, robustez (dt real, bias/ZUPT, slip) y EKF.
- F4 completada en firmware: calibración de geometría en runtime + EEPROM, auto-calibración y script `tools/parse_odometry_log.py`.
- Migración desde la raíz legacy a `.work/features/odometry` (2026-11-20). Evidencia movida a `evidence/`.
- ADRs transversales extraídos: ADR-0001 (signos/ejes), ADR-0002 (EKF), ADR-0004 (sin magnetómetro/fusión absoluta).
- Gate baseline en `main` antes de la migración:

```text
$ ~/.platformio/penv/bin/pio run
Linking .pio/build/custom_STM32F405RGT6/firmware.elf
RAM:   [=         ]   5.5% (used 7176 bytes from 131072 bytes)
Flash: [=         ]   6.3% (used 57700 bytes from 917504 bytes)
========================= [SUCCESS] Took 1.11 seconds =========================
```

## Siguiente

1. F4.3 — rutina de ensayos: recta, cuadrado, círculo, “8”, deriva estacionaria y derrape.
2. F4.6 — documentar la tabla de errores de cada ensayo en el ROADMAP.
3. Revisar el EKF con los datos de pista y decidir el cierre de la feature.

## Bloqueos

- Validación en hardware/pista pendiente (requiere usuario y robot).

## Decisiones cambiadas

- Sin cambios de código. D1, D3, D9, D10 y D11 quedan promocionadas a ADR-0001, ADR-0002 y ADR-0004.

## Notas

- ROADMAP: `ROADMAP.md`.
- Evidencia: `evidence/`.
- ADRs: `../../adr/`.
- Gate del proyecto: `pio run` desde `source_code` (en esta máquina, `~/.platformio/penv/bin/pio run`).
