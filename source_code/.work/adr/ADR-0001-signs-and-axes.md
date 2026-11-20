---
id: ADR-0001
title: Convención de signos y ejes
status: accepted
date: 2026-11-20
deciders: [robotaleh]
supersedes: null
superseded_by: null
related: [odometry, pid_tuning]
---

# ADR-0001 — Convención de signos y ejes

## Contexto

El análisis de odometría detectó una inversión de rumbo: la integral del gyro era horario-positiva mientras la integración de posición usaba rotación CCW-positiva. El mismo signo se filtraba a control, logs y gráficas. Tener convenciones distintas por módulo hace que los errores aparezcan lejos del origen y sean caros de diagnosticar.

## Decisión

- **Rumbo positivo = CCW** (antihorario) visto desde arriba.
- **Eje +y = izquierda** del robot; **+x = delante**.
- Ángulos en **radianes** en la API interna; grados solo en presentación/log.
- Encoders, gyro, `odometry.c`, control, SRAM y scripts de análisis usan la misma convención. No se compensa el signo en cada consumidor.
- Cualquier cambio de convención exige un ADR nuevo y actualizar tests/logs.

## Alternativas consideradas

- **Rumbo horario-positivo**: rechazado porque la mayoría de la literatura y las gráficas esperadas usan CCW+.
- **Mantener signos por módulo y compensar al consumir**: rechazado por repetir el bug H1 y multiplicar los puntos de error.
- **Grados como unidad interna**: rechazado por pérdida de precisión y conversiones innecesarias.

## Consecuencias

- Una única convención verificable en `odometry.h`, `encoders.c`, `lsm6dsr.c` y `control.c`.
- Los logs y las gráficas se interpretan sin invertir signos a mano.
- El bug de rumbo invertido queda cerrado; un test de regresión debe comparar giro físico y signo.
- Requiere disciplina en código nuevo; el ADR es la referencia.

## Enlaces

- `.work/features/odometry/ROADMAP.md` §3 y D1.
- `include/odometry.h`, `src/odometry.c`, `src/encoders.c`, `src/lsm6dsr.c`.
