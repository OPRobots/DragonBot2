---
id: ADR-0002
title: EKF como estimador principal de pose
status: accepted
date: 2026-11-20
deciders: [robotaleh]
supersedes: null
superseded_by: null
related: [odometry, pid_tuning]
---

# ADR-0002 — EKF como estimador principal de pose

## Contexto

La odometría necesitaba una pose `x/y/θ` fiable para navegación y para el tuning. Las alternativas eran un filtro α-β, un pasa-bajos sobre la velocidad o un EKF. El robot está en desarrollo y no necesita un fallback de estimación simple; el coste de mantener dos estimadores y validar ambos es mayor que el de ajustar el EKF.

## Decisión

- El estimador principal es un **EKF de pose** con estado `[x, y, θ, v, ω, b_g]`.
- Se usa **directamente**, sin α-β intermedio ni fallback de integración simple.
- La predicción usa `dt` real medido con DWT; la corrección usa encoder/gyro con gating de innovaciones.
- El EKF publica pose, velocidad y covarianza (`var_x`, `var_y`, `var_theta`) para diagnóstico y control.
- La base de medida va **sin filtros software** de cara al EKF; el filtro es el EKF.

## Alternativas consideradas

- **α-β**: más simple, pero descartado por D10; no queremos dos estimadores.
- **Pasa-bajos sobre velocidad**: rechazado porque añade retardo de fase y no modela el sesgo del gyro.
- **EKF con fallback a integración simple**: rechazado porque oculta divergencias y duplica el mantenimiento.

## Consecuencias

- Más complejidad de implementación y tuning (matrices, ruidos, gating).
- La calibración de geometría y el bias del gyro pasan a ser críticos.
- Los ensayos de pista son la validación real; la covarianza ayuda a detectar divergencias.
- Si en el futuro se necesita un modo degradado, será una decisión nueva y explícita.

## Enlaces

- `.work/features/odometry/ROADMAP.md` §5 y D3/D9/D10.
- `src/odometry.c`, `include/odometry.h`, `tools/parse_odometry_log.py`.
