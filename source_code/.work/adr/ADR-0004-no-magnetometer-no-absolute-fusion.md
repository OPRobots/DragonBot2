---
id: ADR-0004
title: Sin magnetómetro y sin fusión absoluta con la línea
status: accepted
date: 2026-11-20
deciders: [robotaleh]
supersedes: null
superseded_by: null
related: [odometry, robotracer_map]
---

# ADR-0004 — Sin magnetómetro y sin fusión absoluta con la línea

## Contexto

El hardware no incluye magnetómetro y la pista puede tener campos magnéticos e inclinaciones locales. El array de sensores de línea da una referencia lateral, pero no una posición absoluta `x/y` sin un mapa. Se consideró usar la línea como corrección absoluta y el acelerómetro para inclinación.

## Decisión

- **No usar magnetómetro** para rumbo.
- **No usar el acelerómetro** para la estimación de pose en pista nivelada; se elimina del flujo de odometría (D7).
- **No fusionar la línea con la odometría** como posición absoluta mientras no exista un mapa fiable (D11). La línea se usa para control lateral y para el mapa de Robotracer, no para corregir `x/y` de forma absoluta.
- La estimación de pose se basa en encoders + gyro + EKF; la referencia absoluta llega del START/END y del mapa cuando esté disponible.
- Si en el futuro se añade un mapa o una referencia absoluta, será una decisión nueva y explícita.

## Alternativas consideradas

- **Magnetómetro**: rechazado por hardware y por ruido/perturbaciones en pista.
- **Fusión absoluta con línea sin mapa**: rechazada porque la línea no da posición longitudinal ni resuelve ambigüedades.
- **Acelerómetro para inclinación**: rechazado por ruido y porque la pista es nivelada; D7 lo elimina.

## Consecuencias

- La deriva del rumbo se controla con bias/ZUPT y con la validación en pista, no con una referencia absoluta.
- El mapa de Robotracer y el START/END son la referencia de más alto nivel.
- Menos hardware y menos estados; a cambio, no hay corrección absoluta instantánea.
- Cualquier fusión futura con línea o mapa requiere ADR y evidencia de que mejora la pose.

## Enlaces

- `.work/features/odometry/ROADMAP.md` D6/D7/D11.
- `.work/features/robotracer_map/DESIGN.md` (documento legado).
