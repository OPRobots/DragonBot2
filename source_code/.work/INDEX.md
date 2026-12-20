# INDEX — Features y bugs

> Vista global ordenada por `updated` descendente. No renombres features para ordenarlas: la fecha vive en el frontmatter.

| Slug | Tipo | Fase | Estado | Creado | Actualizado | Documento | Resumen |
|---|---|---|---|---|---|---|---|
| odometry-reliability | feature | F2-G | active | 2026-12-17 | 2026-12-20 | [features/odometry-reliability/ROADMAP.md](features/odometry-reliability/ROADMAP.md) | Reduce el error de línea reconstruida, pose y RTMAP frente al SVG de la pista exotic con herramientas host, instrumentación de captura y mejoras de odometría/EKF elegidas a partir de un baseline de 3 vueltas; estado final con LPF1 LIGHT + slip_fast + resblend_all y D21 START −47 mm, pendiente de validación en pista. |
| rtmap_dashboard | feature | F2 | closed | 2026-12-15 | 2026-12-15 | [features/rtmap_dashboard/ROADMAP.md](features/rtmap_dashboard/ROADMAP.md) | Integra la sección RTMAP (mapa XY, perfil y sectores) en el dashboard de debug existente sin tocar firmware ni el overlay. |
| suction_pressure | feature | F3 | closed | 2026-12-10 | 2026-12-10 | [features/suction_pressure/ROADMAP.md](features/suction_pressure/ROADMAP.md) | Diagnóstico de presión bajo la falda con BMP280 (raw, Pa, ΔP, mmH2O y gramos), sin control ni esperas en el SysTick. |
| track_overlays | feature | F2 | closed | 2026-12-08 | 2026-12-08 | [features/track_overlays/ROADMAP.md](features/track_overlays/ROADMAP.md) | Ingesta serie del log de odometría y overlays SVG sobre las pistas opr/exotic. |
| debug_dashboard | feature | F2 | closed | 2026-12-08 | 2026-12-08 | [features/debug_dashboard/ROADMAP.md](features/debug_dashboard/ROADMAP.md) | Un único entrypoint que captura/lee el volcado de debug y genera, además del overlay, un dashboard SVG/PNG de todos los bloques. |
| robotracer_map | feature | F0 | planned | 2026-11-20 | 2026-11-20 | [features/robotracer_map/ROADMAP.md](features/robotracer_map/ROADMAP.md) | Mapa de Robotracer |
| pid_tuning | feature | F4 | active | 2026-10-16 | 2026-11-20 | [features/pid_tuning/ROADMAP.md](features/pid_tuning/ROADMAP.md) | Ajuste de velocidad lineal y posición de línea por estrategia. |
| odometry | feature | F4 | active | 2026-10-15 | 2026-11-20 | [features/odometry/ROADMAP.md](features/odometry/ROADMAP.md) | Fusión encoder+gyro con EKF y calibración de geometría para pose fiable. |
| bugs/2026-12-07-mark-detection | bug |  | cerrado |  |  | [bugs/2026-12-07-mark-detection/DEBUG.md](bugs/2026-12-07-mark-detection/DEBUG.md) | 2026-12-07-mark-detection |
