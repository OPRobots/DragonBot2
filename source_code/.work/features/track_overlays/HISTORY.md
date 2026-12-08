# HISTORY — Overlays SVG de odometría sobre las pistas

> Append-only. Subfases cerradas y notas de apertura; el estado vivo está en `PROGRESS.md`.

## F1 — Host toolchain (overlay offline) — cerrada 2026-12-08

- Port de las 7 tools desde `feat/line_loop_2000` @ `6357953fc124` con solo las
  rutas D2 (`track_config.py:31`, `compare_track_svg.py:69-75`).
- 2 SVG de pista + alias symlink en `.work/features/track_overlays/tracks/`.
- `tools/robotracer_overlay.py`, `tools/verify_overlays.sh` y fixture
  `tools/fixtures/overlay_stream.txt`.
- Evidencia `evidence/overlays/F1/` (H1–H5 + `MANIFEST.md`);
  `verify_overlays.sh all` y `./tools/gate.sh` en verde.
- Review F1 `pass` (ronda 2): `reviews/2026-12-08-F1.md`; 4 findings low cerrados
  (`b0bc625`).
- Commits: `8cc5866` (fase), `b0bc625` (remediación), `de35f0d` (re-review),
  `0506dc5` (cierre).
- F2 (S1/S2) queda diferida a captura real en pista; sin evidencia no hay `pass`.

## F1b — Panel y fondo del overlay — cerrada 2026-12-08 (review pass `bb14e28`)

- Panel `f43e-panel` a la derecha (`data-x`/`data-viewbox`) con título, leyenda,
  muestras sólida/discontinua y escala; `f43e-overlay` solo con marcas,
  START/END, trayectorias y DERIVED.
- Fondo `rect.overlay-background` con el color de la pista (`#000000`) tras
  `<svg>` y cubriendo el `viewBox` final ampliado.
- `plot_odometry_track.py` gana `PanelLayout`, `read_viewbox`,
  `detect_background_color`, `panel_layout`; su salida por defecto no cambia.
- `--verify-artifacts` añade 8 checks de panel/fondo (14→22); `verify_overlays.sh`
  acepta `EVIDENCIA`/`ARTEFACTOS`.
- Evidencia `evidence/overlays/F1b/` (G1–G4 + `MANIFEST.md`); F1 intacta.
- Review F1b `pass` (ronda 2, `bb14e28`, head `f7f3f4d`): 4 findings low cerrados.
- Commits: `ac08c68` (fase), `429f2bc` (remediación), `f7f3f4d` (docs),
  `bb14e28` (re-review).

## F1c — Panel vertical, salida mínima y feedback — cerrada 2026-12-08 (review pass `d20ebbc`)

- Feedback tras probar F1b: panel horizontal con ancho sobrante, falta de
  secciones/etiquetas/iconos, plot poco útil y ejecución sin feedback de espera.
- Contrato en `ROADMAP.md` §5.10 (D14–D16): panel estrecho (≈900 mm) y alto por
  secciones, salida por defecto `.txt` + overlay con `--plot` opt-in, y mensajes
  de progreso por stderr con `--quiet`.
- Implementado: `PanelLayout` con alto, secciones `TRAZAS`/`METRICAS`/`CIERRE D33`,
  iconos inline, `--plot` opt-in, `Progress`/contadores y 6 checks de panel.
- Evidencia `evidence/overlays/F1c/` (G5–G8 + `MANIFEST.md`); F1/F1b intactas y
  F2 (S1/S2) sigue diferida a captura real.
- Remediación review F1c: d_theta con signo, veredicto D33 activo, `panel_sections`
  con `data-y` y `panel_margin` restaurado; commit `f04079f`.
- Review F1c `pass` (ronda 2, `d20ebbc`, head `30128ec`): 4 findings low cerrados.
- Commits: `99494bf` (fase), `f04079f` (remediación), `30128ec` (docs),
  `d20ebbc` (re-review), `93a1ceb` (cierre).

## F1d — Calidad, trazas y panel — cerrada 2026-12-08 (review pass `f0596d1`)

- Feedback tras F1c: el subtítulo duplica la leyenda de TRAZAS; las muestras no
  usan el color real; el SVG base no se atenúa; `CIERRE D33` mezcla leyenda dual
  y veredicto; METRICAS y CALIDAD duplican valores; el panel queda bajo.
- Contrato en `ROADMAP.md` §5.11 (D17–D19): CALIDAD con 4 filas y tick por
  criterio, TRAZAS con `run.color` + circuito original atenuado, style
  `f43e-track-opacity` al 55 %, cabecera simple, METRICAS/CALIDAD separadas y
  `PANEL_MIN_HEIGHT_MM=1320`.
- Implementado: panel F1d, 3 trazas, CALIDAD×4, atenuación del base y
  `quality=` en stdout; `--verify-artifacts` con CALIDAD/data-d33/opacidad.
- Evidencia `evidence/overlays/F1d/` (G9–G12 + `MANIFEST.md`); F1/F1b/F1c
  intactas y F2 (S1/S2) sigue diferida a captura real.
- Ajustes de layout: sin resumen/nota/pie visibles, `data-d33` oculto, gaps de
  sección, `PANEL_MIN_HEIGHT_MM=1400` y fila `ajuste linea/pose`; commit `b13f2cd`.
- Legibilidad: `PANEL_SECTION_GAP_MM=64`, `PANEL_PAD_MM=48`,
  `PANEL_MIN_HEIGHT_MM=1520`, `MÉTRICAS` y tildes coherentes; commit `9d63749`.
- Anti-solape: `ajuste línea/pose` con valor `L / P mm`, `data-width` y check
  `panel_no_overlap`; `quality=` documentado en §5.11; commit `6e25879`.
- Review F1d `pass` (ronda 2, `f0596d1`, head `5e7db0d`); 2 findings cerrados.
- Commits: `8bb98f6` (fase), `b13f2cd` (ajustes), `9d63749` (legibilidad),
  `6e25879` (anti-solape), `5e7db0d` (docs), `f0596d1` (re-review).


## F2 — Captura real en banco (`opr` y `exotic`) — cerrada por waiver 2026-12-08

- **Waiver del usuario:** «si funciona con los txt de capturas anteriores tiene
  que funcionar con las nuevas si no cambiamos nada de código».
- S1/S2 **no ejecutados**; no se crean scripts `tools/bench` y no hay nueva
  puesta en pista.
- Motivo/evidencia: captura real `exotic-20261208-020559.txt` (1043 filas)
  validada offline con el layout F1d (`--verify-artifacts` PASS);
  captura/filtro/nombres no han cambiado desde F1.
- Captura de apoyo: SHA256
  `448e5c86059986a6d5fda0ba6a9d95bcbda7e995dbc08fb7b69a0ae3cc0bdd27`,
  1045 líneas / 48551 bytes; se **descarta del checkout** por decisión del
  usuario y no se versiona.
- Feature cerrada: F1–F1d `pass`, F2 `waived`; pendiente merge a `main`.
