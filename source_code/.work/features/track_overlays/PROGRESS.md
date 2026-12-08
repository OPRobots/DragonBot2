---
feature: track_overlays
phase: F2
phase_name: "Captura real en banco (waived)"
branch: feat/track-overlays
base_branch: main
base: 93a1ceb
status: feature cerrada (F1–F1d pass; F2 waiver); squash a main
updated: 2026-12-08
---

# PROGRESS — Overlays SVG de odometría sobre las pistas

## Ficha

- **Qué:** cadena de overlays de odometría: ingesta/filtro del volcado SRAM, `.txt` + overlay SVG con panel de trazas/métricas/CALIDAD y pistas opr/exotic; F1–F1d `pass`, F2 cerrada por waiver.
- **Hecho cuando:** G9–G12; `--verify-artifacts` valida CALIDAD y `f43e-track-opacity` en ambas pistas; evidencia en `F1d/`.
- **No incluye:** `render_plot`, captura/filtro/nombres/`.txt`, métricas de `reconstruct_track_line.py`, evidencia F1/F1b/F1c y F2.

## Hecho

- [x] F1 cerrada (`pass` en `de35f0d`; docs `0506dc5`).
- [x] F1b cerrada (`pass` en `bb14e28`; docs `d0e7408`).
- [x] F1c cerrada (`pass` en `d20ebbc`; docs `93a1ceb`); detalle en `HISTORY.md`.
- [x] F1d definida en `ROADMAP.md` §5.11 (D17–D19) y `BENCH.md` (G9–G12).
- [x] F1d implementada: CALIDAD×4, 3 trazas, style `f43e-track-opacity`, cabecera simple, `quality=` en stdout y verify/self-test nuevos.
- [x] Ajustes de layout: sin resumen/nota/pie visibles, `data-d33` oculto, gaps de sección, `PANEL_MIN_HEIGHT_MM=1520` y fila `ajuste línea/pose`.
- [x] Legibilidad: `PANEL_SECTION_GAP_MM=64`, `PANEL_PAD_MM=48`, `MÉTRICAS` y etiquetas/descripciones con tildes.
- [x] Anti-solape: valor `L / P mm` con `data-width`, umbral en `x+600`, check `panel_no_overlap` y `quality=` documentado en §5.11.
- [x] Re-review F1d `pass` (`f0596d1`, head `5e7db0d`); F1d cerrada, F2 pendiente.
- [x] F2 cerrada por **waiver del usuario** (2026-12-08): S1/S2 no ejecutados; validación offline con `exotic-20261208-020559.txt` (1043 filas) y layout F1d; sin `tools/bench/*.sh`.

## Evidencia F1d

- [`host.txt`](../../../evidence/overlays/F1d/host.txt) — G9+G10: `self-test PASS (74/74)`, `VERIFY: PASS (host)`.
- [`e2e.txt`](../../../evidence/overlays/F1d/e2e.txt) + `G11/` — G11: `VERIFY: PASS (e2e)`, 2 `.txt` + 2 overlay; `exotic-20261208-025537*` y `opr-20261208-025539*`.
- [`gate.txt`](../../../evidence/overlays/F1d/gate.txt) — G12: `SUCCESS`.
- [`MANIFEST.md`](../../../evidence/overlays/F1d/MANIFEST.md); `workspace.py evidence track_overlays --check` → `evidence: ok`.
- F1/F1b/F1c históricas intactas.

## Siguiente

1. Revisión final de la feature y merge a `main` (con confirmación explícita).

## Bloqueos

- Ninguno. F2 cerrada por waiver del usuario; no hay nueva puesta en pista.

## Enlaces

- Contrato F1d: `ROADMAP.md` §5.11. Estable F1/F1b: `DESIGN.md`. Banco: `BENCH.md`.
- Fases: `PHASES.md`. Reviews: `reviews/2026-12-08-F1c.md`, `reviews/2026-12-08-F1d.md`. Evidencia: `source_code/evidence/overlays/`.
- Commits F1: `8cc5866`, `b0bc625`, `de35f0d`, `0506dc5`. F1b: `ac08c68`, `429f2bc`, `f7f3f4d`, `bb14e28`; docs `d0e7408`. F1c: `99494bf`, `f04079f`, `30128ec`, `d20ebbc`; docs `93a1ceb`. F1d: `8bb98f6`, `b13f2cd`, `9d63749`, `6e25879`, `5e7db0d`, `f0596d1`.
