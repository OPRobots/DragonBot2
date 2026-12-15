# MANIFEST — rtmap_dashboard F2 — S2 (exotic)

> Revalidación offline desde raw existente (sin robot) con `tools/bench/S2.sh`.
> Commit: `43f0b1f` · Fecha: 2026-12-15T17:45:03+01:00
> Resultado: **PASS** — F2 cerrada (S2 pass; S1 waiver usuario 2026-12-15).

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| S2 | `python3 tools/robotracer_overlay.py --from-file evidence/dashboard/rtmap/F2/S2/exotic-20261215-164454-raw.txt --track exotic --split --png --output-dir evidence/dashboard/rtmap/F2/S2` | `43f0b1f` | `82bdbc45403016459ac7c3a7f35adae1` | PASS | `exotic-20261215-174446.txt` `exotic-20261215-174446-overlay.svg` `exotic-20261215-174446-dashboard.svg` `exotic-20261215-174446-dashboard.png` `exotic-20261215-164454-raw.txt` `exotic-20261215-174446-panels/` |

## Verificación

```text
python3 tools/robotracer_overlay.py --verify-artifacts evidence/dashboard/rtmap/F2/S2/exotic-20261215-174446.txt evidence/dashboard/rtmap/F2/S2/exotic-20261215-174446-overlay.svg --min-rows 100 --dashboard evidence/dashboard/rtmap/F2/S2/exotic-20261215-174446-dashboard.svg --split-dir evidence/dashboard/rtmap/F2/S2/exotic-20261215-174446-panels --png
VERIFY: PASS (50 checks, rows=1941)
```

- Dashboard combinado: `exotic-20261215-174446-dashboard.svg` (17 paneles con
  barómetro + 3 `rtmap-*`: `rtmap-map`, `rtmap-profile`, `rtmap-sectors-table`;
  sin `rtmap-sectors-bars`; `data-rtmap=valid`, `data-rtmap-points=921`,
  `data-rtmap-sectors=26`, `data-rtmap-table-rows=26`,
  `data-rtmap-warnings=heading_mismatch`); SVG 1 449 737 B y PNG 2 057 481 B,
  ambos ≤20 MiB; sin `nan`.
- Split: `exotic-20261215-174446-panels/` con 17 SVG (3 `rtmap-*`, sin barras),
  sin PNG por panel (`--png` genera solo el PNG combinado; `--png-split` opt-in).
- `run.txt` refleja el commit final `43f0b1f` y su `git status --short (inicio)`
  está limpio (generado sobre árbol limpio antes de escribir la evidencia).
- Raw fuente conservado: `exotic-20261215-164454-raw.txt` (MD5
  `11503caf2bc12fab4efd508c0538de48`). La captura real original terminó
  (7930 líneas, 1941 filas, `stop=idle`); el Ctrl-C cortó únicamente el render
  `--split` (`rc=130`), por eso se revalidó desde el raw sin recapturar. El set
  antiguo de 18 paneles (con `rtmap-sectors-bars`) se retiró conservando el raw.
- Progreso de render por stderr (`# dashboard,stage=combined`,
  `# dashboard,stage=split,panel=N/17,name=...`, `# dashboard,stage=done`)
  visible en consola y guardado en `run.txt`. Revalidación completa en host:
  ~17 s (lectura, dashboard combinado, 17 SVG y verify), sin PNG de split.
- **Waiver overlay:** el usuario acepta el `quality=fail` del overlay (D33) por
  odometría sin afinar y arranque/parada en START/END, igual que en
  `debug_dashboard`; el criterio S2 del dashboard sigue `pass` con 17 paneles.
- `heading_mismatch`: bug de firmware **aparte**, no corregido en esta rama
  (fuera de alcance). No es solo redondeo: la cabecera declara
  `heading_mrad=122121`, mientras la suma de `heading_ddeg` de los 26 sectores es
  6997 deci-grados = 699.7° ≈ 12212 mrad (escala ~10x). El firmware convierte
  `heading_change_ddeg` con `1800/PI` (`src/robotracer_map.c:160`) y lo suma
  (`:187`), pero la cabecera aplica `PI/180*1000` en vez de `PI/1800*1000`
  (`src/robotracer_map.c:198`). Se documenta aquí y queda visible en
  `data-rtmap-warnings` y el resumen; `verify` lo acepta como aviso informativo.
- S1 (OPR) queda `waived` por decisión explícita del usuario (2026-12-15), sin
  captura ni manifiesto S1. Este script no modifica firmware.
