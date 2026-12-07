# MANIFEST — detección de marcas START/END (bug 2026-12-07-mark-detection)

> Evidencia del bug `fix/mark-detection`. `workspace.py evidence --check` no
> soporta bugs (`assert feature is not None`), así que este manifiesto se
> mantiene a mano con el mismo formato que las features.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| T-GATE | `./tools/gate.sh -t clean && ./tools/gate.sh` | `d069a70` | `8a48fe007257261dc7971bb89c7fc647` | `SUCCESS`; RAM 7212 B / Flash 58760 B; 1 warning preexistente (`bmp280_write_reg` sin uso) | `gate.log` |
| T-MARK-THR-2/3 | captura serie `DEBUG_SRAM` (volcado `LOG_MACROARRAY`), 500 Hz | `3ce94c3` | `a749637984a310e854c1445ac775b235` | END sin flag: el raw cae por debajo del thr 2/3 y la ventana de cruce lo silencia | `gate-stopped-on-start-mark.log` |
| T-MARK-THR-1/2 | captura serie `DEBUG_SRAM` (volcado `LOG_MACROARRAY`), 500 Hz | `ced2df6` (working tree, cabecera `mrk_left`) | `e423183eae0d3d190e702f522052c97c` | END cruza el thr 1/2 (1073<2577, 2040<3197): el `mark_right=0` lo produce el guard de cruce de 125 mm | `gate-thr-half.log` |

## Notas

- T-GATE es el run limpio del último commit de código (`d069a70`); el
  `gate.log` anterior era incremental y previo al fix de cruces.
- Las capturas son **previas** al fix `8acdd6c` (ventana de cruce). No hay
  captura posterior: ver `## Waiver` en `DEBUG.md` (validación en pista).
- `gate-thr-half.log`: 2885 de 3011 líneas son válidas; 103 líneas del volcado
  serie llegan concatenadas y se descartan al filtrar por número de columnas.
- MD5 de los ficheros de captura tal como están versionados; se recalculan y
  verifican con `md5sum evidence/mark-detection/*.log`.
