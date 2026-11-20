# DragonBot2

- **Project root:** este directorio (`source_code`). Contiene `.work/` y es donde se abre OpenCode.
- **Workspace de trabajo:** `.work/README.md`.
- **Base branch:** `main`.

## Gate

Ejecuta desde `source_code`:

```bash
~/.platformio/penv/bin/pio run
```

Si `pio` está en el `PATH`, `pio run` es equivalente. El gate exige compilación limpia; no hay suite de unit tests.

## Verificación

- Para firmware/hardware, la evidencia válida es compilación + log de banco/pista + reproducción determinista o aserción sobre log.
- No declares “done” sin pegar la salida del gate y, en T1/T2, pasar el review.
- No edites `.pio/` ni ficheros generados.
- Mantén `.work/INDEX.md` y `.work/adr/README.md` regenerados; no resuelvas sus conflictos a mano.
