# MANIFEST — rtmap_dashboard F1 — R2 (dashboard)

> Evidencia host de `tools/plot_debug_dashboard.py`. Commit: `0af6539`.
> Resultado: **PASS** — `plot_debug_dashboard self-test: PASS (212/212)`.

| Test | Comando | Commit | MD5 | Resultado | Ficheros |
|---|---|---|---|---|---|
| R2 | `python3 tools/plot_debug_dashboard.py --self-test` | `0af6539` | `5a12a1aa71b86eaae007617e9287ae00` | `plot_debug_dashboard self-test: PASS (212/212)`; 13 paneles, sección, mapa/profile/barras/tabla, fallback sin puntos con `theta (deg)`/`omega (rad/s)`, solo puntos con 2 paneles, cabecera corrupta sin excepción, 18 paneles con barómetro, cap 64, split completo, decimación, tema/leyendas, sin RTMAP intacto | `run.txt` |

## Notas

- Incluye `data-rtmap=valid/absent`, sin `nan`, contraste de la paleta RTMAP,
  13 SVG+13 PNG en split, `… 6 más` con 70 sectores y resolución completa en split.
- MD5 de R2 = `md5sum evidence/dashboard/rtmap/F1/R2/run.txt`.
