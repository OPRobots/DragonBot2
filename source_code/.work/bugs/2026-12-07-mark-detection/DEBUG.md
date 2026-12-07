---
id: 2026-12-07-mark-detection
date: 2026-12-07
type: bug
status: cerrado
branch: fix/mark-detection
base_branch: main
base: 35f87f422826
commit: d069a70
---

# Bug: detección intermitente de marcas derechas START/END

## 1. Síntoma

Intermitente, solo en carrera; perfil `SPEED_EXPLORE` (2000 mm/s). Hay
power-cycle / hard reset antes de cada intento. A mano por la pista no falla
(en menú no se ejecuta la FSM si la carrera no está armada).

| Modo de fallo | Observación |
|---|---|
| START perdido | La vuelta arranca en verde al pasar por END; no hay verde en START. |
| END ignorado | START se detecta bien (verde), END no termina la vuelta y el robot para después de volver a pasar por START. |

Esperado: primer flanco derecho = START (verde, entra en EXPLORE); siguiente
flanco derecho = END (rojo, ENDING).

## 2. Diagnóstico (único)

**Causa principal — la cinta de marca armaba la ventana de bloqueo.** Mientras
`|mm − crossing_intersection_avg_mm| < 125`, `mark_sensors_update_status()`
fuerza `mark_sensor_left/right = false` (`src/sensors.c:617-623`). La cinta de
marca (49,5–89,5 mm del eje) y el array de línea (95 mm, ±47,5 mm) se solapan lo
suficiente para que el ensanche del cruce incluyera el tramo de la cinta y
armara el guard justo en START/END. La captura con thr 1/2 lo demuestra: el END
cruza el umbral (m2 2040<3197, m3 1073<2577) y el flag sigue a 0; los dips
derechos de 2776/2987/3184 mm (bilaterales) y 3760/4179/4665 mm (unilaterales)
coinciden con la ventana. Fix `8acdd6c`: el ensanche cuenta solo los 16 sensores
centrales (excluye 4 por lado), de modo que la cinta no arma el guard.

**Factor secundario — umbral de marca demasiado exigente.** Con `min+2/3` el
END quedaba por debajo del umbral efectivo (m3 mín 1925; thr≈2759 en la captura
inicial). Se bajó a `min+1/2` (`mark_sensor_thr()`, `src/sensors.c`), que se
recalcula al cargar la EEPROM y no depende del thr guardado.

Descartes que siguen en pie: pisado de fase (corregido y el fallo persistía),
debounce/latch (la marca dura ≈9,5 ms a 2000 mm/s), estado de marcas sin reset
(power-cycle antes de cada intento) y caída de alimentación (batería 11,18–12,12 V;
END 11,68 V ≈ START2 11,64 V).

## 3. Evidencia

### Captura thr 2/3 (`gate-stopped-on-start-mark.log`)

3055 muestras de marca a 500 Hz, 6,108 s, mm 0→10543, fase 1→5; cubre START,
END y el 2.º START. END a 9798–9814 mm: 0 flags, m3 mín 1925 (más somero que
los que disparan, 1263/852). `mark_right` bajó a 0 en 231 mm y siguió a 0 hasta
10286 mm. Dips derechos profundos en 3814 y 4717 mm sin flag.

### Captura thr 1/2 (`gate-thr-half.log`)

2885 registros válidos de 3011 líneas (103 concatenadas por el volcado serie),
500 Hz, mm 0→10441, fases 1→5; thr2=3197, thr3=2577. START 153–180, END
9704–9724, START2 10192–10216. El END cruza ambos umbrales y aun así el flag es
0: el bloqueo es la ventana de cruce, no el umbral. Dips derechos ≥2 muestras: 9;
22 de 1 muestra rechazados por debounce. El guard activo sobre el pulso retrasa
el fin del pulso ~16 mm y recorta ~100 mm de los 125.

Conclusión: hacían falta las dos correcciones. El umbral 1/2 solo no habría
desbloqueado el END (el guard seguía activo); el recorte del ensanche solo no
habría dejado margen suficiente al END (1925 vs thr 2/3≈2759).

## 4. Implementado

- Flanco en `mark_sensors_update_status()` (1 kHz): debounce 2 muestras, holdoff
  50 mm, contadores y `mark_sensors_reset_status()` desde `robotracer_start()`.
- `robotracer_loop()` compara el contador de flancos (`robotracer.c:9-15`);
  `last_mark_right_edges` se asigna al contador (un flanco cuenta una vez).
- Umbral de marca a `min + 1/2·(max−min)`; se recalcula en `sensors_load_eeprom()`
  y ya no se persiste `DATA_INDEX_MARK_SENSORS_THR`.
- Cruces: el ensanche cuenta solo los 16 sensores centrales (4…19).
- Log de marcas en SRAM a 500 Hz (`sys_tick.c:30`) **desactivado en carrera**;
  la llamada `robotracer_log_mark_sample()` queda comentada para capturas
  puntuales. Se retira el getter huérfano `get_mark_sensor_left_edges()` y los
  estáticos de ISR pasan a `volatile`.

## 5. Waiver

Decisión del usuario (2026-12-07): se acepta la validación en pista del fix de
cruces (el problema ya no se reproduce) sin captura adicional posterior al fix.
El resto de criterios de banco del review quedan cubiertos por esa validación;
no se añade instrumentación nueva. El log de marcas no debe quedar activo en
carrera.
