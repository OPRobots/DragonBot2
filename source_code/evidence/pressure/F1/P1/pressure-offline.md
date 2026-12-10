# Análisis offline de presión compensada — P1 (F1)

> Fuente: `evidence/pressure/F1/P1/capture.txt` (F1 `8986fca`, OpenOCD
> autónomo, 2026-12-10). Sin tocar firmware ni hardware.
> Coeficientes de `BMP CAL`: t1=28301 t2=26327 t3=50 p1=37460 p2=-10548
> p3=3024 p4=7674 p5=-240 p6=-7 p7=15500 p8=-14600 p9=6000.
> Fórmulas integer de Bosch (BST-BMP280-DS001-26 §3.11.3), presión en Q24.8
> (`Pa = p_q24_8 / 256`). División entera truncada hacia cero, como en C.

## Ventanas

| Ventana | Criterio | n | t (ms) |
|---|---|---|---|
| OFF | todos los `fan=0` antes del escalón | 39 | 11273–13211 |
| ON estable | últimos 5 s de `fan=20` | 99 | 17189–22187 |

No se usa la rampa de 13,2–17,2 s: allí la presión aún se está asentando.

## Resultado

| Ventana | n | P media (Pa) | σP (Pa) | T media (°C) | σT (°C) | ΔP vs OFF (Pa) |
|---|---|---|---|---|---|---|
| OFF (`fan=0`) | 39 | 102331.13 | 0.73 | 35.61 | 0.00 | 0 |
| ON estable (`fan=20`) | 99 | 101602.79 | 18.23 | 34.76 | 0.13 | **−728.34** |
| ON con `t_fine` de OFF | 99 | 101748.83 | 4.61 | 34.76 | 0.13 | **−582.30** |

- `t_fine` medio: OFF 182306, ON 177963 (el ventilador enfría ~0,85 °C).
- **ΔP = P_ON − P_OFF = −728,34 Pa** (la presión baja con el ventilador).
- Con la definición del contrato `ΔP = P_ambiente − P_cavidad`, el resultado es
  **+728,34 Pa** de succión.
- La temperatura explica **−146,04 Pa (20,1 %)** del Δ; a `t_fine` constante
  quedan **−582,30 Pa (79,9 %)** de caída real de presión. No es un artefacto
  térmico: el signo y la mayor parte de la magnitud son presión.

## Unidades (A = 38,25 cm², g = 9,80665 m/s²)

| ΔP | hPa | mmH2O | gramos |
|---|---|---|---|
| Full (P_ON − P_OFF) | −7,283 | −74,27 | −284,1 |
| Solo presión (`t_fine` OFF) | −5,823 | −59,38 | −227,2 |
| Solo térmico | −1,460 | −14,89 | −57,0 |

Con el signo de succión del contrato: **+7,28 hPa, +74,3 mmH2O, +284 g**
nominales (el área aún no está calibrada; F3).

## Dirección del raw y criterio P1

`adc_p` medio: OFF 323032,56 → ON estable 326438,67 (**+3406,1 counts** en esta
ventana de 5 s; el harness con la ventana del contrato, 137 muestras, da
+3416,7). Esto es coherente con la fórmula: la presión compensada empieza por
`1048576 − adc_P`, así que **el código raw sube cuando la presión baja**. El
criterio P1 antiguo («media `adc_p` ON < OFF») estaba invertido; el contrato
corregido usa `|Δadc_p|` con ventana estable y esta captura se reanalizó sin
repetir banco. F2 validará la dirección real con la presión compensada
(`p_pa`/ΔP).

## Coherencia atmosférica y sospecha de escala

- `P_OFF = 102331,13 Pa = 1023,31 hPa`. Está en el límite alto del rango
  esperado (950–1020 hPa), pero no es absurdo ni <900 hPa.
- Si el robot estuviera a ~650 m (Madrid), la presión local sería ~940 hPa y
  este valor quedaría ~80 hPa alto; conviene verificar altitud/referencia. No
  hay indicios de byte order ni de máscara: `adc_t` (562840–566264) y `adc_p`
  (323020–326504) están en rango de 20 bits, ningún sample vale `0x80000`
  (0 descartes) y la respuesta al ventilador es estable y coherente.
- La temperatura de 35,6 °C sugiere sensor/electrónica calientes; no afecta a
  la conclusión (el término térmico es el 20 % y ya está separado).

## Veredicto

**El Δ es real (succión), no un artefacto térmico.** No se sostiene la
hipótesis de plenum presurizado: la presión compensada cae 728 Pa con el
ventilador al 20 %, y 582 Pa de esa caída sobreviven al eliminar el cambio de
temperatura. El FAIL original de P1 fue del **criterio de dirección**, ya
corregido a magnitud; la captura se reanalizó y P1 pasa sin repetir banco.

## Reproducción

Script offline (no versionado, ejecutado desde `source_code`): parsea las líneas
`BMP t=... adc_t=... adc_p=... fan=N`, aplica `t_fine` y la compensación
integer, y promedia OFF (39) y ON estable (99). Los valores de la tabla son la
salida directa; los redondeos son de presentación.
