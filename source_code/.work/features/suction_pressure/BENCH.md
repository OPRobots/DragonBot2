# BENCH — Presión de succión (BMP280)

> Rama: `feat/suction_pressure` · Base: `main@6cbd4b26` · Actualizado: 2026-12-10
> Tarjeta de pruebas vigentes: una fila por prueba y un comando por fila.
> El resultado vive en el `MANIFEST.md` de cada test, no aquí.
> La evidencia se guarda en `source_code/evidence/pressure/`, no en
> `.work/features/suction_pressure/evidence/`.

## Host / offline

| ID | Criterio | Comando | Esperado | Evidencia | Estado |
|---|---|---|---|---|---|
| H1 | Gate F1 | `./tools/gate.sh` | `SUCCESS` | [gate](../../../evidence/pressure/F1/gate.txt) | pass |
| H2 | Self-test F1 (parser/asserts raw) | `python3 tools/bench/_pressure_bench.py --self-test` | `PASS` | [host](../../../evidence/pressure/F1/host.txt) | pass |
| H3 | Gate F2 | `./tools/gate.sh` | `SUCCESS` | [gate](../../../evidence/pressure/F2/gate.txt) | pass |
| H4 | Self-test F2 (vector datasheet, unidades, cero demo) | `python3 tools/bench/_pressure_bench.py --self-test` | `PASS` | [host](../../../evidence/pressure/F2/host.txt) | pass (78/78) |
| H5 | Gate F3 | `./tools/gate.sh` | `SUCCESS` | [gate](../../../evidence/pressure/F3/gate.txt) | pass (91 compilaciones) |
| H6 | Self-test F3 (harness + plot + scale) | `python3 tools/bench/_pressure_bench.py --self-test && python3 tools/plot_suction_curve.py --self-test && python3 tools/bench/_pressure_scale.py --self-test` | `PASS` | [host](../../../evidence/pressure/F3/host.txt) | pass (115/115 + 9/9 + 15/15) |

## Bench

| ID | Criterio | Comando | Esperado | Evidencia | Estado |
|---|---|---|---|---|---|
| P1 | F1: \|Δadc_p\| con ventilador y timing | `tools/bench/P1.sh` | \|Δadc_p\| = \|media ON estable − media OFF\| ≥5σ OFF y ≥20 counts; sin dirección (raw↑=P↓); ventana ON sin rampa; SPI ≤25 µs; update ≤60 µs; `BMP OFF` | [P1](../../../evidence/pressure/F1/P1/MANIFEST.md) | pass (\|Δ\| 3416,7 counts; 5 s offline +3406,1; σ OFF 3,56; SPI 14,8 µs; update 15,2 µs) |
| P2 | F2: cero de demo, OFF estable, unidades y ΔP | `tools/bench/P2.sh --cooldown 180` | A sin cero manual + B con `BMP ZERO`; `P_demo0` = última `p_pa` de los 2 s `fan=0`; \|mean(P_demo0−p_pa)\| ≤2 Pa y σ≤1 Pa en esa ventana; ΔP_ON estable ≥5 Pa y >5σ OFF; deriva boot/manual→demo informativa; coherencia ≤1 %; `p_pa` vs Python ±0,5 Pa; timing | [P2](../../../evidence/pressure/F2/P2/MANIFEST.md) | **pass**: A P_demo0 102204,30 Pa, off 0,94 Pa (σ 0,83), ΔP_on 716,19 Pa; B P_demo0 102148,62 Pa, off 1,54 Pa (σ 0,82), ΔP_on 709,30 Pa; deriva A/B −12,64/−8,78 Pa; unidades ≤0,001 %; g esperado A_eff 272,6/270,0 (pre-D15 279,3/276,7); p_pa ≤0,009 Pa; SPI 14,9/upd 19,9 µs |
| P3 | F3: barrido 0–20 % y curvas (autónomo) | `tools/bench/P3.sh` | niveles 0/5/10/15/20; monotonía `ΔP_{i+1}≥ΔP_i−max(1 Pa,2σ_i)`; `ΔP(20)≥ΔP(5)`; `\|mean ΔP(0)\|≤2 Pa` (8 s) y `σ(0)≤1 Pa` (2 s); deriva 0 % informativa; coherencia mmH2O/g ≤1 % (g con A_eff); `BMP OFF`; SPI≤25/update≤60 µs; PNG/CSV | [P3](../../../evidence/pressure/F3/P3/MANIFEST.md) | **pass (reanálisis)**: σ(0, 2 s)=0,84 Pa (8 s 1,30 informativa); mean ΔP(0, 8 s)=1,09≤2; niveles 0/132,76/388,96/640,37/916,84 Pa; ΔP(20) 916,84; g(20)≈349 con A_eff (357,6 era A_nom); deriva 0 % −0,22 Pa/s; unidades 0,004 % (5–20) y 0,00 Pa (0 % abs); SPI 14,9/upd 19,9 µs; PNG/CSV; 980 muestras; repetición 8/8 |
| P3-scale | F3: calibración con báscula/fuerza (humano) | `P3.sh --scale …` | `m_succ=|m0−m20|` o `--m-succ`; `g_presión` nominal (A_nom); `A_eff=A_nom×m_succ/g_presión`; `\|A_eff/A_nom−1\|≤0,10`; firmware A_eff | [scale](../../../evidence/pressure/F3/P3/scale.txt) | **pass**: pull 349 g (sin peso robot), g_presión nominal 357,605254 g, A_eff 37,3296 cm², ratio 0,9759 (2,4 %); D15: firmware A_eff; A_nom referencia |

P1/P2/P3 necesitan robot físico; P3-scale además báscula. Un test `host` no
evidencia un criterio `bench`: sin robot, la fila queda `pendiente`/`bloqueada`,
nunca `pass`. Los umbrales y la ventana salen del contrato (`ROADMAP.md` §5.8/§5.9),
no de lo observado.

Estado 2026-12-10: feature **CERRADA**. P1/P2/P3/P3-scale **PASS**; P3 σ0 0,84,
mean 1,09, niveles 0/132,76/388,96/640,37/916,84 Pa; P3-scale 349 g, A_eff
37,3296, ratio 0,976. D15 en firmware; A_nom referencia; 20 %≈349 g (no 357,6).
Review final pass-with-findings; findings D15 cerrados en `89fc06e`.

## Procedimiento

### Host / offline

1. `./tools/gate.sh | tee evidence/pressure/<fase>/gate.txt`; debe salir
   `SUCCESS`.
2. `python3 tools/bench/_pressure_bench.py --self-test | tee evidence/pressure/<fase>/host.txt`;
   debe salir `PASS` (incluye el vector de la datasheet y los casos P1/P2/P3).
3. Rellenar el `MANIFEST.md` de la fase con gate, self-test y banco.

### P1 — F1 (robot, sin báscula)

1. Flashea el build de F1; robot sobre superficie plana, falda montada, motores
   parados y ventilador desconectado de cualquier consigna de carrera.
2. `tools/bench/P1.sh --dry-run` imprime los pasos; después `tools/bench/P1.sh`
   (puerto por defecto `/dev/ttyACM0`, 115200 8N1).
3. Cuando el script diga `READY`, haz power cycle. Espera `BMP INIT`, `BMP CAL`
   y `BMP CFG`.
4. Boot: tras power cycle el firmware queda en `sensors_calibration(false)`
   esperando MODE (`src/sensors.c:187`); pulsa MODE >50/<200 ms y repite a los
   ~5 s (`src/sensors.c:390`) hasta el menú de carrera.
5. CONFIG: MODE >200 ms; `menu_run_handler()` devuelve la pulsación larga
   (`src/menu_run.c:147-160`) y `menu_handler()` entra en MENU_CONFIG
   (`src/menu.c:25-29`).
6. DEBUG: con `valueConfig[1]=0`, un toque corto de MODE (>50/<200 ms) cambia a
   DEBUG (`src/menu_configs.c:98-112`); un solo toque.
7. Valor 9: el encoder izquierdo genera UP cada 10 mm (`src/buttons.c:27-33`,
   `src/menu_configs.c:119-121`); gira ~10 mm y suelta 9 veces; `INFO_LED_D`
   (`include/leds.h:23`). El 11 vuelve a 0.
8. SELECT corto (>50 ms) activa debug (`src/debug.c:140-155`): `BMP DEMO fan=0`,
   2 s parado y 8 s a `fan=20`; no toques el robot.
9. SELECT otra vez: `BMP OFF` y fan 0 (`src/debug.c:91-99`); con `valueConfig=0`,
   MODE largo vuelve a MENU_RUN.
10. El script para en `BMP OFF` y analiza; si falla `BMP OFF`, `|Δadc_p|` <5σ/20
    counts o timing, revisa montaje/SPI. `adc_p`↑=P↓; F2 valida con `p_pa`/ΔP.

> Runbook validado por emulación el 2026-12-10: [runbook-check.txt](../../../evidence/pressure/F1/runbook-check.txt) y captura [P1-runbook](../../../evidence/pressure/F1/P1-runbook/MANIFEST.md). El pulso físico del encoder (10 mm) no se ejercita: se emula `left_total_ticks`.

### P2 — F2 (robot, sin báscula)

1. Repite P1 1–3 con F2; `--cooldown 180` entre pasadas.
2. **A (cero automático de demo):** plano, power cycle, P1 4–8; sin modo cero.
   Demo: 2 s `fan=0` (`P_demo0`) + `BMP ZERO src=demo` + 8 s `fan=20` + 0 % al
   salir; SELECT y `BMP OFF`.
3. **B (`BMP ZERO` antes de la demo):** levantado/fan=0, valor 10 y SELECT →
   `BMP ZERO src=manual`; **SELECT para salir del modo 10** (`BMP OFF`), plano,
   valor 9 y SELECT; demo 2 s `fan=0` (`P_demo0`) + `BMP ZERO src=demo` + 8 s
   `fan=20` + 0 % al salir; SELECT y `BMP OFF`.
4. P2.sh calcula `P_demo0` (última `p_pa` de 2 s), `off_delta=|mean(P_demo0−p_pa)|
   ≤2 Pa` y `σ≤1 Pa`, `ΔP_ON` estable ≥5 Pa y `>5σ OFF`, deriva
   baseline/manual→demo informativa, unidades/Python/timing. A sin manual; B
   manual+demo (`capture_auto.txt`/`capture_zero.txt`). Si `off_delta` falla, no
   bajes el umbral. F3 reutilizará `P_demo0`.

### P3 — F3 (robot en fuente; sin báscula)

1. Flashea F3; robot plano, falda montada. Modo 11 (valor 11; LEDs A–E) como
   en P1 4–8; barrido 0/5/10/15/20 %, 10 s por nivel; no superes 20 %.
2. `tools/bench/P3.sh` captura y `tools/plot_suction_curve.py` genera PNG/CSV;
   valida niveles, STEP/STEP END, monotonía, 20≥5, `|mean ΔP(0)|≤2` (8 s),
   `σ(0)≤1` (2 s), deriva 0 % informativa, unidades, `BMP OFF` y timing. La
   captura existente se reanaliza; repeat-check 8/8 (11 repite; demo 9 fan 0).

### P3-scale — báscula (humano)

1. Robot plano sobre báscula rígida, falda sellando, cable de alimentación sin
   tensión mecánica. Entra en modo 11 (valor 11; LEDs A–E) como en P1 4–8.
2. SELECT: barrido 0–20 %, 10 s/nivel; `m0` en los últimos 3 s del tramo 0 % y
   `m20` en los últimos 3 s del 20 %; fan máximo 20 %; al final `BMP STEP END`/
   `BMP OFF` y SELECT. **Pull:** dinamómetro al 20 %, `--m-succ <g> --method pull`.
3. `tools/bench/P3.sh --scale --m0 <m0> --m20 <m20> --csv
   evidence/pressure/F3/P3/suction_curve.csv --a-nom 38.25 --write` calcula
   `m_succ=|m0−m20|`, `g_presión` nominal (A_nom; ≈357,6 g), `A_eff=A_nom×
   m_succ/g_presión`, PASS/FAIL `|ratio−1|≤0,10`; signo invertido → abs; no uses `g` A_eff.
4. Si PASS, registra `A_eff` en ROADMAP/BENCH y `P3/scale.txt`; si FAIL, revisa sellado/medida sin bajar el criterio. **P3 no cierra hasta este paso.**

### Evidencia

- Test: `evidence/pressure/<fase>/<ID>/MANIFEST.md` + `capture.txt` +
  `summary.txt` + `run.txt`.
- Fase: `evidence/pressure/<fase>/MANIFEST.md` con gate, self-test y banco.
- Manifiesto: `Test | Comando | Commit | MD5 | Resultado | Ficheros`.
