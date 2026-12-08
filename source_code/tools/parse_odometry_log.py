#!/usr/bin/env python3
"""Parser y analizador del log de odometria del DragonBot2.

Lee la salida de texto del volcado SRAM (menu config -> DEBUG -> volcado) y:

  - Extrae los campos del log.
  - Imprime un resumen (duracion, distancia, paso entre muestras, rumbo, slip,
    bias, deriva).
  - Grafica la trayectoria x/y, el rumbo, las velocidades y el offset de linea
    (si esta disponible).
  - `--assert-f20b` compara EKF vs encoder/gyro sobre una vuelta mapeada
    (F2.0b): escala EKF/encoder, rumbo EKF vs gyro vs encoder, separacion
    estimada, line_offset y huecos del log. Los umbrales salen del ROADMAP
    (D33: `scale <= 1.04`, `error_end <= 500 mm`), no de la captura.

Formatos aceptados
------------------
Log ligero (SRAM_TYPE_ODOMETRY), una muestra cada LOG_DISTANCE_MM (10 mm en el
perfil normal):
  t,pos_x,pos_y,angle,linear_speed,angular_speed,line_offset,slip

Log completo (SRAM_TYPE_ODOMETRY_DEBUG), una muestra cada LOG_DISTANCE_MM
(5 mm en el perfil debug):
  t,left_speed,right_speed,angular_speed,left_mm,right_mm,pos_x,pos_y,angle,
  linear_speed,encoder_omega,encoder_v,gyro_rate,gyro_bias,slip,dt,line_offset,
  var_x,var_y,var_theta,slip_fast

El volcado del menu imprime tambien bloques de control (ligero y completo);
este parser los ignora y procesa solo los bloques de odometria. Si hay varios
bloques de odometria (p. ej. ligero y completo en el mismo fichero), se
analizan por separado. Tambien acepta el formato antiguo, que repetia
`clave=valor` en cada linea.

Uso:
  python3 parse_odometry_log.py odom_log.txt
  python3 parse_odometry_log.py odom_log.txt --csv odom_clean.csv
  python3 parse_odometry_log.py odom_log.txt --no-plot
  python3 parse_odometry_log.py <volcado> --assert-f20b --json <informe.json>
  python3 parse_odometry_log.py <volcado> --segment --assert-f20b \
      --wheel-separation-mm 125.79 --json <informe.json>

`--assert-f20b` exige el bloque de odometria completo (debug), con muestras
cada LOG_DISTANCE_MM_DEBUG; el bloque ligero solo sirve para el resumen.

`--segment` analiza un tramo (p. ej. O1 desde START hasta despues de las
primeras curvas) aunque el mapa no se haya finalizado: no exige ventana
START->END y valida la continuidad por **paso de distancia** (el log se
muestrea por distancia, no por tiempo). La separacion de ruedas puede venir del
mapa o de `--wheel-separation-mm` (valor calibrado); si no se conoce, el check
`encoder_heading` queda en `n/a` y no invalida el segmento. En modo segmento se
recorta el reset de START del firmware (`|pos| > 50 mm` seguido de
`|pos| < 10 mm`): las muestras pre-START y el salto de ~200 mm no entran en la
distancia EKF (F4.3d/H1).
"""

import argparse
import json
import math
import os
import sys
from collections import defaultdict
from pathlib import Path


# Campos numericos que puede contener un log de odometria.
FIELDS = [
    "t", "left_speed", "right_speed", "angular_speed", "left_mm", "right_mm",
    "pos_x", "pos_y", "angle", "linear_speed", "encoder_omega", "encoder_v",
    "gyro_rate", "gyro_bias", "slip", "dt", "line_offset", "var_x", "var_y",
    "var_theta", "slip_fast",
]

# Campos minimos para aceptar un bloque como log de odometria.
REQUIRED = ("pos_x", "pos_y", "angle")

# Un hueco mayor que esto invalida la integracion entre muestras: el log se
# partio (ring lleno, volcado truncado...). El resumen y F2.0b integran por
# segmentos y reportan la cobertura; no se integra a traves del hueco.
MAX_GAP_MS = 50.0

# F2.0b: umbrales del contrato (D33), no derivados de la captura. La escala
# del mapa exige <= 1.04; un error de rumbo constante que produzca 500 mm de
# residuo en END sobre la vuelta de referencia vale
# asin(500 / lap_mm). Se calcula con el SVG; el valor de reserva es el de la
# pista actual (lap = 10819.7 mm).
F2_MAX_END_ERROR_MM = 500.0
F2_MAX_SCALE = 1.04
F2_MAX_HEADING_DEG_FALLBACK = 2.65
LINE_CLIP_OFFSET = 999
LINE_CLIP_MAX_FRAC = 0.02
# F4.3d/H1: el reset de START pone la pose a 0 al armar la carrera. Se detecta
# como un salto de |pos| grande a casi cero; el umbral sale del salto observado
# (~200 mm) y del ruido de la pose en reposo, no de la captura concreta.
START_RESET_HIGH_MM = 50.0
START_RESET_LOW_MM = 10.0
# F4.3d2/L-2: el salto de pose solo se busca al principio de la captura. Una
# vuelta cerrada puede volver cerca del origen al final; sin esta cota se
# recortaria la vuelta entera. El reset real de las capturas esta en 21/41/17.
RESET_SEARCH_LIMIT = 50


def _split(line):
    return [c.strip() for c in line.split(",")]


def _header_kind(line):
    """Clasifica una linea de cabecera CSV.

    Devuelve (tipo, columnas), donde tipo es "odometry", "control", "other" o
    None si la linea no es una cabecera.
    """
    cols = _split(line)
    if not cols or cols[0] != "t":
        return None, cols
    if all(req in cols for req in REQUIRED):
        return "odometry", cols
    if "ideal_linear_speed" in cols:
        return "control", cols
    return "other", cols


def _parse_key_value(line):
    """Parsea el formato antiguo (clave=valor,clave=valor,...). None si falla."""
    record = {}
    for token in line.split(","):
        if "=" not in token:
            continue
        key, _, value = token.partition("=")
        try:
            record[key.strip()] = float(value.strip())
        except ValueError:
            return None
    return record


def parse(path):
    """Devuelve una lista de bloques de odometria.

    Cada bloque es un dict con dos claves:
      - "header": lista de columnas (None para el formato clave=valor).
      - "data":   dict {campo: [valores]}.
    """
    datasets = []
    current = None
    block = None
    skipped = 0

    with open(path, "r", errors="replace") as fh:
        for raw in fh:
            line = raw.strip()
            if not line:
                continue

            # Cabeceras, captura y metadatos del volcado: no son filas.
            if line.startswith("#"):
                continue

            kind, cols = _header_kind(line)
            if kind is not None:
                block = kind
                if kind == "odometry":
                    current = {"header": cols, "data": defaultdict(list)}
                    datasets.append(current)
                else:
                    # Bloques de control u otros: se ignoran hasta la proxima
                    # cabecera de odometria.
                    current = None
                continue

            if "=" in line:
                # Formato antiguo clave=valor: un unico bloque sin cabecera.
                if block != "kv":
                    current = {"header": None, "data": defaultdict(list)}
                    datasets.append(current)
                    block = "kv"
                record = _parse_key_value(line)
            elif block == "odometry" and current is not None and line[0].isdigit():
                values = _split(line)
                if len(values) != len(current["header"]):
                    skipped += 1
                    continue
                try:
                    record = {k: float(v) for k, v in zip(current["header"], values)}
                except ValueError:
                    skipped += 1
                    continue
            else:
                # Linea de un bloque de control/otro o filas del mapa: se
                # descarta sin contar como error.
                continue

            if record is None or not all(req in record for req in REQUIRED):
                skipped += 1
                continue

            for field in FIELDS:
                if field in record:
                    current["data"][field].append(record[field])

    if skipped:
        print(f"(ignoradas {skipped} lineas sin formato de odometria)", file=sys.stderr)

    return [ds for ds in datasets if ds["data"].get("t")]


def _kind_label(dataset):
    keys = dataset["data"].keys()
    if "left_mm" in keys or "encoder_omega" in keys or "gyro_bias" in keys:
        return "completo"
    return "ligero"


def _dt(data, i):
    """Intervalo (s) entre las muestras i-1 e i.

    El log de odometria se muestrea por distancia (5/10 mm), no a 1 kHz: el
    campo `dt` es el delta de un ciclo del EKF y no el espaciado entre filas.
    Por eso manda el timestamp; `dt` solo es el fallback si no hay tiempos.
    """
    if i <= 0:
        return 0.0
    t = data["t"]
    delta = (t[i] - t[i - 1]) / 1000.0
    if delta > 0.0:
        return delta
    dt = data.get("dt")
    if dt and i < len(dt) and dt[i] > 0:
        return dt[i]
    return 0.0


def _gap_ms(data, i):
    """Hueco en ms entre las muestras i-1 e i (0 si no hay dos tiempos)."""
    t = data["t"]
    if i <= 0 or i >= len(t):
        return 0.0
    return t[i] - t[i - 1]


def _segments(data, start=0, end=None):
    """Parte [start, end] en tramos sin huecos > MAX_GAP_MS."""
    n = len(data["t"])
    if end is None:
        end = n - 1
    start = max(0, start)
    end = min(n - 1, end)
    if end <= start:
        return [(start, end)] if end == start else []
    segments = []
    first = start
    for i in range(start + 1, end + 1):
        if _gap_ms(data, i) > MAX_GAP_MS:
            segments.append((first, i - 1))
            first = i
    segments.append((first, end))
    return segments


def _integral(data, field, segments):
    """Integra `field` por tramos usando el timestamp entre muestras."""
    values = data.get(field)
    if not values:
        return 0.0
    total = 0.0
    for first, last in segments:
        for i in range(first + 1, last + 1):
            total += values[i] * _dt(data, i)
    return total


def _coverage(data, segments, start, end):
    """Fraccion de tiempo cubierta por tramos dentro de [start, end]."""
    total_ms = data["t"][end] - data["t"][start] if end > start else 0.0
    if total_ms <= 0.0:
        return 1.0
    covered = 0.0
    for first, last in segments:
        if last > first:
            covered += data["t"][last] - data["t"][first]
    return max(0.0, min(1.0, covered / total_ms))


def _gaps_inside(data, start, end):
    """Lista de (indice, hueco_ms) con hueco > MAX_GAP_MS en [start, end]."""
    return [
        (i, _gap_ms(data, i))
        for i in range(start + 1, end + 1)
        if _gap_ms(data, i) > MAX_GAP_MS
    ]


def summarize(dataset):
    data = dataset["data"]
    n = len(data.get("t", []))
    if n == 0:
        print("No se han encontrado registros de odometria.")
        return

    t = data["t"]
    duration_s = (t[-1] - t[0]) / 1000.0 if n > 1 else 0.0

    # Distancia recorrida: longitud de la trayectoria si hay posiciones (mas
    # robusta ante huecos temporales, p. ej. el retardo de arranque); si no,
    # integrando la velocidad lineal.
    distance_mm = None
    distance_src = ""
    if "pos_x" in data and "pos_y" in data:
        distance_mm = 0.0
        for i in range(1, n):
            distance_mm += math.hypot(data["pos_x"][i] - data["pos_x"][i - 1],
                                      data["pos_y"][i] - data["pos_y"][i - 1])
        distance_src = "pos"
    elif "linear_speed" in data:
        distance_mm = 0.0
        for i in range(1, n):
            distance_mm += 0.5 * (data["linear_speed"][i] + data["linear_speed"][i - 1]) * _dt(data, i)
        distance_src = "int v"

    # Distancia recta entre inicio y fin (para estimar error de cierre).
    closure_mm = None
    if "pos_x" in data and "pos_y" in data:
        dx = data["pos_x"][-1] - data["pos_x"][0]
        dy = data["pos_y"][-1] - data["pos_y"][0]
        closure_mm = math.hypot(dx, dy)

    # Paso espacial entre muestras: sirve para comprobar el trigger por
    # distancia (10 mm en normal, 5 mm en debug).
    step_mm = None
    if "pos_x" in data and "pos_y" in data and n > 1:
        steps = sorted(
            math.hypot(data["pos_x"][i] - data["pos_x"][i - 1],
                       data["pos_y"][i] - data["pos_y"][i - 1])
            for i in range(1, n)
        )
        step_mm = steps[len(steps) // 2]
    elif distance_mm is not None and n > 1:
        step_mm = distance_mm / (n - 1)

    angle_deg = (data["angle"][-1] - data["angle"][0]) if "angle" in data else None

    # Integrales de velocidad angular: fusion/gyro y encoders. Se integra por
    # tramos para no inventar rotacion a traves de un hueco del log.
    segments = _segments(data)
    gaps = _gaps_inside(data, 0, n - 1)
    coverage = _coverage(data, segments, 0, n - 1)
    gyro_int = None
    if "angular_speed" in data:
        gyro_int = _integral(data, "angular_speed", segments)
    enc_int = None
    if "encoder_omega" in data:
        enc_int = _integral(data, "encoder_omega", segments)

    slip_frac = None
    if "slip" in data and data["slip"]:
        slip_frac = sum(1 for s in data["slip"] if s > 0.5) / len(data["slip"])

    # Metricas B2 (barrido de velocidad): rata angular maxima, fraccion de
    # muestras por encima de 5 rad/s y offset lateral maximo. Son diagnostico
    # (el PASS del contrato es D33); no se derivan umbrales de la captura.
    omega_max = None
    omega_gt5_pct = None
    if data.get("angular_speed"):
        omegas = data["angular_speed"]
        if omegas:
            omega_max = max(abs(value) for value in omegas)
            omega_gt5_pct = 100.0 * sum(
                1 for value in omegas if abs(value) > 5.0
            ) / len(omegas)
    line_offset_max = None
    if data.get("line_offset"):
        line_offset_max = max(abs(value) for value in data["line_offset"])

    bias = data["gyro_bias"][-1] if data.get("gyro_bias") else None

    dt_mean_ms = None
    if data.get("dt"):
        dt_mean_ms = 1000.0 * (sum(data["dt"]) / len(data["dt"]))
    elif n > 1:
        diffs = sorted(t[i] - t[i - 1] for i in range(1, n) if t[i] > t[i - 1])
        if diffs:
            dt_mean_ms = diffs[len(diffs) // 2]

    print(f"=== Resumen odometria ({_kind_label(dataset)}) ===")
    print(f"  muestras         : {n}")
    print(f"  duracion         : {duration_s:.2f} s")
    print(f"  cobertura        : {100.0 * coverage:.1f} % "
          f"({len(gaps)} huecos > {MAX_GAP_MS:.0f} ms)")
    if gaps:
        worst = max(gap for _, gap in gaps)
        print(f"  mayor hueco      : {worst:.0f} ms (se excluye de las integrales)")
    if dt_mean_ms is not None:
        print(f"  dt medio         : {dt_mean_ms:.3f} ms")
    if distance_mm is not None:
        print(f"  distancia ({distance_src}): {distance_mm:.1f} mm")
    if step_mm is not None:
        if step_mm > 0:
            print(f"  paso medio       : {step_mm:.2f} mm ({1000.0 / step_mm:.1f} muestras/m)")
        else:
            print(f"  paso medio       : {step_mm:.2f} mm")
    if closure_mm is not None:
        print(f"  cierre inicio-fin: {closure_mm:.1f} mm")
    if angle_deg is not None:
        print(f"  rumbo final      : {angle_deg:.2f} deg")
    if gyro_int is not None:
        label = "integral gyro" if enc_int is not None else "integral w fus"
        print(f"  {label:<17}: {math.degrees(gyro_int):.2f} deg")
    if enc_int is not None:
        print(f"  integral encoder : {math.degrees(enc_int):.2f} deg")
    if slip_frac is not None:
        print(f"  slip (fraccion)  : {slip_frac * 100:.1f} %")
    if omega_max is not None:
        print(f"  max |w|          : {omega_max:.2f} rad/s "
              f"({omega_gt5_pct:.1f} % > 5 rad/s)")
    if line_offset_max is not None:
        print(f"  line_offset max  : {line_offset_max:.1f}")
    if bias is not None:
        print(f"  gyro_bias final  : {bias:.4f} rad/s")

    if data.get("var_x"):
        print(f"  var final        : x={data['var_x'][-1]:.1f} "
              f"y={data['var_y'][-1]:.1f} th={data['var_theta'][-1]:.6f}")


# ── F2.0b: diagnostico EKF vs encoder/gyro ──────────────────────────────────


def _parse_kv(payload):
    values = {}
    for item in payload.split(","):
        key, separator, value = item.partition("=")
        if separator:
            values[key.strip()] = value.strip()
    return values


def _marker_payload(line, marker):
    """Devuelve el payload de `marker` aunque la linea venga precedida.

    La salida serie puede mezclar el final de un `printf` con el marcador de
    volcado (p. ej. `Sensor 1# dump,begin,...`). El contenido del marcador sigue
    siendo valido; se localiza en cualquier posicion para no perder la cabecera.
    """
    index = line.find(marker)
    if index < 0:
        return None
    return line[index + len(marker):]


def read_capture_meta(path):
    """Cabecera minima del volcado: captura, dump y mapa (clave=valor)."""
    meta = {
        "capture": {},
        "dump_begin": {},
        "dump_end": {},
        "map_begin": {},
        "has_dump_end": False,
    }
    with open(path, "r", errors="replace") as fh:
        for raw in fh:
            line = raw.strip()
            for marker, key in (
                ("# capture,", "capture"),
                ("# dump,begin,", "dump_begin"),
                ("# map,begin,", "map_begin"),
            ):
                payload = _marker_payload(line, marker)
                if payload is not None:
                    meta[key].update(_parse_kv(payload))
                    break
            if "# dump,end" in line:
                meta["has_dump_end"] = True
                payload = _marker_payload(line, "# dump,end,")
                meta["dump_end"] = _parse_kv(payload or "")
    return meta


def _meta_int(meta, key, default=0):
    try:
        return int(str(meta.get(key, default)), 0)
    except (TypeError, ValueError):
        return default


def _reference_lap_mm():
    """Vuelta de referencia del SVG (mm); None si no se puede leer."""
    try:
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from compare_track_svg import DEFAULT_SVG, load_track

        return float(load_track(DEFAULT_SVG).lap_mm)
    except Exception:
        return None


def heading_tolerance_deg():
    """Error de rumbo que agota el residuo END de 500 mm sobre la vuelta.

    Sale del contrato D33 (error_end <= 500 mm) y de la longitud de la vuelta
    de referencia, no de la captura. Si el SVG no esta disponible se usa el
    valor de la pista actual.
    """
    lap = _reference_lap_mm()
    if not lap or lap <= F2_MAX_END_ERROR_MM:
        return F2_MAX_HEADING_DEG_FALLBACK, None
    return math.degrees(math.asin(F2_MAX_END_ERROR_MM / lap)), lap


def _window_indices(data, map_begin, segment=False):
    """Recorta la vuelta START->END usando las distancias del mapa.

    `robotracer_map` guarda en la cabecera la distancia de encoder en START y
    END; la odometria completa registra `left_mm/right_mm` absolutos. Si la
    captura no trae mapa, se analiza el bloque entero. En modo `segment` se
    analiza siempre el bloque entero: el tramo no debe coincidir con una vuelta.
    """
    n = len(data["t"])
    if segment:
        return list(range(n)), "segmento (bloque completo)", None
    start_mm = _meta_int(map_begin, "start_distance_mm", -1)
    end_mm = _meta_int(map_begin, "end_distance_mm", -1)
    if start_mm < 0 or end_mm <= start_mm:
        return list(range(n)), "bloque completo", None
    left = data.get("left_mm")
    right = data.get("right_mm")
    if not left or not right:
        return list(range(n)), "bloque completo", None
    encoder_avg = [0.5 * (left[i] + right[i]) for i in range(n)]
    indices = [i for i in range(n) if start_mm <= encoder_avg[i] <= end_mm]
    if len(indices) < 2:
        return list(range(n)), "bloque completo (sin ventana de mapa)", None
    return indices, "START->END", (start_mm, end_mm)


def _reset_clip_index(data, start_distance_mm=None):
    """Indice de la primera muestra tras el reset de START, o None.

    `odometry_reset()` deja la pose a cero al armar la carrera; si el tramo
    incluye muestras anteriores, la polilinea EKF incluye el salto de pose
    (~200 mm) y la escala EKF/encoder deja de ser valida.

    F4.3d2: el salto de pose solo se busca en las primeras `RESET_SEARCH_LIMIT`
    muestras (L-2). Si no aparece y la captura trae `left_mm/right_mm`, se usa
    `start_distance_mm` (M-4): la primera muestra cuyo encoder alcanza la
    distancia de START.
    """
    return reset_clip(data, start_distance_mm)[0]


def reset_clip(data, start_distance_mm=None):
    """Devuelve `(indice, fuente)` del reset de START (`None, "none"` si no hay).

    Fuentes: `pose_jump` (salto de |pos| dentro de las primeras muestras) y
    `start_distance` (fallback por distancia de encoder en START).
    """
    px = data["pos_x"]
    py = data["pos_y"]
    limit = min(len(px), RESET_SEARCH_LIMIT + 1)
    for i in range(1, limit):
        before = math.hypot(px[i - 1], py[i - 1])
        after = math.hypot(px[i], py[i])
        if before > START_RESET_HIGH_MM and after < START_RESET_LOW_MM:
            return i, "pose_jump"
    if start_distance_mm is not None and start_distance_mm > 0:
        left = data.get("left_mm")
        right = data.get("right_mm")
        if left and right:
            for i in range(len(left)):
                if 0.5 * (left[i] + right[i]) >= start_distance_mm:
                    if i > 0:
                        return i, "start_distance"
                    break
    return None, "none"


def _polyline_mm(points):
    return sum(
        math.hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1])
        for i in range(1, len(points))
    )


def segment_reset_info(data, reset_index, source="none"):
    """Resumen del recorte: muestras pre-START y su longitud/salto."""
    if reset_index is None or reset_index <= 0:
        return {
            "detected": False,
            "source": "none",
            "start_index": 0,
            "pre_start_samples": 0,
            "pre_start_length_mm": 0.0,
            "pre_start_pose_mm": 0.0,
        }
    dropped = [
        (data["pos_x"][i], data["pos_y"][i]) for i in range(reset_index)
    ]
    return {
        "detected": True,
        "source": source,
        "start_index": reset_index,
        "pre_start_samples": reset_index,
        "pre_start_length_mm": _polyline_mm(dropped),
        "pre_start_pose_mm": math.hypot(
            data["pos_x"][reset_index - 1], data["pos_y"][reset_index - 1]
        ),
    }


def analyze_f20b(dataset, meta, segment=False, wheel_separation_mm=None):
    """Compara EKF vs encoder/gyro y estado de linea sobre una vuelta o tramo.

    Devuelve un dict con numeros y checks. No imprime; el veredicto se emite
    en `format_f20b()`/`--json`.
    """
    data = dataset["data"]
    missing = [
        field
        for field in (
            "left_mm", "right_mm", "angle", "pos_x", "pos_y", "gyro_rate",
            "gyro_bias", "line_offset",
        )
        if field not in data
    ]
    if missing:
        raise ValueError(
            "F2.0b necesita el log de odometria completo; faltan: "
            + ", ".join(missing)
        )

    map_begin = meta["map_begin"]
    indices, window_label, window_mm = _window_indices(data, map_begin, segment)
    reset_index = None
    reset_source = "none"
    if segment:
        reset_index, reset_source = reset_clip(
            data, _meta_int(map_begin, "start_distance_mm", -1)
        )
    reset = segment_reset_info(data, reset_index, reset_source)
    if reset["detected"]:
        indices = [i for i in indices if i >= reset_index]
        window_label = "segmento (tras reset de START)"
    if len(indices) < 2:
        raise ValueError("la ventana de analisis tiene menos de 2 muestras")

    separation_mm = None
    if wheel_separation_mm is not None:
        separation_mm = float(wheel_separation_mm)
    elif "wheel_separation_centi" in map_begin:
        separation_mm = _meta_int(map_begin, "wheel_separation_centi") / 100.0
    separation_source = "argumento"
    if wheel_separation_mm is None:
        separation_source = "mapa"
    if separation_mm is None or separation_mm <= 0.0:
        separation_mm = None
        separation_source = "desconocida"

    first, last = indices[0], indices[-1]
    points = [(data["pos_x"][i], data["pos_y"][i]) for i in indices]
    ekf_distance = _polyline_mm(points)
    left_delta = data["left_mm"][last] - data["left_mm"][first]
    right_delta = data["right_mm"][last] - data["right_mm"][first]
    encoder_distance = 0.5 * (left_delta + right_delta)

    segments = _segments(data, first, last)
    gaps = _gaps_inside(data, first, last)
    coverage = _coverage(data, segments, first, last)

    ekf_heading_deg = data["angle"][last] - data["angle"][first]
    gyro_rad = _integral(data, "gyro_rate", segments)
    gyro_bias_rad = _integral(data, "gyro_bias", segments)
    gyro_heading_deg = math.degrees(gyro_rad - gyro_bias_rad)
    encoder_heading_deg = None
    estimated_separation_mm = None
    if separation_mm:
        encoder_heading_rad = (right_delta - left_delta) / separation_mm
        encoder_heading_deg = math.degrees(encoder_heading_rad)
        gyro_heading_rad = gyro_rad - gyro_bias_rad
        if abs(gyro_heading_rad) > 1e-6:
            estimated_separation_mm = (
                (right_delta - left_delta) / gyro_heading_rad
            )

    ratio = ekf_distance / encoder_distance if encoder_distance > 1.0 else None
    scale_ok = ratio is not None and abs(ratio - 1.0) <= (F2_MAX_SCALE - 1.0)
    heading_tol, reference_lap_mm = heading_tolerance_deg()
    ekf_vs_gyro = ekf_heading_deg - gyro_heading_deg
    ekf_vs_encoder = (
        ekf_heading_deg - encoder_heading_deg
        if encoder_heading_deg is not None
        else None
    )
    gyro_vs_encoder = (
        gyro_heading_deg - encoder_heading_deg
        if encoder_heading_deg is not None
        else None
    )
    heading_ok = abs(ekf_vs_gyro) <= heading_tol
    # F2.0c: sin `wheel_separation_centi` no se puede comprobar el rumbo del
    # encoder; el contrato exige |gyro-encoder| <= tolerancia, asi que la
    # ausencia de separacion es un fallo, no un check que se salta. La excepcion
    # es el modo `segment` sin separacion declarada: `encoder_heading` queda
    # `n/a` (no invalida el tramo) y se documenta la causa.
    if encoder_heading_deg is None and segment and separation_mm is None:
        encoder_heading_ok = None
    else:
        encoder_heading_ok = (
            gyro_vs_encoder is not None
            and abs(gyro_vs_encoder) <= heading_tol
        )

    # Escala en ventanas de 1 m: un salto local delata slip o perdida de
    # muestras que la media global esconde.
    windows = []
    if encoder_distance > 1.0:
        base_enc = 0.5 * (data["left_mm"][first] + data["right_mm"][first])
        buckets = {}
        for i in indices:
            enc = 0.5 * (data["left_mm"][i] + data["right_mm"][i]) - base_enc
            bucket = int(enc // 1000.0)
            buckets.setdefault(bucket, []).append(i)
        for bucket in sorted(buckets):
            members = buckets[bucket]
            if len(members) < 2:
                continue
            window_ekf = _polyline_mm(
                [(data["pos_x"][i], data["pos_y"][i]) for i in members]
            )
            window_enc = 0.5 * (
                data["left_mm"][members[-1]] + data["right_mm"][members[-1]]
                - data["left_mm"][members[0]] - data["right_mm"][members[0]]
            )
            if window_enc > 500.0:
                windows.append(
                    {
                        "start_mm": round(
                            0.5 * (data["left_mm"][members[0]] + data["right_mm"][members[0]])
                            - base_enc,
                            1,
                        ),
                        "ekf_mm": round(window_ekf, 1),
                        "encoder_mm": round(window_enc, 1),
                        "ratio": window_ekf / window_enc,
                    }
                )
    scale_jump = 0.0
    for before, after in zip(windows, windows[1:]):
        scale_jump = max(scale_jump, abs(after["ratio"] - before["ratio"]))

    offsets = [abs(data["line_offset"][i]) for i in indices]
    clip_frac = (
        sum(1 for offset in offsets if offset >= LINE_CLIP_OFFSET) / len(offsets)
        if offsets
        else 0.0
    )
    line_ok = clip_frac <= LINE_CLIP_MAX_FRAC
    slip_frac = (
        sum(1 for i in indices if data["slip"][i] > 0.5) / len(indices)
        if "slip" in data
        else None
    )

    # La ventana START->END debe existir y cubrir sus dos extremos: si el log
    # se recorto al principio/final, el diagnostico de la vuelta no es valido.
    # En modo `segment` no hay ventana: la continuidad se mide por distancia.
    window_edges_ok = False
    if segment:
        window_edges_ok = True
    elif window_mm is not None:
        encoder_values = [
            0.5 * (data["left_mm"][i] + data["right_mm"][i]) for i in indices
        ]
        window_edges_ok = (
            abs(encoder_values[0] - window_mm[0]) <= 20.0
            and abs(encoder_values[-1] - window_mm[1]) <= 20.0
        )

    # Continuidad del muestreo por distancia. El log de odometria se emite cada
    # LOG_DISTANCE_MM, asi que un hueco real es un salto de distancia, no un
    # intervalo de tiempo (parado/acelerando puede tardar >50 ms en recorrer
    # los primeros 5 mm). Se compara con la mediana de los pasos.
    encoder_steps = []
    for before, after in zip(indices, indices[1:]):
        step = 0.5 * (
            data["left_mm"][after] + data["right_mm"][after]
            - data["left_mm"][before] - data["right_mm"][before]
        )
        encoder_steps.append(abs(step))
    positive_steps = sorted(step for step in encoder_steps if step > 0.0)
    median_step_mm = (
        positive_steps[len(positive_steps) // 2] if positive_steps else 0.0
    )
    max_step_mm = max(encoder_steps) if encoder_steps else 0.0
    distance_gaps = [
        {"index": index + 1, "step_mm": round(step, 1)}
        for index, step in enumerate(encoder_steps)
        if median_step_mm > 0.0 and step > 1.8 * median_step_mm
    ]
    distance_continuous = (
        median_step_mm > 0.0 and not distance_gaps
    )

    dump_begin_ok = bool(meta["dump_begin"])
    flush_ok = _meta_int(meta["dump_begin"], "flush_ok", 0) != 0
    if segment:
        data_complete = (
            meta["has_dump_end"]
            and dump_begin_ok
            and flush_ok
            and distance_continuous
            and _meta_int(meta["dump_begin"], "dropped", 0) == 0
        )
    else:
        data_complete = (
            meta["has_dump_end"]
            and window_edges_ok
            and not gaps
            and _meta_int(meta["dump_begin"], "dropped", 0) == 0
        )

    checks = {
        "scale": scale_ok,
        "heading": heading_ok,
        "encoder_heading": encoder_heading_ok,
        "line": line_ok,
        "data_complete": data_complete,
    }
    return {
        "format": 1,
        "tool": "parse_odometry_log",
        "segment": segment,
        "window": window_label,
        "window_mm": window_mm,
        "samples": len(indices),
        "gaps": [{"index": index, "gap_ms": gap} for index, gap in gaps],
        "distance_gaps": distance_gaps,
        "distance_step_median_mm": round(median_step_mm, 2),
        "distance_step_max_mm": round(max_step_mm, 2),
        "coverage_frac": coverage,
        "ekf_distance_mm": ekf_distance,
        "encoder_distance_mm": encoder_distance,
        "left_distance_mm": left_delta,
        "right_distance_mm": right_delta,
        "scale_ratio": ratio,
        "scale_max": F2_MAX_SCALE,
        "ekf_heading_deg": ekf_heading_deg,
        "gyro_heading_deg": gyro_heading_deg,
        "encoder_heading_deg": encoder_heading_deg,
        "heading_tolerance_deg": heading_tol,
        "reference_lap_mm": reference_lap_mm,
        "ekf_vs_gyro_deg": ekf_vs_gyro,
        "ekf_vs_encoder_deg": ekf_vs_encoder,
        "gyro_vs_encoder_deg": gyro_vs_encoder,
        "wheel_separation_mm": separation_mm,
        "wheel_separation_source": separation_source,
        "estimated_separation_mm": estimated_separation_mm,
        "wheel_scale_centi": _meta_int(map_begin, "wheel_scale_centi", 0) or None,
        "scale_windows": windows,
        "scale_jump": scale_jump,
        "line_offset_max_abs": max(offsets) if offsets else 0,
        "line_clip_frac": clip_frac,
        "line_clip_max_frac": LINE_CLIP_MAX_FRAC,
        "slip_frac": slip_frac,
        "dump_dropped": _meta_int(meta["dump_begin"], "dropped", 0),
        "dump_begin_present": dump_begin_ok,
        "dump_complete": meta["has_dump_end"],
        "segment_reset": reset,
        "checks": checks,
        "pass": all(ok for ok in checks.values() if ok is not None),
    }


def format_f20b(report, meta):
    """Informe textual estable (clave=valor en cabecera)."""
    capture = meta["capture"]
    map_begin = meta["map_begin"]
    lines = [
        "# f20b,format=1,tool=parse_odometry_log,version=1",
        "# f20b,input_capture=1,"
        f"commit={capture.get('commit', 'unknown')},"
        f"firmware_md5={capture.get('firmware_md5', 'unknown')},"
        f"log_debug={_meta_int(meta['dump_begin'], 'log_debug', -1)},"
        f"dump_records={_meta_int(meta['dump_begin'], 'records', -1)},"
        f"dump_dropped={report['dump_dropped']},"
        f"dump_complete={int(report['dump_complete'])}",
        "# f20b,map_begin="
        f"start_distance_mm={map_begin.get('start_distance_mm', 'unknown')},"
        f"end_distance_mm={map_begin.get('end_distance_mm', 'unknown')},"
        f"wheel_scale_centi={map_begin.get('wheel_scale_centi', 'unknown')},"
        f"wheel_separation_centi={map_begin.get('wheel_separation_centi', 'unknown')}"
        f",start_x_mm={map_begin.get('start_x_mm', 'unknown')}"
        f",start_y_mm={map_begin.get('start_y_mm', 'unknown')}",
        "# f20b,mode="
        f"{'segment' if report['segment'] else 'lap'},"
        f"dump_begin={'present' if report.get('dump_begin_present') else 'missing'},"
        f"distance_step_median_mm={report['distance_step_median_mm']},"
        f"distance_step_max_mm={report['distance_step_max_mm']},"
        f"distance_gaps={len(report['distance_gaps'])}",
        "# f20b,segment_reset="
        f"detected={int(report['segment_reset']['detected'])},"
        f"start_index={report['segment_reset']['start_index']},"
        f"source={report['segment_reset'].get('source', 'none')},"
        f"pre_start_samples={report['segment_reset']['pre_start_samples']},"
        f"pre_start_length_mm={report['segment_reset']['pre_start_length_mm']:.1f},"
        f"pre_start_pose_mm={report['segment_reset']['pre_start_pose_mm']:.1f}",
        "=== F2.0b diagnostico odometria/EKF ===",
        f"  ventana          : {report['window']} "
        f"({report['samples']} muestras)",
        f"  cobertura        : {100.0 * report['coverage_frac']:.1f} % "
        f"({len(report['gaps'])} huecos)",
        f"  distancia EKF    : {report['ekf_distance_mm']:.1f} mm",
        f"  distancia encoder: {report['encoder_distance_mm']:.1f} mm "
        f"(izq {report['left_distance_mm']:.1f}, der {report['right_distance_mm']:.1f})",
        f"  paso distancia   : mediana {report['distance_step_median_mm']:.2f} mm, "
        f"max {report['distance_step_max_mm']:.2f} mm "
        f"({len(report['distance_gaps'])} huecos)",
    ]
    if report["segment"]:
        reset = report["segment_reset"]
        if reset["detected"]:
            lines.append(
                f"  reset START      : recortado en muestra {reset['start_index']} "
                f"por {reset['source']} "
                f"({reset['pre_start_samples']} pre-START, "
                f"{reset['pre_start_length_mm']:.1f} mm recorridos, "
                f"salto {reset['pre_start_pose_mm']:.1f} mm)"
            )
        else:
            lines.append(
                "  reset START      : no detectado (se analiza el bloque completo)"
            )
    if report["scale_ratio"] is None:
        lines.append("  escala EKF/encoder: n/a (sin distancia de encoder)")
    else:
        lines.append(
            f"  escala EKF/encoder: {report['scale_ratio']:.4f} "
            f"(limite {report['scale_max']:.2f})"
        )
    lines += [
        f"  rumbo EKF        : {report['ekf_heading_deg']:.2f} deg",
        f"  rumbo gyro       : {report['gyro_heading_deg']:.2f} deg (bias corregido)",
    ]
    if report["encoder_heading_deg"] is None:
        if report["checks"].get("encoder_heading") is None:
            lines.append(
                "  rumbo encoder    : n/a (segmento sin separacion declarada; "
                "no invalida el tramo)"
            )
        else:
            lines.append(
                "  rumbo encoder    : n/a (sin separacion de ruedas; "
                "encoder_heading falla)"
            )
    else:
        lines.append(f"  rumbo encoder    : {report['encoder_heading_deg']:.2f} deg")
    lines.append(
        f"  error EKF-gyro   : {report['ekf_vs_gyro_deg']:+.2f} deg "
        f"(limite {report['heading_tolerance_deg']:.2f})"
    )
    if report["ekf_vs_encoder_deg"] is not None:
        lines.append(
            f"  error EKF-encoder: {report['ekf_vs_encoder_deg']:+.2f} deg"
        )
        lines.append(
            f"  error gyro-encoder: {report['gyro_vs_encoder_deg']:+.2f} deg"
        )
    if report["wheel_separation_mm"] is None:
        lines.append(
            "  separacion       : n/a (sin separacion declarada; "
            "encoder_heading falla)"
        )
    else:
        lines.append(
            f"  separacion       : {report['wheel_separation_mm']:.2f} mm "
            f"(fuente: {report['wheel_separation_source']})"
        )
    if report["estimated_separation_mm"] is not None:
        lines.append(
            f"  separacion estim.: {report['estimated_separation_mm']:.2f} mm "
            f"(gyro vs encoder)"
        )
    if report["wheel_scale_centi"]:
        lines.append(
            f"  wheel_scale      : {report['wheel_scale_centi'] / 100.0:.4f} um/tick "
            f"({report['wheel_scale_centi']} centi)"
        )
    if report["reference_lap_mm"] and report["encoder_distance_mm"] > 1.0:
        lines.append(
            f"  vuelta ref.      : {report['reference_lap_mm']:.1f} mm; "
            f"encoder/ref = {report['encoder_distance_mm'] / report['reference_lap_mm']:.4f} "
            f"(contexto de forma, no assert)"
        )
    lines.append(
        f"  line_offset max  : {report['line_offset_max_abs']} "
        f"(clip {100.0 * report['line_clip_frac']:.1f} %, "
        f"limite {100.0 * report['line_clip_max_frac']:.0f} %)"
    )
    if report["slip_frac"] is not None:
        lines.append(f"  slip             : {100.0 * report['slip_frac']:.1f} %")
    if report["scale_windows"]:
        ratios = [window["ratio"] for window in report["scale_windows"]]
        lines.append(
            f"  escala por 1 m   : min {min(ratios):.4f} max {max(ratios):.4f} "
            f"salto {report['scale_jump']:.4f}"
        )
    failed = [name for name, ok in report["checks"].items() if ok is False]
    verdict = "PASS" if report["pass"] else "FAIL"
    lines.append(f"F2.0b assert: {verdict}")
    if failed:
        lines.append(f"  falla            : {', '.join(failed)}")
    skipped = [name for name, ok in report["checks"].items() if ok is None]
    if skipped:
        lines.append(f"  n/a              : {', '.join(skipped)}")
    return "\n".join(lines)


def save_csv(dataset, path):
    data = dataset["data"]
    header = dataset["header"]
    if header is None:
        header = [field for field in FIELDS if field in data]

    n = len(data.get("t", []))
    with open(path, "w") as fh:
        fh.write(",".join(header) + "\n")
        for i in range(n):
            row = []
            for field in header:
                values = data.get(field, [])
                row.append(f"{values[i]:.6f}" if i < len(values) else "")
            fh.write(",".join(row) + "\n")
    print(f"CSV guardado en {path} ({n} filas)")


def plot(dataset, suffix=""):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib no disponible: se omite el grafico.", file=sys.stderr)
        return

    data = dataset["data"]
    t = [x / 1000.0 for x in data["t"]]
    has_line = "line_offset" in data
    rows = 3 if has_line else 2

    fig, axes = plt.subplots(rows, 2, figsize=(13, 4.5 * rows))

    # Trayectoria x-y.
    ax = axes[0][0]
    if "pos_x" in data and "pos_y" in data:
        ax.plot(data["pos_x"], data["pos_y"], "-", lw=1)
        ax.plot(data["pos_x"][0], data["pos_y"][0], "go", label="inicio")
        ax.plot(data["pos_x"][-1], data["pos_y"][-1], "ro", label="fin")
        ax.axis("equal")
        ax.legend()
    ax.set_title(f"Trayectoria (mm) - log {_kind_label(dataset)}  +y = izquierda")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.grid(True)

    # Rumbo.
    ax = axes[0][1]
    if "angle" in data:
        ax.plot(t, data["angle"], label="angle (deg)")
        ax.legend()
    ax.set_title("Rumbo")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("grados")
    ax.grid(True)

    # Velocidades.
    ax = axes[1][0]
    if "linear_speed" in data:
        ax.plot(t, data["linear_speed"], label="v fusion (mm/s)")
    if "left_speed" in data:
        ax.plot(t, data["left_speed"], "--", label="v izq (mm/s)", alpha=0.7)
    if "right_speed" in data:
        ax.plot(t, data["right_speed"], "--", label="v der (mm/s)", alpha=0.7)
    if "encoder_v" in data and "linear_speed" not in data:
        ax.plot(t, data["encoder_v"], label="v encoders (mm/s)")
    if any(key in data for key in ("linear_speed", "left_speed", "right_speed", "encoder_v")):
        ax.legend()
    else:
        ax.text(0.5, 0.5, "sin datos de velocidad", ha="center", va="center",
                transform=ax.transAxes)
    ax.set_title("Velocidad lineal")
    ax.set_xlabel("t (s)")
    ax.grid(True)

    # Velocidades angulares + slip.
    ax = axes[1][1]
    if "angular_speed" in data:
        ax.plot(t, data["angular_speed"], label="w fusion (rad/s)")
    if "encoder_omega" in data:
        ax.plot(t, data["encoder_omega"], "--", label="w encoders (rad/s)", alpha=0.7)
    if "gyro_rate" in data and "angular_speed" not in data:
        ax.plot(t, data["gyro_rate"], label="gyro (rad/s)")
    if data.get("slip"):
        for i, value in enumerate(data["slip"]):
            if value > 0.5:
                ax.axvline(t[i], color="red", alpha=0.05)
    if any(key in data for key in ("angular_speed", "encoder_omega", "gyro_rate")):
        ax.legend()
    else:
        ax.text(0.5, 0.5, "sin datos angulares", ha="center", va="center",
                transform=ax.transAxes)
    ax.set_title("Velocidad angular (rojo = slip)")
    ax.set_xlabel("t (s)")
    ax.grid(True)

    if has_line:
        ax = axes[2][0]
        ax.plot(t, data["line_offset"], label="line_offset")
        ax.set_title("Sensor de linea")
        ax.set_xlabel("t (s)")
        ax.set_ylabel("offset")
        ax.grid(True)
        ax.legend()

        ax = axes[2][1]
        ax.set_title("Slip")
        ax.set_xlabel("t (s)")
        if data.get("slip"):
            ax.step(t, data["slip"], where="post", label="slip")
            ax.set_ylim(-0.2, 1.2)
            ax.grid(True)
            ax.legend()
        else:
            ax.axis("off")
    fig.tight_layout()
    out = f"odometry_analysis{suffix}.png"
    fig.savefig(out, dpi=110)
    plt.close(fig)
    print(f"Grafica guardada en {out}")


def main():
    parser = argparse.ArgumentParser(description="Analiza el log de odometria del DragonBot2.")
    parser.add_argument("log", help="fichero de texto con el volcado del log")
    parser.add_argument("--csv", help="exportar los datos limpios a CSV")
    parser.add_argument("--no-plot", action="store_true", help="no generar grafica")
    parser.add_argument(
        "--assert-f20b",
        action="store_true",
        help="diagnostico F2.0b: EKF vs encoder/gyro, escala, rumbo y linea",
    )
    parser.add_argument(
        "--segment",
        action="store_true",
        help="analiza un tramo (sin ventana START->END); continuidad por distancia",
    )
    parser.add_argument(
        "--wheel-separation-mm",
        type=float,
        help="separacion de ruedas calibrada para el check encoder_heading",
    )
    parser.add_argument(
        "--json",
        type=Path,
        help="escribe el informe F2.0b machine-readable (requiere --assert-f20b)",
    )
    args = parser.parse_args()

    if args.json is not None and not args.assert_f20b:
        parser.error("--json requiere --assert-f20b")
    if (args.segment or args.wheel_separation_mm is not None) and not args.assert_f20b:
        parser.error("--segment y --wheel-separation-mm requieren --assert-f20b")

    datasets = parse(args.log)
    if not datasets:
        print("No se han encontrado registros de odometria.")
        return 1

    if args.assert_f20b:
        complete = [ds for ds in datasets if _kind_label(ds) == "completo"]
        if not complete:
            print(
                "F2.0b assert: FAIL (se requiere el log de odometria completo; "
                "compila con LOG_DEBUG_ENABLED=1 y captura una vuelta)",
                file=sys.stderr,
            )
            return 2
        if len(complete) > 1:
            print(
                f"(hay {len(complete)} bloques completos; se analiza el mayor)",
                file=sys.stderr,
            )
        dataset = max(complete, key=lambda ds: len(ds["data"]["t"]))
        meta = read_capture_meta(args.log)
        try:
            report = analyze_f20b(
                dataset,
                meta,
                segment=args.segment,
                wheel_separation_mm=args.wheel_separation_mm,
            )
        except ValueError as error:
            print(f"F2.0b assert: FAIL ({error})", file=sys.stderr)
            return 2
        print(format_f20b(report, meta))
        if args.json is not None:
            args.json.parent.mkdir(parents=True, exist_ok=True)
            args.json.write_text(
                json.dumps(report, indent=2, sort_keys=True) + "\n",
                encoding="utf-8",
            )
        return 0 if report["pass"] else 1

    multiple = len(datasets) > 1
    for index, dataset in enumerate(datasets):
        if multiple:
            print(f"\n--- bloque de odometria {index + 1}/{len(datasets)} ---")
        summarize(dataset)

        if args.csv:
            path = args.csv
            if multiple:
                root, ext = os.path.splitext(args.csv)
                path = f"{root}_{index + 1}{ext or '.csv'}"
            save_csv(dataset, path)

        if not args.no_plot:
            plot(dataset, suffix=f"_{index + 1}" if multiple else "")

    return 0


if __name__ == "__main__":
    sys.exit(main())
