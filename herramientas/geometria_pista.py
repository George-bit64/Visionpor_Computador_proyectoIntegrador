#!/usr/bin/env python3
"""Geometría de la pista ovalada, PURA (sin ROS ni Gazebo), compartida por las herramientas de medición (OT-04 T4-1).

HERRAMIENTA DE MEDICIÓN, fuera de los paquetes de navegación. Geometría (``rv_gazebo/config/pista.yaml``): el eje del
carril son rectas en y = ±R para |x| <= L/2 y semicircunferencias de radio R centradas en (±L/2, 0). El vehículo nace en
(-1,2; -1,0) con rumbo +x y recorre el óvalo en sentido ANTIHORARIO: las curvas son a la izquierda y "fuera del óvalo" es
"a la derecha". La abscisa s crece a lo largo del eje desde el inicio de la recta inferior (x = -L/2).

Convenciones: d > 0 = vehículo a la DERECHA del eje (hacia fuera); e > 0 ⇔ vehículo a la derecha del centro del carril
(contrato técnico §6). Unidades: m, rad.

Uso como utilidad (devuelve ``x y yaw`` de un escenario del YAML de escenarios, para ``campania_rebase.sh``):

    python3 geometria_pista.py --pista-yaml <pista.yaml> --escenarios <escenarios_rebase.yaml> --id E-01
"""
import argparse
import math
import sys
from typing import List, Optional, Sequence, Tuple

import yaml

MITAD = 2.0
GRADOS_A_RAD = math.pi / 180.0
NAN = float("nan")
PUNTOS_CUBO = ((1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0))   # esquinas del cuadrado unitario (en medio lado)


# ---------------------------------------------------------------------------------------------------------------
# Geometría del eje
# ---------------------------------------------------------------------------------------------------------------
def distancia_con_signo(x: float, y: float, longitud: float, radio: float) -> float:
    """Distancia con signo al eje del carril. Entradas: x, y (m) y geometría de la pista (m). Salida: d (m), + hacia fuera."""
    cx = max(-longitud / MITAD, min(longitud / MITAD, x))
    return math.hypot(x - cx, y) - radio


def rumbo_tangente(x: float, y: float, longitud: float) -> float:
    """Rumbo (rad) de la tangente al eje en sentido antihorario. Entradas: x, y (m) y longitud de la recta (m)."""
    if abs(x) <= longitud / MITAD:
        return 0.0 if y < 0.0 else math.pi
    cx = math.copysign(longitud / MITAD, x)
    return math.atan2(y, x - cx) + math.pi / MITAD


def envolver(angulo: float) -> float:
    """Lleva un ángulo (rad) al intervalo (-π, π]."""
    return math.atan2(math.sin(angulo), math.cos(angulo))


def yaw_de_cuaternion(z: float, w: float) -> float:
    """Guiñada (rad) de un cuaternión que solo gira sobre z. Entradas: componentes z y w."""
    return MITAD * math.atan2(z, w)


def tramo(x: float, y: float, longitud: float) -> str:
    """Clasifica el punto como ``"recta"`` (|x| <= L/2) o ``"curva"``. Entradas: x, y, L (m). Salida: cadena."""
    return "recta" if abs(x) <= longitud / MITAD else "curva"


def perimetro(longitud: float, radio: float) -> float:
    """Longitud del eje del óvalo (m). Entradas: longitud de la recta y radio del eje (m)."""
    return MITAD * longitud + MITAD * math.pi * radio


def abscisa(x: float, y: float, longitud: float, radio: float) -> float:
    """Abscisa s (m) de la proyección del punto sobre el eje, en [0, perímetro), antihoraria desde (-L/2, -R).

    Entradas: x, y (m) y geometría (m). Salida: s (m).
    """
    medio = longitud / MITAD
    if abs(x) <= medio:
        if y < 0.0:
            return x + medio
        return longitud + math.pi * radio + (medio - x)
    if x > 0.0:
        theta = math.atan2(y, x - medio)                       # en (-π/2, π/2)
        return longitud + radio * (theta + math.pi / MITAD)
    theta = math.atan2(y, x + medio)
    theta = theta + MITAD * math.pi if theta < 0.0 else theta  # en [π/2, 3π/2]
    return longitud + math.pi * radio + longitud + radio * (theta - math.pi / MITAD)


def punto_en_eje(s: float, longitud: float, radio: float) -> Tuple[float, float, float]:
    """Punto del eje a la abscisa s. Entradas: s (m, se toma módulo del perímetro) y geometría (m).
    Salida: (x, y, rumbo) con rumbo en rad (tangente antihoraria)."""
    medio = longitud / MITAD
    s = s % perimetro(longitud, radio)
    arco = math.pi * radio
    if s < longitud:
        return -medio + s, -radio, 0.0
    if s < longitud + arco:
        theta = (s - longitud) / radio - math.pi / MITAD
        return medio + radio * math.cos(theta), radio * math.sin(theta), theta + math.pi / MITAD
    if s < MITAD * longitud + arco:
        return medio - (s - longitud - arco), radio, math.pi
    theta = (s - MITAD * longitud - arco) / radio + math.pi / MITAD
    return -medio + radio * math.cos(theta), radio * math.sin(theta), theta + math.pi / MITAD


def pose_con_lateral(s: float, lateral: float, longitud: float, radio: float) -> Tuple[float, float, float]:
    """Pose desplazada ``lateral`` m a la DERECHA del eje en la abscisa s. Entradas: s, lateral (m), geometría (m).
    Salida: (x, y, rumbo)."""
    x, y, rumbo = punto_en_eje(s, longitud, radio)
    return x + lateral * math.sin(rumbo), y - lateral * math.cos(rumbo), rumbo


# ---------------------------------------------------------------------------------------------------------------
# Error de referencia
# ---------------------------------------------------------------------------------------------------------------
def _candidatos_t(p0: Tuple[float, float], n: Tuple[float, float], longitud: float, radio: float) -> List[float]:
    """Parámetros t de los puntos donde la recta p0 + t·n corta el eje (rectas y arcos). Salida: lista de t (m)."""
    medio = longitud / MITAD
    ts: List[float] = []
    for y_recta in (-radio, radio):                       # rectas horizontales y = ±R con |x| <= L/2
        if abs(n[1]) > 1e-12:
            t = (y_recta - p0[1]) / n[1]
            if abs(p0[0] + t * n[0]) <= medio + 1e-9:
                ts.append(t)
    for cx, lado in ((medio, 1.0), (-medio, -1.0)):       # arcos: semicircunferencias del lado x >= L/2 y x <= -L/2
        dx, dy = p0[0] - cx, p0[1]
        b = dx * n[0] + dy * n[1]
        c = dx * dx + dy * dy - radio * radio
        disc = b * b - c
        if disc < 0.0:
            continue
        for t in (-b - math.sqrt(disc), -b + math.sqrt(disc)):
            if lado * (p0[0] + t * n[0] - cx) >= -1e-9:
                ts.append(t)
    return ts


def lateral_eje_a_distancia(x: float, y: float, yaw: float, y_mirada: float, longitud: float, radio: float) -> Optional[float]:
    """Coordenada lateral del eje del carril a la distancia ``y_mirada`` delante del vehículo, en su propio marco.

    Intersección EXACTA (no Y²/2R) de la recta perpendicular al rumbo a ``y_mirada`` m con el eje (rectas y arcos
    concéntricos de radio R). Entre varias intersecciones se toma la más cercana al eje longitudinal del vehículo.
    Entradas: x, y (m), yaw (rad), y_mirada (m delante del origen del vehículo) y geometría (m). Salida: coordenada
    lateral en m, + a la IZQUIERDA del vehículo; None si no hay intersección.
    """
    p0 = (x + y_mirada * math.cos(yaw), y + y_mirada * math.sin(yaw))
    n = (-math.sin(yaw), math.cos(yaw))                   # normal izquierda
    ts = _candidatos_t(p0, n, longitud, radio)
    return min(ts, key=abs) if ts else None


def error_referencia_exacto(x: float, y: float, yaw: float, y_franjas: Sequence[float], pesos: Sequence[float],
                            pista: dict) -> float:
    """Error lateral de referencia exacto (adimensional, saturado a [-1, 1]).

    Para cada franja transforma el eje al marco del vehículo y toma la coordenada lateral del eje a la distancia de
    mirada Y_i (``lateral_eje_a_distancia``). e_ref = Σ wᵢ·yᵢ / (Σ wᵢ · ancho_carril/2), con yᵢ + a la izquierda: el eje a
    la izquierda ⇔ vehículo a la derecha ⇔ e > 0. Entradas: pose real (x, y en m; yaw en rad), distancias de mirada
    por franja (m desde el origen del vehículo), pesos, y la sección ``pista`` de ``pista.yaml``. Salida: e_ref; NaN
    si alguna franja no corta el eje.
    """
    suma, suma_p = 0.0, 0.0
    for y_i, w in zip(y_franjas, pesos):
        lateral = lateral_eje_a_distancia(x, y, yaw, y_i, pista["longitud_recta"], pista["radio_eje"])
        if lateral is None:
            return NAN
        suma += w * lateral
        suma_p += w
    bruto = suma / (suma_p * pista["ancho_entre_lineas"] / MITAD)
    return max(-1.0, min(1.0, bruto))


def distancias_franjas(p, ancho_img: int, alto_img: int, avance_lente_m: float) -> List[float]:
    """Distancia de mirada Y_i (m desde el origen del vehículo) de cada franja de la ROI.

    Invierte el modelo pinhole de ``vision_carril.geometria_franja``: Z = f·ancho_carril_m/ancho_px y
    Y = (Z − h·sin pitch)/cos pitch (desde la lente); se suma el avance de la lente. Entradas: ParametrosPercepcion,
    tamaño de imagen (px) y avance de la lente (m). Salida: lista de Y_i (m), de lejana a cercana.
    """
    from rv_perception import vision_carril as vc          # import tardío: solo esta función necesita el paquete
    sup, inf = vc.limites_roi(alto_img, p)
    f_px = (ancho_img / vc.MITAD) / math.tan(p.camara_hfov_rad / vc.MITAD)
    salida = []
    for ini, fin in vc.limites_franjas(inf - sup, p.n_franjas):
        carril_px, _ = vc.geometria_franja(sup + (ini + fin) / MITAD, ancho_img, alto_img, p)
        z = f_px * p.ancho_carril_m / carril_px
        salida.append((z - p.camara_altura_m * math.sin(p.camara_pitch_rad)) / math.cos(p.camara_pitch_rad) + avance_lente_m)
    return salida


def error_referencia_aproximado(d: float, psi_der: float, y_mirada: float, radio: float, signo_curva: float,
                                ancho_carril_m: float) -> float:
    """Fórmula aproximada de OT-02b, conservada solo para comparar: e_ref = (d + Y_L·tan ψ_der + f_curva)/(ancho/2).

    Entradas: d (m), ψ_der (rad), Y_L (m), radio (m), signo_curva (+1 izquierda, -1 derecha, 0 recta) y ancho (m).
    Salida: e_ref adimensional saturado a [-1, 1].
    """
    f_curva = signo_curva * y_mirada ** 2 / (MITAD * radio)
    bruto = (d + y_mirada * math.tan(psi_der) + f_curva) / (ancho_carril_m / MITAD)
    return max(-1.0, min(1.0, bruto))


# ---------------------------------------------------------------------------------------------------------------
# Holgura vehículo–obstáculo
# ---------------------------------------------------------------------------------------------------------------
def _esquinas(cx: float, cy: float, yaw: float, delante: float, detras: float, semiancho: float) -> List[Tuple[float, float]]:
    """Esquinas de un rectángulo orientado. Entradas: centro de referencia (origen del vehículo), yaw (rad) y extensiones (m)."""
    c, s = math.cos(yaw), math.sin(yaw)
    locales = ((delante, semiancho), (delante, -semiancho), (-detras, -semiancho), (-detras, semiancho))
    return [(cx + lx * c - ly * s, cy + lx * s + ly * c) for lx, ly in locales]


def _distancia_punto_segmento(p: Tuple[float, float], a: Tuple[float, float], b: Tuple[float, float]) -> float:
    """Distancia (m) del punto p al segmento ab."""
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    dx, dy = bx - ax, by - ay
    largo2 = dx * dx + dy * dy
    u = 0.0 if largo2 == 0.0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / largo2))
    return math.hypot(p[0] - (ax + u * dx), p[1] - (ay + u * dy))


def holgura_poligonos(a: List[Tuple[float, float]], b: List[Tuple[float, float]]) -> float:
    """Distancia mínima (m) entre dos polígonos convexos; NEGATIVA (profundidad de penetración) si se solapan.

    Entradas: esquinas de ambos polígonos en orden. Salida: holgura en m (> 0 separados, <= 0 contacto).
    """
    penetracion = math.inf
    for poli in (a, b):
        for i in range(len(poli)):
            p1, p2 = poli[i], poli[(i + 1) % len(poli)]
            nx, ny = -(p2[1] - p1[1]), p2[0] - p1[0]
            norma = math.hypot(nx, ny)
            nx, ny = nx / norma, ny / norma
            pa = [px * nx + py * ny for px, py in a]
            pb = [px * nx + py * ny for px, py in b]
            solape = min(max(pa), max(pb)) - max(min(pa), min(pb))
            if solape <= 0.0:                               # eje separador: la distancia real se calcula abajo
                return min(_distancia_punto_segmento(p, q1, q2)
                           for origen, destino in ((a, b), (b, a)) for p in origen
                           for q1, q2 in zip(destino, destino[1:] + destino[:1]))
            penetracion = min(penetracion, solape)
    return -penetracion


def holgura_vehiculo_obstaculo(x: float, y: float, yaw: float, delante: float, detras: float, semiancho: float,
                               obst_x: float, obst_y: float, lado_obst: float) -> float:
    """Holgura (m) entre la huella rectangular del vehículo y el cubo del obstáculo (alineado con los ejes).

    Entradas: pose real del vehículo (x, y en m; yaw en rad), extensiones de la huella desde el origen del modelo
    (delante, detrás y semiancho, m) y pose/lado del cubo (m). Salida: holgura en m; <= 0 significa contacto.
    """
    vehiculo = _esquinas(x, y, yaw, delante, detras, semiancho)
    mitad = lado_obst / MITAD
    cubo = [(obst_x + px * mitad, obst_y + py * mitad) for px, py in PUNTOS_CUBO]
    return holgura_poligonos(vehiculo, cubo)


def distancia_lente_cara(x: float, y: float, yaw: float, avance_lente_m: float, obst_x: float, obst_y: float,
                         lado_obst: float) -> float:
    """Distancia (m) desde la lente hasta la cara frontal del cubo, medida a lo largo del rumbo del vehículo.

    Entradas: pose del vehículo, avance de la lente respecto del origen (m) y pose/lado del cubo (m).
    Salida: distancia en m (negativa si el cubo ya quedó atrás de la lente).
    """
    lx, ly = x + avance_lente_m * math.cos(yaw), y + avance_lente_m * math.sin(yaw)
    return (obst_x - lx) * math.cos(yaw) + (obst_y - ly) * math.sin(yaw) - lado_obst / MITAD


# ---------------------------------------------------------------------------------------------------------------
# Utilidad de línea de órdenes: pose del obstáculo de un escenario
# ---------------------------------------------------------------------------------------------------------------
def pose_obstaculo_escenario(esc: dict, pose_inicial: dict, pista: dict) -> Tuple[float, float, float]:
    """Pose (x, y, yaw) del obstáculo de un escenario del YAML de escenarios.

    ``tramo: recta_inferior`` y ``recta_superior``: ``avance_m`` delante de la pose inicial (inferior) o a la abscisa
    equivalente (superior: ``avance_m`` desde la entrada de la recta superior en x = +L/2). ``tramo: curva``: ``phi_deg``
    desde la entrada de la curva derecha. ``lateral_m``: + a la derecha del eje. Entradas: escenario, pose inicial del
    vehículo y sección ``pista``. Salida: (x, y, yaw) del cubo en el mundo.
    """
    longitud, radio = pista["longitud_recta"], pista["radio_eje"]
    if esc["tramo"] == "recta_inferior":
        s = abscisa(pose_inicial["x"], pose_inicial["y"], longitud, radio) + esc["avance_m"]
    elif esc["tramo"] == "recta_superior":
        s = longitud + math.pi * radio + esc["avance_m"]
    elif esc["tramo"] == "curva":
        s = longitud + radio * esc["phi_deg"] * GRADOS_A_RAD
    else:
        raise ValueError(f"tramo '{esc['tramo']}' desconocido")
    return pose_con_lateral(s, esc.get("lateral_m", 0.0), longitud, radio)


# ---------------------------------------------------------------------------------------------------------------
# Ventana de posiciones del obstáculo en recta (OT-04c C-02, H-20)
# ---------------------------------------------------------------------------------------------------------------
TRAMOS_RECTA = ("recta_inferior", "recta_superior")
AVANCES_SIMBOLICOS = ("minimo", "centro", "maximo")
TOL_VENTANA_M = 1e-6             # tolerancia de redondeo al comparar con los límites de la ventana


def ventana_obstaculo(rampa_m: float, cfg: dict, tramo_recta: str = "recta_inferior") -> Tuple[float, float]:
    """Intervalo de ``avance_m`` (centro del cubo) en el que el rebase termina dentro de la recta.

    El rebase termina, referido al origen del modelo, en ``x_cara − (dist_perdida_cubo + avance_lente) + distancia_ciega +
    rampa``: el detector pierde el cubo cuando su cara está a ``dist_perdida_cubo_m`` de la lente y desde ahí se comandan la
    espera ciega y la rampa. Ese punto debe quedar a ``margen_curva_m`` o más de la entrada de la curva. El mínimo deja
    ``dist_min_inicio_m`` entre la lente y la cara al empezar el tramo.

    Entradas: rampa (m); ``cfg`` con las claves ``longitud_recta``, ``x_inicial`` (m, pose de arranque),
    ``lado_obstaculo_m``, ``avance_lente_m``, ``dist_perdida_cubo_m``, ``distancia_ciega_m``, ``margen_curva_m`` y
    ``dist_min_inicio_m``; tramo. Salida: (avance_min_m, avance_max_m), medidos desde la pose inicial (recta inferior) o
    desde la entrada de la recta superior.
    """
    medio_cubo = cfg["lado_obstaculo_m"] / MITAD
    despues_de_la_cara = cfg["distancia_ciega_m"] - cfg["dist_perdida_cubo_m"] - cfg["avance_lente_m"] + rampa_m
    if tramo_recta == "recta_inferior":
        hasta_curva = cfg["longitud_recta"] / MITAD - cfg["x_inicial"]
    else:
        hasta_curva = cfg["longitud_recta"]
    maximo = hasta_curva - cfg["margen_curva_m"] - despues_de_la_cara + medio_cubo
    minimo = cfg["dist_min_inicio_m"] + cfg["avance_lente_m"] + medio_cubo
    return minimo, maximo


def resolver_avance(esc: dict, rampa_m: float, cfg: dict) -> Tuple[dict, Optional[bool], Optional[Tuple[float, float]]]:
    """Sustituye un ``avance_m`` simbólico y comprueba la ventana.

    Entradas: escenario del YAML, rampa (m) y configuración de ``ventana_obstaculo``. Salida: (escenario con ``avance_m``
    numérico, ventana_ok, ventana); en curva devuelve (escenario, None, None).
    """
    if esc["tramo"] not in TRAMOS_RECTA:
        return esc, None, None
    minimo, maximo = ventana_obstaculo(rampa_m, cfg, esc["tramo"])
    avance = esc["avance_m"]
    if isinstance(avance, str):
        if avance not in AVANCES_SIMBOLICOS:
            raise ValueError(f"avance_m='{avance}' debe ser un número o uno de {AVANCES_SIMBOLICOS}")
        avance = {"minimo": minimo, "centro": (minimo + maximo) / MITAD, "maximo": maximo}[avance]
    ok = minimo <= maximo and minimo - TOL_VENTANA_M <= avance <= maximo + TOL_VENTANA_M
    return {**esc, "avance_m": avance}, ok, (minimo, maximo)


def configuracion_ventana(pista: dict, escenarios: dict, metricas: dict, control: dict) -> dict:
    """Reúne las constantes de la ventana. Entradas: secciones ``pista``, ``escenarios_rebase``, ``herramienta``
    (``metricas.yaml``) y los parámetros de ``nodo_control``. Salida: diccionario para ``ventana_obstaculo``."""
    return {"longitud_recta": pista["longitud_recta"], "x_inicial": escenarios["pose_inicial_rebase"]["x"],
            "lado_obstaculo_m": escenarios["lado_obstaculo_m"], "avance_lente_m": metricas["avance_lente_m"],
            "dist_perdida_cubo_m": escenarios["dist_perdida_cubo_m"], "distancia_ciega_m": control["distancia_ciega_m"],
            "margen_curva_m": escenarios["margen_curva_m"], "dist_min_inicio_m": escenarios["dist_min_inicio_m"]}


def main() -> int:
    """Imprime ``x y yaw`` de la pose del obstáculo de un escenario; en recta verifica antes la ventana.

    Salida: 0 si correcto; 1 si el escenario no existe; 3 si queda fuera de la ventana. El detalle de la ventana va a
    la salida de error.
    """
    ap = argparse.ArgumentParser(description="Pose del obstáculo de un escenario de rebase")
    ap.add_argument("--pista-yaml", required=True)
    ap.add_argument("--escenarios", required=True)
    ap.add_argument("--metricas", required=True, help="metricas.yaml (avance de la lente)")
    ap.add_argument("--control-yaml", required=True, help="control.yaml (distancia ciega y rampa)")
    ap.add_argument("--rampa", type=float, help="rampa (m) si se sobrescribe la de control.yaml")
    ap.add_argument("--id", required=True)
    args = ap.parse_args()
    leidos = []
    for ruta in (args.pista_yaml, args.escenarios, args.metricas, args.control_yaml):
        with open(ruta, encoding="utf-8") as f:
            leidos.append(yaml.safe_load(f))
    pista, cfg, metricas = leidos[0]["pista"], leidos[1]["escenarios_rebase"], leidos[2]["herramienta"]
    control = leidos[3]["nodo_control"]["ros__parameters"]
    esc = next((e for e in cfg["escenarios"] if e["id"] == args.id), None)
    if esc is None:
        print(f"escenario {args.id} no existe", file=sys.stderr)
        return 1
    rampa = args.rampa if args.rampa is not None else control["distancia_rampa_m"]
    esc, ok, ventana = resolver_avance(esc, rampa, configuracion_ventana(pista, cfg, metricas, control))
    if ok is not None:
        print(f"{args.id}: avance_m={esc['avance_m']:.3f} rampa={rampa:.2f} ventana=[{ventana[0]:.3f}, {ventana[1]:.3f}] "
              f"ventana_ok={ok}", file=sys.stderr)
        if not ok:
            return 3
    x, y, yaw = pose_obstaculo_escenario(esc, cfg["pose_inicial_rebase"], pista)
    print(f"{x:.6f} {y:.6f} {yaw:.6f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
