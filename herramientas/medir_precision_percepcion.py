#!/usr/bin/env python3
"""Batería de precisión de la percepción con poses controladas (OT-02b C-03, AUD-OT02 H-03 y H-04; OT-04 T4-1/T4-2).

HERRAMIENTA DE MEDICIÓN, FUERA de los paquetes de navegación: es el único código que lee ``/verdad/odometria``
(contrato técnico, regla 4) y solo lo usa como referencia, nunca para navegar.

Procedimiento por pose: (1) coloca el vehículo detenido con el servicio de Gazebo ``set_pose``; (2) espera
``espera_s``; (3) durante ``ventana_s`` registra ``/rv/error_lateral``, ``/rv/pista_valida`` y la verdad del
simulador; (4) calcula d (desplazamiento lateral con signo respecto del eje del carril; + = vehículo a la DERECHA
según su rumbo) y ψ (guiñada respecto de la tangente del eje; ψ_der + = rumbo hacia la derecha).

Geometría de la pista (``pista.yaml``): el eje son rectas en y = ±radio_eje para |x| <= longitud_recta/2 y
semicircunferencias de radio ``radio_eje`` centradas en (±longitud_recta/2, 0). El vehículo nace en (-1,2; -1,0)
con rumbo +x: recorre la recta inferior hacia +x, o sea en sentido ANTIHORARIO. Los centros de las curvas quedan a
su izquierda, así que todas las curvas son a la IZQUIERDA (e > 0 en curva) y "fuera del óvalo" es "a la derecha":
d = hypot(x - clip(x, -L/2, L/2), y) - radio_eje (positivo hacia fuera).

Referencia geométrica del error (adimensional). La geometría vive en ``geometria_pista.py`` (OT-04 T4-1):

    e_ref_exacta = Σ wᵢ·yᵢ / (Σ wᵢ · ancho_carril/2)

con yᵢ la coordenada lateral del eje del carril a la distancia de mirada Y_i de cada franja, calculada por intersección
exacta con las rectas y los arcos concéntricos de radio R (AUD-OT02b H-10, punto 2). La fórmula aproximada de OT-02b,
e_ref = (d + Y_L·tan ψ_der + Y_L²/2R)/(ancho_carril/2), se conserva solo para comparar (en curva tiene un sesgo de 0,10).
Además se mide el % de franjas con PAR de líneas (evidencia de H-10) procesando el mismo cuadro con ``vision_carril``.

Uso (dentro del contenedor, con la simulación y ``nodo_percepcion`` en marcha en otra terminal):

    export IGN_IP=127.0.0.1; source /rv/ros2_ws/install/setup.bash
    python3 /rv/herramientas/medir_precision_percepcion.py --config /rv/herramientas/precision.yaml \\
        --alternativa ALT-1 --mundo pista_ovalada

Salida: ``<directorio_salida>/precision_<alternativa>_<mundo>.csv`` (una fila por pose) y
``precision_<alternativa>_<mundo>_resumen.txt``. Código de salida: número de criterios incumplidos.
"""
import argparse
import csv
import math
import os
import statistics
import subprocess
import sys
import time
from typing import Dict, List, Optional, Tuple

import rclpy
import yaml
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32

import geometria_pista as gp
import trazabilidad
from rv_perception import vision_carril as vc

GRADOS_A_RAD = gp.GRADOS_A_RAD
MITAD = 2.0
PORCENTAJE = 100.0
PERIODO_SPIN_S = 0.05            # s de cada vuelta del bucle de espera (no es un umbral de la medición)
NAN = float("nan")
ANCHO_IMG_PX, ALTO_IMG_PX = 320, 240   # tamaño de imagen del sensor (model.sdf); solo para las distancias de mirada


def pose_deseada(pose: dict, pista: dict, pose_inicial: dict) -> Tuple[float, float, float]:
    """Calcula (x, y, yaw) en el mundo para una fila de la tabla de poses.

    recta: sobre la recta inferior, en la x de arranque, desplazada d hacia la derecha (y = -radio_eje - d), con
    yaw = -ψ_der. curva: φ medido desde la entrada de la curva derecha, radio radio_eje + d y rumbo tangente
    (yaw = φ - ψ_der). sin_pista: (x_m, y_m) con rumbo +x. Entradas: fila, geometría (m) y pose de arranque.
    Salida: (x m, y m, yaw rad).
    """
    radio, longitud = pista["radio_eje"], pista["longitud_recta"]
    psi = pose["psi_der_deg"] * GRADOS_A_RAD
    if pose["tramo"] == "recta":
        return pose_inicial["x"], -radio - pose["d_m"], -psi
    if pose["tramo"] == "curva":
        phi = pose["phi_deg"] * GRADOS_A_RAD
        r = radio + pose["d_m"]
        return longitud / MITAD + r * math.sin(phi), -r * math.cos(phi), phi - psi
    return pose["x_m"], pose["y_m"], 0.0


def distancia_mirada(p: vc.ParametrosPercepcion, ancho_img: int, alto_img: int, avance_lente_m: float) -> float:
    """Distancia de mirada Y_L (m) desde el origen del modelo, ponderada por ``pesos_franjas``.

    Para cada franja se obtiene el ancho del carril en px con ``geometria_franja`` y se invierte el modelo pinhole:
    Z = f·ancho_carril_m/ancho_px (profundidad sobre el eje óptico) y Y = (Z − h·sin pitch)/cos pitch (distancia
    horizontal desde la lente). Entradas: parámetros, tamaño de imagen (px) y avance de la lente (m). Salida: Y_L (m).
    """
    sup, inf = vc.limites_roi(alto_img, p)
    f_px = (ancho_img / vc.MITAD) / math.tan(p.camara_hfov_rad / vc.MITAD)
    suma, pesos = 0.0, 0.0
    for (ini, fin), peso in zip(vc.limites_franjas(inf - sup, p.n_franjas), p.pesos_franjas):
        carril_px, _ = vc.geometria_franja(sup + (ini + fin) / MITAD, ancho_img, alto_img, p)
        z = f_px * p.ancho_carril_m / carril_px
        y = (z - p.camara_altura_m * math.sin(p.camara_pitch_rad)) / math.cos(p.camara_pitch_rad)
        suma += peso * y
        pesos += peso
    return suma / pesos + avance_lente_m


def spearman(xs: List[float], ys: List[float]) -> float:
    """Coeficiente de Spearman (adimensional) por rangos medios; devuelve NaN si una serie es constante."""
    def rangos(v: List[float]) -> List[float]:
        orden = sorted(range(len(v)), key=lambda i: v[i])
        r = [0.0] * len(v)
        i = 0
        while i < len(orden):
            j = i
            while j + 1 < len(orden) and v[orden[j + 1]] == v[orden[i]]:
                j += 1
            for k in range(i, j + 1):
                r[orden[k]] = (i + j) / MITAD + 1.0
            i = j + 1
        return r
    rx, ry = rangos(xs), rangos(ys)
    mx, my = statistics.fmean(rx), statistics.fmean(ry)
    num = sum((a - mx) * (b - my) for a, b in zip(rx, ry))
    den = math.sqrt(sum((a - mx) ** 2 for a in rx) * sum((b - my) ** 2 for b in ry))
    return num / den if den > 0.0 else NAN


# ---------------------------------------------------------------------------------------------------------------
# Nodo de medición
# ---------------------------------------------------------------------------------------------------------------
class MedidorPrecision(Node):
    """Nodo auxiliar que acumula error, validez y verdad del simulador durante una ventana de medición."""

    def __init__(self, cfg: dict, p: vc.ParametrosPercepcion):
        """Crea las suscripciones. Entradas: sección ``herramienta`` del YAML y parámetros de la alternativa en ejecución
        (con ellos se procesa el mismo cuadro para contar franjas con par). Salida: ninguna."""
        super().__init__("medidor_precision")
        self.cfg = cfg
        self.p = p
        self.puente = CvBridge()
        self.registrando = False
        self.ultimo_error: Optional[float] = None
        self.muestras: List[Tuple[float, bool]] = []          # (error, pista_valida) por cuadro
        self.verdad: List[Tuple[float, float, float]] = []    # (x, y, yaw) del simulador
        self.franjas: List[Tuple[int, int]] = []              # (franjas con par, franjas) por cuadro (H-10)
        self.create_subscription(Image, cfg["topico_imagen"], self._al_imagen, qos_profile_sensor_data)
        self.create_subscription(Float32, cfg["topico_error"], self._al_error, 10)
        self.create_subscription(Bool, cfg["topico_pista_valida"], self._al_valida, 10)
        self.create_subscription(Odometry, cfg["topico_verdad"], self._al_verdad, 10)

    def _al_error(self, msg: Float32) -> None:
        """Guarda el último error (el nodo publica error y luego validez en cada cuadro). Entrada: Float32."""
        self.ultimo_error = float(msg.data)

    def _al_valida(self, msg: Bool) -> None:
        """Cierra la muestra del cuadro con la validez. Entrada: Bool."""
        if self.registrando and self.ultimo_error is not None:
            self.muestras.append((self.ultimo_error, bool(msg.data)))

    def _al_imagen(self, msg: Image) -> None:
        """Cuenta las franjas con par de líneas del cuadro (mismo módulo y parámetros que ``nodo_percepcion``). Entrada: Image."""
        if not self.registrando:
            return
        res = vc.procesar_cuadro(self.puente.imgmsg_to_cv2(msg, desired_encoding="bgr8"), None, self.p)
        self.franjas.append((sum(izq is not None and der is not None for izq, der in res.lineas_por_franja),
                             len(res.lineas_por_franja)))

    def _al_verdad(self, msg: Odometry) -> None:
        """Guarda x, y y guiñada reales (solo referencia de medición). Entrada: Odometry."""
        if self.registrando:
            q = msg.pose.pose.orientation
            self.verdad.append((msg.pose.pose.position.x, msg.pose.pose.position.y, gp.yaw_de_cuaternion(q.z, q.w)))

    def esperar(self, segundos: float) -> None:
        """Procesa mensajes durante ``segundos`` (reloj de pared). Entrada: s."""
        fin = time.monotonic() + segundos
        while time.monotonic() < fin and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=PERIODO_SPIN_S)

    def colocar(self, x: float, y: float, yaw: float) -> bool:
        """Coloca el vehículo con el servicio ``set_pose`` de Gazebo. Entradas: x, y (m) y yaw (rad). Salida: éxito."""
        c = self.cfg
        peticion = (f'name: "{c["modelo"]}", position: {{x: {x:.6f}, y: {y:.6f}, z: {c["z_modelo_m"]}}}, '
                    f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / MITAD):.8f}, w: {math.cos(yaw / MITAD):.8f}}}')
        orden = ["ign", "service", "-s", f'/world/{c["nombre_mundo_gz"]}/set_pose', "--reqtype", "ignition.msgs.Pose",
                 "--reptype", "ignition.msgs.Boolean", "--timeout", str(c["timeout_servicio_ms"]), "--req", peticion]
        res = subprocess.run(orden, capture_output=True, text=True, check=False)
        return "true" in res.stdout.lower()

    def medir(self, ventana_s: float) -> None:
        """Vacía los registros y acumula durante ``ventana_s`` (s)."""
        self.muestras, self.verdad, self.franjas = [], [], []
        self.registrando = True
        self.esperar(ventana_s)
        self.registrando = False


# ---------------------------------------------------------------------------------------------------------------
# Proceso de la batería
# ---------------------------------------------------------------------------------------------------------------
def cargar_yaml(ruta: str) -> dict:
    """Lee un YAML. Entrada: ruta. Salida: diccionario."""
    with open(ruta, encoding="utf-8") as f:
        return yaml.safe_load(f)


def parametros_alternativa(directorio: str, alternativa: str) -> vc.ParametrosPercepcion:
    """Construye ParametrosPercepcion desde ``<directorio>/<alternativa>.yaml``. Salida: ParametrosPercepcion."""
    datos = cargar_yaml(os.path.join(directorio, f"{alternativa}.yaml"))["nodo_percepcion"]["ros__parameters"]
    campos = {c for c in vc.ParametrosPercepcion.__dataclass_fields__}
    valores = {k: v for k, v in datos.items() if k in campos}
    valores["pesos_franjas"] = tuple(valores["pesos_franjas"])
    return vc.ParametrosPercepcion(**valores)


def medir_pose(medidor: MedidorPrecision, pose: dict, pista: dict, p: vc.ParametrosPercepcion, y_mirada: float,
               y_franjas: List[float]) -> Dict[str, float]:
    """Mide una pose y devuelve una fila con d, ψ, estadísticos del error, e_ref (exacta y aproximada), % de válidas y
    % de franjas con par (m, grados, adimensional, %)."""
    cfg = medidor.cfg
    x, y, yaw = pose_deseada(pose, pista, cfg["pose_inicial"] | {"yaw": 0.0})
    fila: Dict[str, float] = {"id": pose["id"], "grupo": pose["grupo"]}
    if not medidor.colocar(x, y, yaw):
        medidor.get_logger().error(f"set_pose falló en la pose {pose['id']}")
        return fila | {"n": 0}
    medidor.esperar(cfg["espera_s"])
    medidor.medir(cfg["ventana_s"])
    n = len(medidor.muestras)
    if n < cfg["muestras_min"] or not medidor.verdad:
        medidor.get_logger().error(f"pose {pose['id']}: solo {n} cuadros; ¿corre nodo_percepcion con use_sim_time?")
        return fila | {"n": n}
    xm = statistics.fmean(v[0] for v in medidor.verdad)
    ym = statistics.fmean(v[1] for v in medidor.verdad)
    yawm = math.atan2(statistics.fmean(math.sin(v[2]) for v in medidor.verdad),
                      statistics.fmean(math.cos(v[2]) for v in medidor.verdad))
    d = gp.distancia_con_signo(xm, ym, pista["longitud_recta"], pista["radio_eje"])
    psi_der = -gp.envolver(yawm - gp.rumbo_tangente(xm, ym, pista["longitud_recta"]))
    validos = [e for e, ok in medidor.muestras if ok]
    pct = PORCENTAJE * len(validos) / n
    n_par, n_fr = sum(f[0] for f in medidor.franjas), sum(f[1] for f in medidor.franjas)
    fila |= {"n": n, "d_m": d, "psi_der_deg": psi_der / GRADOS_A_RAD, "pct_validas": pct,
             "pct_franjas_par": PORCENTAJE * n_par / n_fr if n_fr else NAN,
             "e_media": statistics.fmean(validos) if validos else NAN,
             "e_desv": statistics.pstdev(validos) if len(validos) > 1 else (0.0 if validos else NAN)}
    if pose["tramo"] == "sin_pista":
        fila |= {"e_ref": NAN, "e_ref_exacta": NAN, "err_abs": NAN, "err_aprox": NAN}
        return fila
    signo = 0.0
    if pose["tramo"] == "curva":
        cx = math.copysign(pista["longitud_recta"] / MITAD, xm)
        # el centro está a la izquierda del rumbo si el producto cruz (rumbo × centro-posición) es positivo
        rumbo = gp.rumbo_tangente(xm, ym, pista["longitud_recta"])
        cruz = math.cos(rumbo) * (0.0 - ym) - math.sin(rumbo) * (cx - xm)
        signo = 1.0 if cruz > 0.0 else -1.0
    e_aprox = gp.error_referencia_aproximado(d, psi_der, y_mirada, pista["radio_eje"], signo, p.ancho_carril_m)
    e_exacta = gp.error_referencia_exacto(xm, ym, yawm, y_franjas, p.pesos_franjas, pista)
    fila |= {"e_ref": e_aprox, "e_ref_exacta": e_exacta,
             "err_aprox": abs(fila["e_media"] - e_aprox) if validos else NAN,
             "err_abs": abs(fila["e_media"] - e_exacta) if validos else NAN}      # err_abs = |e − e_ref_exacta|
    return fila


def evaluar(filas: List[dict], crit: dict) -> Tuple[List[str], int]:
    """Evalúa CA-P1…CA-P5 con la referencia EXACTA (CA-06 de OT-04). Entradas: filas medidas y criterios.
    Salida: (líneas de texto, número de criterios fallidos)."""
    def por_grupo(g: str) -> List[dict]:
        return [f for f in filas if f["grupo"] == g and f.get("n", 0) and "e_ref" in f]
    lineas, fallos = [], 0

    def informar(nombre: str, ok: bool, detalle: str) -> None:
        nonlocal fallos
        fallos += int(not ok)
        lineas.append(f"{nombre}: {'CUMPLE' if ok else 'NO CUMPLE'}  {detalle}")

    rectas = [f for f in por_grupo("recta") if not math.isnan(f["err_abs"])]
    mae_r = statistics.fmean(f["err_abs"] for f in rectas) if rectas else NAN
    rho = spearman([f["d_m"] for f in rectas], [f["e_media"] for f in rectas]) if len(rectas) > 2 else NAN
    informar("CA-P1", bool(rectas) and mae_r <= crit["recta_mae_max"] and rho >= crit["recta_spearman_min"],
             f"MAE rectas={mae_r:.3f} (<= {crit['recta_mae_max']})  Spearman={rho:.2f} (>= {crit['recta_spearman_min']})")
    yaws = por_grupo("yaw")
    signo_ok = all(f["e_media"] * f["psi_der_deg"] > 0.0 for f in yaws if not math.isnan(f["e_media"]))
    max_y = max((f["err_abs"] for f in yaws if not math.isnan(f["err_abs"])), default=NAN)
    informar("CA-P2", bool(yaws) and signo_ok and max_y <= crit["yaw_error_max"],
             f"signo correcto={signo_ok}  max|e-e_ref|={max_y:.3f} (<= {crit['yaw_error_max']})")
    curvas = por_grupo("curva")
    mae_c = statistics.fmean(f["err_abs"] for f in curvas if not math.isnan(f["err_abs"])) if curvas else NAN
    max_c = max((f["err_abs"] for f in curvas if not math.isnan(f["err_abs"])), default=NAN)
    min_v = min((f["pct_validas"] for f in curvas), default=NAN)
    informar("CA-P3", bool(curvas) and min_v >= crit["curva_validas_min_pct"] and max_c <= crit["curva_error_max"],
             f"MAE curva={mae_c:.3f}  max|e-e_ref_exacta|={max_c:.3f} (<= {crit['curva_error_max']})  "
             f"min % válidas={min_v:.1f} (>= {crit['curva_validas_min_pct']})")
    pares = [f["pct_franjas_par"] for f in curvas if not math.isnan(f["pct_franjas_par"])]
    min_par = min(pares, default=NAN)
    informar("CA-P5", bool(pares) and min_par >= crit["curva_franjas_par_min_pct"],
             f"mín. % de franjas con par en curva={min_par:.1f} (>= {crit['curva_franjas_par_min_pct']}) (H-10 estático)")
    sp = [f for f in filas if f["grupo"] == "sin_pista" and f.get("n", 0)]
    falsas = max((f["pct_validas"] for f in sp), default=NAN)
    informar("CA-P4", bool(sp) and falsas <= crit["sp_validas_max_pct"],
             f"% de válidas falsas en SP={falsas:.1f} (<= {crit['sp_validas_max_pct']})")
    lineas.append(f"MAE rectas={mae_r:.4f}  MAE curva={mae_c:.4f}  % válidas curva (mín.)={min_v:.1f}  "
                  f"% válidas falsas SP={falsas:.1f}")
    return lineas, fallos


def escribir_salidas(filas: List[dict], resumen: List[str], base: str) -> None:
    """Escribe ``<base>.csv`` (una fila por pose) y ``<base>_resumen.txt``. Entradas: filas, líneas de resumen y ruta base."""
    columnas = ["id", "d_m", "psi_der_deg", "e_media", "e_desv", "e_ref", "e_ref_exacta", "err_aprox", "err_abs",
                "pct_validas", "pct_franjas_par", "n"]
    with open(base + ".csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["pose", "d_m", "psi_der_deg", "e_media", "e_desv", "e_ref_aprox", "e_ref_exacta",
                    "abs_e_menos_eref_aprox", "abs_e_menos_eref_exacta", "pct_validas", "pct_franjas_par", "n_cuadros"])
        for fila in filas:
            w.writerow([fila["id"]] + [f"{fila[c]:.4f}" if isinstance(fila.get(c), float) else fila.get(c, "")
                                       for c in columnas[1:]])
    with open(base + "_resumen.txt", "w", encoding="utf-8") as f:
        f.write("\n".join(resumen) + "\n")


def main() -> int:
    """Punto de entrada. Salida: número de criterios incumplidos (0 = todo cumple)."""
    ap = argparse.ArgumentParser(description="Batería de precisión de percepción (OT-02b C-03, OT-04 T4-2)")
    ap.add_argument("--config", required=True, help="ruta de precision.yaml")
    ap.add_argument("--alternativa", required=True, help="ALT-1 | ALT-2 | ALT-3 (YAML de la alternativa en ejecución)")
    ap.add_argument("--mundo", required=True, help="nombre del mundo en ejecución (solo etiqueta el archivo)")
    args = ap.parse_args()
    cfg = cargar_yaml(args.config)["herramienta"]
    pista = cargar_yaml(cfg["pista_yaml"])["pista"]
    p = parametros_alternativa(cfg["directorio_alternativas"], args.alternativa)
    y_mirada = distancia_mirada(p, ANCHO_IMG_PX, ALTO_IMG_PX, cfg["avance_lente_m"])
    y_franjas = gp.distancias_franjas(p, ANCHO_IMG_PX, ALTO_IMG_PX, cfg["avance_lente_m"])

    rclpy.init()
    medidor = MedidorPrecision(cfg, p)
    log = medidor.get_logger()
    log.info(f"Distancia de mirada Y_L = {y_mirada:.3f} m; Y por franja = {[round(y, 3) for y in y_franjas]} "
             f"(incluyen el avance de lente {cfg['avance_lente_m']} m)")
    filas: List[dict] = []
    try:
        medidor.esperar(cfg["espera_s"])
        for pose in cfg["poses"]:
            fila = medir_pose(medidor, pose, pista, p, y_mirada, y_franjas)
            filas.append(fila)
            log.info(f"{pose['id']}: " + ", ".join(f"{k}={v:.3f}" if isinstance(v, float) else f"{k}={v}"
                                                   for k, v in fila.items() if k not in ("id", "grupo")))
        pi = cfg["pose_inicial"]
        medidor.colocar(pi["x"], pi["y"], pi["yaw_deg"] * GRADOS_A_RAD)
    finally:
        medidor.destroy_node()
        rclpy.shutdown()
    lineas, fallos = evaluar(filas, cfg["criterios"])
    cabecera = [f"Precisión de percepción · {args.alternativa} · {args.mundo} · Y_L={y_mirada:.3f} m"]
    resumen = cabecera + [trazabilidad.sello()] + lineas
    os.makedirs(cfg["directorio_salida"], exist_ok=True)
    escribir_salidas(filas, resumen, os.path.join(cfg["directorio_salida"], f"precision_{args.alternativa}_{args.mundo}"))
    rclpy.logging.get_logger("medidor_precision").info("\n" + "\n".join(resumen))
    return fallos


if __name__ == "__main__":
    sys.exit(main())
