#!/usr/bin/env python3
"""Calibración del detector de obstáculo con poses controladas (OT-04 T4-3). HERRAMIENTA DE MEDICIÓN fuera de los paquetes.

Con el vehículo quieto en la recta inferior, coloca el cubo con el servicio de Gazebo ``set_pose`` a distancias lente–cara
de ``distancia_min_m`` a ``distancia_max_m`` (paso ``distancia_paso_m``) y desplazamientos laterales ``laterales_m`` (+ = a la
derecha del vehículo), y registra ``/rv/obstaculo`` durante ``ventana_s``. La pose del cubo sale de la geometría que se
comanda (no usa ``/verdad/odometria``). Salida: curva área–distancia, cotas d_min/d_max de RF-07 y las áreas a 1,5 m y a
0,55 m, que confirman ``area_inicio_rebase`` y ``area_paso_min`` de ``control.yaml``.

Uso (con la simulación, ``nodo_percepcion`` y ``nodo_obstaculo`` en marcha y SIN ``nodo_control``):

    export IGN_IP=127.0.0.1; source /rv/ros2_ws/install/setup.bash
    python3 /rv/herramientas/calibrar_obstaculo.py --config /rv/herramientas/calibracion_obstaculo.yaml --mundo pista_ovalada

Salida: ``<directorio_salida>/calib_obstaculo_<mundo>.csv`` y ``calib_obstaculo_<mundo>_resumen.txt``.
Código de salida: 0 si se midieron todas las posiciones, 1 si alguna falló.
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
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

import trazabilidad

MITAD = 2.0
PORCENTAJE = 100.0
PERIODO_SPIN_S = 0.05            # s de cada vuelta del bucle de espera (no es un umbral de la medición)
NAN = float("nan")
TOLERANCIA_REDONDEO = 1e-9       # evita perder el último punto del barrido por redondeo de flotantes


def cargar_yaml(ruta: str) -> dict:
    """Lee un YAML. Entrada: ruta. Salida: diccionario."""
    with open(ruta, encoding="utf-8") as f:
        return yaml.safe_load(f)


def colocar(cfg: dict, modelo: str, x: float, y: float, yaw: float) -> bool:
    """Coloca un modelo con ``set_pose``. Entradas: configuración, nombre del modelo, x, y (m) y yaw (rad). Salida: éxito."""
    peticion = (f'name: "{modelo}", position: {{x: {x:.6f}, y: {y:.6f}, z: {cfg["z_modelo_m"]}}}, '
                f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / MITAD):.8f}, w: {math.cos(yaw / MITAD):.8f}}}')
    orden = ["ign", "service", "-s", f'/world/{cfg["nombre_mundo_gz"]}/set_pose', "--reqtype", "ignition.msgs.Pose",
             "--reptype", "ignition.msgs.Boolean", "--timeout", str(cfg["timeout_servicio_ms"]), "--req", peticion]
    return "true" in subprocess.run(orden, capture_output=True, text=True, check=False).stdout.lower()


class Registrador(Node):
    """Nodo auxiliar que acumula los mensajes de ``/rv/obstaculo`` durante una ventana."""

    def __init__(self, topico: str):
        """Crea la suscripción. Entrada: nombre del tópico. Salida: ninguna."""
        super().__init__("calibrador_obstaculo")
        self.registrando = False
        self.muestras: List[Tuple[float, float, float]] = []      # (detectado, x_norm, area_norm)
        self.create_subscription(Float32MultiArray, topico, self._al_mensaje, 10)

    def _al_mensaje(self, msg: Float32MultiArray) -> None:
        """Guarda un ``[detectado, x_norm, area_norm]`` si se está registrando. Entrada: Float32MultiArray."""
        if self.registrando and len(msg.data) == 3:
            self.muestras.append((float(msg.data[0]), float(msg.data[1]), float(msg.data[2])))

    def esperar(self, segundos: float) -> None:
        """Procesa mensajes durante ``segundos`` (reloj de pared). Entrada: s."""
        fin = time.monotonic() + segundos
        while time.monotonic() < fin and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=PERIODO_SPIN_S)

    def medir(self, ventana_s: float) -> None:
        """Vacía los registros y acumula durante ``ventana_s`` (s)."""
        self.muestras = []
        self.registrando = True
        self.esperar(ventana_s)
        self.registrando = False


def barrido(cfg: dict) -> List[float]:
    """Distancias lente–cara del barrido (m). Entrada: configuración. Salida: lista ascendente."""
    n = int(round((cfg["distancia_max_m"] - cfg["distancia_min_m"]) / cfg["distancia_paso_m"] + TOLERANCIA_REDONDEO))
    return [round(cfg["distancia_min_m"] + k * cfg["distancia_paso_m"], 6) for k in range(n + 1)]


def estadisticas(muestras: List[Tuple[float, float, float]]) -> Dict[str, float]:
    """Resume una ventana. Entrada: lista de (detectado, x_norm, area_norm). Salida: n, % detección, área media/desv. y x media."""
    n = len(muestras)
    det = [m for m in muestras if m[0] > 0.5]
    areas = [m[2] for m in det]
    return {"n": n, "pct": PORCENTAJE * len(det) / n if n else NAN,
            "area_media": statistics.fmean(areas) if areas else 0.0,
            "area_desv": statistics.pstdev(areas) if len(areas) > 1 else 0.0,
            "x_media": statistics.fmean(m[1] for m in det) if det else NAN}


def interpolar_area(filas: List[dict], lateral: float, distancia: float) -> float:
    """Área a ``distancia`` m para un lateral, con interpolación geométrica (log) entre los dos puntos vecinos.

    Entradas: filas medidas, lateral (m) y distancia (m). Salida: area_norm media; NaN si no hay puntos vecinos con detección.
    """
    pts = sorted((f["distancia_m"], f["area_media"]) for f in filas if f["lateral_m"] == lateral and f["area_media"] > 0.0)
    for (d0, a0), (d1, a1) in zip(pts, pts[1:]):
        if d0 - TOLERANCIA_REDONDEO <= distancia <= d1 + TOLERANCIA_REDONDEO:
            u = 0.0 if d1 == d0 else (distancia - d0) / (d1 - d0)
            return math.exp(math.log(a0) + u * (math.log(a1) - math.log(a0)))
    return NAN


def resumir(filas: List[dict], cfg: dict, mundo: str) -> List[str]:
    """Construye el resumen: cotas de RF-07, áreas de referencia y criterio CA-11. Entradas: filas, configuración, mundo."""
    umbral = cfg["deteccion_fiable_pct"]
    laterales = cfg["laterales_m"]
    distancias = sorted({f["distancia_m"] for f in filas})
    fiables = [d for d in distancias if all(f["pct"] >= umbral for f in filas if f["distancia_m"] == d)]
    lineas = [f"Calibración del detector de obstáculo · {mundo} · {len(filas)} posiciones "
              f"({len(distancias)} distancias × {len(laterales)} laterales)"]
    if fiables:
        lineas.append(f"Detección fiable (>= {umbral:.0f} % en todos los laterales): d_min={min(fiables):.2f} m  d_max={max(fiables):.2f} m "
                      f"(cotas de RF-07)")
        lineas.append(f"Distancias NO fiables: {[d for d in distancias if d not in fiables]}")
    else:
        lineas.append("Ninguna distancia alcanza el criterio de detección fiable")
    for d_ref in cfg["distancias_referencia_m"]:
        a = interpolar_area(filas, 0.0, d_ref)
        lineas.append(f"area_norm a {d_ref} m (lateral 0): {a:.5f}")
    n_ok = sum(f["pct"] >= umbral for f in filas)
    lineas.append(f"CA-11 (>= 10 posiciones con >= {umbral:.0f} %): {'CUMPLE' if n_ok >= 10 else 'NO CUMPLE'}  "
                  f"posiciones fiables={n_ok}/{len(filas)}")
    return lineas


def main() -> int:
    """Punto de entrada. Salida: 0 si todas las posiciones se midieron; 1 si alguna falló."""
    ap = argparse.ArgumentParser(description="Calibración del detector de obstáculo (OT-04 T4-3)")
    ap.add_argument("--config", required=True, help="ruta de calibracion_obstaculo.yaml")
    ap.add_argument("--mundo", required=True, help="nombre del mundo en ejecución (solo etiqueta los archivos)")
    args = ap.parse_args()
    cfg = cargar_yaml(args.config)["herramienta"]
    pv = cfg["pose_vehiculo"]
    x_lente = pv["x"] + cfg["avance_lente_m"] * math.cos(pv["yaw"])
    rclpy.init()
    nodo = Registrador(cfg["topico_obstaculo"])
    log = nodo.get_logger()
    filas: List[dict] = []
    fallos = 0
    try:
        if not colocar(cfg, cfg["modelo_vehiculo"], pv["x"], pv["y"], pv["yaw"]):
            log.error("set_pose del vehículo falló")
            return 1
        nodo.esperar(cfg["espera_s"])
        for lateral in cfg["laterales_m"]:
            for dist in barrido(cfg):
                # centro del cubo: lente + distancia a la cara + media arista; lateral + a la derecha (rumbo +x ⇒ −y)
                ox = x_lente + dist + cfg["lado_obstaculo_m"] / MITAD
                oy = pv["y"] - lateral
                if not colocar(cfg, cfg["modelo_obstaculo"], ox, oy, 0.0):
                    log.error(f"set_pose del obstáculo falló en d={dist} lateral={lateral}")
                    fallos += 1
                    continue
                nodo.esperar(cfg["espera_s"])
                nodo.medir(cfg["ventana_s"])
                est = estadisticas(nodo.muestras)
                if est["n"] < cfg["muestras_min"]:
                    log.error(f"d={dist} lateral={lateral}: solo {est['n']} mensajes; ¿corre nodo_obstaculo con use_sim_time?")
                    fallos += 1
                filas.append({"distancia_m": dist, "lateral_m": lateral, **est})
                log.info(f"d={dist:.2f} m lateral={lateral:+.2f} m: n={est['n']} detección={est['pct']:.0f} % "
                         f"area={est['area_media']:.5f}±{est['area_desv']:.5f} x={est['x_media']:+.3f}")
    finally:
        nodo.destroy_node()
        rclpy.shutdown()
    base = os.path.join(cfg["directorio_salida"], f"calib_obstaculo_{args.mundo}")
    os.makedirs(cfg["directorio_salida"], exist_ok=True)
    with open(base + ".csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["distancia_m", "lateral_m", "n_mensajes", "pct_deteccion", "area_norm_media", "area_norm_desv", "x_norm_media"])
        for fila in filas:
            w.writerow([f"{fila['distancia_m']:.2f}", f"{fila['lateral_m']:+.2f}", fila["n"], f"{fila['pct']:.1f}",
                        f"{fila['area_media']:.6f}", f"{fila['area_desv']:.6f}", f"{fila['x_media']:.4f}"])
    resumen = [trazabilidad.sello()] + resumir(filas, cfg, args.mundo)
    with open(base + "_resumen.txt", "w", encoding="utf-8") as f:
        f.write("\n".join(resumen) + "\n")
    print("\n".join(resumen))
    return int(fallos > 0)


if __name__ == "__main__":
    sys.exit(main())
