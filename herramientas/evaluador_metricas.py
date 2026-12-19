#!/usr/bin/env python3
"""Evaluador de métricas del lazo de control (OT-04 T4-4). HERRAMIENTA FUERA DEL LAZO: no publica nada.

Es el único código en ejecución que lee ``/verdad/odometria`` (contrato técnico, regla 4): la pose real del simulador sirve
SOLO para medir (error lateral real, holgura con el obstáculo, margen a la línea), nunca para navegar. Se lanza aparte, en
otra terminal, con la demo en marcha (``demo.launch.py`` no lo lanza).

Por cada cuadro (``/rv/pista_valida`` dispara la muestra) calcula: t_sim, x, y, yaw, abscisa s, tramo, d_real (error
lateral real respecto del eje, + = vehículo a la derecha), e percibido, e_ref_exacta, pista_valida, estado, v, ω,
obstáculo detectado, holgura vehículo–obstáculo y margen a la línea = limite_lateral − (|d_real| + semiancho).
Detecta vueltas por la abscisa y termina tras ``n_vueltas`` o ``t_max_s`` (tiempo de simulación; es tiempo de MEDICIÓN y
no actúa sobre el robot). Un rebase es un episodio EVADIR_OBSTACULO → SEGUIR_PISTA.

Uso (dentro del contenedor, con la simulación y los 3 nodos en marcha):

    export IGN_IP=127.0.0.1; source /rv/ros2_ws/install/setup.bash
    python3 /rv/herramientas/evaluador_metricas.py --config /rv/herramientas/metricas.yaml --mundo pista_ovalada \\
        --etiqueta humo [--escenario E-01 | --obst-x X --obst-y Y | --sin-obstaculo] [--hasta-rebase] [--grabar]

Salidas en ``<directorio_salida>/<etiqueta>_<mundo>/``: ``muestras.csv``, ``rebases.csv`` y ``resumen.txt``.
Código de salida: número de criterios incumplidos.
"""
import argparse
import csv
import math
import os
import signal
import statistics
import subprocess
import sys
import time
from typing import Dict, List, Optional, Tuple

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

import geometria_pista as gp
import trazabilidad
from rv_perception import vision_carril as vc

ANCHO_IMG_PX, ALTO_IMG_PX = 320, 240   # tamaño de imagen del sensor (model.sdf); solo para las distancias de mirada
PORCENTAJE = 100.0
SEGUIR = "SEGUIR_PISTA"
EVADIR = "EVADIR_OBSTACULO"
REINCORPORAR = "REINCORPORAR"
RECUPERAR = "RECUPERAR_PISTA"
PARADA = "PARADA_SEGURA"
PERIODO_SPIN_S = 0.05            # s de cada vuelta del bucle de espera (no es un umbral de la medición)
PERCENTIL_BAJO = 0.05            # p5 de la tasa de cuadros
NAN = float("nan")
COLUMNAS = ["t_sim", "x", "y", "yaw", "s", "vuelta", "tramo", "d_real", "e", "e_ref_exacta", "pista_valida", "estado",
            "v", "w", "obst_detectado", "obst_visible", "obst_x_norm", "obst_area", "dist_lente_obst", "holgura", "margen"]
COLUMNAS_REBASES = ["id", "exito", "completo", "t_inicio_s", "dist_lente_obst_inicio_m", "holgura_min_m", "margen_min_m",
                    "t_reincorporacion_s", "t_reidentificacion_s", "d_real_final_m",
                    "pista_perdida", "mae_5s_post_m", "ca13_estricto", "ca13_d04", "exito_estricto"]


def cargar_yaml(ruta: str) -> dict:
    """Lee un YAML. Entrada: ruta. Salida: diccionario."""
    with open(ruta, encoding="utf-8") as f:
        return yaml.safe_load(f)


def t_reidentificacion(filas: List[Dict], t_reinc: Optional[float], t_fin: Optional[float],
                       n_recuperada: int) -> Tuple[float, int]:
    """RF-09: tiempo desde el inicio de REINCORPORAR hasta recuperar la pista, si se llegó a perder.

    ``t_reidentificacion`` = instante en que ``pista_valida`` vuelve a ser verdadera ``n_recuperada`` cuadros seguidos
    tras una pérdida, menos el inicio de REINCORPORAR; 0 si la pista nunca se perdió desde ese inicio.
    Entradas: filas con ``t_sim`` (s) y ``pista_valida``; inicio de REINCORPORAR y fin del episodio (s, mismo origen que
    ``t_sim``); cuadros exigidos. Salida: (segundos, pista_perdida 0/1); (NaN, 0) si no hubo REINCORPORAR y
    (NaN, 1) si se perdió y no se recuperó dentro de los datos.
    """
    if t_reinc is None:
        return NAN, 0
    perdida, seguidos = False, 0
    for f in filas:
        if f["t_sim"] < t_reinc or (not perdida and t_fin is not None and f["t_sim"] > t_fin):
            continue
        if not f["pista_valida"]:
            perdida, seguidos = True, 0
        elif perdida:
            seguidos += 1
            if seguidos >= n_recuperada:
                return f["t_sim"] - t_reinc, 1
    return (NAN, 1) if perdida else (0.0, 0)


def mae_posterior(filas: List[Dict], t_fin: Optional[float], ventana_s: float) -> float:
    """MAE de |d_real| (m) en los ``ventana_s`` s de simulación posteriores a ``t_fin``.

    Entradas: filas con ``t_sim`` (s) y ``d_real`` (m), fin del rebase (s) y ventana (s). Salida: m; NaN si el episodio
    no terminó o los datos no cubren la ventana completa.
    """
    if t_fin is None or not filas or filas[-1]["t_sim"] < t_fin + ventana_s:
        return NAN
    return media([abs(f["d_real"]) for f in filas if t_fin <= f["t_sim"] <= t_fin + ventana_s])


def percentil(valores: List[float], fraccion: float) -> float:
    """Percentil por posición ordenada. Entradas: lista (cualquier unidad) y fracción en [0, 1]. Salida: valor; NaN si vacía."""
    if not valores:
        return NAN
    ordenados = sorted(valores)
    return ordenados[min(len(ordenados) - 1, int(fraccion * len(ordenados)))]


def media(valores: List[float]) -> float:
    """Media aritmética; NaN si la lista está vacía. Entrada: lista. Salida: media en la misma unidad."""
    return statistics.fmean(valores) if valores else NAN


class Episodio:
    """Estado de un rebase en curso (EVADIR_OBSTACULO → SEGUIR_PISTA)."""

    def __init__(self, indice: int, t: float, dist_inicio: float):
        """Abre el episodio. Entradas: número, tiempo de inicio (s de simulación) y distancia lente–cara inicial (m)."""
        self.indice = indice
        self.t_inicio = t
        self.dist_inicio = dist_inicio
        self.holgura_min = math.inf
        self.margen_min = math.inf
        self.t_reinc_inicio: Optional[float] = None      # salida de AVANZAR_LATERAL (entrada a REINCORPORAR)
        self.t_banda_desde: Optional[float] = None
        self.t_reincorporacion: Optional[float] = None
        self.t_fin: Optional[float] = None
        self.d_final = NAN


class Evaluador(Node):
    """Nodo de medición: acumula una fila por cuadro y calcula las métricas al terminar la corrida."""

    def __init__(self, cfg: dict, pista: dict, y_franjas: List[float], pesos: List[float], obstaculo: Optional[Tuple[float, float]],
                 hasta_rebase: bool, hasta_banda: bool = False):
        """Crea las suscripciones. Entradas: configuración, geometría de pista, distancias de mirada y pesos por franja,
        pose del cubo (None = sin obstáculo), bandera de terminar tras el primer rebase y bandera de terminar al entrar en
        la banda de reincorporación (prueba RF-05). Salida: ninguna."""
        super().__init__("evaluador_metricas", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.cfg, self.pista, self.y_franjas, self.pesos = cfg, pista, y_franjas, pesos
        self.obstaculo, self.hasta_rebase, self.hasta_banda = obstaculo, hasta_rebase, hasta_banda
        self.t_banda_run: Optional[float] = None         # inicio del intervalo sostenido con |d_real| en banda (RF-05)
        self.t_convergencia: Optional[float] = None      # s desde el inicio hasta |d_real| <= banda sostenido (RF-05)
        self.long, self.radio = pista["longitud_recta"], pista["radio_eje"]
        self.perimetro = gp.perimetro(self.long, self.radio)
        self.pose: Optional[Tuple[float, float, float]] = None
        self.e = 0.0
        self.obst = (0.0, 0.0, 0.0)
        self.estado = "SIN_ESTADO"
        self.v = self.w = 0.0
        self.filas: List[Dict[str, float]] = []
        self.episodios: List[Episodio] = []
        self.episodio: Optional[Episodio] = None
        self.estado_previo: Optional[str] = None
        self.s_previo: Optional[float] = None
        self.s_acum = 0.0
        self.t0: Optional[float] = None
        self.t_cierre: Optional[float] = None            # tiempo del cierre del primer rebase (--hasta-rebase)
        self.terminado = False
        self.motivo = ""
        self.llegadas_pista: List[Tuple[float, float]] = []    # (pared, sim) de cada /rv/pista_valida
        self.llegadas_camara: List[Tuple[float, float]] = []   # (pared, sim del header) de cada imagen
        self.create_subscription(Odometry, cfg["topico_verdad"], self._al_verdad, 10)
        self.create_subscription(Float32, cfg["topico_error"], self._al_error, 10)
        self.create_subscription(Float32MultiArray, cfg["topico_obstaculo"], self._al_obstaculo, 10)
        self.create_subscription(String, cfg["topico_estado"], self._al_estado, 10)
        self.create_subscription(Twist, cfg["topico_cmd_vel"], self._al_cmd, 10)
        self.create_subscription(Image, cfg["topico_imagen"], self._al_imagen, qos_profile_sensor_data)
        self.create_subscription(Bool, cfg["topico_pista_valida"], self._al_pista_valida, 10)

    def _ahora_s(self) -> float:
        """Tiempo de simulación actual (s)."""
        return self.get_clock().now().nanoseconds / 1e9

    def _al_verdad(self, msg: Odometry) -> None:
        """Guarda la pose real (solo medición). Entrada: Odometry."""
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, gp.yaw_de_cuaternion(q.z, q.w))

    def _al_error(self, msg: Float32) -> None:
        """Guarda el último error percibido. Entrada: Float32."""
        self.e = float(msg.data)

    def _al_obstaculo(self, msg: Float32MultiArray) -> None:
        """Guarda el último ``[detectado, x_norm, area_norm]``. Entrada: Float32MultiArray."""
        if len(msg.data) == 3:
            self.obst = (float(msg.data[0]), float(msg.data[1]), float(msg.data[2]))

    def _al_estado(self, msg: String) -> None:
        """Guarda el estado de la FSM (primer campo de ``ESTADO;e=..``). Entrada: String."""
        self.estado = msg.data.split(";")[0]

    def _al_cmd(self, msg: Twist) -> None:
        """Guarda la última orden de velocidad. Entrada: Twist."""
        self.v, self.w = msg.linear.x, msg.angular.z

    def _al_imagen(self, msg: Image) -> None:
        """Registra la llegada de un cuadro de cámara (solo la cabecera). Entrada: Image."""
        self.llegadas_camara.append((time.monotonic(), msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9))

    def _al_pista_valida(self, msg: Bool) -> None:
        """Toma una muestra por cuadro y actualiza vueltas, episodios de rebase y el fin de la corrida. Entrada: Bool."""
        if self.terminado or self.pose is None:
            return
        c = self.cfg
        t = self._ahora_s()
        self.llegadas_pista.append((time.monotonic(), t))
        x, y, yaw = self.pose
        s = gp.abscisa(x, y, self.long, self.radio)
        if self.s_previo is not None:
            ds = (s - self.s_previo + self.perimetro / 2.0) % self.perimetro - self.perimetro / 2.0
            self.s_acum += ds
        self.s_previo = s
        if self.t0 is None:
            self.t0 = t
        d_real = gp.distancia_con_signo(x, y, self.long, self.radio)
        margen = c["limite_lateral_m"] - (abs(d_real) + c["semiancho_vehiculo_m"])
        holgura = dist_lente = NAN
        visible = 0.0
        if self.obstaculo is not None:
            ox, oy = self.obstaculo
            holgura = gp.holgura_vehiculo_obstaculo(x, y, yaw, c["largo_delante_m"], c["largo_detras_m"],
                                                    c["semiancho_vehiculo_m"], ox, oy, c["lado_obstaculo_m"])
            dist_lente = gp.distancia_lente_cara(x, y, yaw, c["avance_lente_m"], ox, oy, c["lado_obstaculo_m"])
            lx, ly = x + c["avance_lente_m"] * math.cos(yaw), y + c["avance_lente_m"] * math.sin(yaw)
            azimut = math.atan2(-(ox - lx) * math.sin(yaw) + (oy - ly) * math.cos(yaw),
                                (ox - lx) * math.cos(yaw) + (oy - ly) * math.sin(yaw))
            visible = float(c["visible_dist_min_m"] <= dist_lente <= c["visible_dist_max_m"]
                            and abs(azimut) <= c["visible_ang_max_rad"])
        e_ref = gp.error_referencia_exacto(x, y, yaw, self.y_franjas, self.pesos, self.pista)
        self.filas.append({
            "t_sim": t - self.t0, "x": x, "y": y, "yaw": yaw, "s": s, "vuelta": int(max(0.0, self.s_acum) // self.perimetro) + 1,
            "tramo": gp.tramo(x, y, self.long), "d_real": d_real, "e": self.e, "e_ref_exacta": e_ref,
            "pista_valida": int(msg.data), "estado": self.estado, "v": self.v, "w": self.w,
            "obst_detectado": self.obst[0], "obst_visible": visible, "obst_x_norm": self.obst[1],
            "obst_area": self.obst[2], "dist_lente_obst": dist_lente, "holgura": holgura, "margen": margen})
        self._actualizar_episodios(t, d_real, holgura, margen, dist_lente)
        self.estado_previo = self.estado
        if self.hasta_banda and self.t_convergencia is None:
            if abs(d_real) <= c["banda_reincorporacion_m"]:
                self.t_banda_run = t if self.t_banda_run is None else self.t_banda_run
                if t - self.t_banda_run >= c["banda_sostenida_s"]:
                    self.t_convergencia = self.t_banda_run - self.t0
            else:
                self.t_banda_run = None
        self._revisar_fin(t)

    def _actualizar_episodios(self, t: float, d_real: float, holgura: float, margen: float, dist_lente: float) -> None:
        """Abre, actualiza y cierra el episodio de rebase según el estado de la FSM. Entradas: tiempo de simulación (s),
        d_real, holgura y margen (m) y distancia lente–cara (m)."""
        c = self.cfg
        if self.estado == EVADIR and self.episodio is None:
            self.episodio = Episodio(len(self.episodios) + 1, t, dist_lente)
            self.episodios.append(self.episodio)
        ep = self.episodio
        if ep is None:
            return
        if not math.isnan(holgura):
            ep.holgura_min = min(ep.holgura_min, holgura)
        ep.margen_min = min(ep.margen_min, margen)
        if self.estado == REINCORPORAR and ep.t_reinc_inicio is None:
            ep.t_reinc_inicio = t
        if ep.t_reinc_inicio is not None and ep.t_reincorporacion is None:
            if abs(d_real) <= c["banda_reincorporacion_m"]:
                ep.t_banda_desde = t if ep.t_banda_desde is None else ep.t_banda_desde
                if t - ep.t_banda_desde >= c["banda_sostenida_s"]:
                    ep.t_reincorporacion = ep.t_banda_desde - ep.t_reinc_inicio
            else:
                ep.t_banda_desde = None
        if self.estado == SEGUIR and self.estado_previo not in (None, SEGUIR):
            ep.t_fin, ep.d_final = t, d_real
            self.episodio = None
            if self.t_cierre is None:
                self.t_cierre = t

    def _revisar_fin(self, t: float) -> None:
        """Decide si la corrida terminó. Entrada: tiempo de simulación actual (s). Salida: ninguna (fija ``terminado``)."""
        c = self.cfg
        if self.hasta_banda:
            if self.t_convergencia is not None:
                self.terminado, self.motivo = True, "banda de reincorporación alcanzada (RF-05)"
        elif self.hasta_rebase:
            if self.t_cierre is not None and t - self.t_cierre >= c["post_rebase_s"]:
                self.terminado, self.motivo = True, "primer rebase completado"
        elif self.s_acum >= c["n_vueltas"] * self.perimetro:
            self.terminado, self.motivo = True, f"{c['n_vueltas']} vueltas completadas"
        t_max = c["t_max_escenario_s"] if (self.hasta_rebase or self.hasta_banda) else c["t_max_s"]
        if t - (self.t0 or t) >= t_max and not self.terminado:
            self.terminado, self.motivo = True, "t_max_s alcanzado"


# ---------------------------------------------------------------------------------------------------------------
# Cálculo de métricas
# ---------------------------------------------------------------------------------------------------------------
def tasas_fps(llegadas: List[Tuple[float, float]], ventana_s: float, columna: int) -> List[float]:
    """Tasa instantánea (Hz) por ventanas consecutivas de ``ventana_s``.

    Entradas: lista de (pared s, sim s), ventana (s) y columna (0 = reloj de pared, 1 = tiempo de simulación).
    Salida: lista de tasas en Hz (ventanas completas).
    """
    if len(llegadas) < 2:
        return []
    t0 = llegadas[0][columna]
    cuentas: Dict[int, int] = {}
    for ll in llegadas:
        k = int((ll[columna] - t0) // ventana_s)
        cuentas[k] = cuentas.get(k, 0) + 1
    ultimo = max(cuentas)
    return [cuentas[k] / ventana_s for k in sorted(cuentas) if k != ultimo]


def calcular(ev: Evaluador, cfg: dict, sin_obstaculo: bool) -> Tuple[List[str], List[dict], int]:
    """Calcula las métricas del resumen y los criterios. Entradas: evaluador con los datos, configuración y bandera de
    corrida sin obstáculo. Salida: (líneas del resumen, filas de rebases, número de criterios incumplidos)."""
    crit, filas = cfg["criterios"], ev.filas
    lineas: List[str] = []
    fallos = 0

    def informar(nombre: str, ok: bool, detalle: str) -> None:
        nonlocal fallos
        fallos += int(not ok)
        lineas.append(f"{nombre}: {'CUMPLE' if ok else 'NO CUMPLE'}  {detalle}")

    n = len(filas)
    duracion = filas[-1]["t_sim"] if filas else 0.0
    lineas.append(f"Muestras={n}  duración (sim)={duracion:.1f} s  vueltas completadas={ev.s_acum / ev.perimetro:.2f}  "
                  f"fin: {ev.motivo or 'interrumpida'}")
    seguir = [f for f in filas if f["estado"] == SEGUIR]
    por_tramo = {}
    for tramo in ("recta", "curva"):
        d = [abs(f["d_real"]) for f in seguir if f["tramo"] == tramo]
        d_con_signo = [f["d_real"] for f in seguir if f["tramo"] == tramo]
        por_tramo[tramo] = (media(d), max(d, default=NAN), media(d_con_signo), len(d))
        lineas.append(f"|d_real| en {tramo}s (SEGUIR_PISTA): MAE={por_tramo[tramo][0] * 100:.2f} cm  pico={por_tramo[tramo][1] * 100:.2f} cm  "
                      f"d medio con signo={por_tramo[tramo][2] * 100:+.2f} cm  muestras={por_tramo[tramo][3]}")
    if ev.hasta_banda:
        d0 = filas[0]["d_real"] if filas else NAN
        informar("RF-05", ev.t_convergencia is not None and ev.t_convergencia <= crit["reincorporacion_max_s"],
                 f"d0={d0 * 100:+.1f} cm: t hasta |d_real| <= {cfg['banda_reincorporacion_m'] * 100:.0f} cm = "
                 f"{ev.t_convergencia if ev.t_convergencia is not None else NAN:.2f} s (cota D-03 {crit['reincorporacion_max_s']} s)")
    margen_min = min((f["margen"] for f in filas), default=NAN)
    lineas.append(f"Margen mínimo a la línea (toda la corrida)={margen_min * 100:.2f} cm")
    validas = PORCENTAJE * sum(f["pista_valida"] for f in filas) / n if n else NAN
    desv_curva = statistics.pstdev([f["e"] for f in seguir if f["tramo"] == "curva"]) if sum(f["tramo"] == "curva" for f in seguir) > 1 else NAN
    lineas.append(f"e en curva: desviación típica={desv_curva:.3f}")
    # saltos |Δe| fuera de transiciones de la FSM, por vuelta
    saltos: Dict[int, int] = {}
    for i in range(2, n):
        a, b, antes = filas[i], filas[i - 1], filas[i - 2]
        if abs(a["e"] - b["e"]) > cfg["salto_e_max"] and a["estado"] == b["estado"] == antes["estado"]:
            saltos[a["vuelta"]] = saltos.get(a["vuelta"], 0) + 1
    vueltas = max((f["vuelta"] for f in filas), default=1)
    lineas.append(f"Saltos |Δe| > {cfg['salto_e_max']} fuera de transiciones, por vuelta: "
                  f"{[saltos.get(v, 0) for v in range(1, vueltas + 1)]}")
    # FPS en ambos relojes
    fps = {}
    for nombre, llegadas in (("pista_valida", ev.llegadas_pista), ("cámara", ev.llegadas_camara)):
        for etiqueta, col in (("pared", 0), ("sim", 1)):
            tasas = tasas_fps(llegadas, cfg["ventana_fps_s"], col)
            fps[(nombre, etiqueta)] = (media(tasas), min(tasas, default=NAN), percentil(tasas, PERCENTIL_BAJO))
            lineas.append(f"FPS {nombre} (reloj {etiqueta}): media={fps[(nombre, etiqueta)][0]:.1f}  mín={fps[(nombre, etiqueta)][1]:.1f}  "
                          f"p5={fps[(nombre, etiqueta)][2]:.1f}")
    # detección del obstáculo
    visibles = [f for f in filas if f["obst_visible"] > 0.0]
    if not sin_obstaculo:
        detec = PORCENTAJE * sum(f["obst_detectado"] > 0.5 for f in visibles) / len(visibles) if visibles else NAN
        lineas.append(f"Detección del obstáculo con el cubo visible: {detec:.1f} % de {len(visibles)} cuadros")
    fps_pista = fps[("pista_valida", "pared")]
    # rebases
    reb: List[dict] = []
    for ep in ev.episodios:
        completo = ep.t_fin is not None
        # CA-12: completo, sin contacto y sin pisar la línea; la reincorporación (CA-13) se informa aparte
        exito = completo and ep.holgura_min > 0.0 and ep.margen_min >= crit["margen_min_m"]
        t0 = ev.t0 or 0.0
        t_fin = ep.t_fin - t0 if completo else None
        t_reinc0 = ep.t_reinc_inicio - t0 if ep.t_reinc_inicio is not None else None
        t_reid, perdida = t_reidentificacion(filas, t_reinc0, t_fin, cfg["n_cuadros_pista_recuperada"])
        mae_post = mae_posterior(filas, t_fin, cfg["mae_post_s"])
        ca13_estricto = completo and abs(ep.d_final) <= cfg["banda_reincorporacion_m"]
        ca13_d04 = completo and abs(ep.d_final) <= crit["pico_max_m"] and mae_post <= cfg["banda_reincorporacion_m"]
        reb.append({"id": ep.indice, "exito": int(exito), "completo": int(completo), "t_inicio_s": ep.t_inicio - (ev.t0 or 0.0),
                    "dist_lente_obst_inicio_m": ep.dist_inicio, "holgura_min_m": ep.holgura_min,
                    "margen_min_m": ep.margen_min, "t_reincorporacion_s": ep.t_reincorporacion if ep.t_reincorporacion is not None else NAN,
                    "t_reidentificacion_s": t_reid, "d_real_final_m": ep.d_final, "pista_perdida": perdida,
                    "mae_5s_post_m": mae_post, "ca13_estricto": int(ca13_estricto), "ca13_d04": int(ca13_d04),
                    "exito_estricto": int(exito and ca13_estricto)})
    if not sin_obstaculo:
        ok_reb = sum(r["exito"] for r in reb)
        lineas.append(f"Rebases exitosos/total: {ok_reb}/{len(reb)}")
        lineas.append(f"CA-13 estricto (|d| <= {cfg['banda_reincorporacion_m'] * 100:.1f} cm al volver): "
                      f"{sum(r['ca13_estricto'] for r in reb)}/{len(reb)}")
        lineas.append(f"CA-13 D-04 (|d| <= {crit['pico_max_m'] * 100:.1f} cm al volver y MAE {cfg['mae_post_s']:.0f} s <= "
                      f"{cfg['banda_reincorporacion_m'] * 100:.1f} cm): {sum(r['ca13_d04'] for r in reb)}/{len(reb)}")
        t_reinc = [r["t_reincorporacion_s"] for r in reb if r["exito"] and not math.isnan(r["t_reincorporacion_s"])]
        lineas.append(f"t_reincorporación (RF-10): media={media(t_reinc):.2f} s  máx={max(t_reinc, default=NAN):.2f} s "
                      f"(cota D-03 = {crit['reincorporacion_max_s']} s)")
        for r in reb:
            lineas.append(f"  rebase {r['id']}: éxito={r['exito']} completo={r['completo']} dist_inicio={r['dist_lente_obst_inicio_m']:.2f} m "
                          f"holgura_mín={r['holgura_min_m'] * 100:.1f} cm margen_mín={r['margen_min_m'] * 100:.1f} cm "
                          f"t_reinc={r['t_reincorporacion_s']:.2f} s t_reident={r['t_reidentificacion_s']:.2f} s d_final={r['d_real_final_m'] * 100:+.1f} cm "
                          f"mae_5s={r['mae_5s_post_m'] * 100:.2f} cm pista_perdida={r['pista_perdida']}")
    else:
        eventos = sum(1 for i in range(1, n) if filas[i]["obst_detectado"] > 0.5 >= filas[i - 1]["obst_detectado"])
        eventos += int(n > 0 and filas[0]["obst_detectado"] > 0.5)
        fp_min = eventos / (duracion / 60.0) if duracion > 0 else NAN
        lineas.append(f"Falsos positivos (corrida sin obstáculo): {eventos} eventos en {duracion:.0f} s = {fp_min:.2f}/min; "
                      f"cuadros con detección={PORCENTAJE * sum(f['obst_detectado'] > 0.5 for f in filas) / max(n, 1):.2f} %")
    # criterios
    informar("CA-08", all(por_tramo[t][0] <= crit["mae_max_m"] for t in por_tramo if por_tramo[t][3])
             and max(por_tramo[t][1] for t in por_tramo if por_tramo[t][3]) <= crit["pico_max_m"] and margen_min >= crit["margen_min_m"],
             f"MAE rectas={por_tramo['recta'][0] * 100:.2f} cm curvas={por_tramo['curva'][0] * 100:.2f} cm (<= {crit['mae_max_m'] * 100:.1f}); "
             f"pico={max(por_tramo['recta'][1], por_tramo['curva'][1]) * 100:.2f} cm (<= {crit['pico_max_m'] * 100:.1f}); "
             f"margen mín={margen_min * 100:.2f} cm (>= {crit['margen_min_m'] * 100:.1f})")
    informar("CA-09", validas >= crit["validas_min_pct"], f"% de cuadros con pista válida={validas:.1f} (>= {crit['validas_min_pct']})")
    informar("CA-10", fps_pista[0] >= crit["fps_min"] and fps_pista[2] >= crit["fps_min"],
             f"FPS /rv/pista_valida (pared) media={fps_pista[0]:.1f} p5={fps_pista[2]:.1f} (>= {crit['fps_min']}); "
             f"en tiempo de simulación media={fps[('pista_valida', 'sim')][0]:.1f}")
    informar("CA-07 (dinámico, solo saltos)", all(saltos.get(v, 0) <= crit["saltos_e_max_por_vuelta"] for v in range(1, vueltas + 1)),
             f"saltos por vuelta={[saltos.get(v, 0) for v in range(1, vueltas + 1)]} (<= {crit['saltos_e_max_por_vuelta']})")
    return lineas, reb, fallos


def escribir(directorio: str, ev: Evaluador, lineas: List[str], reb: List[dict]) -> None:
    """Escribe ``muestras.csv``, ``rebases.csv`` y ``resumen.txt``. Entradas: carpeta, evaluador, líneas y rebases."""
    os.makedirs(directorio, exist_ok=True)
    with open(os.path.join(directorio, "muestras.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(COLUMNAS)
        for fila in ev.filas:
            w.writerow([f"{fila[c]:.5f}" if isinstance(fila[c], float) else fila[c] for c in COLUMNAS])
    with open(os.path.join(directorio, "rebases.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(COLUMNAS_REBASES)
        for r in reb:
            w.writerow([f"{r[c]:.4f}" if isinstance(r[c], float) else r[c] for c in COLUMNAS_REBASES])
    with open(os.path.join(directorio, "resumen.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(lineas) + "\n")


def main() -> int:
    """Punto de entrada. Salida: número de criterios incumplidos (0 = todo cumple; 99 si no hubo datos)."""
    ap = argparse.ArgumentParser(description="Evaluador de métricas del lazo (OT-04 T4-4); único lector de /verdad/odometria")
    ap.add_argument("--config", required=True, help="ruta de metricas.yaml")
    ap.add_argument("--mundo", required=True, help="nombre del mundo en ejecución (solo etiqueta la carpeta)")
    ap.add_argument("--etiqueta", required=True, help="etiqueta de la corrida (humo, E-01, base, ...)")
    grupo = ap.add_mutually_exclusive_group()
    grupo.add_argument("--escenario", help="ID de escenarios_rebase.yaml: pose del cubo del escenario")
    grupo.add_argument("--obst-x", type=float, help="x del cubo (m); requiere --obst-y")
    grupo.add_argument("--sin-obstaculo", action="store_true", help="corrida sin obstáculo (falsos positivos)")
    ap.add_argument("--obst-y", type=float, help="y del cubo (m)")
    ap.add_argument("--n-vueltas", type=int, help="sobrescribe n_vueltas del YAML")
    ap.add_argument("--hasta-rebase", action="store_true", help="termina tras el primer rebase completado")
    ap.add_argument("--hasta-banda", action="store_true", help="RF-05: termina al llegar a |d_real| <= banda sostenido")
    ap.add_argument("--grabar", action="store_true", help="graba un rosbag mcap local (no se entrega)")
    args = ap.parse_args()
    cfg = cargar_yaml(args.config)["herramienta"]
    if args.n_vueltas:
        cfg["n_vueltas"] = args.n_vueltas
    pista = cargar_yaml(cfg["pista_yaml"])["pista"]
    datos = cargar_yaml(cfg["percepcion_yaml"])["nodo_percepcion"]["ros__parameters"]
    campos = vc.ParametrosPercepcion.__dataclass_fields__
    valores = {k: v for k, v in datos.items() if k in campos}
    valores["pesos_franjas"] = tuple(valores["pesos_franjas"])
    p = vc.ParametrosPercepcion(**valores)
    control = cargar_yaml(cfg["control_yaml"])["nodo_control"]["ros__parameters"]
    cfg["n_cuadros_pista_recuperada"] = control["n_cuadros_pista_recuperada"]
    y_franjas = gp.distancias_franjas(p, ANCHO_IMG_PX, ALTO_IMG_PX, cfg["avance_lente_m"])
    if args.sin_obstaculo:
        obstaculo = None
    elif args.escenario:
        esc_cfg = cargar_yaml(cfg["escenarios_yaml"])["escenarios_rebase"]
        esc = next(e for e in esc_cfg["escenarios"] if e["id"] == args.escenario)
        obstaculo = gp.pose_obstaculo_escenario(esc, esc_cfg["pose_inicial_rebase"], pista)[:2]
    elif args.obst_x is not None and args.obst_y is not None:
        obstaculo = (args.obst_x, args.obst_y)
    else:
        obstaculo = (cfg["obstaculo_defecto"]["x"], cfg["obstaculo_defecto"]["y"])

    directorio = os.path.join(cfg["directorio_salida"], f"{args.etiqueta}_{args.mundo}")
    bag = None
    if args.grabar:
        os.makedirs(cfg["directorio_bags"], exist_ok=True)
        bag = subprocess.Popen(["ros2", "bag", "record", "-s", "mcap", "-o",
                                os.path.join(cfg["directorio_bags"], f"{args.etiqueta}_{args.mundo}_{int(time.time())}")]
                               + cfg["topicos_bag"])
    rclpy.init()
    ev = Evaluador(cfg, pista, y_franjas, list(p.pesos_franjas), obstaculo, args.hasta_rebase, args.hasta_banda)
    log = ev.get_logger()
    log.info(f"Evaluando {args.etiqueta}/{args.mundo}; Y por franja={[round(y, 3) for y in y_franjas]}; "
             f"obstáculo={'ninguno' if obstaculo is None else tuple(round(c, 3) for c in obstaculo)}")
    inicio_pared = time.monotonic()
    try:
        while rclpy.ok() and not ev.terminado:
            rclpy.spin_once(ev, timeout_sec=PERIODO_SPIN_S)
            if not ev.filas and time.monotonic() - inicio_pared > cfg["espera_datos_max_s"]:
                log.error("sin muestras: ¿corren la simulación y los 3 nodos con use_sim_time?")
                break
    except KeyboardInterrupt:
        log.warn("interrumpido: se calculan las métricas con lo medido")
    finally:
        if bag is not None:
            bag.send_signal(signal.SIGINT)
            bag.wait(timeout=30)
        ev.destroy_node()
        rclpy.shutdown()
    if not ev.filas:
        return 99
    lineas, reb, fallos = calcular(ev, cfg, args.sin_obstaculo)
    cabecera = f"Evaluación · {args.etiqueta} · {args.mundo} · obstáculo={'ninguno' if obstaculo is None else tuple(round(c, 3) for c in obstaculo)}"
    escribir(directorio, ev, [cabecera, trazabilidad.sello()] + lineas, reb)
    print("\n".join([cabecera] + lineas))
    return fallos


if __name__ == "__main__":
    sys.exit(main())
