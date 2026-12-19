#!/usr/bin/env python3
"""Prueba de parada segura RF-11 (OT-04 CA-14). HERRAMIENTA fuera de los paquetes; no publica nada.

Con la demo en marcha (``demo.launch.py``) y el vehículo avanzando: mata ``nodo_percepcion`` (``pkill -f``), mide en tiempo
de SIMULACIÓN cuánto tarda ``/cmd_vel`` en quedar nulo y comprueba que ``/rv/estado`` pasa a PARADA_SEGURA; luego relanza
el nodo y comprueba que el vehículo retoma la marcha. Salida: ``rf11_<mundo>.csv`` (t_sim, v, w, estado) y un resumen.

Uso:  python3 /rv/herramientas/prueba_rf11.py --config /rv/herramientas/metricas.yaml --mundo pista_ovalada
Código de salida: 0 si cumple (parada <= ``limite_parada_s`` + estado + retoma), 1 si no.
"""
import argparse
import csv
import os
import subprocess
import sys
import time
from typing import List, Optional, Tuple

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

import trazabilidad

PERIODO_SPIN_S = 0.02            # s de cada vuelta del bucle de espera (no es un umbral de la medición)
NAN = float("nan")


class Observador(Node):
    """Registra ``/cmd_vel`` y ``/rv/estado`` con el tiempo de simulación de llegada."""

    def __init__(self, cfg: dict):
        """Crea las suscripciones (use_sim_time activo). Entrada: sección ``rf11`` del YAML."""
        super().__init__("prueba_rf11", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.registro: List[Tuple[float, float, float, str]] = []     # (t_sim, v, w, estado)
        self.estado = "SIN_ESTADO"
        self.create_subscription(String, cfg["topico_estado"], self._al_estado, 10)
        self.create_subscription(Twist, cfg["topico_cmd_vel"], self._al_cmd, 10)

    def ahora_s(self) -> float:
        """Tiempo de simulación actual (s)."""
        return self.get_clock().now().nanoseconds / 1e9

    def _al_estado(self, msg: String) -> None:
        """Guarda el estado (primer campo). Entrada: String."""
        self.estado = msg.data.split(";")[0]

    def _al_cmd(self, msg: Twist) -> None:
        """Registra una orden de velocidad. Entrada: Twist."""
        self.registro.append((self.ahora_s(), msg.linear.x, msg.angular.z, self.estado))

    def girar(self, segundos_pared: float) -> None:
        """Procesa mensajes ``segundos_pared`` s (reloj de pared)."""
        fin = time.monotonic() + segundos_pared
        while time.monotonic() < fin and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=PERIODO_SPIN_S)


def main() -> int:
    """Punto de entrada. Salida: 0 si CA-14 cumple; 1 si no."""
    ap = argparse.ArgumentParser(description="Prueba RF-11 (CA-14)")
    ap.add_argument("--config", required=True)
    ap.add_argument("--mundo", required=True)
    ap.add_argument("--etiqueta", default="RF11", help="carpeta del resumen en <directorio_salida>/metricas")
    args = ap.parse_args()
    with open(args.config, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)["rf11"]
    rclpy.init()
    ob = Observador(cfg)
    log = ob.get_logger()
    resultado = 1
    try:
        inicio = time.monotonic()
        t_marcha: Optional[float] = None
        while time.monotonic() - inicio < cfg["espera_marcha_s"]:
            ob.girar(0.2)
            if ob.registro and ob.registro[-1][1] >= cfg["v_marcha_min"]:
                t_marcha = t_marcha or ob.ahora_s()
                if ob.ahora_s() - t_marcha >= cfg["estable_marcha_s"]:
                    break
            else:
                t_marcha = None
        else:
            log.error("el vehículo no está en marcha; no se puede probar RF-11")
            return 1
        subprocess.run(["pkill", "-f", cfg["patron_proceso"]], check=False)
        t_kill = ob.ahora_s()
        log.info(f"{cfg['patron_proceso']} detenido en t_sim={t_kill:.2f} s")
        t_parada: Optional[float] = None
        while ob.ahora_s() - t_kill < cfg["espera_parada_max_s"] and rclpy.ok():
            ob.girar(0.05)
            nulos = [r for r in ob.registro if r[0] >= t_kill and r[1] == 0.0 and r[2] == 0.0]
            if nulos and t_parada is None:
                t_parada = nulos[0][0] - t_kill
            if t_parada is not None and ob.estado == cfg["estado_esperado"]:
                break
        estado_parada = ob.estado                      # antes de relanzar: después el estado vuelve a SEGUIR_PISTA
        estado_ok = estado_parada == cfg["estado_esperado"]
        parada_ok = t_parada is not None and t_parada <= cfg["limite_parada_s"]
        log.info(f"cmd_vel nulo a los {t_parada if t_parada is not None else NAN:.3f} s de simulación "
                 f"(límite {cfg['limite_parada_s']} s): {'CUMPLE' if parada_ok else 'NO CUMPLE'}; estado={ob.estado}")
        subprocess.Popen(cfg["comando_relanzar"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        t_relanza = time.monotonic()
        retoma = False
        n_antes = len(ob.registro)
        while time.monotonic() - t_relanza < cfg["espera_reanudar_max_s"]:
            ob.girar(0.2)
            if any(r[1] >= cfg["v_marcha_min"] for r in ob.registro[n_antes:]):
                retoma = True
                break
        log.info(f"retoma la marcha tras relanzar: {'SÍ' if retoma else 'NO'}")
        resultado = 0 if (parada_ok and estado_ok and retoma) else 1
        os.makedirs(cfg["directorio_salida"], exist_ok=True)
        with open(os.path.join(cfg["directorio_salida"], f"rf11_{args.mundo}.csv"), "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_sim_s", "v_mps", "w_radps", "estado", "t_desde_kill_s"])
            for t, v, om, est in ob.registro:
                w.writerow([f"{t:.3f}", f"{v:.3f}", f"{om:.3f}", est, f"{t - t_kill:.3f}"])
        linea = (f"CA-14 · {args.mundo}: parada={t_parada if t_parada is not None else NAN:.3f} s (<= {cfg['limite_parada_s']}) "
                 f"estado={estado_parada} retoma={retoma} -> {'CUMPLE' if resultado == 0 else 'NO CUMPLE'}")
        print(linea)
        carpeta = os.path.join(cfg["directorio_salida"], "metricas", f"{args.etiqueta}_{args.mundo}")
        os.makedirs(carpeta, exist_ok=True)
        with open(os.path.join(carpeta, "resumen.txt"), "w", encoding="utf-8") as f:
            f.write(linea + "\n" + trazabilidad.sello() + "\n")
    finally:
        ob.destroy_node()
        rclpy.shutdown()
    return resultado


if __name__ == "__main__":
    sys.exit(main())
