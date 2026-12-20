#!/usr/bin/env python3
"""Compara ``ros2 param dump`` de un nodo con su YAML de configuración (OT-04c, CA-05). HERRAMIENTA fuera de los paquetes.

Uso:  python3 comparar_param_dump.py --par <nodo>:<config.yaml>:<dump.yaml> [--par ...] [--salida <resumen.txt>]
Cada clave del YAML de configuración debe aparecer en el volcado con el mismo valor. Las claves que solo existen en el
volcado (``use_sim_time``, parámetros internos de ROS) no cuentan. Código de salida: número de diferencias (tope 99).
"""
import argparse
import math
import os
import sys
from typing import List

import yaml

import trazabilidad

TOL = 1e-9                       # tolerancia relativa/absoluta al comparar reales
SALIDA_MAX = 99                  # mayor código de salida
AUSENTE = "<ausente>"


def parametros(documento: dict, nodo: str) -> dict:
    """Sección ``ros__parameters`` de ``nodo``. Entradas: YAML cargado (clave con o sin ``/``) y nombre. Salida: dict."""
    for clave, valor in (documento or {}).items():
        if clave.strip("/") == nodo:
            return valor["ros__parameters"]
    raise KeyError(f"el YAML no contiene el nodo '{nodo}'")


def iguales(a, b) -> bool:
    """Igualdad de valores de parámetro (reales con tolerancia, listas elemento a elemento, sin confundir bool con int)."""
    if isinstance(a, (list, tuple)) or isinstance(b, (list, tuple)):
        return (isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)) and len(a) == len(b)
                and all(iguales(x, y) for x, y in zip(a, b)))
    if isinstance(a, bool) or isinstance(b, bool):
        return type(a) is type(b) and a == b
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return math.isclose(a, b, rel_tol=TOL, abs_tol=TOL)
    return a == b


def diferencias(config: dict, volcado: dict) -> List[str]:
    """Lista ``clave: config=… dump=…`` de lo que no coincide. Entradas: parámetros del YAML y del volcado."""
    return [f"{k}: config={v!r} dump={volcado.get(k, AUSENTE)!r}" for k, v in config.items()
            if k not in volcado or not iguales(v, volcado[k])]


def main() -> int:
    """Punto de entrada. Salida: número de diferencias."""
    ap = argparse.ArgumentParser(description="CA-05: ros2 param dump contra los YAML")
    ap.add_argument("--par", action="append", required=True, help="nodo:config.yaml:dump.yaml")
    ap.add_argument("--salida", help="archivo de resumen")
    args = ap.parse_args()
    lineas, total = [], 0
    for par in args.par:
        nodo, ruta_config, ruta_dump = par.split(":")
        with open(ruta_config, encoding="utf-8") as f:
            config = parametros(yaml.safe_load(f), nodo)
        with open(ruta_dump, encoding="utf-8") as f:
            volcado = parametros(yaml.safe_load(f), nodo)
        difs = diferencias(config, volcado)
        total += len(difs)
        lineas.append(f"{nodo}: {len(config)} parámetros comparados, {len(difs)} diferencias")
        lineas += [f"  {d}" for d in difs]
    lineas.insert(0, f"CA-05: {'CUMPLE' if total == 0 else 'NO CUMPLE'}  diferencias={total}")
    lineas.append(trazabilidad.sello())
    texto = "\n".join(lineas) + "\n"
    if args.salida:
        os.makedirs(os.path.dirname(args.salida), exist_ok=True)
        with open(args.salida, "w", encoding="utf-8") as f:
            f.write(texto)
    sys.stdout.write(texto)
    return min(total, SALIDA_MAX)


if __name__ == "__main__":
    sys.exit(main())
