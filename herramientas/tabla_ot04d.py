#!/usr/bin/env python3
"""Tablas de la OT-04d a partir de las corridas ``<ID>_<etiqueta>_rep<n>_<mundo>``. Sin ROS.

Uso:  python3 herramientas/tabla_ot04d.py --etiqueta d2r0.6 --logs docker/salida [--salida tabla.md]
Columnas: las del barrido de rampa más ``dist_inicio``, ``n_cuadros_estable`` y la transición a EVADIR del log de control.
El criterio por corrida es el de ``tabla_rampa.cumple_d08`` (margen >= 0, holgura >= 2 cm y CA-13 D-04).
"""
import argparse
import csv
import glob
import os
import re
import sys

import yaml

import tabla_rampa as tr

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
PATRON_EVADIR = re.compile(r"SEGUIR_PISTA → EVADIR_OBSTACULO \(e=([+-][\d.]+), e_obj=([+-][\d.]+)\)")


def transicion_evadir(ruta_log: str):
    """Primera transición a EVADIR del log. Entrada: ruta. Salida: (e, e_obj, línea) o (None, None, "")."""
    with open(ruta_log, encoding="utf-8") as f:
        for linea in f:
            m = PATRON_EVADIR.search(linea)
            if m:
                return m.group(1), m.group(2), linea.strip()
    return None, None, ""


def main() -> int:
    """Punto de entrada. Salida: 0 si todas las corridas cumplen; 1 si alguna no."""
    ap = argparse.ArgumentParser(description="Tabla de corridas de la OT-04d")
    ap.add_argument("--etiqueta", required=True)
    ap.add_argument("--metricas", default=os.path.join(RAIZ, "docker", "salida", "metricas"))
    ap.add_argument("--logs", default=os.path.join(RAIZ, "docker", "salida"))
    ap.add_argument("--mundo", default="pista_ovalada")
    ap.add_argument("--n-cuadros-estable", type=int, help="valor usado; por omisión el de control.yaml")
    ap.add_argument("--salida")
    args = ap.parse_args()
    with open(os.path.join(RAIZ, "ros2_ws", "src", "rv_control", "config", "control.yaml"), encoding="utf-8") as f:
        n_estable = args.n_cuadros_estable or yaml.safe_load(f)["nodo_control"]["ros__parameters"]["n_cuadros_estable"]
    lineas = [f"# OT-04d · corridas {args.etiqueta} · {args.mundo}", "",
              "| escenario | rep | n_cuadros_estable | e al entrar en EVADIR | e_obj | dist_inicio (m) | holgura (cm) "
              "| margen (cm) | d_final (cm) | MAE 5 s (cm) | t_reinc (s) | RF-11 | cumple |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    logs, todas, total = ["", "## Transiciones a EVADIR (línea del log)", "", "```"], True, 0
    for carpeta in sorted(glob.glob(os.path.join(args.metricas, f"*_{args.etiqueta}_rep?_{args.mundo}"))):
        esc, rep = re.match(rf"(.+?)_{re.escape(args.etiqueta)}_rep(\d+)_", os.path.basename(carpeta)).groups()
        ruta_log = os.path.join(args.logs, f"campania_{args.mundo}_{esc}_{args.etiqueta}_rep{rep}_control.log")
        e, e_obj, linea = transicion_evadir(ruta_log)
        with open(ruta_log, encoding="utf-8") as f:
            rf11 = sum("RF-11" in x for x in f)
        c = tr.leer_corrida(carpeta)
        total += 1
        logs.append(f"{esc} rep{rep}: {linea}")
        if c["sin_episodio"]:
            lineas.append(f"| {esc} | {rep} | {n_estable} | {e} | {e_obj} | — | — | — | — | — | — | {rf11} | NO (sin rebase) |")
            todas = False
            continue
        with open(os.path.join(carpeta, "rebases.csv"), encoding="utf-8") as f:
            dist = float(next(csv.DictReader(f))["dist_lente_obst_inicio_m"])
        ok = tr.cumple_d08(c)
        todas = todas and ok
        lineas.append(f"| {esc} | {rep} | {n_estable} | {e} | {e_obj} | {dist:.2f} | {c['holgura'] * 100:+.1f} | "
                      f"{c['margen'] * 100:+.1f} | {c['d_final'] * 100:+.1f} | {c['mae5'] * 100:.2f} | {c['t_reinc']:.1f} | "
                      f"{rf11} | {'sí' if ok else 'NO'} |")
    texto = "\n".join(lineas + logs + ["```"]) + "\n"
    if args.salida:
        with open(args.salida, "w", encoding="utf-8") as f:
            f.write(texto)
    sys.stdout.write(texto)
    return 0 if todas and total else 1


if __name__ == "__main__":
    sys.exit(main())
