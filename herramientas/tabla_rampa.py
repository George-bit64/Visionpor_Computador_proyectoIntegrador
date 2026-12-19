#!/usr/bin/env python3
"""Tabla del barrido de rampa (OT-04c C-03) a partir de las corridas ``E-0x_r<r>_rep<n>_<mundo>``. Sin ROS.

Uso:  python3 herramientas/tabla_rampa.py [--metricas DIR] [--mundo pista_ovalada] [--salida tabla_rampa.md]
La regla de elección (D-08) es: la rampa más corta que cumpla margen >= 0, holgura >= 2 cm y CA-13 (D-04) en TODAS sus
corridas. Se informa además si la reincorporación terminó en la misma recta (sin pisar la curva).
"""
import argparse
import csv
import glob
import math
import os
import re
import statistics
import sys

import yaml

import geometria_pista as gp

HOLGURA_MIN_M = 0.02             # D-08: holgura mínima exigida
AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)


def leer_corrida(carpeta: str) -> dict:
    """Lee un rebase medido. Entrada: carpeta de la corrida. Salida: dict con exito=None si no hubo episodio."""
    with open(os.path.join(carpeta, "rebases.csv"), encoding="utf-8") as f:
        filas = list(csv.DictReader(f))
    if not filas:
        return {"sin_episodio": True}
    r = filas[0]
    with open(os.path.join(carpeta, "muestras.csv"), encoding="utf-8") as f:
        muestras = list(csv.DictReader(f))
    ini = next((i for i, m in enumerate(muestras) if m["estado"] == "REINCORPORAR"), None)
    misma = False
    if ini is not None:
        for m in muestras[ini:]:
            if m["tramo"] != "recta":
                break
            if m["estado"] == "SEGUIR_PISTA":
                misma = True
                break
    return {"sin_episodio": False, "completo": int(r["completo"]), "holgura": float(r["holgura_min_m"]),
            "margen": float(r["margen_min_m"]), "d_final": float(r["d_real_final_m"]), "mae5": float(r["mae_5s_post_m"]),
            "t_reinc": float(r["t_reincorporacion_s"]), "d04": int(r["ca13_d04"]), "estricto": int(r["ca13_estricto"]),
            "misma_recta": misma}


def cumple_d08(c: dict) -> bool:
    """¿La corrida cumple D-08? Entrada: dict de ``leer_corrida``."""
    return (not c["sin_episodio"] and c["completo"] == 1 and c["margen"] >= 0.0 and c["holgura"] >= HOLGURA_MIN_M
            and c["d04"] == 1)


def finitos(valores):
    """Valores sin NaN."""
    return [v for v in valores if not math.isnan(v)]


def main() -> int:
    """Punto de entrada. Salida: 0 si alguna rampa cumple; 1 si ninguna."""
    ap = argparse.ArgumentParser(description="Tabla del barrido de rampa (C-03)")
    ap.add_argument("--metricas", default=os.path.join(RAIZ, "docker", "salida", "metricas"))
    ap.add_argument("--mundo", default="pista_ovalada")
    ap.add_argument("--salida", default=os.path.join(RAIZ, "docker", "salida", "tabla_rampa.md"))
    args = ap.parse_args()
    leer = lambda *r: yaml.safe_load(open(os.path.join(RAIZ, *r), encoding="utf-8"))
    cfg = gp.configuracion_ventana(leer("ros2_ws", "src", "rv_gazebo", "config", "pista.yaml")["pista"],
                                   leer("herramientas", "escenarios_rebase.yaml")["escenarios_rebase"],
                                   leer("herramientas", "metricas.yaml")["herramienta"],
                                   leer("ros2_ws", "src", "rv_control", "config", "control.yaml")["nodo_control"]["ros__parameters"])
    rampas = {}
    for carpeta in sorted(glob.glob(os.path.join(args.metricas, f"E-0?_r*_rep?_{args.mundo}"))):
        m = re.match(rf"(E-\d\d)_r([\d.]+)_rep(\d+)_{args.mundo}$", os.path.basename(carpeta))
        if m:
            rampas.setdefault(float(m.group(2)), []).append((m.group(1), int(m.group(3)), leer_corrida(carpeta)))
    cm = lambda v: f"{v * 100:+.1f}"
    lineas = [f"# C-03 · Barrido de rampa · {args.mundo}", "",
              "| rampa (m) | ventana min–máx (m) | corridas | margen mín (cm) | holgura mín (cm) | \\|d\\| al volver media / máx (cm) "
              "| MAE 5 s máx (cm) | t_reinc media / máx (s) | termina en la recta | CA-13 estricto | cumple D-08 |",
              "|---|---|---|---|---|---|---|---|---|---|---|"]
    detalle = ["", "## Corridas", "", "| rampa | escenario | rep | margen | holgura | d_final | MAE 5 s | t_reinc | en la recta | D-08 |",
               "|---|---|---|---|---|---|---|---|---|---|"]
    elegida = None
    for r in sorted(rampas):
        corridas = rampas[r]
        ok = [c for *_, c in corridas if not c["sin_episodio"]]
        vmin, vmax = gp.ventana_obstaculo(r, cfg)
        d = finitos([abs(c["d_final"]) for c in ok])
        t = finitos([c["t_reinc"] for c in ok])
        n_ok = sum(cumple_d08(c) for *_, c in corridas)
        if n_ok == len(corridas) and elegida is None:
            elegida = r
        lineas.append(f"| {r} | {vmin:.2f}–{vmax:.2f} | {len(corridas)} | {cm(min((c['margen'] for c in ok), default=math.nan))} | "
                      f"{cm(min((c['holgura'] for c in ok), default=math.nan))} | "
                      f"{statistics.fmean(d) * 100:.1f} / {max(d) * 100:.1f} | "
                      f"{max(finitos([c['mae5'] for c in ok]), default=math.nan) * 100:.2f} | "
                      + (f"{statistics.fmean(t):.1f} / {max(t):.1f}" if t else "sin dato")
                      + f" | {sum(c['misma_recta'] for c in ok)}/{len(corridas)} | {sum(c['estricto'] for c in ok)}/{len(corridas)} | "
                      f"{n_ok}/{len(corridas)} |")
        for esc, rep, c in sorted(corridas, key=lambda z: z[:2]):
            if c["sin_episodio"]:
                detalle.append(f"| {r} | {esc} | {rep} | — | — | — | — | — | — | NO (sin rebase) |")
                continue
            detalle.append(f"| {r} | {esc} | {rep} | {cm(c['margen'])} | {cm(c['holgura'])} | {cm(c['d_final'])} | "
                           f"{c['mae5'] * 100:.2f} | {c['t_reinc']:.1f} | {'sí' if c['misma_recta'] else 'no'} | "
                           f"{'sí' if cumple_d08(c) else 'NO'} |")
    lineas += ["", f"Rampa elegida por D-08: {elegida if elegida is not None else 'NINGUNA cumple en todas sus corridas'}"]
    texto = "\n".join(lineas + detalle) + "\n"
    with open(args.salida, "w", encoding="utf-8") as f:
        f.write(texto)
    sys.stdout.write(texto)
    return 0 if elegida is not None else 1


if __name__ == "__main__":
    sys.exit(main())
