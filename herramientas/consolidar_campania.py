#!/usr/bin/env python3
"""Consolida la campaña congelada del Hito 3 en ``docs/RESULTADOS_H3.md`` (OT-04c C-08). Sin ROS ni Gazebo.

Lee ``docker/salida/metricas/<etiqueta>_<mundo>/resumen.txt`` y ``rebases.csv``. Rechaza las corridas cuyo ``commit=`` no
sea el HEAD o cuyo ``yaml_sha``/``codigo_sha`` no coincidan con el árbol actual. Ningún número se escribe a mano.

Uso:  python3 herramientas/consolidar_campania.py [--metricas DIR] [--salida docs/RESULTADOS_H3.md]
Código de salida: 0 si no se rechazó ninguna corrida; 1 si se rechazó alguna.
"""
import argparse
import csv
import math
import os
import re
import statistics
import sys
from typing import Dict, List, Optional

import trazabilidad

MUNDOS = ("pista_ovalada", "pista_ovalada_luz_baja", "pista_ovalada_luz_alta")
RECTAS = ("E-01", "E-02", "E-03", "E-04", "E-05", "E-06", "E-07", "E-11", "E-12")
CURVAS = ("E-08", "E-09", "E-10")
COTA_RF05_S = 4.8                # requisito vigente antes de D-06
COTA_RF10_S = 4.8
COTA_CA14_S = 0.5
MIN_REBASES_CA12 = 12
MIN_EXITO_CA12 = 0.90
N_DISPERSION = 5                 # con n menor se informa mín–máx en lugar de σ
PERCENTIL_95 = 0.95
NAN = float("nan")


def p95(v: List[float]) -> float:
    """Percentil 95 por posición ordenada; NaN si la lista está vacía."""
    return sorted(v)[min(len(v) - 1, int(PERCENTIL_95 * len(v)))] if v else NAN


def estad(v: List[float], escala: float = 1.0, dec: int = 2) -> str:
    """``n, media y dispersión`` (σ, o mín–máx si n < 5) de una lista. Entradas: valores, factor de escala y decimales."""
    v = [x * escala for x in v if not math.isnan(x)]
    if not v:
        return "sin dato"
    disp = (f"σ {statistics.pstdev(v):.{dec}f}" if len(v) >= N_DISPERSION else f"{min(v):.{dec}f}–{max(v):.{dec}f}")
    return f"n={len(v)} media {statistics.fmean(v):.{dec}f} ({disp})"


def veredicto(ok: Optional[bool]) -> str:
    """CUMPLE / NO CUMPLE / NO MEDIDO."""
    return "NO MEDIDO" if ok is None else ("CUMPLE" if ok else "NO CUMPLE")


def numero(patron: str, texto: str) -> float:
    """Primer grupo numérico de ``patron`` en ``texto``; NaN si no aparece."""
    m = re.search(patron, texto)
    return float(m.group(1)) if m else NAN


class Campania:
    """Corridas válidas de la carpeta de métricas, indexadas por (mundo, etiqueta)."""

    def __init__(self, directorio: str):
        """Lee y filtra las corridas por trazabilidad. Entrada: carpeta de métricas."""
        self.textos: Dict[tuple, str] = {}
        self.rebases: Dict[tuple, List[dict]] = {}
        self.carpetas: Dict[tuple, str] = {}
        self.rechazadas: List[str] = []
        esperado = trazabilidad.sello()
        patron = re.compile(r"^(SIN(?:_rep\d+)?|E-\d\d(?:_rep2)?|RF05_rep\d+|RF11_rep\d+|CA\d\d)_(" + "|".join(MUNDOS) + r")$")
        for nombre in sorted(os.listdir(directorio)):
            m = patron.match(nombre)
            ruta = os.path.join(directorio, nombre, "resumen.txt")
            if not m or not os.path.isfile(ruta):
                continue
            with open(ruta, encoding="utf-8") as f:
                texto = f.read()
            if esperado not in texto:
                self.rechazadas.append(nombre)
                continue
            clave = (m.group(2), m.group(1))
            self.textos[clave] = texto
            self.carpetas[clave] = os.path.join(directorio, nombre)
            csv_reb = os.path.join(directorio, nombre, "rebases.csv")
            if os.path.isfile(csv_reb):
                with open(csv_reb, encoding="utf-8") as f:
                    self.rebases[clave] = list(csv.DictReader(f))

    def de(self, mundo: str, patron: str) -> List[tuple]:
        """Claves de un mundo cuya etiqueta cumple la expresión ``patron`` completa."""
        return [k for k in self.textos if k[0] == mundo and re.fullmatch(patron, k[1])]

    def intentos(self, mundo: str, ids) -> List[dict]:
        """Un registro por intento de rebase (sin episodio cuenta como intento fallido)."""
        salida = []
        for k in self.de(mundo, "(" + "|".join(ids) + ")(_rep2)?"):
            filas = self.rebases.get(k, [])
            r = dict(filas[0]) if filas else {}
            r.update({"clave": k, "escenario": k[1].split("_")[0], "hubo": bool(filas), "misma_recta": self.misma_recta(k)})
            salida.append(r)
        return salida

    def misma_recta(self, clave: tuple) -> bool:
        """¿La reincorporación terminó sin salir de la recta en la que empezó? Entrada: clave de la corrida."""
        ruta = os.path.join(self.carpetas[clave], "muestras.csv")
        if not os.path.isfile(ruta):
            return False
        dentro = False
        with open(ruta, encoding="utf-8") as f:
            for m in csv.DictReader(f):
                dentro = dentro or m["estado"] == "REINCORPORAR"
                if dentro and m["tramo"] != "recta":
                    return False
                if dentro and m["estado"] == "SEGUIR_PISTA":
                    return True
        return False


def col(filas: List[dict], nombre: str) -> List[float]:
    """Columna numérica de los intentos con episodio, sin NaN."""
    return [x for x in (float(r[nombre]) for r in filas if r["hubo"]) if not math.isnan(x)]


def criterios_mundo(c: Campania, mundo: str) -> Dict[str, tuple]:
    """Calcula cada criterio de un mundo. Salida: {id: (texto de n/media/dispersión, cumple | None)}."""
    res: Dict[str, tuple] = {}

    def simple(clave: str, etiqueta: str, patron: str, unidad: str = ""):
        k = c.de(mundo, etiqueta)
        if not k:
            res[clave] = ("sin dato", None)
            return
        linea = next((l for l in c.textos[k[0]].splitlines() if l.startswith(patron)), "")
        res[clave] = (linea[len(patron):].split("  ", 1)[-1].strip() + unidad, linea.startswith(patron + ": CUMPLE") if linea else None)

    simple("CA-03", "CA03", "CA-03")
    simple("CA-05", "CA05", "CA-05")
    k = c.de(mundo, "CA06")
    if k:
        t = c.textos[k[0]]
        cp = [l for l in t.splitlines() if re.match(r"CA-P[135]:", l)]
        res["CA-06"] = ("; ".join(l.split("  ", 1)[1] for l in cp), bool(cp) and all(": CUMPLE" in l for l in cp))
    else:
        res["CA-06"] = ("sin dato", None)
    sin = [c.textos[k] for k in c.de(mundo, r"SIN(_rep\d+)?")]
    for ident, patron, medida, texto in (
            ("CA-07", "CA-07 (dinámico, solo saltos)", None, "saltos"),
            ("CA-08", "CA-08", r"\|d_real\| en curvas \(SEGUIR_PISTA\): MAE=([\d.]+)", "MAE curva (cm)"),
            ("CA-09", "CA-09", r"pista válida=([\d.]+)", "% válidas"),
            ("CA-10", "CA-10", r"\(pared\) media=([\d.]+)", "FPS pared")):
        lineas = [l for t in sin for l in t.splitlines() if l.startswith(patron + ":")]
        if not lineas:
            res[ident] = ("sin dato", None)
            continue
        if medida:
            detalle = texto + " " + estad([numero(medida, t) for t in sin])
            if ident == "CA-08":
                detalle = ("MAE recta (cm) " + estad([numero(r"en rectas \(SEGUIR_PISTA\): MAE=([\d.]+)", t) for t in sin])
                           + "; " + detalle + "; pico (cm) " + estad([numero(r"pico=([\d.]+) cm \(<=", t) for t in sin]))
        else:
            detalle = lineas[0].split("  ", 1)[1]
        res[ident] = (detalle, all(": CUMPLE" in l for l in lineas))
    fp = [numero(r"= ([\d.]+)/min", t) for t in sin]
    calib = c.de(mundo, "CA11")
    if calib:
        t = c.textos[calib[0]]
        linea = next((l for l in t.splitlines() if l.startswith("CA-11")), "")
        cotas = re.search(r"d_min=([\d.]+) m\s+d_max=([\d.]+)", t)
        res["CA-11"] = ((linea.split("  ", 1)[-1] + (f"; d_min={cotas.group(1)} m d_max={cotas.group(2)} m" if cotas else "")
                         + "; FP/min " + estad(fp)),
                        ": CUMPLE" in linea and bool(fp) and max(fp) <= 2.0)
    else:
        res["CA-11"] = ("sin calibración; FP/min " + estad(fp), None)
    rectas = c.intentos(mundo, RECTAS)
    if rectas:
        exitos = sum(int(r["exito"]) for r in rectas if r["hubo"])
        contactos = sum(1 for r in rectas if r["hubo"] and float(r["holgura_min_m"]) <= 0.0)
        pisadas = sum(1 for r in rectas if r["hubo"] and float(r["margen_min_m"]) < 0.0)
        res["CA-12"] = (f"{exitos}/{len(rectas)} exitosos, {contactos} contactos, {pisadas} con margen < 0; holgura (cm) "
                        f"{estad(col(rectas, 'holgura_min_m'), 100)}",
                        len(rectas) >= MIN_REBASES_CA12 and exitos / len(rectas) >= MIN_EXITO_CA12 and contactos == 0
                        and pisadas == 0)
        for ident, campo in (("CA-13 estricto", "ca13_estricto"), ("CA-13 (D-04)", "ca13_d04")):
            ok = sum(int(r[campo]) for r in rectas if r["hubo"])
            res[ident] = (f"{ok}/{len(rectas)} rebases; |d| al volver (cm) "
                          f"{estad([abs(x) for x in col(rectas, 'd_real_final_m')], 100)}; MAE 5 s (cm) "
                          f"{estad(col(rectas, 'mae_5s_post_m'), 100)}", ok == len(rectas))
        t = col(rectas, "t_reincorporacion_s")
        res["RF-10"] = (f"(s) {estad(t)}; máx {max(t, default=NAN):.1f}; {sum(r['misma_recta'] for r in rectas)}/{len(rectas)} "
                        f"terminan en la misma recta", bool(t) and len(t) == len(rectas) and max(t) <= COTA_RF10_S)
        t = col(rectas, "t_reidentificacion_s")
        perdidas = sum(int(r["pista_perdida"]) for r in rectas if r["hubo"])
        res["RF-09"] = (f"(s) {estad(t)}; pista perdida en {perdidas}/{len(rectas)}", None if not t else len(t) == len(rectas))
    rf05 = [numero(r"t hasta \|d_real\| <= \d+ cm = ([\d.]+) s", c.textos[k]) for k in c.de(mundo, r"RF05_rep\d+")]
    validos = [x for x in rf05 if not math.isnan(x)]
    res["RF-05"] = ((f"(s) {estad(validos)}; p95 {p95(validos):.2f}; sin converger {len(rf05) - len(validos)}"
                     if rf05 else "sin dato"), None if not rf05 else len(validos) == len(rf05) and max(validos) <= COTA_RF05_S)
    rf11 = [c.textos[k] for k in c.de(mundo, r"RF11_rep\d+")]
    paradas = [numero(r"parada=([\d.]+) s", t) for t in rf11]
    res["CA-14"] = ((f"parada (s) {estad(paradas, 1.0, 3)}; máx {max(paradas):.3f}; {sum('-> CUMPLE' in t for t in rf11)}/{len(rf11)} "
                     f"con PARADA_SEGURA y retoma" if rf11 else "sin dato"),
                    None if not rf11 else all("-> CUMPLE" in t for t in rf11))
    return res


def documento(c: Campania) -> str:
    """Construye el Markdown de resultados. Entrada: campaña. Salida: texto."""
    orden = ["CA-03", "CA-05", "CA-06", "CA-07", "CA-08", "CA-09", "CA-10", "CA-11", "CA-12", "CA-13 estricto",
             "CA-13 (D-04)", "CA-14", "RF-05", "RF-09", "RF-10"]
    por_mundo = {m: criterios_mundo(c, m) for m in MUNDOS}
    lin = ["# Resultados del Hito 3 · campaña con la configuración congelada", "",
           "Generado por `herramientas/consolidar_campania.py`; ningún número está escrito a mano.", "",
           f"Trazabilidad: `{trazabilidad.sello()}`. Corridas válidas: {len(c.textos)}; rechazadas por sello distinto: "
           f"{len(c.rechazadas)}{' (' + ', '.join(c.rechazadas) + ')' if c.rechazadas else ''}.", "",
           "## Criterios por mundo", "", "| Criterio | Mundo | n, media y dispersión | Veredicto |", "|---|---|---|---|"]
    for ident in orden:
        for m in MUNDOS:
            texto, ok = por_mundo[m].get(ident, ("sin dato", None))
            lin.append(f"| {ident} | {m} | {texto.replace('|', chr(92) + '|')} | {veredicto(ok)} |")
    lin += ["", "## Por escenario y mundo", "",
            "| Escenario | Mundo | n | exitosos | holgura mín (cm) | margen mín (cm) | d al volver (cm) | MAE 5 s (cm) | "
            "t_reinc (s) | t_reident (s) | termina en la misma recta |", "|---|---|---|---|---|---|---|---|---|---|---|"]
    for esc in RECTAS + CURVAS:
        for m in MUNDOS:
            r = c.intentos(m, (esc,))
            if not r:
                lin.append(f"| {esc} | {m} | 0 | — | — | — | — | — | — | — | — |")
                continue
            f = lambda campo, k=100.0, fn=min: (f"{fn(col(r, campo)) * k:+.1f}" if col(r, campo) else "—")
            media = lambda campo, k=1.0: (f"{statistics.fmean(col(r, campo)) * k:+.2f}" if col(r, campo) else "—")
            lin.append(f"| {esc}{' (curva)' if esc in CURVAS else ''} | {m} | {len(r)} | "
                       f"{sum(int(x['exito']) for x in r if x['hubo'])}/{len(r)} | {f('holgura_min_m')} | {f('margen_min_m')} | "
                       f"{media('d_real_final_m', 100)} | {media('mae_5s_post_m', 100)} | {media('t_reincorporacion_s')} | "
                       f"{media('t_reidentificacion_s')} | {sum(x['misma_recta'] for x in r)}/{len(r)} |")
    lin += ["", "## Limitaciones medidas", ""]
    for m in MUNDOS:
        curva = c.intentos(m, CURVAS)
        if curva:
            lin.append(f"- Rebase en curva, {m} (D-05): {sum(int(x['exito']) for x in curva if x['hubo'])}/{len(curva)} exitosos; "
                       f"margen mín {min(col(curva, 'margen_min_m'), default=NAN) * 100:+.1f} cm.")
        for esc in ("E-06", "E-07"):
            r = c.intentos(m, (esc,))
            if col(r, "holgura_min_m"):
                lin.append(f"- {esc} (tras curva), {m}: holgura mín {min(col(r, 'holgura_min_m')) * 100:+.1f} cm, "
                           f"{sum(int(x['exito']) for x in r if x['hubo'])}/{len(r)} exitosos.")
        for ident in ("RF-05", "RF-10"):
            if ident in por_mundo[m]:
                lin.append(f"- {ident}, {m}: {por_mundo[m][ident][0]} → {veredicto(por_mundo[m][ident][1])}.")
    return "\n".join(lin) + "\n"


def main() -> int:
    """Punto de entrada. Salida: 1 si se rechazó alguna corrida por trazabilidad."""
    raiz = trazabilidad.RAIZ
    ap = argparse.ArgumentParser(description="Consolidación de la campaña congelada (C-08)")
    ap.add_argument("--metricas", default=os.path.join(raiz, "docker", "salida", "metricas"))
    ap.add_argument("--salida", default=os.path.join(raiz, "docs", "RESULTADOS_H3.md"))
    args = ap.parse_args()
    c = Campania(args.metricas)
    with open(args.salida, "w", encoding="utf-8") as f:
        f.write(documento(c))
    sys.stderr.write(f"{args.salida}: {len(c.textos)} corridas, {len(c.rechazadas)} rechazadas\n")
    return int(bool(c.rechazadas))


if __name__ == "__main__":
    sys.exit(main())
