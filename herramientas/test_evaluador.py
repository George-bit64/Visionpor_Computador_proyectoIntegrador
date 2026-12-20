"""Pruebas sintéticas de las métricas del evaluador (OT-04c C-06). Requiere el entorno ROS (se ejecuta en Docker)."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
# vision_carril es puro: se toma del código fuente para no depender del workspace compilado
sys.path.insert(1, os.path.join(os.path.dirname(__file__), "..", "ros2_ws", "src", "rv_perception"))
ev = pytest.importorskip("evaluador_metricas")

DT = 0.1                         # s entre filas sintéticas
N = 5                            # cuadros para dar la pista por recuperada


def filas(validas, d=0.0):
    """Filas sintéticas a paso DT. Entradas: lista de pista_valida y |d_real| (m) constante."""
    return [{"t_sim": i * DT, "pista_valida": int(v), "d_real": d} for i, v in enumerate(validas)]


def test_nunca_perdida_da_cero():
    assert ev.t_reidentificacion(filas([1] * 50), 1.0, 3.0, N) == (0.0, 0)


def test_perdida_y_recuperada():
    validas = [1] * 15 + [0] * 5 + [1] * 30             # se pierde en t=1,5 s; vuelve en t=2,0 s
    t, perdida = ev.t_reidentificacion(filas(validas), 1.0, 4.0, N)
    assert perdida == 1
    assert t == pytest.approx(2.0 + (N - 1) * DT - 1.0)


def test_perdida_sin_recuperar_y_sin_reincorporar():
    t, perdida = ev.t_reidentificacion(filas([1] * 15 + [0] * 30), 1.0, None, N)
    assert math.isnan(t) and perdida == 1
    t, perdida = ev.t_reidentificacion(filas([1] * 15), None, None, N)
    assert math.isnan(t) and perdida == 0


def test_mae_posterior():
    assert ev.mae_posterior(filas([1] * 80, d=-0.02), 1.0, 5.0) == pytest.approx(0.02)
    assert math.isnan(ev.mae_posterior(filas([1] * 30), 1.0, 5.0))       # no hay 5 s de datos
    assert math.isnan(ev.mae_posterior(filas([1] * 80), None, 5.0))
