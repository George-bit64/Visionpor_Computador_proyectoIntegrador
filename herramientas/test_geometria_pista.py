"""Pruebas de ``geometria_pista`` (sin ROS). Ejecutar:  python3 -m pytest herramientas/test_geometria_pista.py"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
import geometria_pista as gp  # noqa: E402

PISTA = {"longitud_recta": 3.0, "radio_eje": 1.0, "ancho_entre_lineas": 0.6}
Y_FRANJAS = (0.70, 0.60, 0.51)   # m (OT-04 modelo cinemático)
PESOS = (0.5, 0.3, 0.2)
TOL = 1e-6


def test_recta_centrada_da_error_cero_y_signo():
    assert gp.error_referencia_exacto(-1.2, -1.0, 0.0, Y_FRANJAS, PESOS, PISTA) == pytest.approx(0.0, abs=TOL)
    # vehículo a la derecha del eje (y más negativo, hacia fuera) ⇒ e > 0
    assert gp.error_referencia_exacto(-1.2, -1.1, 0.0, Y_FRANJAS, PESOS, PISTA) > 0
    assert gp.error_referencia_exacto(-1.2, -0.9, 0.0, Y_FRANJAS, PESOS, PISTA) < 0


def test_recta_coincide_con_la_formula_lineal():
    d, psi = 0.05, math.radians(3)                 # vehículo a la derecha con rumbo hacia la derecha (yaw negativo)
    e = gp.error_referencia_exacto(-1.2, -1.0 - d, -psi, Y_FRANJAS, PESOS, PISTA)
    esperado = sum(w * (d / math.cos(psi) + y * math.tan(psi)) for y, w in zip(Y_FRANJAS, PESOS)) / (sum(PESOS) * 0.3)
    assert e == pytest.approx(esperado, rel=1e-6)


def test_curva_centrada_corrige_el_sesgo_de_la_aproximacion():
    x, y, rumbo = gp.punto_en_eje(3.0 + math.pi / 4, 3.0, 1.0)        # mitad de la curva derecha
    exacto = gp.error_referencia_exacto(x, y, rumbo, Y_FRANJAS, PESOS, PISTA)
    aprox = gp.error_referencia_aproximado(0.0, 0.0, sum(w * y_ for y_, w in zip(Y_FRANJAS, PESOS)) / sum(PESOS), 1.0, 1.0, 0.6)
    assert exacto > 0 and aprox > 0                  # en curva a la izquierda el eje queda a la izquierda ⇒ e > 0
    assert exacto - aprox == pytest.approx(0.10, abs=0.02)   # sesgo e = e_ref − 0,10 de la fórmula Y²/2R (AUD-OT02b H-10)


def test_abscisa_y_punto_en_eje_son_inversas():
    for s in (0.0, 1.5, 3.0, 4.0, 5.0, 6.14, 7.5, 9.14, 10.0, 12.0):
        x, y, _ = gp.punto_en_eje(s, 3.0, 1.0)
        assert gp.abscisa(x, y, 3.0, 1.0) == pytest.approx(s % gp.perimetro(3.0, 1.0), abs=1e-6)
        assert gp.distancia_con_signo(x, y, 3.0, 1.0) == pytest.approx(0.0, abs=1e-9)


def test_pose_con_lateral_a_la_derecha():
    x, y, _ = gp.pose_con_lateral(1.5, 0.05, 3.0, 1.0)          # recta inferior, rumbo +x: derecha = −y
    assert (x, y) == pytest.approx((0.0, -1.05))
    assert gp.distancia_con_signo(x, y, 3.0, 1.0) == pytest.approx(0.05)


def test_holgura_vehiculo_cubo():
    # vehículo en el origen mirando +x; cubo de 0,10 m con su cara cercana a 0,30 m del frente (0,10)
    assert gp.holgura_vehiculo_obstaculo(0, 0, 0, 0.10, 0.10, 0.0825, 0.45, 0.0, 0.10) == pytest.approx(0.30)
    # al costado: hueco lateral = 0,20 − 0,05 − 0,0825
    assert gp.holgura_vehiculo_obstaculo(0, 0, 0, 0.10, 0.10, 0.0825, 0.0, 0.20, 0.10) == pytest.approx(0.20 - 0.05 - 0.0825)
    # solape: contacto ⇒ negativa
    assert gp.holgura_vehiculo_obstaculo(0, 0, 0, 0.10, 0.10, 0.0825, 0.08, 0.0, 0.10) < 0


def test_pose_obstaculo_escenario():
    pista = {"longitud_recta": 3.0, "radio_eje": 1.0}
    inicial = {"x": -1.2, "y": -1.0}
    x, y, _ = gp.pose_obstaculo_escenario({"tramo": "recta_inferior", "avance_m": 2.0, "lateral_m": 0.0}, inicial, pista)
    assert (x, y) == pytest.approx((0.8, -1.0))                 # = pose por defecto del obstáculo en el mundo
    x, y, _ = gp.pose_obstaculo_escenario({"tramo": "curva", "phi_deg": 90.0, "lateral_m": 0.0}, inicial, pista)
    assert (x, y) == pytest.approx((2.5, 0.0))
