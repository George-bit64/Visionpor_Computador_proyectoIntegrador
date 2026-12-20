"""Pruebas de ``geometria_pista`` (sin ROS). Ejecutar:  python3 -m pytest herramientas/test_geometria_pista.py"""
import math
import os
import sys

import pytest
import yaml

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


# Constantes de la ventana leídas de los YAML reales (sin duplicar valores)
def _cfg_ventana():
    raiz = os.path.join(os.path.dirname(__file__), "..", "ros2_ws", "src")
    leer = lambda ruta: yaml.safe_load(open(ruta, encoding="utf-8"))
    aqui = os.path.dirname(__file__)
    esc = leer(os.path.join(aqui, "escenarios_rebase.yaml"))["escenarios_rebase"]
    cfg = gp.configuracion_ventana(leer(os.path.join(raiz, "rv_gazebo", "config", "pista.yaml"))["pista"], esc,
                                   leer(os.path.join(aqui, "metricas.yaml"))["herramienta"],
                                   leer(os.path.join(raiz, "rv_control", "config", "control.yaml"))["nodo_control"]["ros__parameters"])
    return cfg, esc


def test_la_ventana_se_encoge_al_crecer_la_rampa():
    cfg, _ = _cfg_ventana()
    maximos = [gp.ventana_obstaculo(r, cfg)[1] for r in (0.6, 0.8, 1.0)]
    assert maximos[0] > maximos[1] > maximos[2]
    # Con la pérdida del cubo MEDIDA (-0,02 m) y el arranque en x = -1,45 el máximo con rampa 1,0 es 1,47 m.
    assert 1.42 <= gp.ventana_obstaculo(1.0, cfg)[1] <= 1.52


def test_ventana_con_rampa_corta_tiene_ancho_suficiente_y_usa_la_pose_de_rebase():
    cfg, esc = _cfg_ventana()
    minimo, maximo = gp.ventana_obstaculo(0.6, cfg)
    assert maximo - minimo >= 0.15                                     # OT-04d D-1
    assert cfg["x_inicial"] == esc["pose_inicial_rebase"]["x"]
    assert cfg["dist_min_inicio_m"] == esc["dist_min_inicio_m"]


def test_escenarios_en_recta_dentro_de_la_ventana():
    cfg, esc = _cfg_ventana()
    for rampa in (0.6, 0.8, 1.0):
        for e in esc["escenarios"]:
            _, ok, _ = gp.resolver_avance(e, rampa, cfg)
            assert ok is None or ok, (rampa, e["id"])


def test_avance_fuera_de_ventana_se_detecta():
    cfg, _ = _cfg_ventana()
    _, ok, _ = gp.resolver_avance({"id": "X", "tramo": "recta_inferior", "avance_m": 2.5}, 1.0, cfg)
    assert ok is False
