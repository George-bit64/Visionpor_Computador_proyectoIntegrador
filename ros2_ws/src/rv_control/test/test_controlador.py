"""Pruebas del módulo puro ``controlador`` (sin ROS). Casos C-01…C-06 (OT-04 T3-7)."""
import dataclasses

import pytest
from conftest import cargar_yaml, construir

from rv_control import controlador as ctl

DT = 1.0 / 30.0                  # s, periodo de un ciclo a 30 Hz
E_PRUEBA = 0.5                   # error de prueba de C-01
KP_GRANDE = 50.0                 # ganancia que satura ω con cualquier error apreciable (C-02, C-03)
KI_PRUEBA = 0.3                  # ganancia integral de C-03
KP_PEQUENO = 0.05                # ganancia que NO satura ω (C-03, cota de la integral)
N_CICLOS_WINDUP = 1000           # ciclos de C-03
CICLOS_RETORNO = 10              # ω debe volver a ~0 en menos de estos ciclos (C-03)
TOL_OMEGA_CERO = 0.01            # |ω| que se considera cero (rad/s)
ERROR_SATURADO = 1.0             # e máximo del contrato
DT_FUERA = (0.0, 1.0)            # Δt inválidos de C-04 (cero y mayor que dt_max_s)


def pid(**cambios) -> ctl.ControladorPID:
    """Controlador con los parámetros de producción y ``cambios`` opcionales."""
    return ctl.ControladorPID(construir(ctl.ParametrosControl, **cambios))


def test_c01_signo_omega_igual_al_del_error():
    c = pid(kd=0.0)
    assert c.calcular(E_PRUEBA, 0.0, cargar_yaml()["v_crucero"], 0.0) > 0       # vehículo a la derecha ⇒ gira a la izquierda
    c = pid(kd=0.0)
    assert c.calcular(-E_PRUEBA, 0.0, cargar_yaml()["v_crucero"], 0.0) < 0
    c = pid(kd=0.0)
    assert c.calcular(0.0, -E_PRUEBA, cargar_yaml()["v_crucero"], 0.0) > 0      # e_c = e − e_obj > 0 ⇒ ω > 0


def test_c02_saturacion_en_omega_max():
    p = construir(ctl.ParametrosControl, kp=KP_GRANDE)
    c = ctl.ControladorPID(p)
    assert c.calcular(ERROR_SATURADO, 0.0, p.v_crucero, 0.0) == pytest.approx(p.omega_max)
    assert c.calcular(-ERROR_SATURADO, 0.0, p.v_crucero, DT) == pytest.approx(-p.omega_max)


def test_c03_antiwindup_y_retorno_a_cero():
    # (a) con kp grande ω satura desde el inicio: no se integra y ω vuelve a 0 al desaparecer el error
    p = construir(ctl.ParametrosControl, kp=KP_GRANDE, ki=KI_PRUEBA)
    c = ctl.ControladorPID(p)
    t = 0.0
    for _ in range(N_CICLOS_WINDUP):
        c.calcular(ERROR_SATURADO, 0.0, p.v_crucero, t)
        t += DT
        assert abs(c.integral) <= p.integral_max
    omega = [c.calcular(0.0, 0.0, p.v_crucero, t + (k + 1) * DT) for k in range(CICLOS_RETORNO)]
    assert abs(omega[-1]) < TOL_OMEGA_CERO
    # (b) con kp pequeño ω no satura y la integral queda acotada por integral_max
    p = construir(ctl.ParametrosControl, kp=KP_PEQUENO, ki=KI_PRUEBA, integral_max=0.5, omega_max=10.0)
    c = ctl.ControladorPID(p)
    t = 0.0
    for _ in range(N_CICLOS_WINDUP):
        c.calcular(ERROR_SATURADO, 0.0, p.v_crucero, t)
        t += DT
        assert abs(c.integral) <= p.integral_max


@pytest.mark.parametrize("dt", DT_FUERA)
def test_c04_dt_invalido_congela_d_e_i(dt):
    p = construir(ctl.ParametrosControl, ki=KI_PRUEBA)
    c = ctl.ControladorPID(p)
    t = 0.0
    for e in (0.1, 0.2, 0.3):                      # ciclos válidos para que D e I no sean cero
        c.calcular(e, 0.0, p.v_crucero, t)
        t += DT
    d0, i0 = c.derivada, c.integral
    c.calcular(0.9, 0.0, p.v_crucero, t - DT + dt)     # Δt inválido: no lanza, D e I sin cambio
    assert c.derivada == d0 and c.integral == i0


def test_c05_kp_escala_con_la_velocidad():
    p = construir(ctl.ParametrosControl, kd=0.0, ki=0.0, escalar_kp_con_v=True)
    v_rebase = cargar_yaml()["v_rebase"]
    w_crucero = ctl.ControladorPID(p).calcular(E_PRUEBA, 0.0, p.v_crucero, 0.0)
    w_rebase = ctl.ControladorPID(p).calcular(E_PRUEBA, 0.0, v_rebase, 0.0)
    assert w_rebase == pytest.approx(w_crucero * v_rebase / p.v_crucero)
    sin_escala = dataclasses.replace(p, escalar_kp_con_v=False)
    assert ctl.ControladorPID(sin_escala).calcular(E_PRUEBA, 0.0, v_rebase, 0.0) == pytest.approx(w_crucero)


@pytest.mark.parametrize("cambios", ({"kp": -1.0}, {"alfa_derivada": 1.5}, {"alfa_derivada": -0.1},
                                     {"integral_max": 0.0}, {"omega_max": 0.0}, {"v_crucero": 0.0},
                                     {"dt_min_s": 0.3, "dt_max_s": 0.2}, {"dt_min_s": 0.0}))
def test_c06_parametros_invalidos(cambios):
    with pytest.raises(ValueError):
        construir(ctl.ParametrosControl, **cambios)


def test_reiniciar_borra_integral_y_derivada():
    p = construir(ctl.ParametrosControl, ki=KI_PRUEBA)
    c = ctl.ControladorPID(p)
    for k in range(5):
        c.calcular(0.3 * (k + 1), 0.0, p.v_crucero, k * DT)
    c.reiniciar()
    assert c.integral == 0.0 and c.derivada == 0.0
    # tras reiniciar el primer ciclo no deriva: un salto de e_obj no produce pico
    assert c.calcular(0.5, 0.0, p.v_crucero, 10.0) == pytest.approx(p.kp * 0.5)
