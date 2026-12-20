"""Pruebas del armado de la vigilancia RF-11 (sin ROS)."""
import pytest

from rv_control.vigilancia import ArmadoVigilancia

N = 5
DT = 1.0 / 30.0


def test_los_cuadros_con_reloj_en_cero_no_arman():
    a = ArmadoVigilancia(N)
    for _ in range(60):                       # medido: hasta 68 cuadros antes del primer /clock
        assert a.registrar(0.0) is False
    assert not a.armada


def test_arma_al_llegar_n_cuadros_con_reloj_en_marcha():
    a = ArmadoVigilancia(N)
    for i in range(N - 1):
        assert a.registrar(11.0 + i * DT) is True
    assert not a.armada
    a.registrar(11.0 + N * DT)
    assert a.armada


def test_un_retroceso_del_reloj_se_detecta_y_desarma_al_reiniciar():
    a = ArmadoVigilancia(N)
    for i in range(N):
        a.registrar(20.0 + i * DT)
    assert not a.retrocedio(21.0)
    assert a.retrocedio(1.0)
    a.reiniciar()
    assert not a.armada and not a.retrocedio(1.0)


def test_parametro_invalido():
    with pytest.raises(ValueError):
        ArmadoVigilancia(0)
