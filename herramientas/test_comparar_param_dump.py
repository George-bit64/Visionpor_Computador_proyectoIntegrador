"""Pruebas de ``comparar_param_dump`` (sin ROS)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
import comparar_param_dump as cp  # noqa: E402

CONFIG = {"kp": 0.33, "n": 5, "usar": True, "pesos": [0.5, 0.3, 0.2], "nombre": "x"}


def test_identicos_aunque_el_dump_tenga_extras():
    assert cp.diferencias(CONFIG, {**CONFIG, "use_sim_time": True}) == []


def test_valor_distinto_ausente_y_bool():
    difs = cp.diferencias(CONFIG, {"kp": 0.45, "n": 5, "usar": 1, "pesos": [0.5, 0.3]})
    assert [d.split(":")[0] for d in difs] == ["kp", "usar", "pesos", "nombre"]


def test_nodo_con_barra_y_nodo_ausente():
    doc = {"/nodo_control": {"ros__parameters": {"kp": 1.0}}}
    assert cp.parametros(doc, "nodo_control") == {"kp": 1.0}
    with pytest.raises(KeyError):
        cp.parametros(doc, "otro")
