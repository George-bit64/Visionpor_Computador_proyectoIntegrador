"""Utilidades de prueba compartidas: lectura de ``config/control.yaml`` (sin duplicar valores)."""
import dataclasses
import os

import yaml


def cargar_yaml() -> dict:
    """Lee ``config/control.yaml``. Salida: diccionario de parámetros de ``nodo_control``."""
    ruta = os.path.join(os.path.dirname(__file__), "..", "config", "control.yaml")
    with open(ruta, encoding="utf-8") as f:
        return yaml.safe_load(f)["nodo_control"]["ros__parameters"]


def construir(clase, **cambios):
    """Construye un dataclass de parámetros desde el YAML con ``cambios`` opcionales. Entradas: clase y cambios."""
    campos = {c.name for c in dataclasses.fields(clase)}
    valores = {k: v for k, v in cargar_yaml().items() if k in campos}
    valores.update(cambios)
    return clase(**valores)
