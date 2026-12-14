"""Pruebas sintéticas del módulo puro ``vision_carril`` (sin ROS). Casos P-01…P-08 de la OT-02.

Los parámetros se leen de ``config/percepcion.yaml`` (sin duplicar valores).
"""
import dataclasses
import os

import numpy as np
import pytest
import yaml

from rv_perception import vision_carril as vc

ANCHO, ALTO = 320, 240           # tamaño de imagen de la cámara simulada (px)
TOL_CENTRADO = 0.05              # |e| máximo con carril centrado
TOL_ROBUSTEZ = 0.05              # variación máxima de e frente al caso limpio
DESPLAZ_FRAC = 0.25              # desplazamiento lateral en fracción del semiancho del carril
BRILLOS = (0.4, 1.6)             # factores de brillo de P-06
LADO_CAJA_PX = 30                # lado del cuadrado rojo de P-07
ROJO_BGR = (0, 0, 255)
BLANCO = 255


def cargar_parametros(**cambios) -> vc.ParametrosPercepcion:
    """Construye ParametrosPercepcion desde el YAML de producción, con ``cambios`` opcionales."""
    ruta = os.path.join(os.path.dirname(__file__), "..", "config", "percepcion.yaml")
    with open(ruta, encoding="utf-8") as f:
        datos = yaml.safe_load(f)["nodo_percepcion"]["ros__parameters"]
    campos = {c.name for c in dataclasses.fields(vc.ParametrosPercepcion)}
    valores = {k: v for k, v in datos.items() if k in campos}
    valores["pesos_franjas"] = tuple(valores["pesos_franjas"])
    valores.update(cambios)
    return vc.ParametrosPercepcion(**valores)


def fila_central(p):
    """Fila central de la ROI (px)."""
    sup, inf = vc.limites_roi(ALTO, p)
    return (sup + inf) / 2


def imagen_carril(p, desplazamiento_px=0.0, izq=True, der=True):
    """Imagen BGR negra con dos franjas blancas verticales separadas lo que da ``geometria_franja`` en la fila central."""
    carril, linea = vc.geometria_franja(fila_central(p), ANCHO, ALTO, p)
    img = np.zeros((ALTO, ANCHO, 3), np.uint8)
    centro = ANCHO / 2 + desplazamiento_px
    semi_linea = max(1, int(round(linea / 2)))
    for activa, x in ((izq, centro - carril / 2), (der, centro + carril / 2)):
        if activa:
            img[:, int(round(x)) - semi_linea:int(round(x)) + semi_linea] = BLANCO
    return img


def semiancho_px(p):
    """Semiancho del carril en la fila central (px)."""
    return vc.geometria_franja(fila_central(p), ANCHO, ALTO, p)[0] / 2


def test_p01_carril_centrado():
    p = cargar_parametros()
    r = vc.procesar_cuadro(imagen_carril(p), None, p)
    assert r.pista_valida and abs(r.error) <= TOL_CENTRADO


def test_p02_carril_a_la_izquierda_error_positivo():
    p = cargar_parametros()
    r = vc.procesar_cuadro(imagen_carril(p, -DESPLAZ_FRAC * semiancho_px(p)), None, p)
    assert r.pista_valida and r.error > 0


def test_p03_carril_a_la_derecha_error_negativo():
    p = cargar_parametros()
    r = vc.procesar_cuadro(imagen_carril(p, DESPLAZ_FRAC * semiancho_px(p)), None, p)
    assert r.pista_valida and r.error < 0


def test_p04_solo_linea_derecha_con_signo_correcto():
    p = cargar_parametros()
    previo = vc.procesar_cuadro(imagen_carril(p), None, p)
    # carril desplazado a la izquierda y solo se ve la línea derecha: e > 0
    r = vc.procesar_cuadro(imagen_carril(p, -DESPLAZ_FRAC * semiancho_px(p), izq=False), previo, p)
    assert r.pista_valida and r.error > 0
    # carril desplazado a la derecha y solo se ve la línea derecha: e < 0
    r = vc.procesar_cuadro(imagen_carril(p, DESPLAZ_FRAC * semiancho_px(p), izq=False), previo, p)
    assert r.pista_valida and r.error < 0
    # solo la izquierda
    r = vc.procesar_cuadro(imagen_carril(p, -DESPLAZ_FRAC * semiancho_px(p), der=False), previo, p)
    assert r.pista_valida and r.error > 0


def test_p05_imagen_negra_no_es_valida():
    p = cargar_parametros()
    previo = vc.procesar_cuadro(imagen_carril(p, -DESPLAZ_FRAC * semiancho_px(p)), None, p)
    r = vc.procesar_cuadro(np.zeros((ALTO, ANCHO, 3), np.uint8), previo, p)
    assert not r.pista_valida
    assert r.error == previo.error      # conserva el último error válido


@pytest.mark.parametrize("factor", BRILLOS)
def test_p06_robustez_al_brillo(factor):
    p = cargar_parametros()
    img = np.clip(imagen_carril(p).astype(np.float32) * factor, 0, BLANCO).astype(np.uint8)
    r = vc.procesar_cuadro(img, None, p)
    assert r.pista_valida and abs(r.error) <= TOL_CENTRADO


def _con_caja_roja(p):
    img = imagen_carril(p)
    y, x = int(fila_central(p)), ANCHO // 2
    mitad = LADO_CAJA_PX // 2
    img[y - mitad:y + mitad, x - mitad:x + mitad] = ROJO_BGR
    return img, (y - mitad, y + mitad, x - mitad, x + mitad)


def test_p07_caja_roja_canal_v_es_linea_espuria():
    p = cargar_parametros(canal="v")
    img, (y0, y1, x0, x1) = _con_caja_roja(p)
    suave = vc.suavizar(vc.convertir_canal(img, p), p)
    roi, off = vc.extraer_roi(suave, p)
    binaria, _ = vc.binarizar(roi, p)
    centro = binaria[int(fila_central(p)) - off, ANCHO // 2]
    assert centro == vc.MAX_UINT8       # con V puro la caja roja se segmenta como "línea"


@pytest.mark.parametrize("canal", ["gris", "v_baja_sat"])
def test_p07_caja_roja_no_altera_error(canal):
    p = cargar_parametros(canal=canal)
    img, _ = _con_caja_roja(p)
    limpio = vc.procesar_cuadro(imagen_carril(p), None, p)
    r = vc.procesar_cuadro(img, None, p)
    assert r.pista_valida and abs(r.error - limpio.error) <= TOL_ROBUSTEZ


def test_p08_parametros_invalidos():
    p = cargar_parametros()
    with pytest.raises(ValueError):
        dataclasses.replace(p, gauss_kernel_px=4)
    with pytest.raises(ValueError):
        dataclasses.replace(p, pesos_franjas=(0.5, 0.5))
    with pytest.raises(ValueError):
        dataclasses.replace(p, roi_fila_sup_frac=p.roi_fila_inf_frac)
    with pytest.raises(ValueError):       # kernel morfológico mayor que la línea (≈ 7 px en la fila más lejana)
        vc.validar_parametros(dataclasses.replace(p, morf_kernel_px=9), ANCHO, ALTO)


def test_parametros_de_produccion_son_validos():
    vc.validar_parametros(cargar_parametros(), ANCHO, ALTO)


@pytest.mark.parametrize("metodo", ["otsu", "adaptativo"])
def test_alternativa_metodo_umbral(metodo):
    p = cargar_parametros(metodo_umbral=metodo)
    r = vc.procesar_cuadro(imagen_carril(p), None, p)
    assert r.pista_valida and abs(r.error) <= TOL_CENTRADO
