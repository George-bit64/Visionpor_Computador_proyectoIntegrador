"""Pruebas del módulo puro ``vision_obstaculo`` (sin ROS). Casos O-01…O-07 (OT-04 T2).

Los parámetros se leen de ``config/percepcion.yaml`` (clave ``nodo_obstaculo``). Los cuadros reales están en
``test/datos/``: ``cuadro_sin_obstaculo_<mundo>.png`` (caja fuera de la vista) y ``cuadro_obstaculo_<mundo>.png`` (caja en el eje a ≈ 1 m
lente–cara, colocada con ``set_pose``).
"""
import dataclasses
import os

import cv2
import numpy as np
import pytest
import yaml

from rv_perception import vision_obstaculo as vo

ANCHO, ALTO = 320, 240           # tamaño de imagen de la cámara simulada (px)
PISO = 45                        # nivel de gris del piso (P-11)
BLANCO = 255
GROSOR_LINEA_PX = 8              # ancho de las líneas blancas sintéticas (px)
LADO_CUADRADO_PX = 20            # lado del cuadrado rojo sintético (px)
ROJO_BGR = (0, 0, 200)           # rojo sintético de O-02/O-03
FILA_CUADRADO = 120              # fila superior del cuadrado (dentro de la ROI de búsqueda)
DESPLAZ_CUADRADO_PX = 60         # desplazamiento horizontal del cuadrado respecto del centro (px)
FACTORES_V = (0.4, 1.6)          # factores de brillo del rojo en O-04
TOL_X_EJE = 0.1                  # |x_norm| máximo con la caja en el eje (O-06)
MUNDOS = ("pista_ovalada", "pista_ovalada_luz_baja", "pista_ovalada_luz_alta")
LINEAS_X = ((100, 20), (220, 300))   # (x arriba, x abajo) de la línea izquierda y de la derecha (px)


def cargar_parametros(**cambios) -> vo.ParametrosObstaculo:
    """Construye ParametrosObstaculo desde el YAML de producción, con ``cambios`` opcionales."""
    ruta = os.path.join(os.path.dirname(__file__), "..", "config", "percepcion.yaml")
    with open(ruta, encoding="utf-8") as f:
        datos = yaml.safe_load(f)["nodo_obstaculo"]["ros__parameters"]
    campos = {c.name for c in dataclasses.fields(vo.ParametrosObstaculo)}
    valores = {k: v for k, v in datos.items() if k in campos}
    valores.update(cambios)
    return vo.ParametrosObstaculo(**valores)


def fondo_con_lineas() -> np.ndarray:
    """Imagen BGR de piso gris ``PISO`` con dos líneas blancas oblicuas (como P-11). Salida: uint8 (ALTO, ANCHO, 3)."""
    img = np.full((ALTO, ANCHO, 3), PISO, np.uint8)
    for x_arriba, x_abajo in LINEAS_X:
        cv2.line(img, (x_arriba, 0), (x_abajo, ALTO - 1), (BLANCO, BLANCO, BLANCO), GROSOR_LINEA_PX)
    return img


def con_cuadrado(img: np.ndarray, desplaz_px: int, color=ROJO_BGR) -> np.ndarray:
    """Dibuja un cuadrado de ``LADO_CUADRADO_PX`` centrado a ``desplaz_px`` del centro de la imagen. Devuelve copia."""
    salida = img.copy()
    x0 = ANCHO // 2 + desplaz_px - LADO_CUADRADO_PX // 2
    salida[FILA_CUADRADO:FILA_CUADRADO + LADO_CUADRADO_PX, x0:x0 + LADO_CUADRADO_PX] = color
    return salida


def leer(nombre: str) -> np.ndarray:
    """Lee un PNG de ``test/datos/`` (BGR uint8). Entrada: nombre de archivo. Falla si no existe."""
    ruta = os.path.join(os.path.dirname(__file__), "datos", nombre)
    img = cv2.imread(ruta)
    assert img is not None, f"no se pudo leer {ruta}"
    return img


def test_o01_sin_caja_no_detecta():
    r = vo.detectar_obstaculo(fondo_con_lineas(), cargar_parametros())
    assert not r.detectado and r.x_norm == 0.0 and r.area_norm == 0.0


def test_o02_cuadrado_a_la_derecha():
    r = vo.detectar_obstaculo(con_cuadrado(fondo_con_lineas(), DESPLAZ_CUADRADO_PX), cargar_parametros())
    assert r.detectado and r.x_norm > 0
    assert r.area_norm == pytest.approx(LADO_CUADRADO_PX ** 2 / (ANCHO * ALTO), rel=0.05)


def test_o03_cuadrado_a_la_izquierda():
    r = vo.detectar_obstaculo(con_cuadrado(fondo_con_lineas(), -DESPLAZ_CUADRADO_PX), cargar_parametros())
    assert r.detectado and r.x_norm < 0


@pytest.mark.parametrize("factor", FACTORES_V)
def test_o04_robusto_al_brillo_del_rojo(factor):
    color = tuple(int(min(vo.MAX_UINT8, c * factor)) for c in ROJO_BGR)
    r = vo.detectar_obstaculo(con_cuadrado(fondo_con_lineas(), DESPLAZ_CUADRADO_PX, color), cargar_parametros())
    assert r.detectado


@pytest.mark.parametrize("mundo", MUNDOS)
def test_o05_cuadros_reales_sin_obstaculo(mundo):
    r = vo.detectar_obstaculo(leer(f"cuadro_sin_obstaculo_{mundo}.png"), cargar_parametros())
    assert not r.detectado


@pytest.mark.parametrize("mundo", MUNDOS)
def test_o05b_cuadros_de_ot02_tienen_el_obstaculo_lejano(mundo):
    """Los cuadros ``cuadro_<mundo>.png`` de OT-02 se tomaron con el obstáculo en su pose por defecto (1,86 m): se ve."""
    r = vo.detectar_obstaculo(leer(f"cuadro_{mundo}.png"), cargar_parametros())
    assert r.detectado and abs(r.x_norm) <= TOL_X_EJE


@pytest.mark.parametrize("mundo", MUNDOS)
def test_o06_cuadros_reales_con_obstaculo(mundo):
    r = vo.detectar_obstaculo(leer(f"cuadro_obstaculo_{mundo}.png"), cargar_parametros())
    assert r.detectado and abs(r.x_norm) <= TOL_X_EJE and r.bbox is not None


@pytest.mark.parametrize("cambios", ({"h_alto_1": 181}, {"h_bajo_2": -1}, {"h_bajo_1": 11, "h_alto_1": 10},
                                     {"morf_kernel_px": 0}, {"morf_kernel_px": -3}, {"s_min": 256},
                                     {"area_min_norm": 0.0}, {"roi_obst_fila_sup_frac": 1.0}))
def test_o07_parametros_invalidos(cambios):
    with pytest.raises(ValueError):
        cargar_parametros(**cambios)


def test_depuracion_no_modifica_la_entrada():
    p = cargar_parametros()
    img = con_cuadrado(fondo_con_lineas(), 0)
    copia = img.copy()
    salida = vo.dibujar_depuracion_obstaculo(img, vo.detectar_obstaculo(img, p), p)
    assert np.array_equal(img, copia) and salida.shape == img.shape
