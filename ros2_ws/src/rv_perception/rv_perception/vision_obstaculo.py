"""Módulo PURO de detección del obstáculo rojo (solo numpy + cv2, sin rclpy ni cv_bridge).

Convierte un cuadro BGR de la cámara frontal en ``(detectado, x_norm, area_norm)``:

    ROI inferior → HSV → máscara de rojo (dos rangos de H) → apertura → componente conexa de mayor área

El rojo cruza el 0 del matiz de OpenCV (H en [0, 180]), por eso se unen dos rangos de H. El blanco de las líneas
tiene saturación baja y no entra en la máscara (``s_min``); el piso negro tampoco (``v_min``).

Convención (contrato técnico §6): ``x_norm`` en [-1, 1], positivo = obstáculo a la DERECHA del centro de la imagen.
``area_norm`` = área de la componente / (ancho × alto de la imagen), adimensional. Todos los valores numéricos llegan
en :class:`ParametrosObstaculo` (cargado del YAML por el nodo); aquí solo hay constantes con nombre.
"""
from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np

# --- Constantes con nombre (no son parámetros de ajuste) -------------------------------------------------------
MAX_UINT8 = 255                  # valor máximo de un píxel de 8 bits (blanco en la máscara)
H_MAX = 180                      # máximo del matiz H en OpenCV (el matiz se mide en [0, 180])
MITAD = 2                        # divisor para obtener el centro de la imagen
MIN_KERNEL_PX = 1                # menor tamaño de kernel admitido (px)
CONECTIVIDAD = 8                 # vecindad de las componentes conexas
INDICE_ETIQUETA_FONDO = 0        # la etiqueta 0 de connectedComponents es el fondo
SIN_DETECCION = (0.0, 0.0, 0.0)  # [detectado, x_norm, area_norm] publicado sin obstáculo

# Constantes de dibujo de la imagen de depuración (BGR y píxeles)
COLOR_ROI = (0, 255, 0)
COLOR_BBOX = (0, 255, 255)
COLOR_CENTRO = (255, 0, 255)
COLOR_TEXTO = (0, 255, 0)
COLOR_TEXTO_NO = (0, 0, 255)
GROSOR_LINEA = 1                 # px
RADIO_MARCA = 3                  # px
POS_TEXTO = (4, 28)              # esquina del texto (x, y) en px; bajo el texto de percepción (y = 14)
ESCALA_TEXTO = 0.45


@dataclass(frozen=True)
class ParametrosObstaculo:
    """Parámetros del detector (todos provienen de ``config/percepcion.yaml``, sin valores por defecto).

    Unidades: matiz H en [0, 180] (OpenCV), S y V en [0, 255], fracciones de la altura o del área en [0, 1], px.
    """
    roi_obst_fila_sup_frac: float  # borde superior de la ROI de búsqueda (fracción de la altura)
    h_bajo_1: int                  # primer rango de matiz (extremo bajo, incluido)
    h_alto_1: int                  # primer rango de matiz (extremo alto, incluido)
    h_bajo_2: int                  # segundo rango de matiz (extremo bajo, incluido)
    h_alto_2: int                  # segundo rango de matiz (extremo alto, incluido)
    s_min: int                     # saturación mínima (el blanco tiene S baja y se descarta)
    v_min: int                     # valor (brillo) mínimo
    morf_kernel_px: int            # lado del kernel de la apertura (px)
    area_min_norm: float           # área mínima (fracción de la imagen) para declarar detección

    def __post_init__(self):
        """Valida los parámetros; lanza ``ValueError`` con un mensaje claro si alguno es inválido."""
        _validar(self)


@dataclass(frozen=True)
class ResultadoObstaculo:
    """Resultado de un cuadro.

    detectado: hay un obstáculo con ``area_norm`` ≥ ``area_min_norm``. x_norm: centro horizontal normalizado en
    [-1, 1] (+ = derecha; 0 sin detección). area_norm: área / (ancho·alto) (0 sin detección). bbox: (x, y, ancho, alto)
    en px de la imagen completa, o None sin detección. n_px: píxeles de la componente elegida (0 sin ninguna).
    """
    detectado: bool
    x_norm: float
    area_norm: float
    bbox: Optional[Tuple[int, int, int, int]]
    n_px: int


def _validar(p: ParametrosObstaculo) -> None:
    """Valida los parámetros del detector. Entrada: p. Salida: ninguna; lanza ValueError si algo falla."""
    for nombre in ("h_bajo_1", "h_alto_1", "h_bajo_2", "h_alto_2"):
        valor = getattr(p, nombre)
        if not 0 <= valor <= H_MAX:
            raise ValueError(f"{nombre}={valor} fuera de [0, {H_MAX}] (matiz H de OpenCV)")
    if p.h_bajo_1 > p.h_alto_1 or p.h_bajo_2 > p.h_alto_2:
        raise ValueError("cada rango de matiz exige h_bajo <= h_alto")
    if not 0 <= p.s_min <= MAX_UINT8 or not 0 <= p.v_min <= MAX_UINT8:
        raise ValueError(f"s_min y v_min deben estar en [0, {MAX_UINT8}]")
    if p.morf_kernel_px < MIN_KERNEL_PX:
        raise ValueError(f"morf_kernel_px={p.morf_kernel_px} debe ser >= {MIN_KERNEL_PX}")
    if not 0.0 <= p.roi_obst_fila_sup_frac < 1.0:
        raise ValueError("roi_obst_fila_sup_frac debe estar en [0, 1)")
    if not 0.0 < p.area_min_norm <= 1.0:
        raise ValueError("area_min_norm debe estar en (0, 1]")


def mascara_rojo(bgr: np.ndarray, p: ParametrosObstaculo) -> np.ndarray:
    """Máscara binaria del rojo: unión de dos rangos de H con S ≥ ``s_min`` y V ≥ ``v_min``.

    Entradas: cuadro (o recorte) BGR uint8 y parámetros. Salida: imagen uint8 del mismo alto y ancho, con
    ``MAX_UINT8`` donde hay rojo y 0 en el resto.
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    minimo_1 = (p.h_bajo_1, p.s_min, p.v_min)
    maximo_1 = (p.h_alto_1, MAX_UINT8, MAX_UINT8)
    minimo_2 = (p.h_bajo_2, p.s_min, p.v_min)
    maximo_2 = (p.h_alto_2, MAX_UINT8, MAX_UINT8)
    return cv2.inRange(hsv, minimo_1, maximo_1) | cv2.inRange(hsv, minimo_2, maximo_2)


def detectar_obstaculo(bgr: np.ndarray, p: ParametrosObstaculo) -> ResultadoObstaculo:
    """Detecta el obstáculo rojo de mayor área en las filas ``[H·roi_obst_fila_sup_frac, H)``.

    Pasos: HSV → máscara de rojo → apertura con ``morf_kernel_px`` → componente conexa de mayor área →
    ``area_norm = área_px/(W·H)`` y ``x_norm = (cx − W/2)/(W/2)``. ``detectado`` = ``area_norm`` ≥ ``area_min_norm``;
    sin detección, ``x_norm`` y ``area_norm`` valen 0. Entradas: cuadro BGR uint8 (alto, ancho, 3) y parámetros.
    Salida: ResultadoObstaculo (bbox en px de la imagen completa).
    """
    alto, ancho = bgr.shape[:2]
    fila_sup = int(alto * p.roi_obst_fila_sup_frac)
    mascara = mascara_rojo(bgr[fila_sup:, :], p)
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (p.morf_kernel_px, p.morf_kernel_px))
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, kernel)
    n, _, stats, centroides = cv2.connectedComponentsWithStats(mascara, connectivity=CONECTIVIDAD)
    if n <= INDICE_ETIQUETA_FONDO + 1:
        return ResultadoObstaculo(False, 0.0, 0.0, None, 0)
    mejor = max(range(INDICE_ETIQUETA_FONDO + 1, n), key=lambda i: stats[i, cv2.CC_STAT_AREA])
    n_px = int(stats[mejor, cv2.CC_STAT_AREA])
    area_norm = n_px / float(ancho * alto)
    if area_norm < p.area_min_norm:
        return ResultadoObstaculo(False, 0.0, 0.0, None, n_px)
    x_norm = (float(centroides[mejor][0]) - ancho / MITAD) / (ancho / MITAD)
    bbox = (int(stats[mejor, cv2.CC_STAT_LEFT]), int(stats[mejor, cv2.CC_STAT_TOP]) + fila_sup,
            int(stats[mejor, cv2.CC_STAT_WIDTH]), int(stats[mejor, cv2.CC_STAT_HEIGHT]))
    return ResultadoObstaculo(True, max(-1.0, min(1.0, x_norm)), area_norm, bbox, n_px)


def dibujar_depuracion_obstaculo(bgr: np.ndarray, res: ResultadoObstaculo, p: ParametrosObstaculo) -> np.ndarray:
    """Dibuja la ROI de búsqueda, el rectángulo del obstáculo y el texto ``obst=1 x=+0,12 a=0,0031``.

    Entradas: cuadro BGR uint8, resultado y parámetros. Salida: copia BGR uint8 anotada (no modifica la entrada).
    """
    img = bgr.copy()
    alto, ancho = img.shape[:2]
    cv2.rectangle(img, (0, int(alto * p.roi_obst_fila_sup_frac)), (ancho - 1, alto - 1), COLOR_ROI, GROSOR_LINEA)
    if res.bbox is not None:
        x, y, w, h = res.bbox
        cv2.rectangle(img, (x, y), (x + w, y + h), COLOR_BBOX, GROSOR_LINEA)
        cv2.drawMarker(img, (x + w // MITAD, y + h // MITAD), COLOR_CENTRO, cv2.MARKER_CROSS, RADIO_MARCA * MITAD,
                       GROSOR_LINEA)
    texto = f"obst={int(res.detectado)} x={res.x_norm:+.2f} a={res.area_norm:.4f}"
    cv2.putText(img, texto.replace(".", ","), POS_TEXTO, cv2.FONT_HERSHEY_SIMPLEX, ESCALA_TEXTO,
                COLOR_TEXTO if res.detectado else COLOR_TEXTO_NO, GROSOR_LINEA, cv2.LINE_AA)
    return img
