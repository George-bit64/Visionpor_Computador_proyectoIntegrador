"""Módulo PURO de visión de carril (solo numpy + cv2, sin rclpy ni cv_bridge).

Convierte un cuadro BGR de la cámara frontal en un error lateral normalizado a [-1, 1]:

    canal → gaussiano → ROI → binarización → apertura/cierre → franjas → componentes conexas → centro → error

Convención del error (contrato técnico §6): e > 0 ⇔ el centro del carril aparece a la IZQUIERDA del centro de la
imagen ⇔ el vehículo está a la DERECHA del centro del carril (o con rumbo hacia la derecha). El control usará
``angular.z`` > 0 (giro a la izquierda) para e > 0. Normalización: semiancho del carril en píxeles en cada franja,
de modo que e = ±1 significa que el eje óptico está sobre una de las líneas.

Todos los valores numéricos llegan en :class:`ParametrosPercepcion` (cargado del YAML por el nodo); aquí solo hay
constantes con nombre. Ninguna función guarda estado: el cuadro anterior entra como argumento.
"""
import math
from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np

# --- Constantes con nombre (no son parámetros de ajuste) -------------------------------------------------------
MAX_UINT8 = 255                  # valor máximo de un píxel de 8 bits (blanco en la imagen binaria)
MITAD = 2                        # divisor para obtener mitades (centro de imagen, semiancho, paridad)
MEDIO_PIXEL = 0.5                # desplazamiento del centro del píxel respecto de su borde (px)
ERROR_NEUTRO = 0.0               # error publicado mientras no haya ninguna medida válida previa
ERROR_MAX = 1.0                  # saturación del error normalizado
RAZON_IDEAL = 1.0                # razón separación/esperada de un par perfecto
CONECTIVIDAD = 8                 # vecindad de las componentes conexas
MIN_KERNEL_PX = 1                # menor tamaño de kernel admitido (px)
MIN_BLOQUE_ADAPTATIVO_PX = 3     # menor bloque del umbral adaptativo admitido por OpenCV (px)
INDICE_S = 1                     # índice del canal S en una imagen HSV
INDICE_V = 2                     # índice del canal V en una imagen HSV
CANALES = ("gris", "v", "v_baja_sat")
UMBRALES_ADMITIDOS = ("otsu", "adaptativo")

# Constantes de dibujo de la imagen de depuración (BGR y píxeles)
COLOR_ROI = (0, 255, 0)
COLOR_FRANJA = (0, 255, 255)
COLOR_LINEA_IZQ = (255, 128, 0)
COLOR_LINEA_DER = (0, 128, 255)
COLOR_CENTRO_EST = (255, 0, 255)
COLOR_CENTRO_IMG = (255, 255, 255)
COLOR_TEXTO = (0, 255, 0)
COLOR_TEXTO_INVALIDO = (0, 0, 255)
GROSOR_LINEA = 1                 # px
RADIO_MARCA = 3                  # px
POS_TEXTO = (4, 14)              # esquina del texto (x, y) en px
ESCALA_TEXTO = 0.45
SEPARADOR_NLIN = "/"


@dataclass(frozen=True)
class ParametrosPercepcion:
    """Parámetros de la visión de carril (todos provienen de ``config/percepcion.yaml``, sin valores por defecto).

    Unidades: m, rad, px, fracciones de la altura de imagen en [0, 1] y niveles de gris 0-255.
    """
    camara_altura_m: float        # altura de la lente sobre el suelo (m)
    camara_pitch_rad: float       # inclinación hacia abajo (rad)
    camara_hfov_rad: float        # campo de visión horizontal (rad)
    ancho_carril_m: float         # distancia entre los ejes de las líneas (m)
    ancho_linea_m: float          # ancho de cada línea (m)
    canal: str                    # "gris" | "v" | "v_baja_sat"
    sat_max: int                  # saturación máxima (0-255) para ser "blanco" en v_baja_sat
    gauss_kernel_px: int          # lado del núcleo gaussiano (px, impar)
    gauss_sigma: float            # sigma gaussiano (px); 0 = lo calcula OpenCV
    metodo_umbral: str            # "otsu" | "adaptativo"
    otsu_contraste_min: int       # contraste mínimo entre clases de Otsu (niveles 0-255); por debajo = ROI sin líneas
    adapt_bloque_px: int          # lado del bloque del umbral adaptativo (px, impar)
    adapt_c: float                # constante restada a la media local (niveles de gris)
    morf_kernel_px: int           # lado del kernel morfológico (px)
    morf_iteraciones: int         # iteraciones de apertura y de cierre
    roi_fila_sup_frac: float      # borde superior de la ROI (fracción de la altura)
    roi_fila_inf_frac: float      # borde inferior de la ROI (fracción de la altura)
    n_franjas: int                # franjas horizontales de la ROI
    pesos_franjas: Tuple[float, ...]  # pesos de lejana a cercana, longitud n_franjas
    area_min_frac: float          # fracción del área esperada de línea para aceptar una componente
    sep_par_min_frac: float       # razón mínima separación/esperada para aceptar un par de líneas (< 1)
    sep_par_max_frac: float       # razón máxima separación/esperada para aceptar un par de líneas (> 1)
    min_franjas_validas: int      # franjas con medida necesarias para declarar pista válida

    def __post_init__(self):
        """Valida lo que no depende del tamaño de imagen; lanza ``ValueError`` si algo es inválido."""
        _validar_basicos(self)


@dataclass(frozen=True)
class ResultadoPercepcion:
    """Resultado de un cuadro.

    error: error lateral normalizado en [-1, 1] (adimensional). pista_valida: hay franjas válidas suficientes.
    centros_px: centro del carril por franja (px en la imagen completa) o None. lineas_por_franja: (x_izq, x_der)
    por franja (px) con None si falta. umbral_usado: umbral de binarización (Otsu) o None. n_franjas_validas: franjas
    con medida. contraste: diferencia de medias entre las dos clases de Otsu en la ROI (niveles de gris 0-255; 0 si
    una clase está vacía) o None si no se midió.
    """
    error: float
    pista_valida: bool
    centros_px: Tuple[Optional[float], ...]
    lineas_por_franja: Tuple[Tuple[Optional[float], Optional[float]], ...]
    umbral_usado: Optional[float]
    n_franjas_validas: int
    contraste: Optional[float] = None


def _es_impar_positivo(valor: int, minimo: int) -> bool:
    """Indica si ``valor`` es entero impar y al menos ``minimo`` (entrada y salida adimensionales)."""
    return int(valor) == valor and valor >= minimo and valor % MITAD != 0


def _validar_basicos(p: ParametrosPercepcion) -> None:
    """Valida los parámetros independientes del tamaño de imagen.

    Entradas: p (ParametrosPercepcion). Salida: ninguna; lanza ValueError con un mensaje claro si algo falla.
    """
    if p.canal not in CANALES:
        raise ValueError(f"canal '{p.canal}' inválido; use uno de {CANALES}")
    if p.metodo_umbral not in UMBRALES_ADMITIDOS:
        raise ValueError(f"metodo_umbral '{p.metodo_umbral}' inválido; use uno de {UMBRALES_ADMITIDOS}")
    if not _es_impar_positivo(p.gauss_kernel_px, MIN_KERNEL_PX):
        raise ValueError(f"gauss_kernel_px={p.gauss_kernel_px} debe ser un entero impar positivo")
    if not _es_impar_positivo(p.adapt_bloque_px, MIN_BLOQUE_ADAPTATIVO_PX):
        raise ValueError(f"adapt_bloque_px={p.adapt_bloque_px} debe ser un entero impar >= {MIN_BLOQUE_ADAPTATIVO_PX}")
    if p.morf_kernel_px < MIN_KERNEL_PX or p.morf_iteraciones < 1:
        raise ValueError("morf_kernel_px y morf_iteraciones deben ser >= 1")
    if not 0 <= p.sat_max <= MAX_UINT8 or not 0 <= p.otsu_contraste_min <= MAX_UINT8:
        raise ValueError(f"sat_max y otsu_contraste_min deben estar en [0, {MAX_UINT8}]")
    if not 0.0 <= p.roi_fila_sup_frac < p.roi_fila_inf_frac <= 1.0:
        raise ValueError("se exige 0 <= roi_fila_sup_frac < roi_fila_inf_frac <= 1")
    if p.n_franjas < 1 or len(p.pesos_franjas) != p.n_franjas:
        raise ValueError(f"len(pesos_franjas)={len(p.pesos_franjas)} debe ser igual a n_franjas={p.n_franjas}")
    if any(w <= 0.0 for w in p.pesos_franjas):
        raise ValueError("todos los pesos_franjas deben ser positivos")
    if not 1 <= p.min_franjas_validas <= p.n_franjas:
        raise ValueError("min_franjas_validas debe estar entre 1 y n_franjas")
    if min(p.camara_altura_m, p.camara_hfov_rad, p.ancho_carril_m, p.ancho_linea_m) <= 0.0:
        raise ValueError("altura, hfov, ancho de carril y ancho de línea deben ser positivos")
    if p.area_min_frac <= 0.0:
        raise ValueError("area_min_frac debe ser positivo")
    if not 0.0 < p.sep_par_min_frac < 1.0 < p.sep_par_max_frac:
        raise ValueError(f"se exige 0 < sep_par_min_frac < 1 < sep_par_max_frac "
                         f"(recibido {p.sep_par_min_frac} y {p.sep_par_max_frac})")


def limites_roi(alto_img: int, p: ParametrosPercepcion) -> Tuple[int, int]:
    """Filas [sup, inf) de la ROI. Entradas: alto de imagen (px) y parámetros. Salida: (sup, inf) en px."""
    return int(alto_img * p.roi_fila_sup_frac), int(alto_img * p.roi_fila_inf_frac)


def limites_franjas(alto_roi: int, n_franjas: int) -> Tuple[Tuple[int, int], ...]:
    """Divide ``alto_roi`` filas en ``n_franjas`` bandas contiguas, de lejana (arriba) a cercana (abajo).

    Entradas: alto de la ROI (px) y número de franjas. Salida: tupla de (fila_ini, fila_fin) relativas a la ROI.
    """
    cortes = [i * alto_roi // n_franjas for i in range(n_franjas + 1)]
    return tuple((cortes[i], cortes[i + 1]) for i in range(n_franjas))


def validar_parametros(p: ParametrosPercepcion, ancho_img: int, alto_img: int) -> None:
    """Validación completa al arrancar: lo básico más lo que depende del tamaño de imagen y la geometría.

    Exige que los kernels morfológico y gaussiano sean menores que el ancho esperado de la línea en la fila más
    lejana de la ROI (si no, la apertura borra la línea). Entradas: parámetros y tamaño de imagen (px). Salida:
    ninguna; lanza ValueError si falla.
    """
    _validar_basicos(p)
    sup, inf = limites_roi(alto_img, p)
    if inf - sup < p.n_franjas:
        raise ValueError(f"la ROI de {inf - sup} filas no alcanza para {p.n_franjas} franjas")
    _, ancho_linea_min = geometria_franja(sup, ancho_img, alto_img, p)
    if p.morf_kernel_px >= ancho_linea_min or p.gauss_kernel_px >= ancho_linea_min:
        raise ValueError(
            f"kernels demasiado grandes: morf_kernel_px={p.morf_kernel_px} y gauss_kernel_px={p.gauss_kernel_px} "
            f"deben ser < {ancho_linea_min:.1f} px (ancho de la línea en la fila {sup}, la más lejana de la ROI)")


def convertir_canal(bgr: np.ndarray, p: ParametrosPercepcion) -> np.ndarray:
    """Convierte el cuadro BGR a un canal de un solo plano.

    ``"gris"``: COLOR_BGR2GRAY. ``"v"``: canal V de HSV. ``"v_baja_sat"``: V puesto a 0 donde S > ``sat_max``
    (el blanco es V alto y S baja; la caja roja tiene V alto pero S alta). Entradas: bgr uint8 (alto, ancho, 3) y
    parámetros. Salida: uint8 (alto, ancho), niveles 0-255.
    """
    if p.canal == "gris":
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    v = hsv[:, :, INDICE_V]
    if p.canal == "v":
        return v
    if p.canal == "v_baja_sat":
        return np.where(hsv[:, :, INDICE_S] > p.sat_max, 0, v).astype(np.uint8)
    raise ValueError(f"canal '{p.canal}' inválido")


def suavizar(img: np.ndarray, p: ParametrosPercepcion) -> np.ndarray:
    """Filtro gaussiano. Entradas: imagen uint8 y parámetros (``gauss_kernel_px`` impar, ``gauss_sigma`` en px).
    Salida: imagen uint8 del mismo tamaño."""
    if not _es_impar_positivo(p.gauss_kernel_px, MIN_KERNEL_PX):
        raise ValueError(f"gauss_kernel_px={p.gauss_kernel_px} debe ser un entero impar positivo")
    return cv2.GaussianBlur(img, (p.gauss_kernel_px, p.gauss_kernel_px), p.gauss_sigma)


def medir_contraste_otsu(img: np.ndarray) -> Tuple[float, float, np.ndarray]:
    """Aplica Otsu y mide el contraste entre sus dos clases (AUD-OT02 H-01).

    contraste = mu_blanco − mu_negro, con mu_blanco la media de los píxeles > umbral y mu_negro la de los ≤ umbral.
    Con líneas el contraste es alto (95-153 niveles medidos en la ROI); con solo piso, Otsu parte el ruido y el
    contraste es de 1-2 niveles, sea cual sea el nivel del piso. Entradas: imagen uint8 de un canal (ROI suavizada).
    Salida: (umbral de Otsu en niveles de gris, contraste en niveles de gris —0 si una clase está vacía—, imagen
    binaria de Otsu uint8 con blanco = MAX_UINT8).
    """
    umbral, binaria = cv2.threshold(img, 0, MAX_UINT8, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    blancos = img[img > umbral]
    negros = img[img <= umbral]
    if blancos.size == 0 or negros.size == 0:
        return float(umbral), 0.0, binaria
    return float(umbral), float(blancos.mean()) - float(negros.mean()), binaria


def binarizar(img: np.ndarray, p: ParametrosPercepcion) -> Tuple[np.ndarray, Optional[float], float]:
    """Binariza (blanco = MAX_UINT8) con Otsu o umbral adaptativo gaussiano, con criterio de "sin líneas".

    Ambos métodos comparten el mismo criterio (AUD-OT02 H-01): se calcula Otsu sobre la ROI y, si alguna clase está
    vacía o el contraste entre clases es menor que ``otsu_contraste_min``, la región no tiene líneas y se devuelve
    una imagen vacía (binarizar ruido daría falsos blancos). Con ``adaptativo`` el Otsu solo sirve para medir el
    contraste; la imagen sale del umbral adaptativo. Entradas: imagen uint8 y parámetros. Salida: (imagen binaria
    uint8, umbral de Otsu usado en niveles de gris o None para el adaptativo, contraste medido en niveles de gris).
    """
    if p.metodo_umbral not in UMBRALES_ADMITIDOS:
        raise ValueError(f"metodo_umbral '{p.metodo_umbral}' inválido")
    umbral, contraste, binaria_otsu = medir_contraste_otsu(img)
    umbral_usado = umbral if p.metodo_umbral == "otsu" else None
    if contraste < p.otsu_contraste_min:
        return np.zeros_like(img), umbral_usado, contraste
    if p.metodo_umbral == "otsu":
        return binaria_otsu, umbral_usado, contraste
    binaria = cv2.adaptiveThreshold(img, MAX_UINT8, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY,
                                    p.adapt_bloque_px, p.adapt_c)
    return binaria, umbral_usado, contraste


def morfologia(binaria: np.ndarray, p: ParametrosPercepcion) -> np.ndarray:
    """Apertura y luego cierre con kernel rectangular ``morf_kernel_px`` × ``morf_iteraciones``.

    Entradas: imagen binaria uint8 y parámetros. Salida: imagen binaria uint8. Lanza ValueError si el kernel es
    menor que 1 px.
    """
    if p.morf_kernel_px < MIN_KERNEL_PX or p.morf_iteraciones < 1:
        raise ValueError("morf_kernel_px y morf_iteraciones deben ser >= 1")
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (p.morf_kernel_px, p.morf_kernel_px))
    abierta = cv2.morphologyEx(binaria, cv2.MORPH_OPEN, kernel, iterations=p.morf_iteraciones)
    return cv2.morphologyEx(abierta, cv2.MORPH_CLOSE, kernel, iterations=p.morf_iteraciones)


def extraer_roi(img: np.ndarray, p: ParametrosPercepcion) -> Tuple[np.ndarray, int]:
    """Recorta las filas ``[int(H·sup_frac), int(H·inf_frac))`` con todas las columnas.

    Entradas: imagen (alto, ancho[, canales]) y parámetros. Salida: (ROI, fila_offset en px de la imagen completa).
    """
    sup, inf = limites_roi(img.shape[0], p)
    return img[sup:inf, :], sup


def geometria_franja(fila_centro: float, ancho_img: int, alto_img: int,
                     p: ParametrosPercepcion) -> Tuple[float, float]:
    """Ancho esperado del carril y de la línea (px) en una fila, con el modelo pinhole y suelo plano.

    f = (W/2)/tan(hfov/2); α = pitch + atan((v + 0,5 − H/2)/f); Y = h/tan α; Z = Y·cos(pitch) + h·sin(pitch);
    px = f·metros/Z. Entradas: fila (px, 0 = arriba), tamaño de imagen (px) y parámetros (m, rad). Salida:
    (ancho_carril_px, ancho_linea_px). Lanza ValueError si la fila está en o sobre el horizonte.
    """
    f_px = (ancho_img / MITAD) / math.tan(p.camara_hfov_rad / MITAD)
    alfa = p.camara_pitch_rad + math.atan((fila_centro + MEDIO_PIXEL - alto_img / MITAD) / f_px)
    if alfa <= 0.0 or alfa >= math.pi / MITAD:
        raise ValueError(f"la fila {fila_centro} no ve el suelo (ángulo bajo la horizontal = {alfa:.3f} rad)")
    y_m = p.camara_altura_m / math.tan(alfa)
    z_m = y_m * math.cos(p.camara_pitch_rad) + p.camara_altura_m * math.sin(p.camara_pitch_rad)
    return f_px * p.ancho_carril_m / z_m, f_px * p.ancho_linea_m / z_m


def detectar_lineas_franja(franja_bin: np.ndarray, ancho_carril_px: float, ancho_linea_px: float,
                           p: ParametrosPercepcion,
                           centro_previo_px: Optional[float]) -> Tuple[Optional[float], Optional[float]]:
    """Localiza las líneas izquierda y derecha en una franja binaria.

    Descarta componentes con área < ``area_min_frac`` × (ancho_linea_px × alto_franja). Acepta un par (x_i, x_j) si
    ``sep_par_min_frac`` ≤ (x_j − x_i)/ancho_carril_px ≤ ``sep_par_max_frac`` (tolerancia ASIMÉTRICA: en curva la
    separación por fila solo crece, AUD-OT02b H-10) y, entre varios, el de razón más cercana a 1. Sin par,
    devuelve la única línea plausible y su lado: el que implica un centro más cercano a ``centro_previo_px``
    (si es None, al centro de la franja). Entradas: franja uint8 (alto, ancho), anchos esperados (px), parámetros,
    centro previo (px o None). Salida: (x_izq, x_der) en px, None donde falte.
    """
    alto, ancho = franja_bin.shape
    n, _, stats, centroides = cv2.connectedComponentsWithStats(franja_bin, connectivity=CONECTIVIDAD)
    area_min = p.area_min_frac * ancho_linea_px * alto
    xs = sorted(centroides[i][0] + MEDIO_PIXEL for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= area_min)
    if not xs:
        return None, None
    mejor = None
    for i, x_i in enumerate(xs):
        for x_j in xs[i + 1:]:
            razon = (x_j - x_i) / ancho_carril_px
            desv = abs(razon - RAZON_IDEAL)
            if p.sep_par_min_frac <= razon <= p.sep_par_max_frac and (mejor is None or desv < mejor[0]):
                mejor = (desv, x_i, x_j)
    if mejor is not None:
        return mejor[1], mejor[2]
    referencia = ancho / MITAD if centro_previo_px is None else centro_previo_px
    semi = ancho_carril_px / MITAD
    opciones = [(abs(x + semi - referencia), x, True) for x in xs] + [(abs(x - semi - referencia), x, False) for x in xs]
    _, x_sel, es_izquierda = min(opciones)
    return (x_sel, None) if es_izquierda else (None, x_sel)


def calcular_error(roi_bin: np.ndarray, fila_offset: int, alto_img: int,
                   estado_previo: Optional[ResultadoPercepcion], p: ParametrosPercepcion) -> ResultadoPercepcion:
    """Calcula el error lateral normalizado a partir de la ROI binaria.

    Divide la ROI en ``n_franjas``. Por franja: con dos líneas x_c = (x_izq + x_der)/2; con una,
    x_c = x_izq + ancho_carril_px/2 ó x_der − ancho_carril_px/2. e_i = (W/2 − x_c)/(ancho_carril_px/2).
    Error = Σ wᵢ·eᵢ / Σ wᵢ sobre las franjas válidas, saturado a [-1, 1]. Si hay menos de ``min_franjas_validas``,
    ``pista_valida`` = False y el error es el del cuadro anterior (``ERROR_NEUTRO`` si no hay).
    Entradas: ROI binaria uint8, fila inicial de la ROI y alto de la imagen (px), resultado previo o None,
    parámetros. Salida: ResultadoPercepcion (error adimensional, centros y líneas en px de la imagen).
    """
    ancho = roi_bin.shape[1]
    limites = limites_franjas(roi_bin.shape[0], p.n_franjas)
    centros, lineas, suma_pe, suma_p = [], [], 0.0, 0.0
    for i, (ini, fin) in enumerate(limites):
        fila_centro = fila_offset + (ini + fin) / MITAD
        carril_px, linea_px = geometria_franja(fila_centro, ancho, alto_img, p)
        previo = None
        if estado_previo is not None and len(estado_previo.centros_px) == p.n_franjas:
            previo = estado_previo.centros_px[i]
        x_izq, x_der = detectar_lineas_franja(roi_bin[ini:fin, :], carril_px, linea_px, p, previo)
        lineas.append((x_izq, x_der))
        if x_izq is not None and x_der is not None:
            x_c = (x_izq + x_der) / MITAD
        elif x_izq is not None:
            x_c = x_izq + carril_px / MITAD
        elif x_der is not None:
            x_c = x_der - carril_px / MITAD
        else:
            centros.append(None)
            continue
        centros.append(x_c)
        suma_pe += p.pesos_franjas[i] * (ancho / MITAD - x_c) / (carril_px / MITAD)
        suma_p += p.pesos_franjas[i]
    n_validas = sum(c is not None for c in centros)
    valida = n_validas >= p.min_franjas_validas
    if valida:
        error = max(-ERROR_MAX, min(ERROR_MAX, suma_pe / suma_p))
    else:
        error = ERROR_NEUTRO if estado_previo is None else estado_previo.error
    return ResultadoPercepcion(error=float(error), pista_valida=valida, centros_px=tuple(centros),
                               lineas_por_franja=tuple(lineas), umbral_usado=None, n_franjas_validas=n_validas)


def procesar_cuadro(bgr: np.ndarray, estado_previo: Optional[ResultadoPercepcion],
                    p: ParametrosPercepcion) -> ResultadoPercepcion:
    """Pipeline completo de un cuadro: canal → gaussiano → ROI → binarización → morfología → error.

    La ROI se recorta antes de binarizar para que Otsu vea solo la región de líneas (y cueste menos). Entradas:
    cuadro BGR uint8, resultado previo o None, parámetros. Salida: ResultadoPercepcion con ``umbral_usado`` y
    ``contraste`` (niveles de gris).
    """
    suave = suavizar(convertir_canal(bgr, p), p)
    roi, fila_offset = extraer_roi(suave, p)
    binaria, umbral, contraste = binarizar(roi, p)
    res = calcular_error(morfologia(binaria, p), fila_offset, bgr.shape[0], estado_previo, p)
    return ResultadoPercepcion(error=res.error, pista_valida=res.pista_valida, centros_px=res.centros_px,
                               lineas_por_franja=res.lineas_por_franja, umbral_usado=umbral,
                               n_franjas_validas=res.n_franjas_validas, contraste=contraste)


def dibujar_depuracion(bgr: np.ndarray, resultado: ResultadoPercepcion, p: ParametrosPercepcion) -> np.ndarray:
    """Dibuja ROI, franjas, líneas, centro estimado, centro de imagen y el texto ``e=+0,23 valida=1 nlin=2/1/2 c=121``
    (``c`` = contraste de Otsu en niveles de gris, ``c=--`` si no se midió).

    Entradas: cuadro BGR uint8, resultado y parámetros. Salida: copia BGR uint8 anotada (no modifica la entrada).
    """
    img = bgr.copy()
    alto, ancho = img.shape[:2]
    sup, inf = limites_roi(alto, p)
    cv2.rectangle(img, (0, sup), (ancho - 1, inf - 1), COLOR_ROI, GROSOR_LINEA)
    x_img = int(ancho / MITAD)
    cv2.line(img, (x_img, sup), (x_img, inf - 1), COLOR_CENTRO_IMG, GROSOR_LINEA)
    nlin = []
    for (ini, fin), (x_izq, x_der), x_c in zip(limites_franjas(inf - sup, p.n_franjas),
                                                resultado.lineas_por_franja, resultado.centros_px):
        cv2.line(img, (0, sup + ini), (ancho - 1, sup + ini), COLOR_FRANJA, GROSOR_LINEA)
        y_c = sup + (ini + fin) // MITAD
        for x, color in ((x_izq, COLOR_LINEA_IZQ), (x_der, COLOR_LINEA_DER)):
            if x is not None:
                cv2.circle(img, (int(x), y_c), RADIO_MARCA, color, GROSOR_LINEA)
        if x_c is not None:
            cv2.drawMarker(img, (int(x_c), y_c), COLOR_CENTRO_EST, cv2.MARKER_CROSS, RADIO_MARCA * MITAD, GROSOR_LINEA)
        nlin.append(str((x_izq is not None) + (x_der is not None)))
    contraste = "--" if resultado.contraste is None else f"{resultado.contraste:.0f}"
    texto = (f"e={resultado.error:+.2f} valida={int(resultado.pista_valida)} nlin={SEPARADOR_NLIN.join(nlin)} "
             f"c={contraste}")
    color_texto = COLOR_TEXTO if resultado.pista_valida else COLOR_TEXTO_INVALIDO
    cv2.putText(img, texto.replace(".", ","), POS_TEXTO, cv2.FONT_HERSHEY_SIMPLEX, ESCALA_TEXTO, color_texto,
                GROSOR_LINEA, cv2.LINE_AA)
    return img
