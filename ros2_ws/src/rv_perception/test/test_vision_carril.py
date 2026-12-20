"""Pruebas del módulo puro ``vision_carril`` (sin ROS). Casos P-01…P-08 (OT-02) y P-09…P-12 (OT-02b).

Los parámetros se leen de ``config/percepcion.yaml`` (sin duplicar valores). Los cuadros reales de P-10 están en
``test/datos/`` y se localizan con una ruta relativa a ``__file__`` (no se instalan con ``setup.py``).
"""
import dataclasses
import os

import cv2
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

# --- Constantes de OT-02b (AUD-OT02 H-01, H-02): piso medido en la auditoría -----------------------------------
PISOS_SIN_LINEAS = (25, 45, 50)  # niveles de gris del piso medidos en luz baja, normal y alta (auditoría OT-02)
RUIDO_SIGMA = 6.0                # desviación típica del ruido del piso medida en la auditoría (niveles de gris)
SEMILLA_RUIDO = 0                # semilla de np.random.default_rng para repetir P-09
PISO_P11 = 45                    # piso gris (no negro) de P-11, nivel de la luz normal
MUNDOS_REALES = ("pista_ovalada", "pista_ovalada_luz_baja", "pista_ovalada_luz_alta")
TOL_REAL = 0.05                  # |e| máximo en cuadros reales con el vehículo centrado
MARGEN_PISO = 20                 # niveles sobre la mediana del piso que se consideran línea (≈ 3σ del ruido)
KERNEL_LINEAS_PX = 5             # lado del kernel que dilata la máscara de líneas antes del inpaint (px)
RADIO_INPAINT_PX = 3             # radio de vecindad de cv2.inpaint (px)
CONTRASTE_FUERA_RANGO = (-1, 256)  # valores de otsu_contraste_min inválidos (P-12)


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
    binaria, _, _ = vc.binarizar(roi, p)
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


def _piso_ruidoso(nivel):
    """Imagen BGR de gris uniforme ``nivel`` con ruido gaussiano de σ = RUIDO_SIGMA (semilla fija), sin líneas."""
    rng = np.random.default_rng(SEMILLA_RUIDO)
    ruido = rng.normal(nivel, RUIDO_SIGMA, (ALTO, ANCHO, 1))
    return np.repeat(np.clip(ruido, 0, BLANCO).astype(np.uint8), 3, axis=2)


@pytest.mark.parametrize("metodo", ["otsu", "adaptativo"])
@pytest.mark.parametrize("nivel", PISOS_SIN_LINEAS)
def test_p09_piso_sin_lineas_no_es_pista(nivel, metodo):
    p = cargar_parametros(metodo_umbral=metodo)
    r = vc.procesar_cuadro(_piso_ruidoso(nivel), None, p)
    assert not r.pista_valida
    assert r.contraste is not None and r.contraste < p.otsu_contraste_min


def _cuadro_real(mundo):
    """Lee ``test/datos/cuadro_<mundo>.png`` (BGR uint8), capturado con ``capturar_cuadro`` en la pose inicial."""
    ruta = os.path.join(os.path.dirname(__file__), "datos", f"cuadro_{mundo}.png")
    img = cv2.imread(ruta)
    assert img is not None, f"no se pudo leer {ruta}"
    return img


def _sin_lineas(img, p):
    """Borra las líneas de un cuadro real con ``cv2.inpaint``.

    La máscara marca, en TODA la imagen, los píxeles más claros que la mediana del piso en la ROI en MARGEN_PISO
    niveles (incluye los bordes suavizados de la línea) y se dilata KERNEL_LINEAS_PX px. Se enmascara toda la imagen
    y no solo la ROI porque, si el borde de la máscara cae sobre la línea, ``inpaint`` arrastra su brillo hacia dentro.
    """
    gris = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    sup, inf = vc.limites_roi(ALTO, p)
    piso = np.median(gris[sup:inf, :])
    mascara = ((gris > piso + MARGEN_PISO) * vc.MAX_UINT8).astype(np.uint8)
    mascara = cv2.dilate(mascara, np.ones((KERNEL_LINEAS_PX, KERNEL_LINEAS_PX), np.uint8))
    return cv2.inpaint(img, mascara, RADIO_INPAINT_PX, cv2.INPAINT_TELEA)


@pytest.mark.parametrize("mundo", MUNDOS_REALES)
def test_p10_cuadros_reales_con_y_sin_lineas(mundo):
    p = cargar_parametros()
    img = _cuadro_real(mundo)
    con = vc.procesar_cuadro(img, None, p)
    assert con.pista_valida and abs(con.error) <= TOL_REAL
    assert con.contraste > p.otsu_contraste_min
    sin = vc.procesar_cuadro(_sin_lineas(img, p), None, p)
    assert not sin.pista_valida
    assert sin.contraste < p.otsu_contraste_min    # lo rechaza el criterio de contraste, no la geometría


@pytest.mark.parametrize("factor", BRILLOS)
def test_p11_piso_gris_y_brillo(factor):
    p = cargar_parametros()
    base = imagen_carril(p)
    img = np.where(base > 0, BLANCO, PISO_P11).astype(np.float32)
    img = np.clip(img * factor, 0, BLANCO).astype(np.uint8)
    r = vc.procesar_cuadro(img, None, p)
    assert r.pista_valida and abs(r.error) <= TOL_CENTRADO


@pytest.mark.parametrize("valor", CONTRASTE_FUERA_RANGO)
def test_p12_contraste_fuera_de_rango(valor):
    p = cargar_parametros()
    with pytest.raises(ValueError):
        dataclasses.replace(p, otsu_contraste_min=valor)


# --- OT-04 T1 (AUD-OT02b H-10): tolerancia asimétrica del par de líneas -------------------------------------------
DESPLAZ_CURVA_FRAC = 0.1         # desplazamiento lateral del centro del carril en P-13, fracción del semiancho
TOL_E_GEOM = 0.05                # |e − e_geom| máximo en P-13
RAZON_EN_CURVA = 1.30            # separación/esperada del par en la franja media de la curva R = 1 m (P-13)
RAZON_MUY_CERCA = 0.60           # separación/esperada que debe rechazarse por estrecha (P-14)
RAZON_MUY_LEJOS = 1.70           # separación/esperada que debe rechazarse por ancha (P-15)


def imagen_carril_razon(p, razon, desplazamiento_frac=0.0):
    """Imagen BGR negra con un par de líneas cuya separación es ``razon`` × la esperada EN CADA FRANJA.

    Entradas: parámetros, razón separación/esperada (adimensional) y desplazamiento del centro como fracción del
    semiancho esperado. Salida: imagen uint8 (ALTO, ANCHO, 3). Cada franja se dibuja con su propia geometría pinhole.
    """
    sup, inf = vc.limites_roi(ALTO, p)
    img = np.zeros((ALTO, ANCHO, 3), np.uint8)
    for ini, fin in vc.limites_franjas(inf - sup, p.n_franjas):
        carril, linea = vc.geometria_franja(sup + (ini + fin) / 2, ANCHO, ALTO, p)
        centro = ANCHO / 2 + desplazamiento_frac * carril / 2
        semi_linea = max(1, int(round(linea / 2)))
        for signo in (-1, 1):
            x = int(round(centro + signo * razon * carril / 2))
            img[sup + ini:sup + fin, x - semi_linea:x + semi_linea] = BLANCO
    return img


def test_p13_par_ancho_de_curva_es_aceptado_en_las_3_franjas():
    p = cargar_parametros()
    r = vc.procesar_cuadro(imagen_carril_razon(p, RAZON_EN_CURVA, DESPLAZ_CURVA_FRAC), None, p)
    assert r.pista_valida
    assert all(izq is not None and der is not None for izq, der in r.lineas_por_franja)
    assert abs(r.error + DESPLAZ_CURVA_FRAC) <= TOL_E_GEOM      # e_geom = −desplazamiento del carril / semiancho


@pytest.mark.parametrize("razon", (RAZON_MUY_CERCA, RAZON_MUY_LEJOS))
def test_p14_p15_par_fuera_de_rango_se_rechaza(razon):
    p = cargar_parametros()
    r = vc.procesar_cuadro(imagen_carril_razon(p, razon), None, p)
    assert all(izq is None or der is None for izq, der in r.lineas_por_franja)    # respaldo de una línea, sin par


@pytest.mark.parametrize("cambios", ({"sep_par_min_frac": 1.0}, {"sep_par_min_frac": 1.2}, {"sep_par_max_frac": 1.0},
                                     {"sep_par_max_frac": 0.9}, {"sep_par_min_frac": 0.0}))
def test_p16_sep_par_invalida(cambios):
    p = cargar_parametros()
    with pytest.raises(ValueError):
        dataclasses.replace(p, **cambios)
