"""Pruebas del módulo puro ``fsm_rebase`` (sin ROS). Casos F-01…F-08 (OT-04 T3-7), uno por fila de la tabla.

Las secuencias son sintéticas: se alimenta ``EntradaFSM`` cuadro a cuadro. La FSM no recibe tiempo, solo cuadros y la
distancia comandada, de modo que las pruebas no dependen de ningún reloj.
"""
import dataclasses
import inspect

import pytest
from conftest import construir

from rv_control import fsm_rebase as fsm
from rv_control.fsm_rebase import Estado, ModoOmega

PASO_M = 0.005                   # m comandados por ciclo en las pruebas (0,15 m/s a ~30 Hz)
AREA_GRANDE = 0.01               # area_norm que supera area_inicio_rebase y no llega a area_paso_min
AREA_PASO = 0.03                 # area_norm de una caja cercana (≥ area_paso_min)
AREA_LEJANA = 0.003              # area_norm de una detección lejana (≥ area_inicio_rebase, < area_paso_min)
X_LADO = 0.3                     # |x_norm| claramente descentrado (> x_lado_umbral)
MAX_CICLOS = 5000                # tope de seguridad de los bucles de prueba


def nueva(**cambios) -> fsm.FSMRebase:
    """FSM con los parámetros de producción y ``cambios`` opcionales."""
    return fsm.FSMRebase(construir(fsm.ParametrosFSM, **cambios))


def ent(e=0.0, valida=True, det=False, x=0.0, area=0.0, fresco=True, d=PASO_M) -> fsm.EntradaFSM:
    """Entrada de un ciclo con valores por defecto neutros (sin obstáculo, pista válida)."""
    return fsm.EntradaFSM(e=e, pista_valida=valida, obst_detectado=det, x_norm=x, area_norm=area,
                          obst_fresco=fresco, distancia_cmd_m=d)


def correr(f, n, **kw):
    """Aplica ``n`` ciclos iguales y devuelve la última salida."""
    s = None
    for _ in range(n):
        s = f.actualizar(ent(**kw))
    return s


def llevar_a_evadir(f, x=0.0):
    """Lleva la FSM hasta EVADIR_OBSTACULO con un obstáculo grande. Devuelve la salida del último ciclo."""
    return correr(f, max(f.p.n_cuadros_confirmar_obstaculo, f.p.n_cuadros_recta), det=True, x=x, area=AREA_GRANDE)


def llevar_a_avanzar(f):
    """Lleva la FSM hasta AVANZAR_LATERAL con e en e_obj. Devuelve la salida del último ciclo."""
    s = llevar_a_evadir(f)
    return correr(f, f.p.n_cuadros_lateral, e=s.e_obj, det=True, area=AREA_PASO)


def test_f01_confirma_en_n_cuadros():
    f = nueva()
    n = f.p.n_cuadros_confirmar_obstaculo
    correr(f, f.p.n_cuadros_recta)                            # ya en recta: manda la confirmación del obstáculo
    s = correr(f, n - 1, det=True, area=AREA_GRANDE)
    assert s.estado is Estado.SEGUIR_PISTA and s.v == f.p.v_crucero and s.e_obj == 0.0
    s = f.actualizar(ent(det=True, area=AREA_GRANDE))
    assert s.estado is Estado.EVADIR_OBSTACULO and s.v == f.p.v_rebase
    # un cuadro aislado en medio reinicia el conteo
    f = nueva()
    correr(f, f.p.n_cuadros_recta)
    correr(f, n - 1, det=True, area=AREA_GRANDE)
    f.actualizar(ent())
    assert correr(f, n - 1, det=True, area=AREA_GRANDE).estado is Estado.SEGUIR_PISTA


def test_f01b_obstaculo_pequeno_o_fuera_del_corredor_no_dispara():
    f = nueva()
    assert correr(f, 10, det=True, area=f.p.area_inicio_rebase / 2).estado is Estado.SEGUIR_PISTA
    assert correr(f, 10, det=True, area=AREA_GRANDE, x=f.p.x_corredor_max + 0.1).estado is Estado.SEGUIR_PISTA
    assert correr(f, 10, det=True, area=AREA_GRANDE, fresco=False).estado is Estado.SEGUIR_PISTA


def test_f02_eleccion_de_lado():
    f = nueva()
    assert llevar_a_evadir(f, x=X_LADO).e_obj == pytest.approx(-f.p.e_desplazamiento)    # caja a la derecha ⇒ pasa por la izquierda
    f = nueva()
    assert llevar_a_evadir(f, x=-X_LADO).e_obj == pytest.approx(f.p.e_desplazamiento)
    f = nueva(lado_preferido="izquierda")
    assert llevar_a_evadir(f, x=0.0).e_obj == pytest.approx(-f.p.e_desplazamiento)
    f = nueva(lado_preferido="derecha")
    assert llevar_a_evadir(f, x=0.0).e_obj == pytest.approx(f.p.e_desplazamiento)


def test_f03_recorrido_completo():
    f = nueva()
    estados = [llevar_a_evadir(f).estado]
    s = correr(f, f.p.n_cuadros_lateral, e=f.actualizar(ent(det=True, area=AREA_PASO)).e_obj, det=True, area=AREA_PASO)
    estados.append(s.estado)
    s = correr(f, f.p.n_cuadros_libre, e=s.e_obj)            # la caja sale por el borde inferior
    estados.append(s.estado)
    e = s.e_obj
    for _ in range(MAX_CICLOS):
        s = f.actualizar(ent(e=e))
        e += 0.2 * (s.e_obj - e)                              # e simulado: sigue a e_obj con un lazo de primer orden
        if s.estado is Estado.SEGUIR_PISTA:
            break
    estados.append(s.estado)
    assert estados == [Estado.EVADIR_OBSTACULO, Estado.AVANZAR_LATERAL, Estado.REINCORPORAR, Estado.SEGUIR_PISTA]
    assert f.rebases_completos == 1 and f.rebases_abortados == 0
    assert s.v == f.p.v_crucero and s.e_obj == 0.0


def test_f04_espera_ciega_y_rampa():
    f = nueva()
    s = llevar_a_avanzar(f)
    e_obj_rebase = s.e_obj
    s = correr(f, f.p.n_cuadros_libre, e=e_obj_rebase)       # entra en REINCORPORAR con distancia = 0
    assert s.estado is Estado.REINCORPORAR and s.e_obj == e_obj_rebase
    acumulada = 0.0
    previo = e_obj_rebase
    while acumulada < f.p.distancia_ciega_m + f.p.distancia_rampa_m + PASO_M:
        s = f.actualizar(ent(e=e_obj_rebase))
        acumulada += PASO_M
        if acumulada <= f.p.distancia_ciega_m:
            assert s.e_obj == e_obj_rebase                   # constante durante la espera ciega
        elif acumulada < f.p.distancia_ciega_m + f.p.distancia_rampa_m:
            assert abs(s.e_obj) <= abs(previo) + 1e-12       # la rampa solo reduce |e_obj|
        previo = s.e_obj
        if s.estado is Estado.SEGUIR_PISTA:
            break
    assert s.e_obj == 0.0 or s.estado is Estado.SEGUIR_PISTA


def test_f05_perdida_lejana_aborta_sin_espera_ciega():
    f = nueva()
    s = llevar_a_evadir(f)                                    # área vista = AREA_GRANDE (< area_paso_min)
    s = correr(f, f.p.n_cuadros_libre, e=s.e_obj)
    assert s.estado is Estado.REINCORPORAR and f.rebases_abortados == 1
    s = f.actualizar(ent(e=s.e_obj))                          # sin espera: la rampa empieza de inmediato
    assert abs(s.e_obj) < f.p.e_desplazamiento
    assert f.rebases_completos == 0


def test_f06_perdida_de_pista_en_evadir():
    f = nueva()
    s = llevar_a_evadir(f)
    s = f.actualizar(ent(valida=False, e=s.e_obj))
    assert s.estado is Estado.RECUPERAR_PISTA and s.v == f.p.v_recuperacion and s.modo_omega is ModoOmega.BUSQUEDA
    s = correr(f, f.p.n_cuadros_pista_recuperada - 1, valida=True)
    assert s.estado is Estado.RECUPERAR_PISTA
    s = f.actualizar(ent(valida=True))
    assert s.estado is Estado.REINCORPORAR                    # venía de un rebase


def test_f06b_recuperar_desde_seguir_vuelve_a_seguir_y_busca_hacia_el_lado_correcto():
    f = nueva()
    correr(f, 3, e=0.4)                                       # último e válido > 0 ⇒ vehículo a la derecha
    s = f.actualizar(ent(valida=False, e=0.4))
    assert s.estado is Estado.RECUPERAR_PISTA and s.signo_busqueda > 0          # ω > 0 gira a la izquierda
    s = correr(f, f.p.n_cuadros_pista_recuperada, valida=True, e=0.4)
    assert s.estado is Estado.SEGUIR_PISTA
    f = nueva()
    correr(f, 3, e=-0.4)
    assert f.actualizar(ent(valida=False)).signo_busqueda < 0


def test_f07_parada_segura_y_recuperacion():
    f = nueva()
    f.forzar_parada()
    s = f.actualizar(ent(valida=False))
    assert s.estado is Estado.PARADA_SEGURA and s.v == 0.0 and s.modo_omega is ModoOmega.CERO
    s = correr(f, f.p.n_cuadros_pista_recuperada - 1, valida=True)
    assert s.estado is Estado.PARADA_SEGURA
    assert f.actualizar(ent(valida=True)).estado is Estado.SEGUIR_PISTA


def _secuencia(d):
    """Estados visitados por la secuencia completa de F-03 con ``distancia_cmd_m`` = ``d`` por ciclo."""
    f = nueva()
    visitados = []
    s = llevar_a_evadir(f)
    visitados.append(s.estado)
    s = correr(f, f.p.n_cuadros_lateral, e=s.e_obj, det=True, area=AREA_PASO, d=d)
    visitados.append(s.estado)
    s = correr(f, f.p.n_cuadros_libre, e=s.e_obj, d=d)
    visitados.append(s.estado)
    for _ in range(MAX_CICLOS):
        s = f.actualizar(ent(e=0.0 if s.e_obj == 0.0 else s.e_obj, d=d))
        if s.estado is not visitados[-1]:
            visitados.append(s.estado)
        if s.estado is Estado.SEGUIR_PISTA:
            break
    return visitados


def test_f07_independencia_del_tiempo():
    """La misma secuencia de entradas produce los mismos estados con distinto Δt (la FSM solo ve la distancia)."""
    assert _secuencia(PASO_M) == _secuencia(PASO_M)
    # con la mitad de distancia por ciclo la secuencia de ESTADOS es la misma (solo tarda el doble de cuadros)
    assert _secuencia(PASO_M) == _secuencia(PASO_M / 2)


def test_f08_las_transiciones_del_rebase_no_usan_tiempo():
    fuente = inspect.getsource(fsm)
    for prohibido in ("time", "perf_counter", "monotonic", "create" + "_timer", "rclpy"):
        assert prohibido not in fuente.replace("sin reloj interno", "")
    # sin entrada visual el rebase no avanza: EVADIR sin e en banda y con la caja visible se queda donde está
    f = nueva()
    s = llevar_a_evadir(f)
    s = correr(f, MAX_CICLOS, e=0.0, det=True, area=AREA_PASO)
    assert s.estado is Estado.EVADIR_OBSTACULO


def test_obstaculo_viejo_no_cuenta_como_libre():
    """Si /rv/obstaculo deja de llegar (obst_fresco = False) no se interpreta como «obstáculo superado»."""
    f = nueva()
    s = llevar_a_avanzar(f)
    s = correr(f, 3 * f.p.n_cuadros_libre, e=s.e_obj, fresco=False)
    assert s.estado is Estado.AVANZAR_LATERAL


@pytest.mark.parametrize("cambios", ({"v_rebase": 0.5}, {"e_desplazamiento": 1.0}, {"e_desplazamiento": 0.0},
                                     {"area_paso_min": 0.001}, {"lado_preferido": "centro"},
                                     {"n_cuadros_libre": 0}, {"distancia_rampa_m": 0.0}))
def test_parametros_invalidos(cambios):
    with pytest.raises(ValueError):
        construir(fsm.ParametrosFSM, **cambios)


def test_parametros_de_produccion_son_validos():
    assert dataclasses.is_dataclass(construir(fsm.ParametrosFSM))


E_CURVA = 0.6                    # |e| típico en curva (medido: media 0,56)
E_E07 = 0.557                    # e con el que arrancó el rebase fallido de E-07


def test_r01_en_curva_no_arranca_el_rebase():
    f = nueva()
    assert correr(f, 200, e=E_CURVA, det=True, area=AREA_GRANDE).estado is Estado.SEGUIR_PISTA


def test_r02_al_volver_a_la_recta_arranca_y_elige_el_lado_por_x_norm():
    f = nueva()
    correr(f, 100, e=E_CURVA, det=True, area=AREA_GRANDE, x=-X_LADO)
    s = correr(f, f.p.n_cuadros_recta - 1, det=True, area=AREA_GRANDE, x=X_LADO)
    assert s.estado is Estado.SEGUIR_PISTA
    s = f.actualizar(ent(det=True, area=AREA_GRANDE, x=X_LADO))
    assert s.estado is Estado.EVADIR_OBSTACULO
    assert s.e_obj == pytest.approx(-f.p.e_desplazamiento)


def test_r03_el_contador_de_recta_se_reinicia_al_salir_de_la_banda():
    f = nueva()
    correr(f, f.p.n_cuadros_recta - 1, det=True, area=AREA_GRANDE)
    f.actualizar(ent(e=f.p.e_max_inicio_rebase + 0.01, det=True, area=AREA_GRANDE))
    assert correr(f, f.p.n_cuadros_recta - 1, det=True, area=AREA_GRANDE).estado is Estado.SEGUIR_PISTA
    assert f.actualizar(ent(det=True, area=AREA_GRANDE)).estado is Estado.EVADIR_OBSTACULO


def test_r04_regresion_e07_nunca_avanza_lateral_sin_haberse_movido():
    f = nueva()
    for _ in range(MAX_CICLOS):
        s = f.actualizar(ent(e=E_E07, det=True, area=AREA_GRANDE))
        assert s.estado is not Estado.AVANZAR_LATERAL


def test_n_cuadros_estable_un_cruce_por_cero_corto_no_reincorpora():
    """OT-04d CD-04: la mirada cruza el centro antes que el cuerpo; 5 cuadros en banda no bastan."""
    f = nueva()
    llevar_a_avanzar(f)
    s = correr(f, f.p.n_cuadros_libre)
    assert s.estado is Estado.REINCORPORAR
    fuera = f.p.banda_e_estable + 0.05
    rampa = int((f.p.distancia_ciega_m + f.p.distancia_rampa_m) / PASO_M) + 2
    assert correr(f, rampa, e=-fuera).estado is Estado.REINCORPORAR       # rampa terminada, aún fuera de banda
    assert correr(f, 5, e=0.0).estado is Estado.REINCORPORAR              # cruce por cero de 5 cuadros
    assert correr(f, 1, e=fuera).estado is Estado.REINCORPORAR
    assert correr(f, f.p.n_cuadros_estable - 1, e=0.0).estado is Estado.REINCORPORAR
    assert correr(f, 1, e=0.0).estado is Estado.SEGUIR_PISTA
