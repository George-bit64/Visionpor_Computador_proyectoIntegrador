# Bitácora de cambios por hito (Anexo E · AUD-OT02b H-11)

Una fila por cambio. «Commit» es el hash corto del historial de `main`; en OT-04 los commits los ejecuta el líder, por lo que
la columna trae el número del commit propuesto en la orden OT-04 (§4) hasta que se
reemplace por el hash real. Autor = autor del commit (reparto de autoría del equipo).

## OT-02 · Hito 2, Fase A · Cámara y percepción

| Fecha | Autor | Cambio | Hallazgo | Commit |
|---|---|---|---|---|
| 2026-12-14 | Jorge Vizcaino | Cámara a 0,24 m, 25° hacia abajo, 80° de campo; mástil de 0,16 m (`model.sdf`) | G-01, G-02, G-03 | `ba94cab` |
| 2026-12-14 | Tommy Murillo | Módulo puro `vision_carril` (canal → gaussiano → ROI → binarización → franjas → error lateral) | T2-1 | `d375ac0` |
| 2026-12-14 | Marcos Niola | Utilidad `capturar_cuadro` | T2-6 | `a18a117` |
| 2026-12-14 | Tommy Murillo | `nodo_percepcion`, `percepcion.yaml` y launch | T2-2…T2-5 | `b3c5cd1` |
| 2026-12-14 | Marcos Niola | Pruebas sintéticas P-01…P-08 | T2-7 | `929ab02` |
| 2026-12-14 | Pablo De la Torre | README y tabla de alternativas T3 | T3 | `18f9cf6` |

## OT-02b · Correcciones de la auditoría de OT-02

| Fecha | Autor | Cambio | Hallazgo | Commit |
|---|---|---|---|---|
| 2026-12-14 | Tommy Murillo | Criterio de contraste de Otsu: una ROI sin líneas deja de ser pista válida | AUD-OT02 H-01 | `84342b3` |
| 2026-12-14 | Marcos Niola | Pruebas con piso sin líneas y cuadros reales (P-09…P-12) | AUD-OT02 H-02 | `f13cda8` |
| 2026-12-14 | Pablo De la Torre | Batería de precisión con poses controladas (`medir_precision_percepcion.py`) | AUD-OT02 H-03, H-04 | `d4e60c3` |
| 2026-12-14 | Tommy Murillo | Medición de `t_total` y `t_vision` en el nodo | AUD-OT02 H-05 | `876df12` |
| 2026-12-14 | Jorge Vizcaino | `maintainer` en los `package.xml` | AUD-OT02 H-06 | `0fdb9dc` |
| 2026-12-14 | Jorge Vizcaino | Soporte físico de la cámara en `model.sdf` | AUD-OT02 H-07 | `100fa16` |
| 2026-12-14 | Pablo De la Torre | Tabla T3-bis y ejecución con `IGN_IP` | AUD-OT02 H-08 | `f59d743` |
| 2026-12-14 | Jorge Vizcaino | Ignorar archivos de trabajo y rosbags de la entrega | AUD-OT02 H-09 | `9bcbed9` |

## OT-04 · Hito 3, Fase 3A · Control, rebase y métricas

| Fecha | Autor | Cambio | Hallazgo | Commit |
|---|---|---|---|---|
| 2026-12-14 | Tommy Murillo | Par de líneas con tolerancia asimétrica (`sep_par_min_frac`, `sep_par_max_frac`) y contadores de franjas con par en el log | AUD-OT02b H-10 | propuesto #1 |
| 2026-12-14 | Marcos Niola | Detector de obstáculo rojo `vision_obstaculo` y `nodo_obstaculo` (`/rv/obstaculo`) | RF-06, RF-07, RNF-03 | propuesto #2 |
| 2026-12-14 | Pablo De la Torre | Controlador PID con anti-windup, filtro de derivada y protección del Δt | RF-03, RNF-02 | propuesto #3 |
| 2026-12-14 | Marcos Niola | FSM del rebase con condiciones visuales y parada segura | RF-08, RF-09, RF-11 | propuesto #4 |
| 2026-12-14 | Jorge Vizcaino | `nodo_control`, `control.yaml` y `demo.launch.py` | RF-05, RNF-04 | propuesto #5 |
| 2026-12-14 | Pablo De la Torre | README de `rv_control` (ley de control, FSM, ajuste de ganancias) | C4, C8 | propuesto #6 |
| 2026-12-14 | Pablo De la Torre | Geometría de pista común y `e_ref` exacta en `herramientas/` | AUD-OT02b H-10 | propuesto #7 |
| 2026-12-14 | Pablo De la Torre | `evaluador_metricas.py` y `metricas.yaml` (único lector de `/verdad/odometria`) | CA-08…CA-13 | propuesto #8 |
| 2026-12-14 | Marcos Niola | Calibración del obstáculo y campaña de rebase | CA-11, CA-12 | propuesto #9 |
| 2026-12-14 | Jorge Vizcaino | Esta bitácora | AUD-OT02b H-11 | propuesto #10 |

> Hallazgo de la ejecución de OT-04 (T2): los cuadros `cuadro_<mundo>.png` de OT-02 que se creían «sin obstáculo» tienen la caja
> en su pose por defecto (1,86 m delante de la lente) y el detector la ve (`area_norm` ≈ 0,002). Para O-05 se capturaron cuadros
> nuevos `cuadro_sin_obstaculo_<mundo>.png` con la caja fuera de la vista.

## OT-04c · Cierre de la Fase 3A (hasta C-06)

| Fecha | Autor | Cambio | Hallazgo | Commit |
|---|---|---|---|---|
| 2026-12-18 | Marcos Niola | Ventana geométrica del obstáculo y escenarios E-01…E-12 | H-20 (C-02) | propuesto OT-04c #1 |
| 2026-12-18 | Pablo De la Torre | Sello de trazabilidad, `mae_5s_post_m`, RF-09 y CA-13 en dos líneas | H-21, H-24 (C-01, C-06) | propuesto OT-04c #2 |
| 2026-12-18 | Jorge Vizcaino | Sin citas a órdenes de trabajo en YAML y README; limitación de E-07 | H-25 (C-01, C-04) | propuesto OT-04c #3 |
| 2026-12-18 | Jorge Vizcaino | Barrido de rampa: ninguna cumple, se mantiene 1,00 m | D-08 (C-03) | propuesto OT-04c #4 |

## OT-04d · Rampa y rebase tras curva

| Fecha | Autor | Cambio | Hallazgo | Commit |
|---|---|---|---|---|
| 2026-12-18 | Marcos Niola | Arranque de los escenarios en x = −1,45 y distancia mínima de 1,30 m | D-10 | propuesto OT-04c #1 |
| 2026-12-18 | Jorge Vizcaino | Rampa 0,6 m y `n_cuadros_estable` 30; prueba del cruce por cero; E-07 queda como limitación | D-08', D-09' | propuesto OT-04c #3 |

## OT-04e · Arranque de RF-11 y obstáculo tras curva

| Fecha | Autor | Cambio | Hallazgo | Commit |
|---|---|---|---|---|
| 2026-12-18 | Jorge Vizcaino | La vigilancia «sin datos» se arma con el reloj de simulación en marcha (`vigilancia.py`) | E-1, RF-11 | propuesto #3 |
| 2026-12-18 | Marcos Niola | El rebase solo arranca en recta (0,10 / 15); E-06 y E-07 al máximo de la ventana | E-2, C-04 | propuesto #1 y #3 |
