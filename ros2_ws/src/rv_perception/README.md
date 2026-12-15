# rv_perception

Percepción visual de Robot-Vision. `visor_camara` es el ejemplo docente (no se borra); `nodo_percepcion` es el nodo del Hito 2.

## Percepción (Hito 2)

Cámara (`/camera/image_raw`) → error lateral normalizado `[-1, 1]` (`/rv/error_lateral`, `std_msgs/Float32`) y validez
(`/rv/pista_valida`, `std_msgs/Bool`). Convención: **e > 0 ⇔ vehículo a la derecha del centro del carril** (el control gira a
la izquierda, `angular.z` > 0). e = ±1 ⇒ el eje óptico está sobre una línea. La cámara es el único sensor de navegación.

Estructura: `rv_perception/vision_carril.py` (módulo puro, numpy + cv2), `nodo_percepcion.py` (ROS 2),
`capturar_cuadro.py` (utilidad), `config/percepcion.yaml`, `launch/percepcion.launch.py`, `test/test_vision_carril.py` (+ `test/datos/`: 3 cuadros reales).
La batería de precisión contra la pose real del simulador está **fuera** de este paquete: `herramientas/` en la raíz del repo.

### Comandos (dentro de Docker, desde `docker/`)

```bash
# C-1 Compilación limpia + pruebas unitarias (P-01…P-12, 27 casos)
./ejecutar.sh bash -lc 'cd /rv/ros2_ws && rm -rf build install log \
  && colcon build --symlink-install 2>&1 | tee /rv/docker/salida/ot02_build.log \
  && source install/setup.bash \
  && colcon test --packages-select rv_perception && colcon test-result --verbose'

# Lanzar simulación + percepción (mundo: pista_ovalada.sdf | pista_ovalada_luz_baja.sdf | pista_ovalada_luz_alta.sdf)
# IGN_IP es OBLIGATORIO en Docker y en WSL2: fija la interfaz de Ignition Transport.
# Síntoma si falta: los tópicos de Gazebo aparecen en `ros2 topic list` pero con 0 Hz (la cámara no llega al nodo).
export IGN_IP=127.0.0.1 && cd /rv/ros2_ws && source install/setup.bash
ros2 launch rv_perception percepcion.launch.py mundo:=pista_ovalada.sdf [gui:=true] [params:=<otro.yaml>]

# En otra terminal
ros2 param dump /nodo_percepcion                  # debe coincidir con config/percepcion.yaml
ros2 topic hz /rv/error_lateral                   # ≈ 27-30 Hz
ros2 run rv_perception capturar_cuadro --ros-args -p mundo:=pista_ovalada   # PNG en /rv/docker/salida
ros2 run rqt_image_view rqt_image_view /rv/percepcion/depuracion             # requiere --gui
```

El log periódico (cada `periodo_log_s`) informa FPS, `t_total` (desde la entrada al callback, antes de `imgmsg_to_cv2`, hasta
publicar `/rv/pista_valida`) y `t_vision` (solo `procesar_cuadro`) con media y p95 en ms, el contraste de Otsu mínimo y medio, y el
% de pista válida. La imagen de depuración se publica después y queda fuera de ambos tiempos.

Sin el YAML, el nodo no arranca (parámetros sin valor por defecto) y lo dice en el log.

### Parámetros (`config/percepcion.yaml`, nodo `nodo_percepcion`)

| Parámetro | Valor | Unidad / significado |
|---|---|---|
| `topico_imagen`, `topico_error`, `topico_pista_valida`, `topico_depuracion` | ver YAML | tópicos (contrato §4 y §6) |
| `publicar_depuracion` | true | imagen anotada; apagar en la prueba de carga |
| `camara_altura_m` / `camara_pitch_rad` / `camara_hfov_rad` | 0,24 / 0,436 / 1,396 | m / rad / rad; **deben coincidir con `model.sdf`** |
| `ancho_carril_m` / `ancho_linea_m` | 0,60 / 0,025 | m entre ejes de líneas / m |
| `canal` | gris | `gris` \| `v` \| `v_baja_sat` |
| `sat_max` | 60 | 0-255, solo `v_baja_sat` |
| `gauss_kernel_px` / `gauss_sigma` | 5 / 0,0 | px impar / px (0 = automático) |
| `metodo_umbral` | otsu | `otsu` \| `adaptativo` |
| `otsu_contraste_min` | 40 | niveles de gris; contraste mínimo entre clases de Otsu, por debajo la ROI se considera sin líneas (AUD-OT02 H-01) |
| `adapt_bloque_px` / `adapt_c` | 31 / -10,0 | px impar / niveles de gris |
| `morf_kernel_px` / `morf_iteraciones` | 3 / 1 | px (< ancho de línea) / veces |
| `roi_fila_sup_frac` / `roi_fila_inf_frac` | 0,45 / 0,57 | fracción de la altura (filas 108-137) |
| `n_franjas` / `pesos_franjas` | 3 / [0,5; 0,3; 0,2] | franjas / pesos de lejana a cercana |
| `area_min_frac` | 0,3 | fracción del área esperada de línea |
| `sep_par_min_frac` / `sep_par_max_frac` | 0,75 / 1,55 | razón separación/esperada aceptada para el par de líneas (asimétrica, AUD-OT02b H-10) |
| `min_franjas_validas` | 2 | franjas con medida para `pista_valida` |
| `periodo_log_s` | 5,0 | s (reloj de pared) |

### Comparación de alternativas (T3, 3 mundos, vehículo en la pose inicial y avanzando 4 s a 0,15 m/s)

YAML de cada alternativa en `config/alternativas/` (solo cambian `canal` y `metodo_umbral`; no son de producción).
Medido en PC dentro de Docker; tiempos = rango de los 3 registros de 5 s del log (reloj de pared), no Pi 4.

| Alt. | Mundo | % válidos reposo / avance | e media ± desv. (reposo) | Proceso medio (ms) | p95 (ms) |
|---|---|---|---|---|---|
| ALT-1 gris + Otsu | normal | 100 / 100 | 0,000 ± 0,000 | 2,2–2,4 | 3,5–5,4 |
| ALT-1 gris + Otsu | luz baja | 100 / 100 | 0,000 ± 0,000 | 1,7–3,0 | 2,5–6,5 |
| ALT-1 gris + Otsu | luz alta | 100 / 100 | 0,000 ± 0,000 | 1,4–1,6 | 2,0–2,4 |
| ALT-2 gris + adaptativo | normal | 100 / 100 | 0,001 ± 0,000 | 1,6–2,0 | 2,1–3,3 |
| ALT-2 gris + adaptativo | luz baja | 100 / 100 | 0,000 ± 0,000 | 1,7–2,0 | 2,2–3,2 |
| ALT-2 gris + adaptativo | luz alta | 100 / 100 | 0,000 ± 0,000 | 2,4–2,9 | 3,2–6,8 |
| ALT-3 V baja sat. + Otsu | normal | 100 / 100 | 0,000 ± 0,000 | 2,9–3,3 | 3,8–8,5 |
| ALT-3 V baja sat. + Otsu | luz baja | 100 / 100 | 0,000 ± 0,000 | 3,4–3,5 | 4,3–10,2 |
| ALT-3 V baja sat. + Otsu | luz alta | 100 / 100 | 0,000 ± 0,000 | 3,3–4,0 | 5,3–10,1 |

**Producción: ALT-1 (`gris` + `otsu`).** En el peor mundo (luz baja) las tres alternativas dan 100 % válidos y e ≈ 0, así
que no se distinguen por precisión en esta prueba; ALT-1 no necesita conversión a HSV (ALT-3 es la más lenta, p95 hasta
10 ms), el umbral se adapta solo a la iluminación y tiene menos parámetros que ALT-2. Los tiempos varían mucho entre
registros (CPU compartida con Gazebo): la diferencia entre ALT-1 y ALT-2 no es concluyente.
La ventaja de `v_baja_sat` frente a la caja roja se demuestra en la prueba unitaria P-07, no en estas corridas.

### Criterio de "sin líneas" por contraste (AUD-OT02 H-01)

`binarizar` calcula Otsu sobre la ROI suavizada y mide `contraste = mu_blanco − mu_negro` (medias de cada lado del umbral). Si una
clase está vacía o `contraste < otsu_contraste_min` (40), la ROI no tiene líneas y la binaria sale vacía (`pista_valida = false`).
El criterio es el mismo para `otsu` y `adaptativo` (en este el Otsu solo mide). Un umbral absoluto no sirve: el piso va de 25 a 50
niveles según la iluminación, pero el contraste con líneas es 95–153 y sin líneas 1–3. La depuración muestra `c=<valor>`.

| Mundo | Contraste con líneas (log, pose inicial) | Piso sin líneas (σ = 6) |
|---|---|---|
| normal | 140,1–140,3 | 2,7 |
| luz baja | 95,3 | 2,7 |
| luz alta | 152,4–152,5 | 2,7 |

### Precisión con poses controladas: T3-bis (AUD-OT02 H-03 y H-04)

Herramienta: `herramientas/medir_precision_percepcion.py` + `herramientas/precision.yaml`. Coloca el vehículo detenido con el servicio
`set_pose` de Gazebo, registra 3 s de `/rv/error_lateral` y `/rv/pista_valida` y compara con
`e_ref = (d + Y_L·tan ψ_der + Y_L²/(2R)) / (ancho_carril/2)`, con `Y_L = 0,613 m` (distancia de mirada ponderada + 0,09 m de la lente).
La pose real del simulador solo se lee en la herramienta, fuera de los paquetes de navegación (regla 4 del contrato).

```bash
# Terminal 1 (por alternativa y mundo)
export IGN_IP=127.0.0.1; source /rv/ros2_ws/install/setup.bash
ros2 launch rv_perception percepcion.launch.py mundo:=<M>.sdf params:=/rv/ros2_ws/src/rv_perception/config/alternativas/<ALT>.yaml
# Terminal 2
export IGN_IP=127.0.0.1; source /rv/ros2_ws/install/setup.bash
python3 /rv/herramientas/medir_precision_percepcion.py --config /rv/herramientas/precision.yaml --alternativa <ALT> --mundo <M>
```

Resultados (13 poses por corrida; CSV en `docker/salida/precision_<alt>_<mundo>.csv`; PC con Docker, no Pi 4):

| Alt. | Mundo | MAE rectas | MAE curva | % válidas curva (mín.) | % válidas falsas SP | t_vision medio / p95 (ms) |
|---|---|---|---|---|---|---|
| ALT-1 | normal | 0,002 | 0,101 | 100,0 | 0,0 | 0,78 / 1,05 |
| ALT-1 | luz baja | 0,002 | 0,101 | 100,0 | 0,0 | 0,83 / 1,15 |
| ALT-1 | luz alta | 0,002 | 0,102 | 100,0 | 0,0 | 0,78 / 1,02 |
| ALT-2 | normal | 0,001 | 0,102 | 100,0 | 0,0 | 0,95 / 1,25 |
| ALT-2 | luz baja | 0,001 | 0,102 | 100,0 | 0,0 | 0,95 / 1,30 |
| ALT-2 | luz alta | 0,001 | 0,102 | 100,0 | 0,0 | 0,97 / 1,34 |
| ALT-3 | normal | 0,002 | 0,101 | 100,0 | 0,0 | 1,32 / 1,75 |
| ALT-3 | luz baja | 0,002 | 0,101 | 100,0 | 0,0 | 1,32 / 1,72 |
| ALT-3 | luz alta | 0,002 | 0,102 | 100,0 | 0,0 | 1,38 / 1,94 |

CA-P1 a CA-P4 se cumplen en las 9 combinaciones (rectas: Spearman = 1; guiñada ≤ 0,002 de diferencia; curvas ≤ 0,104; sin pista: 0 %
de válidas falsas). **Producción: ALT-1.** MAE medio sobre las 12 poses con referencia, en el peor mundo: 0,0431 en las tres
(diferencia < 0,01 ⇒ empate), así que decide el tiempo: ALT-1 es la más rápida (t_vision medio 0,80 ms frente a 0,96 y 1,34 ms).

Observaciones: (1) en curva e es **≈ 0,10 menor** que e_ref en las tres alternativas y los tres mundos (por ejemplo 0,527 frente a
0,627): es un sesgo común de la fórmula aproximada de e_ref (arco aproximado por Y²/2R y líneas a radios distintos), no de la
alternativa; no distingue entre ellas. (2) Con el vehículo detenido y sin ruido en la cámara simulada, `e_desv` = 0: la dispersión real
solo se verá con ruido (`<noise>`) o en movimiento. (3) En C90 ambas líneas siguen dentro de la ROI (100 % válidas), así que no hay caso que reportar para la Sec. VIII.
