# ORDEN DE TRABAJO #2b · Hito 2 · Fase 2A · Correcciones de la auditoría OT-02

**De:** Auditora (líder técnico: Jorge Vizcaino) **Para:** Cuenta B (Ejecutora, Claude Code CLI)
**Base:** el árbol de trabajo actual con la entrega OT-02 aplicada. El commit 1 (`model.sdf`) ya está aprobado y no se reabre, salvo C-06.
**Informe de auditoría:** `ordenes/auditoria_OT02/AUD-OT02_Informe.md` (hallazgos H-01…H-09).
**Reglas:** las mismas de la OT-02 (sin `/odom` ni `/verdad/odometria` en `rv_perception` ni `rv_control`, cero valores mágicos, parámetros sin valor por defecto, sin commits ni push). **No incluyas rosbags en la entrega** (H-09).

---

## C-01 · Criterio de "ROI sin líneas" por contraste (H-01, Alta)

**Objetivo atómico:** que la ROI sin líneas nunca produzca `pista_valida = true`, en cualquier iluminación.

1. `vision_carril.binarizar` (rama `otsu`): después de `cv2.threshold(... THRESH_OTSU)`, calcula `mu_blanco` y `mu_negro`, las medias de la ROI suavizada a cada lado del umbral. Si alguna clase está vacía o `mu_blanco − mu_negro < p.otsu_contraste_min`, devuelve una imagen vacía. Devuelve además el contraste medido, para el log y la depuración.
2. Rama `adaptativo`: aplica el mismo control de contraste con el umbral de Otsu calculado solo para medir. Así las tres alternativas comparten el mismo criterio de "sin líneas" y la comparación de T3-bis es justa.
3. `ParametrosPercepcion`, `percepcion.yaml`, `config/alternativas/*.yaml`, `TIPOS` del nodo y README: **eliminar** `otsu_umbral_min` y **agregar** `otsu_contraste_min: 40`, con este comentario: `# niveles de gris; medido en la ROI: con líneas 95-153 (luz baja-alta), sin líneas 1-2 (ruido σ=6). AUD-OT02 H-01`. Valídalo en [0, 255].
4. `ResultadoPercepcion`: añade `contraste` (float o None). `dibujar_depuracion` muestra `c=<valor>` en el texto.
5. El log periódico del nodo informa el contraste mínimo y medio del periodo. Es la evidencia de margen en cada mundo.

## C-02 · Pruebas que cubren la ROI sin líneas (H-02, Alta)

Añadir a `test/test_vision_carril.py`:

| Caso | Entrada | Esperado |
|---|---|---|
| P-09 | Imagen BGR uniforme de gris 25, 45 y 50 (parametrizada), con ruido gaussiano σ = 6 (`np.random.default_rng(0)`), sin líneas | `pista_valida == False` en los 3 |
| P-10 | Los 3 PNG reales de la entrega (`cuadro_<mundo>.png`) copiados a `test/datos/` y los mismos con las líneas borradas (`cv2.inpaint` sobre la máscara de líneas, generada en la propia prueba) | con líneas: válida y \|e\| ≤ 0,05; sin líneas: **inválida** |
| P-11 | P-01 con fondo gris 45 (no negro) y brillo × 0,4 y × 1,6 | válida y \|e\| ≤ 0,05 (reemplaza la motivación falsa de P-06) |
| P-12 | `otsu_contraste_min` fuera de [0, 255] | `ValueError` |

Las constantes de prueba (25, 45, 50, σ = 6) van como constantes con nombre al inicio del archivo, con comentario de su origen (piso medido en la auditoría).

`setup.py`: si los PNG de `test/datos/` no se instalan, la prueba los lee con una ruta relativa a `__file__` (como ya hace el YAML).

## C-03 · Batería de precisión con poses controladas: T3-bis (H-03 y H-04, Media)

**Objetivo atómico:** que la comparación de alternativas (C3) y la precisión del error lateral (C7) tengan datos que las diferencien, medidos contra la verdad del simulador **fuera** del lazo de navegación.

### C-03.1 · Herramienta `herramientas/medir_precision_percepcion.py` (raíz del repo, NO dentro de `rv_perception`)

- Lee `pista.yaml` (o los argumentos de `generar_pista.py`) para obtener el eje del carril: rectas de 3,0 m y curvas de R = 1,0 m. Confirma y documenta el centro de cada curva y el sentido de recorrido.
- Para cada pose de la tabla: (1) coloca el vehículo con el servicio de Gazebo `set_pose`, **con el robot detenido**; (2) espera `espera_s`; (3) durante `ventana_s` registra `/rv/error_lateral` y `/rv/pista_valida` y, solo como referencia, `/verdad/odometria`; (4) calcula d (desplazamiento lateral con signo respecto del eje, + = vehículo a la derecha según su rumbo) y ψ (guiñada respecto de la tangente del eje).
- Referencia geométrica de e: **e_ref = (d + Y_L·tan ψ_der + f_curva) / (ancho_carril/2)**, donde Y_L es la distancia de mirada ponderada de las franjas (calculada con `geometria_franja`, más el avance de la lente de 0,09 m), ψ_der es la guiñada hacia la derecha y f_curva = Y_L²/(2R), con el signo de la curva (0 en recta). Documenta la fórmula en el docstring.
- Todos los valores (poses, `espera_s`, `ventana_s`, nombre del mundo y del modelo) vienen de `herramientas/precision.yaml`.
- Salida: CSV `docker/salida/precision_<alternativa>_<mundo>.csv` (una fila por pose: d, ψ, e_media, e_desv, e_ref, |e − e_ref|, % válidas) y un resumen en texto.

Comando de referencia del servicio (obtén los nombres reales con `ign service -l | grep set_pose` y `ign model --list`):

```bash
ign service -s /world/<mundo>/set_pose --reqtype ignition.msgs.Pose --reptype ignition.msgs.Boolean \
  --timeout 2000 --req 'name: "<modelo>", position: {x: -1.2, y: -1.10, z: 0.0}, orientation: {x: 0, y: 0, z: 0, w: 1}'
```

### C-03.2 · Poses (las 3 alternativas × los 3 mundos)

| ID | Tramo | d (m) | ψ | Esperado |
|---|---|---|---|---|
| R-0 | recta inferior | 0 | 0° | e_ref = 0 |
| R±5 | recta | ±0,05 | 0° | signo de e = signo de d |
| R±10 | recta | ±0,10 | 0° | signo de e = signo de d |
| Y±5 | recta | 0 | ±5° | signo según la convención (rumbo a la derecha ⇒ e > 0) |
| C30, C60, C90 | curva, φ = 30°, 60° y 90° del arco | 0 | tangente | e > 0 si la curva es a la izquierda (lo contrario si no), \|e − e_ref\| ≤ 0,15 |
| C60±8 | curva, φ = 60° | ±0,08 | tangente | válida y signo coherente |
| SP | **sin pista**: centro del óvalo (0, 0) con rumbo +x (solo piso dentro de la ROI; verifícalo con `capturar_cuadro`) | — | — | **`pista_valida = false` en ≥ 95 % de los cuadros** |

### C-03.3 · Criterios de aceptación (producción)

| ID | Criterio |
|---|---|
| CA-P1 | Rectas (R-0, R±5, R±10): MAE \|e − e_ref\| ≤ 0,05 y e monótona en d (Spearman = 1) en los 3 mundos |
| CA-P2 | Guiñada (Y±5): signo correcto y \|e − e_ref\| ≤ 0,10 |
| CA-P3 | Curva (C30, C60, C90, C60±8): `pista_valida` ≥ 95 % y \|e − e_ref\| ≤ 0,15 |
| CA-P4 | Sin pista (SP): `pista_valida = false` ≥ 95 % en los 3 mundos (evidencia de RF-11 en simulación) |
| CA-P5 | Tabla T3-bis en el README: por alternativa y mundo, MAE en rectas, MAE en curva, % válidas en curva, % de válidas falsas en SP, y t_vision medio/p95 |
| CA-P6 | La alternativa de producción es la de **menor MAE en el peor mundo** que cumple CA-P4. Solo si hay empate (diferencia ≤ 0,01), decide el tiempo. Justificación en una línea en el README |

Si alguna alternativa falla CA-P3 en la curva C90 porque una línea sale de la ROI, **no cambies la ROI**: registra el caso y repórtalo. Es un dato para la Sec. VIII y para la auditoría de la geometría.

## C-04 · Medición de tiempos (H-05, Baja)

`nodo_percepcion.al_recibir`: `t_total` va desde la entrada al callback (antes de `imgmsg_to_cv2`) hasta la publicación de `/rv/pista_valida`, y `t_vision` es solo `procesar_cuadro`. El log reporta la media y el p95 de ambos. La depuración queda fuera de ambos tiempos (se publica después).

## C-05 · Limpieza (H-06, H-08)

- `package.xml`: `<maintainer email="<correo institucional de Jorge>">Jorge Vizcaino</maintainer>`. Si el correo no está en el repo ni en el BLOQUE 0 de la OT-01, deja el `maintainer` original del entorno base y repórtalo como `PENDIENTE-EQUIPO`. **No** dejes "complete con sus datos".
- README de `rv_perception`, sección de ejecución: `export IGN_IP=127.0.0.1` antes de `ros2 launch`, con el síntoma si falta (tópicos de Gazebo a 0 Hz). Debe valer para Docker y para WSL2.

## C-06 · Soporte físico de la cámara (H-07, Baja)

`model.sdf`: añade al enlace `mastil` (o a un enlace fijo nuevo) un `<visual>` y un `<collision>` `soporte_camara` (caja) que una el tope del mástil (x = 0,07 m, z = 0,225 m) con la cara trasera del cuerpo de la cámara (x = 0,08 m), entero **detrás** del plano de la lente (x < 0,09 m). Sin cambiar la pose de la cámara. Repetir CA-04: ningún píxel del soporte en la imagen de los 3 mundos. Commit aparte: `fix(rv_description): soporte físico de la cámara`.

---

## COMANDOS DE VERIFICACIÓN (Jorge, Docker)

```bash
cd robot-vision-entorno/docker
# V-1 compilación y pruebas (esperado: 18 o más pruebas, 0 fallos)
./ejecutar.sh bash -lc 'cd /rv/ros2_ws && rm -rf build install log && colcon build --symlink-install \
  && source install/setup.bash && colcon test --packages-select rv_perception && colcon test-result --verbose'
# V-2 auditoría estática (vacías)
grep -rnE "odom|verdad" ../ros2_ws/src/rv_perception ../ros2_ws/src/rv_control
grep -rn "otsu_umbral_min\|complete con sus datos" ../ros2_ws/src
# V-3 por mundo (terminal 1)
export IGN_IP=127.0.0.1; source /rv/ros2_ws/install/setup.bash
ros2 launch rv_perception percepcion.launch.py mundo:=<M>
# V-4 batería (terminal 2), una vez por alternativa
export IGN_IP=127.0.0.1; source /rv/ros2_ws/install/setup.bash
python3 /rv/herramientas/medir_precision_percepcion.py --config /rv/herramientas/precision.yaml \
  --alternativa ALT-1 --mundo <M>
```

## ENTREGABLE DE LA CUENTA B

1. Diff por archivo y commits propuestos (sin ejecutar): `fix(rv_perception): criterio de contraste para ROI sin líneas` · `test(rv_perception): pruebas de piso sin líneas y cuadros reales` · `feat(herramientas): batería de precisión de percepción` · `docs(rv_perception): tabla T3-bis y ejecución con IGN_IP` · `fix(rv_description): soporte físico de la cámara`.
2. Salidas de V-1 y V-2, los 9 CSV de precisión (3 alternativas × 3 mundos) y la tabla T3-bis.
3. Contraste mínimo medido por mundo con líneas (debe ser > 40 con margen) y % de válidas falsas en SP.
4. **Sin rosbags** en la entrega.
5. "Puntos clave para sustentación oral" actualizados (abajo).

## PUNTOS CLAVE PARA SUSTENTACIÓN ORAL (añadir a los de la OT-02)

1. **¿Cómo sabe el nodo que no ve pista?** Por el contraste entre las dos clases de Otsu: con líneas es 95–153 niveles; con solo piso, 1–2. Un umbral absoluto no sirve, porque el piso cambia de 26 a 50 niveles según la iluminación.
2. **¿Por qué se descartó `otsu_umbral_min`?** Con 20, el piso gris (24–48 niveles de Otsu) pasaba por líneas y el robot creía ver pista sin tenerla. Es un ejemplo de por qué se prueba con cuadros reales y no solo con imágenes sintéticas.
3. **¿Cómo se midió la precisión sin usar odometría para navegar?** Se coloca el vehículo con `set_pose` en desplazamientos conocidos y se compara e con e_ref = d/0,30. `/verdad/odometria` solo lo lee la herramienta de medición, fuera de los paquetes de navegación.
4. **¿Por qué en la curva e ≠ 0 aunque el robot esté centrado?** Porque la cámara mira 0,4–0,6 m por delante y el carril ya se curvó: la flecha Y²/2R aparece como error. Para el control es una anticipación útil.
5. **¿Qué alternativa ganó y por qué?** La de menor error en el peor mundo y sin válidas falsas. El tiempo solo decide si hay empate (citar la tabla T3-bis).
