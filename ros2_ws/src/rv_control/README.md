# rv_control · decisión y control (OT-04, Hito 3 Fase 3A)

Paquete `ament_python`. `nodo_control` es el **único publicador de `/cmd_vel` y de `/rv/estado`**. Combina un PID sobre el error
lateral con una máquina de estados (FSM) que decide el objetivo de error durante el rebase de un obstáculo. Solo usa los tópicos
de la percepción por cámara: `/rv/error_lateral`, `/rv/pista_valida` y `/rv/obstaculo` (no usa odometría).

```
rv_control/
├── rv_control/controlador.py      # PURO: PID sobre (e − e_obj), saturación, anti-windup, filtro de derivada
├── rv_control/fsm_rebase.py       # PURO: estados, transiciones visuales, salida (v, e_obj, modo)
├── rv_control/nodo_control.py     # nodo ROS 2: único publicador de /cmd_vel y /rv/estado
├── rv_control/avance_constante.py # ejemplo docente: se conserva, no se lanza
├── config/control.yaml            # parámetros (clave = nombre del nodo)
├── launch/demo.launch.py          # simulación + percepción + obstáculo + control
└── test/                          # pytest sin ROS: test_controlador.py, test_fsm_rebase.py
```

## Cómo ejecutar

Dentro del contenedor Docker (`/rv`). En el equipo CachyOS usar `rv-docker` o `-e IGN_IP=127.0.0.1 -e IGN_PARTITION=rv_local`
(los tópicos aparecen a 0 Hz con `ejecutar.sh` a secas).

```bash
cd /rv/ros2_ws && colcon build --symlink-install && source install/setup.bash
colcon test --packages-select rv_perception rv_control && colcon test-result --verbose

# demo completa (no lanza avance_constante ni el evaluador)
export IGN_IP=127.0.0.1; ros2 launch rv_control demo.launch.py [mundo:=pista_ovalada_luz_baja.sdf] [gui:=true]

# métricas (otra terminal; único lector de /verdad/odometria, no publica nada)
python3 /rv/herramientas/evaluador_metricas.py --config /rv/herramientas/metricas.yaml --mundo pista_ovalada --etiqueta humo

# campaña de rebase y calibración
bash /rv/herramientas/campania_rebase.sh pista_ovalada
python3 /rv/herramientas/calibrar_obstaculo.py --config /rv/herramientas/calibracion_obstaculo.yaml --mundo pista_ovalada
```

## Ley de control

Convención (contrato técnico §6): `e > 0` ⇔ el vehículo está a la **derecha** del centro del carril ⇒ `ω > 0` (giro a la izquierda).

```
e_c(k) = e(k) − e_obj(k)
ω(k)   = sat_{±ω_max}[ k_p,ef · e_c(k) + k_i · I(k) + k_d · D(k) ]
k_p,ef = k_p · v / v_crucero                       (si escalar_kp_con_v)
I(k)   = sat_{±integral_max}[ I(k−1) + e_c(k) · Δt ]   (no integra mientras ω está saturado)
D(k)   = α · (e_c(k) − e_c(k−1)) / Δt + (1 − α) · D(k−1)
```

Si `Δt ∉ [dt_min_s, dt_max_s]` se congela D y no se integra (protege contra saltos del reloj de simulación). Δt es la diferencia
de tiempo de **simulación** entre ciclos. `reiniciar()` borra I, D y la memoria del ciclo anterior en cada cambio de estado de la FSM
(así un salto de `e_obj` no produce un pico de derivada).

Por qué `k_p = 0,33` y no 1,2: la cámara mira ≈ 0,6 m adelante, de modo que en una curva de R = 1 m el error ya vale ≈ 0,6 con el
vehículo centrado. Con `k_p = 2·v·(a/2)/Y_L² = 2·0,20·0,30/0,60²` el robot gira lo que la curva pide (0,2 rad/s) estando centrado;
con 1,2 giraría de más y cortaría la curva ≈ 15 cm (modelo cinemático de uniciclo).

## Máquina de estados del rebase

```mermaid
stateDiagram-v2
    [*] --> SEGUIR_PISTA
    SEGUIR_PISTA --> EVADIR_OBSTACULO: obstáculo grande en el corredor\n(n_cuadros_confirmar_obstaculo) y en recta (n_cuadros_recta)
    EVADIR_OBSTACULO --> AVANZAR_LATERAL: |e − e_obj| ≤ banda_e_lateral\n(n_cuadros_lateral)
    EVADIR_OBSTACULO --> REINCORPORAR: obstáculo sin verse (n_cuadros_libre)
    AVANZAR_LATERAL --> REINCORPORAR: obstáculo sin verse (n_cuadros_libre)
    REINCORPORAR --> SEGUIR_PISTA: e_obj = 0 y |e| ≤ banda_e_estable\n(n_cuadros_estable)
    SEGUIR_PISTA --> RECUPERAR_PISTA: pista_valida = False
    EVADIR_OBSTACULO --> RECUPERAR_PISTA: pista_valida = False
    AVANZAR_LATERAL --> RECUPERAR_PISTA: pista_valida = False
    REINCORPORAR --> RECUPERAR_PISTA: pista_valida = False
    RECUPERAR_PISTA --> SEGUIR_PISTA: pista_valida (n_cuadros_pista_recuperada)\nsi no venía de un rebase
    RECUPERAR_PISTA --> REINCORPORAR: pista_valida (n_cuadros_pista_recuperada)\nsi venía de un rebase
    SEGUIR_PISTA --> PARADA_SEGURA: vigilancia RF-11
    EVADIR_OBSTACULO --> PARADA_SEGURA: vigilancia RF-11
    AVANZAR_LATERAL --> PARADA_SEGURA: vigilancia RF-11
    REINCORPORAR --> PARADA_SEGURA: vigilancia RF-11
    RECUPERAR_PISTA --> PARADA_SEGURA: vigilancia RF-11
    PARADA_SEGURA --> SEGUIR_PISTA: pista_valida (n_cuadros_pista_recuperada)
```

| Desde | Condición (visual, contada en cuadros) | Hacia | Acción en el estado destino |
|---|---|---|---|
| SEGUIR_PISTA | obstáculo fresco y detectado, `area_norm ≥ area_inicio_rebase`, `\|x_norm\| ≤ x_corredor_max`, `n_cuadros_confirmar_obstaculo` cuadros seguidos, **y** `\|e\| ≤ e_max_inicio_rebase` durante `n_cuadros_recta` cuadros | EVADIR_OBSTACULO | fija el lado una vez: `x_norm ≥ x_lado_umbral` ⇒ por la izquierda (`e_obj = −e_desplazamiento`); `x_norm ≤ −x_lado_umbral` ⇒ por la derecha; si no, `lado_preferido`. `v = v_rebase` |
| EVADIR_OBSTACULO | `\|e − e_obj\| ≤ banda_e_lateral` durante `n_cuadros_lateral` cuadros | AVANZAR_LATERAL | mantiene `e_obj` y `v_rebase` |
| EVADIR / AVANZAR | el obstáculo deja de verse `n_cuadros_libre` cuadros y el **mayor** `area_norm` visto fue `≥ area_paso_min` (salió por el borde inferior) | REINCORPORAR | acumula `distancia_cmd_m`; mantiene `e_obj` hasta `distancia_ciega_m` y lo lleva a 0 en rampa lineal a lo largo de `distancia_rampa_m` |
| EVADIR / AVANZAR | el obstáculo deja de verse `n_cuadros_libre` cuadros y el mayor `area_norm` fue `< area_paso_min` (se perdió lejos) | REINCORPORAR | rampa sin espera ciega; `rebases_abortados` + 1 |
| REINCORPORAR | `e_obj = 0` y `\|e\| ≤ banda_e_estable` durante `n_cuadros_estable` cuadros | SEGUIR_PISTA | `v = v_crucero`; `rebases_completos` + 1 |
| cualquiera salvo PARADA_SEGURA | `pista_valida = False` | RECUPERAR_PISTA | `v = v_recuperacion`; `ω = omega_busqueda · signo(último e válido)` |
| RECUPERAR_PISTA | `pista_valida` durante `n_cuadros_pista_recuperada` cuadros | REINCORPORAR (si venía de un rebase) o SEGUIR_PISTA | la espera ciega se conserva entera |
| cualquiera | vigilancia del nodo (RF-11): sin `/rv/pista_valida` durante `t_sin_datos_max_s` **o** pista inválida continua durante `t_pista_perdida_max_s` | PARADA_SEGURA | `v = 0`, `ω = 0` |
| PARADA_SEGURA | `pista_valida` durante `n_cuadros_pista_recuperada` cuadros | SEGUIR_PISTA | — |

Notas de diseño:

- **La FSM no conoce el tiempo.** Solo recibe cuadros y `distancia_cmd_m` = velocidad que el propio nodo publicó × Δt del ciclo (no es un
  sensor). El único `create_timer` del paquete es la vigilancia de RF-11 y no interviene en ninguna transición del rebase.
- **Espera geométrica (D-02).** La cámara deja de ver el suelo a 0,155 m de la lente (rayo inferior a 57,2° con 25°/80°/0,24 m). Cuando
  el obstáculo sale por abajo aún faltan ≈ 0,155 + 0,10 (cubo) + 0,19 (lente–parte trasera) = 0,445 m para que la trasera lo deje atrás.
  `distancia_ciega_m = 0,50` (con 0,05 m de margen). Con regreso inmediato el modelo predice contacto.
- **Un obstáculo caduco no cuenta como «superado».** Si `/rv/obstaculo` deja de llegar (`obst_fresco = False`) los contadores de «libre» no avanzan.
- **El rebase solo arranca en recta.** Girando, el cubo se ve corrido y el lado de paso se elige mal. **Limitación medida:**
  un obstáculo a menos de ≈ 1,9 m (centro del cubo) de la salida de una curva no está validado: la espera a estar en recta
  consume distancia. Medido a 1,92 m: E-06 y E-07 pasan 3/3; a 1,5 m, E-06 toca el cubo (holgura −2,8 cm).
- **Limitación conocida:** en curva un obstáculo descentrado no se distingue con fiabilidad por `x_norm` (la curvatura desplaza la
  imagen); los escenarios en curva usan el obstáculo en el eje.

## Parámetros (`config/control.yaml`)

Todos se declaran **sin valor por defecto**: si el YAML no carga, el nodo no arranca. Origen: modelo cinemático de la Auditora
(uniciclo) y calibración en Gazebo (ver «Ajuste»).

| Parámetro | Valor | Unidad | Origen |
|---|---|---|---|
| `kp` | 0,33 | rad/s por unidad de e a `v_crucero` | persecución geométrica, D-01 opción A |
| `ki` | 0,0 | rad/s² por unidad de e·s | el modelo ya cumple RNF-02 sin integral |
| `kd` | 0,02 | rad por unidad de e/s | ruido de e ≈ 0,02 a 30 Hz ⇒ σ_ω ≈ 0,02 rad/s |
| `alfa_derivada` | 0,3 | adimensional | filtro exponencial de D |
| `integral_max` | 0,5 | unidad de e·s | anti-windup |
| `escalar_kp_con_v` | true | — | misma curvatura por unidad de e a cualquier v |
| `omega_max` | 1,0 | rad/s | curva R = 1 m a 0,20 m/s exige 0,20 (margen ×5) |
| `dt_min_s` / `dt_max_s` | 0,005 / 0,2 | s de simulación | protección del reloj |
| `v_crucero` / `v_rebase` / `v_recuperacion` | 0,20 / 0,15 / 0,08 | m/s | RNF-01: 1,3 cm por cuadro a 15 FPS |
| `omega_busqueda` | 0,4 | rad/s | giro de búsqueda en RECUPERAR_PISTA |
| `t_sin_datos_max_s` / `t_pista_perdida_max_s` | 0,4 / 0,5 | s de simulación | RF-11 |
| `periodo_vigilancia_s` | 0,05 | s | 10 muestras dentro de la ventana de RF-11 |
| `n_datos_armar_vigilancia` | 5 | cuadros | con reloj > 0; antes de `/clock` el reloj vale 0 y el salto parecía un hueco de datos |
| `n_cuadros_confirmar_obstaculo` | 3 | cuadros | filtra detecciones aisladas (RNF-03) |
| `area_inicio_rebase` | 0,0026 | fracción de la imagen | cubo a ≈ 1,5 m; confirmado con `calibrar_obstaculo.py` |
| `e_max_inicio_rebase` / `n_cuadros_recta` | 0,10 / 15 | adim. / cuadros | el rebase solo arranca en recta (\|e\| medio en recta 0,06; p5 en curva 0,32) |
| `x_corredor_max` / `x_lado_umbral` | 0,6 / 0,02 | adimensional | corredor y elección de lado |
| `e_desplazamiento` | 0,55 | adimensional (≈ 0,17 m) | semicubo 0,05 + semiancho 0,08 + holgura 0,04 |
| `banda_e_lateral` / `n_cuadros_lateral` | 0,10 / 5 | adim. / cuadros | desplazamiento logrado |
| `area_paso_min` | 0,015 | fracción de la imagen | ≈ 0,55 m: salió por el borde inferior |
| `n_cuadros_libre` | 3 | cuadros | obstáculo sin verse |
| `distancia_ciega_m` / `distancia_rampa_m` | 0,50 / 0,60 | m comandados | 0,155 + 0,10 + 0,19 + 0,05 de margen |
| `banda_e_estable` / `n_cuadros_estable` | 0,05 / 30 | adim. / cuadros | RNF-02 (3 cm / 0,30 m) |
| `n_cuadros_pista_recuperada` | 5 | cuadros | salida de RECUPERAR_PISTA y de PARADA_SEGURA |
| `obstaculo_edad_max_s` | 0,2 | s de simulación | un `/rv/obstaculo` más viejo no se usa |
| `periodo_log_s` | 5,0 | s (pared) | log dentro del ciclo de control |

## Ajuste de ganancias y del rebase

Iteraciones medidas en `pista_ovalada` (una vuelta o un rebase por corrida; `herramientas/campania_rebase.sh` con
`CTL_EXTRA`). Un parámetro por iteración salvo c3. Las corridas con `d_final` entre paréntesis se lanzaron con el estado
del simulador contaminado por el escenario anterior y se descartaron (ver «Limitaciones»).

| Iter. | Cambio respecto a la anterior | MAE recta / curva (cm) | d medio curva (cm) | RF-05 (s hasta \|d\| ≤ 3 cm) | Rebase E-01 / E-04: d_final (cm) · margen mín (cm) |
|---|---|---|---|---|---|
| c0 | kp 0,33 · ki 0 · kd 0,02 · rampa 0,4 m · banda_e_estable 0,10 (línea base de la OT) | 1,51 / 2,66 | +0,66 | 5,25–6,79 (NO cumple 4,8) | −14,7 / −19,1 · 2,6 / 1,4 |
| c1 | kp 0,50 · kd 0,05 | 0,74 / 2,00 | −1,97 (pico 6,45 cm > 6) | 5,91 | −14,3 (E-01) · 3,1 |
| c2 | rampa 1,0 m (kp 0,33) | — | — | — | +4,3 / +4,2 · 2,6 / −0,4 |
| c3 | rampa 1,0 · kp 0,45 · kd 0,04 | no concluyente (la corrida RF05 se colgó) | — | — | — |
| c4 | c2 + banda_e_estable 0,05 | — | — | — | +3,6 / +3,7 · 2,6 / −0,4 |
| **final** | c4 + e_desplazamiento 0,57 → 0,55 · t_sin_datos_max_s 0,5 → 0,4 | 1,06 / 2,57 (SIN, 2 vueltas) | +0,75 | ≈ 5,2 (NO cumple 4,8) | +3,6 / +3,8 · 3,2 / 0,1 |
| **OT-04d** | rampa 1,0 → 0,6 m · `n_cuadros_estable` 10 → 30 · arranque de E-xx en x = −1,45 | 1,27 / 2,66 (SIN, 2 vueltas) | +0,67 | no re-medido | E-01 / E-04, 3 corridas: +3,2 / +3,2 · 3,2 / 2,7 |

La OT-04d acorta la rampa para ampliar la ventana del obstáculo en recta y exige 1 s de error estable, porque la cámara mira
por delante: al volver en diagonal ese punto cruza el centro antes que el cuerpo.

Conclusiones: (1) el error `e` se mide 0,41–0,61 m por delante; con kp bajo el vehículo apunta al eje antes de haber
corregido el desplazamiento y la FSM vuelve a SEGUIR_PISTA con `d` real de varios centímetros; (2) alargar la rampa a
1,0 m y estrechar la banda de salida reduce `d_final` de 14–19 cm a ≈ 3,6 cm, pero no llega a 3 cm (CA-13 NO cumple);
(3) subir kp mejora rectas pero empeora el sesgo en curva. Se conservan kp 0,33 / ki 0 / kd 0,02 (D-01).

## Limitaciones

- Obstáculo en curva solo en el eje (ver arriba).
- **Rebase en curva NO validado:** E-08/E-09/E-10 (30°/60°/90°) salían de la pista en la OT-04 (margen mín −0,7 / −12,3 /
  −20,8 cm); no se han vuelto a medir. El rebase se considera validado solo en recta (E-01, E-02, E-04, E-06 y E-07); E-05, E-11 y E-12
  no se han medido con estos parámetros, y E-03 solo antes de añadir el arranque en recta.
- **CA-13:** criterio oficial (D-04) `|d|` ≤ 6 cm al volver y MAE de 5 s ≤ 3 cm: cumple en las rectas medidas. El estricto
  (≤ 3 cm al volver) NO cumple: `d` = 3,2–3,3 cm.
- **RF-11 al arrancar (corregido):** antes de llegar `/clock` el reloj del nodo vale 0; el salto posterior se tomaba como un
  hueco de datos. La vigilancia de «sin datos» se arma tras `n_datos_armar_vigilancia` cuadros con reloj > 0: si la
  percepción cayera antes de ese quinto cuadro, esa vigilancia no actuaría.
- **RF-05 ≈ 5,2 s** hasta |d| ≤ 3 cm desde 15 cm de desvío; la cota de la OT (D-03) es 4,8 s: NO cumple.
- Las mediciones dependen de la carga del equipo (factor de tiempo real ≈ 0,7): reportar siempre reloj de pared y de simulación.
- La FSM usa el **mayor** `area_norm` visto durante el rebase (no el último) para distinguir una salida por el borde inferior de una pérdida lejana: al salir, la caja queda recortada y su área cae antes de desaparecer.
- `avance_constante` conserva su propio temporizador (ejemplo docente, no se lanza).
