#!/bin/bash
# Campaña de rebase (OT-04 T4-5): 10 escenarios por mundo + 1 corrida sin obstáculo de 2 vueltas (falsos positivos).
# HERRAMIENTA de medición, fuera de los paquetes. Dentro del contenedor, con IGN_IP=127.0.0.1 exportado.
# Uso:  bash /rv/herramientas/campania_rebase.sh <mundo_sin_.sdf> [ID ...]
#   sin lista de ID: E-01 … E-12 y la corrida sin obstáculo; con lista: solo esos (SIN = corrida sin obstáculo).
# IDs especiales: SIN (2 vueltas sin obstáculo) y RF05 (vehículo a d0 = +0,15 m, mide el tiempo hasta |d| <= 3 cm).
# Variables opcionales: CTL_EXTRA="-p kp:=0.4 -p kd:=0.03" (sobrescribe parámetros de control, para el ajuste T5),
#   SUFIJO=_k04 (se añade a la etiqueta de cada corrida), VUELTAS_ARG="--n-vueltas 1".
# Salidas: docker/salida/metricas/<ID>_<mundo>/ y docker/salida/metricas/rebases_<mundo>.csv (consolidado).
# Por escenario: pose del obstáculo con set_pose, vehículo en pose_inicial_rebase, nodo_control NUEVO (FSM limpia), evaluador
# con --hasta-rebase. La simulación, nodo_percepcion y nodo_obstaculo se lanzan una sola vez por mundo.
# No usa set -u: /opt/ros/humble/setup.bash referencia variables no definidas.
MUNDO=${1:?uso: campania_rebase.sh <mundo> [ID ...]}
shift
HERR=/rv/herramientas
SAL=/rv/docker/salida/metricas
LOGS=/rv/docker/salida
ESCENARIOS=$HERR/escenarios_rebase.yaml
PISTA=/rv/ros2_ws/src/rv_gazebo/config/pista.yaml
ESPERA_ARRANQUE_S=60      # s de pared máximos para que el simulador y los nodos estén listos
ESPERA_ASENTAR_S=4        # s de pared tras colocar el escenario, antes de medir
D0_RF05_M=0.15            # m, desplazamiento inicial de la prueba RF-05 (+ = a la derecha del eje)
ESPERA_EVALUADOR_S=3     # s de pared para que el evaluador se suscriba antes de arrancar el control
ESPERA_APAGAR_S=3         # s de pared para que los procesos terminen
VUELTAS_SIN_OBSTACULO=2   # vueltas de la corrida de falsos positivos (metricas.yaml n_vueltas manda; esto solo etiqueta)

source /opt/ros/humble/setup.bash
source /rv/ros2_ws/install/setup.bash
# Estado limpio: cada escenario se corre con un simulador NUEVO (un set_pose no borra la velocidad ni el yaw del vehículo y
# el ID anterior contaminaba el siguiente). El script se llama a sí mismo con UNICO=1 por ID y luego consolida.
if [ -z "$UNICO" ]; then
  if [ $# -eq 0 ]; then IDS_TODOS="E-01 E-02 E-03 E-04 E-05 E-06 E-07 E-11 E-12 E-08 E-09 E-10 SIN"; else IDS_TODOS="$@"; fi
  FALLOS_TOTAL=0
  for ID in $IDS_TODOS; do
    UNICO=1 bash "$0" "$MUNDO" "$ID"; FALLOS_TOTAL=$((FALLOS_TOTAL + $?))
    pkill -f "ign gazebo"; pkill -f parameter_bridge; sleep 3
  done
  mkdir -p /rv/docker/salida/metricas
  CONSOLIDADO=/rv/docker/salida/metricas/rebases_${MUNDO}${SUFIJO}.csv
  : > $CONSOLIDADO
  for ID in $IDS_TODOS; do
    F=/rv/docker/salida/metricas/${ID}${SUFIJO}_${MUNDO}/rebases.csv
    [ -f "$F" ] || continue
    if [ ! -s $CONSOLIDADO ]; then echo "escenario,$(head -n 1 $F)" > $CONSOLIDADO; fi
    tail -n +2 $F | sed "s/^/$ID,/" >> $CONSOLIDADO
  done
  echo "consolidado: $CONSOLIDADO"
  exit $FALLOS_TOTAL
fi
export IGN_IP=${IGN_IP:-127.0.0.1}
export IGN_PARTITION=${IGN_PARTITION:-rv_local}
mkdir -p "$SAL"
PARAMS_PER=$(ros2 pkg prefix rv_perception)/share/rv_perception/config/percepcion.yaml
PARAMS_CTL=$(ros2 pkg prefix rv_control)/share/rv_control/config/control.yaml

poner_modelo() {   # poner_modelo <nombre> <x> <y> <yaw>
  ign service -s /world/pista_ovalada/set_pose --reqtype ignition.msgs.Pose --reptype ignition.msgs.Boolean --timeout 2000 \
    --req "name: \"$1\", position: {x: $2, y: $3, z: 0.0}, orientation: {x: 0, y: 0, z: $(python3 -c "import math;print(math.sin($4/2))"), w: $(python3 -c "import math;print(math.cos($4/2))")}" > /dev/null
}
parar_vehiculo() { # detiene el vehículo directamente en Gazebo (no en ROS): el control ya está apagado
  ign topic -t /cmd_vel -m ignition.msgs.Twist -p 'linear: {x: 0}, angular: {z: 0}' > /dev/null 2>&1
}
matar() { kill -INT "$@" 2>/dev/null; sleep $ESPERA_APAGAR_S; kill -TERM "$@" 2>/dev/null; wait "$@" 2>/dev/null; }

ros2 launch rv_perception percepcion.launch.py mundo:=$MUNDO.sdf > $LOGS/campania_${MUNDO}_sim.log 2>&1 &
PID_SIM=$!
ros2 run rv_perception nodo_obstaculo --ros-args --params-file $PARAMS_PER -p use_sim_time:=true > $LOGS/campania_${MUNDO}_obst.log 2>&1 &
PID_OBST=$!
LISTO=0
for _ in $(seq $ESPERA_ARRANQUE_S); do
  if ign service -l 2>/dev/null | grep -q "/world/pista_ovalada/set_pose" && timeout 10 ros2 topic echo --once /rv/obstaculo > /dev/null 2>&1; then LISTO=1; break; fi
  sleep 1
done
[ $LISTO = 1 ] || { echo "el simulador no arrancó en ${ESPERA_ARRANQUE_S} s"; matar $PID_OBST $PID_SIM; exit 2; }

if [ $# -eq 0 ]; then
  IDS="E-01 E-02 E-03 E-04 E-05 E-06 E-07 E-11 E-12 E-08 E-09 E-10 SIN"
else
  IDS="$@"
fi
read -r X0 Y0 YAW0 < <(python3 -c "import yaml; c = yaml.safe_load(open('$ESCENARIOS'))['escenarios_rebase']['pose_inicial']; print(c['x'], c['y'], c['yaw'])")
read -r XR YR YAWR < <(python3 -c "import yaml; c = yaml.safe_load(open('$ESCENARIOS'))['escenarios_rebase']['pose_inicial_rebase']; print(c['x'], c['y'], c['yaw'])")
read -r XF YF < <(python3 -c "import yaml; c = yaml.safe_load(open('$ESCENARIOS'))['escenarios_rebase']['obstaculo_fuera']; print(c['x'], c['y'])")
FALLOS=0
for ID in $IDS; do
  echo "=== $ID · $MUNDO ==="
  poner_modelo rv $X0 $Y0 $YAW0
  ETQ=${ID}${SUFIJO}
  if [ "$ID" = "SIN" ]; then
    poner_modelo obstaculo $XF $YF 0
    ARGS_EVAL="--sin-obstaculo $VUELTAS_ARG"
  elif [ "$ID" = "RF05" ]; then
    poner_modelo rv $X0 $(python3 -c "print($Y0 - $D0_RF05_M)") $YAW0
    poner_modelo obstaculo $XF $YF 0
    ARGS_EVAL="--sin-obstaculo --hasta-banda"
  else
    # la rampa efectiva (CTL_EXTRA) define la ventana; fuera de ella la corrida se ABORTA (OT-04c C-02)
    RAMPA=$(echo "$CTL_EXTRA" | sed -n 's/.*distancia_rampa_m:=\([0-9.]*\).*/\1/p')
    if ! POSE=$(python3 $HERR/geometria_pista.py --pista-yaml $PISTA --escenarios $ESCENARIOS --metricas $HERR/metricas.yaml \
          --control-yaml $PARAMS_CTL ${RAMPA:+--rampa $RAMPA} --id $ID); then
      echo "ABORTADO: $ID no existe o queda fuera de la ventana geométrica"; matar $PID_OBST $PID_SIM; exit 3
    fi
    read -r OX OY OYAW <<< "$POSE"
    poner_modelo obstaculo $OX $OY $OYAW
    poner_modelo rv $XR $YR $YAWR    # los escenarios E-xx arrancan en pose_inicial_rebase (OT-04d D-10)
    ARGS_EVAL="--obst-x $OX --obst-y $OY --hasta-rebase"
  fi
  sleep $ESPERA_ASENTAR_S
  # nodo_control no se lanza hasta que la percepción publique (OT-04d D-1)
  if ! timeout $ESPERA_ARRANQUE_S ros2 topic echo --once /rv/pista_valida > /dev/null 2>&1; then
    echo "ABORTADO: sin /rv/pista_valida en ${ESPERA_ARRANQUE_S} s"; matar $PID_OBST $PID_SIM; exit 2
  fi
  # el evaluador se lanza ANTES que nodo_control para no perder el inicio del primer episodio
  python3 $HERR/evaluador_metricas.py --config $HERR/metricas.yaml --mundo $MUNDO --etiqueta $ETQ $ARGS_EVAL \
    > $LOGS/campania_${MUNDO}_${ETQ}_eval.log 2>&1 &
  PID_EVAL=$!
  sleep $ESPERA_EVALUADOR_S
  ros2 run rv_control nodo_control --ros-args --params-file $PARAMS_CTL -p use_sim_time:=true $CTL_EXTRA > $LOGS/campania_${MUNDO}_${ID}${SUFIJO}_control.log 2>&1 &
  PID_CTL=$!
  wait $PID_EVAL
  FALLOS=$((FALLOS + $? ))
  matar $PID_CTL
  pkill -INT -f "lib/rv_control/nodo_control"; sleep 1; pkill -KILL -f "lib/rv_control/nodo_control"   # por si el proceso hijo sobrevivió
  parar_vehiculo
  tail -n 4 $LOGS/campania_${MUNDO}_${ETQ}_eval.log | cut -c1-200
done

# consolidado de rebases: una fila por episodio con el ID del escenario
CONSOLIDADO=$SAL/rebases_${MUNDO}.csv
: > $CONSOLIDADO
for ID in $IDS; do
  F=$SAL/${ID}${SUFIJO}_${MUNDO}/rebases.csv
  [ -f "$F" ] || continue
  if [ ! -s $CONSOLIDADO ]; then echo "escenario,$(head -n 1 $F)" > $CONSOLIDADO; fi
  tail -n +2 $F | sed "s/^/$ID,/" >> $CONSOLIDADO
done
echo "consolidado: $CONSOLIDADO"
matar $PID_OBST $PID_SIM
pkill -f "ign gazebo"; pkill -f parameter_bridge
exit $FALLOS
