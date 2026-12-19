#!/bin/bash
# Pruebas de la campaña que no son rebases (OT-04c C-07: CA-03, CA-05, CA-06, CA-11, CA-14). DENTRO del contenedor.
# Uso:  bash /rv/herramientas/prueba_mundo.sh <ca03|ca05|ca06|ca11|rf11> <mundo_sin_.sdf> [rep]
# Salida: docker/salida/metricas/<CAxx|RF11_repN>_<mundo>/resumen.txt. Código de salida: el de la comprobación.
# No usa set -u (setup.bash de ROS referencia variables no definidas).
PRUEBA=${1:?uso: prueba_mundo.sh <ca03|ca05|ca06|ca11|rf11> <mundo> [rep]}
MUNDO=${2:?falta el mundo}
REP=${3:-1}
HERR=/rv/herramientas
SAL=/rv/docker/salida
MET=$SAL/metricas
ARRANQUE_S=30          # s de pared para que el simulador y los nodos estén listos
source /opt/ros/humble/setup.bash
source /rv/ros2_ws/install/setup.bash
PARAMS_PER=$(ros2 pkg prefix rv_perception)/share/rv_perception/config/percepcion.yaml
mkdir -p $MET
copiar() {             # copiar <resumen_origen> <etiqueta>; el origen debe haberse escrito en esta corrida
  [ "$1" -nt "$MARCA" ] || { echo "la herramienta no escribió $1"; return 1; }
  mkdir -p $MET/$2_$MUNDO && cp "$1" $MET/$2_$MUNDO/resumen.txt
}
MARCA=$(mktemp)
case $PRUEBA in
  ca03|ca05|rf11)
    ros2 launch rv_control demo.launch.py mundo:=$MUNDO.sdf > $SAL/${PRUEBA}_${MUNDO}_demo.log 2>&1 &
    PID=$!
    sleep $ARRANQUE_S ;;
  ca06)
    ros2 launch rv_perception percepcion.launch.py mundo:=$MUNDO.sdf > $SAL/ca06_${MUNDO}_sim.log 2>&1 &
    PID=$!
    sleep $ARRANQUE_S ;;
  ca11)
    ros2 launch rv_perception percepcion.launch.py mundo:=$MUNDO.sdf > $SAL/ca11_${MUNDO}_sim.log 2>&1 &
    PID=$!
    ros2 run rv_perception nodo_obstaculo --ros-args --params-file $PARAMS_PER -p use_sim_time:=true > $SAL/ca11_${MUNDO}_obst.log 2>&1 &
    PID="$PID $!"
    sleep $ARRANQUE_S ;;
  *) echo "prueba desconocida: $PRUEBA"; exit 2 ;;
esac
RC=0
case $PRUEBA in
  ca03)
    INFO=$(ros2 topic info /cmd_vel -v)
    N=$(echo "$INFO" | sed -n 's/^Publisher count: //p')
    NODO=$(echo "$INFO" | sed -n '/^Publisher count/,/^Subscription count/s/^Node name: //p' | tr '\n' ' ')
    if [ "$N" = "1" ] && [ "$NODO" = "nodo_control " ]; then V=CUMPLE; else V="NO CUMPLE"; RC=1; fi
    mkdir -p $MET/CA03_$MUNDO
    { echo "CA-03: $V  Publisher count=$N publicadores=$NODO"; python3 $HERR/trazabilidad.py; echo; echo "$INFO"; } > $MET/CA03_$MUNDO/resumen.txt
    cat $MET/CA03_$MUNDO/resumen.txt ;;
  ca05)
    PARES=""
    for NODO in nodo_percepcion nodo_obstaculo nodo_control; do
      timeout 30 ros2 param dump /$NODO > $SAL/dump_${NODO}_$MUNDO.yaml
      if [ $NODO = nodo_control ]; then CFG=/rv/ros2_ws/src/rv_control/config/control.yaml; else CFG=/rv/ros2_ws/src/rv_perception/config/percepcion.yaml; fi
      PARES="$PARES --par $NODO:$CFG:$SAL/dump_${NODO}_$MUNDO.yaml"
    done
    python3 $HERR/comparar_param_dump.py $PARES --salida $MET/CA05_$MUNDO/resumen.txt; RC=$? ;;
  rf11)
    python3 $HERR/prueba_rf11.py --config $HERR/metricas.yaml --mundo $MUNDO --etiqueta RF11_rep$REP; RC=$?
    cp $SAL/rf11_$MUNDO.csv $MET/RF11_rep${REP}_$MUNDO/ 2>/dev/null ;;
  ca06)
    python3 $HERR/medir_precision_percepcion.py --config $HERR/precision.yaml --alternativa ALT-1 --mundo $MUNDO; RC=$?
    copiar $SAL/precision_ALT-1_${MUNDO}_resumen.txt CA06 && cp $SAL/precision_ALT-1_$MUNDO.csv $MET/CA06_$MUNDO/ ;;
  ca11)
    python3 $HERR/calibrar_obstaculo.py --config $HERR/calibracion_obstaculo.yaml --mundo $MUNDO; RC=$?
    copiar $SAL/calib_obstaculo_${MUNDO}_resumen.txt CA11 && cp $SAL/calib_obstaculo_$MUNDO.csv $MET/CA11_$MUNDO/ ;;
esac
kill -INT $PID 2>/dev/null; sleep 3
exit $RC
