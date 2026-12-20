#!/bin/bash
# Campaña completa de UN mundo con la configuración congelada (OT-04c C-07). HERRAMIENTA del anfitrión.
# Uso:  herramientas/campania_mundo.sh <mundo_sin_.sdf> [repeticiones_SIN]
# Cada corrida usa un contenedor nuevo (corrida_aislada.sh). Requiere el espacio de trabajo ya compilado.
RAIZ=$(cd "$(dirname "$0")/.." && pwd)
MUNDO=${1:?uso: campania_mundo.sh <mundo> [repeticiones_SIN]}
REP_SIN=${2:-1}
REP_RF05=5                  # D-06: media y p95 de RF-05
REP_RF11=10                 # CA-14
N_REPETIR=3                 # rebases de menor holgura que se repiten (>= 12 rebases en total)
CORRER="$RAIZ/herramientas/corrida_aislada.sh"
ENTORNO='source /opt/ros/humble/setup.bash; source /rv/ros2_ws/install/setup.bash'

rebase() {   # rebase <ID> <sufijo>
  "$CORRER" "C-07 $MUNDO $1$2" "$ENTORNO; SUFIJO=$2 bash /rv/herramientas/campania_rebase.sh $MUNDO $1"
}
prueba() {   # prueba <tipo> [rep]
  "$CORRER" "C-07 $MUNDO $1 $2" "bash /rv/herramientas/prueba_mundo.sh $1 $MUNDO $2"
}

rebase SIN ""
for n in $(seq 2 $REP_SIN); do rebase SIN _rep$n; done
RECTAS="E-01 E-02 E-03 E-04 E-05 E-06 E-07 E-11 E-12"
for ID in $RECTAS; do rebase $ID ""; done
# los N de menor holgura (un rebase sin episodio cuenta como el peor) se repiten
PEORES=$(for ID in $RECTAS; do
  F=$RAIZ/docker/salida/metricas/${ID}_$MUNDO/rebases.csv
  H=$(awk -F, 'NR==1{for(i=1;i<=NF;i++) if($i=="holgura_min_m") c=i} NR==2{print $c}' "$F" 2>/dev/null)
  echo "${H:--9} $ID"
done | sort -g | head -n $N_REPETIR | awk '{print $2}')
for ID in $PEORES; do rebase $ID _rep2; done
for ID in E-08 E-09 E-10; do rebase $ID ""; done
for n in $(seq $REP_RF05); do rebase RF05 _rep$n; done
for n in $(seq $REP_RF11); do prueba rf11 $n; done
for P in ca11 ca06 ca03 ca05; do prueba $P; done
echo "$(date '+%F %T') C-07 $MUNDO terminada" >> "$RAIZ/docker/salida/progreso_OT04c.log"
