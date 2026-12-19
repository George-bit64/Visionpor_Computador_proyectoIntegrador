#!/bin/bash
# Corridas de la OT-04d (D-2 y D-4): N repeticiones de una lista de escenarios, un contenedor nuevo por corrida.
# HERRAMIENTA del anfitrión. Uso: herramientas/campania_ot04d.sh <etiqueta> "<CTL_EXTRA>" <ID ...>
#   Salida: docker/salida/metricas/<ID>_<etiqueta>_rep<n>_pista_ovalada/ (CTL_EXTRA se pasa a campania_rebase.sh).
RAIZ=$(cd "$(dirname "$0")/.." && pwd)
export PROGRESO_LOG=$RAIZ/docker/salida/progreso_OT04d.log
REPETICIONES=3
ETIQUETA=${1:?uso: campania_ot04d.sh <etiqueta> <ctl_extra> <ID ...>}
EXTRA=${2?falta CTL_EXTRA (puede ser vacío)}
shift 2
for REP in $(seq $REPETICIONES); do
  for ID in "$@"; do
    "$RAIZ"/herramientas/corrida_aislada.sh "$ETIQUETA $ID rep$REP [$EXTRA]" "source /opt/ros/humble/setup.bash; source /rv/ros2_ws/install/setup.bash; CTL_EXTRA='$EXTRA' SUFIJO=_${ETIQUETA}_rep$REP bash /rv/herramientas/campania_rebase.sh pista_ovalada $ID"
  done
done
