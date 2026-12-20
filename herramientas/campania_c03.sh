#!/bin/bash
# Barrido de rampa (OT-04c C-03): 3 repeticiones por valor sobre E-01 y E-03, un contenedor nuevo por corrida.
# HERRAMIENTA del anfitrión. Uso: herramientas/campania_c03.sh
RAIZ=$(cd "$(dirname "$0")/.." && pwd)
for REP in 1 2 3; do
  for R in 0.6 0.8 1.0; do
    for ID in E-01 E-03; do
      "$RAIZ"/herramientas/corrida_aislada.sh "C-03 rampa=$R $ID rep$REP" "source /opt/ros/humble/setup.bash; source /rv/ros2_ws/install/setup.bash; CTL_EXTRA='-p distancia_rampa_m:=$R' SUFIJO=_r${R}_rep$REP bash /rv/herramientas/campania_rebase.sh pista_ovalada $ID"
    done
  done
done
