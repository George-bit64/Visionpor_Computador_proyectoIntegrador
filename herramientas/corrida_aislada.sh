#!/bin/bash
# Ejecuta UNA corrida de medición en un contenedor nuevo, sin ninguna otra simulación activa (OT-04c, regla 7 / H-13).
# HERRAMIENTA del anfitrión. Uso (desde cualquier sitio):
#   herramientas/corrida_aislada.sh "<descripción>" "<orden bash dentro del contenedor>"
# Escribe inicio y fin con marca de hora en docker/salida/progreso_OT04c.log (o en $PROGRESO_LOG). Salida: código de la orden.
RAIZ=$(cd "$(dirname "$0")/.." && pwd)
LOG=${PROGRESO_LOG:-$RAIZ/docker/salida/progreso_OT04c.log}
IMAGEN=robot-vision:humble
NOMBRE=ot04c_corrida
LIMITE_S=900                      # s de pared máximos por corrida; evita que una corrida colgada bloquee la campaña
DESC=${1:?uso: corrida_aislada.sh <descripcion> <orden>}
ORDEN=${2:?falta la orden}
if [ -n "$(docker ps -q --filter ancestor=$IMAGEN)" ]; then
  echo "$(date '+%F %T') ABORTADA (hay otro contenedor $IMAGEN activo): $DESC" >> "$LOG"; exit 90
fi
echo "$(date '+%F %T') INICIO $DESC" >> "$LOG"
timeout $LIMITE_S docker run --rm --name $NOMBRE --net=host -e IGN_IP=127.0.0.1 -e IGN_PARTITION=rv_local \
  -v "$RAIZ":/rv $IMAGEN bash -lc "$ORDEN"
RC=$?
[ $RC = 124 ] && docker rm -f $NOMBRE > /dev/null 2>&1      # solo el contenedor que este script lanzó
echo "$(date '+%F %T') FIN rc=$RC $DESC" >> "$LOG"
exit $RC
