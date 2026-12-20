#!/bin/bash
# Ejecuta UNA corrida de medición en un entorno limpio, sin ninguna otra simulación activa (OT-04c, regla 7 / H-13).
# HERRAMIENTA del anfitrión. Uso (desde cualquier sitio):
#   herramientas/corrida_aislada.sh "<descripción>" "<orden bash>"
# Modos (variable RV_MODO):
#   docker (por defecto): la orden corre en un contenedor nuevo de robot-vision:humble (CachyOS de Jorge).
#   local (OT-04f): WSL2 o máquina virtual del curso, sin Docker, con el repo ya en /rv. Antes de la corrida se exige
#     que no haya procesos de simulación ni nodos; al terminar se matan solo esos procesos, para dejar el equipo como
#     un contenedor nuevo.
# Escribe inicio y fin con marca de hora en docker/salida/progreso_OT04c.log (o en $PROGRESO_LOG). Salida: código de la orden.
RAIZ=$(cd "$(dirname "$0")/.." && pwd)
LOG=${PROGRESO_LOG:-$RAIZ/docker/salida/progreso_OT04c.log}
MODO=${RV_MODO:-docker}
IMAGEN=robot-vision:humble
NOMBRE=ot04c_corrida
LIMITE_S=900                      # s de pared máximos por corrida; evita que una corrida colgada bloquee la campaña
ESPERA_APAGAR_S=3                 # s de pared entre SIGINT y SIGKILL al limpiar (modo local)
PROCESOS='ign gazebo|parameter_bridge|rv_perception|rv_control|evaluador_metricas|prueba_rf11|calibrar_obstaculo|medir_precision'
CODIGO_OCUPADO=90                 # otra simulación activa: la corrida no se lanza
CODIGO_TIMEOUT=124                # código de timeout(1)
DESC=${1:?uso: corrida_aislada.sh <descripcion> <orden>}
ORDEN=${2:?falta la orden}
mkdir -p "$(dirname "$LOG")"

limpiar_local() {                 # mata solo los procesos de la simulación y de las herramientas de medición
  pkill -INT -f "$PROCESOS" 2>/dev/null
  sleep $ESPERA_APAGAR_S
  pkill -KILL -f "$PROCESOS" 2>/dev/null
}

case $MODO in
  docker)
    if [ -n "$(docker ps -q --filter ancestor=$IMAGEN)" ]; then
      echo "$(date '+%F %T') ABORTADA (hay otro contenedor $IMAGEN activo): $DESC" >> "$LOG"; exit $CODIGO_OCUPADO
    fi
    echo "$(date '+%F %T') INICIO $DESC" >> "$LOG"
    timeout $LIMITE_S docker run --rm --name $NOMBRE --net=host -e IGN_IP=127.0.0.1 -e IGN_PARTITION=rv_local \
      -v "$RAIZ":/rv $IMAGEN bash -lc "$ORDEN"
    RC=$?
    [ $RC = $CODIGO_TIMEOUT ] && docker rm -f $NOMBRE > /dev/null 2>&1      # solo el contenedor que este script lanzó
    ;;
  local)
    if pgrep -f "$PROCESOS" > /dev/null; then
      echo "$(date '+%F %T') ABORTADA (hay procesos de simulación activos: $(pgrep -f "$PROCESOS" | tr '\n' ' ')): $DESC" >> "$LOG"
      exit $CODIGO_OCUPADO
    fi
    echo "$(date '+%F %T') INICIO [local] $DESC" >> "$LOG"
    timeout $LIMITE_S bash -lc "export IGN_IP=127.0.0.1 IGN_PARTITION=rv_local; $ORDEN"
    RC=$?
    limpiar_local
    ;;
  *)
    echo "RV_MODO desconocido: $MODO (docker | local)"; exit 2 ;;
esac
echo "$(date '+%F %T') FIN rc=$RC $DESC" >> "$LOG"
exit $RC
