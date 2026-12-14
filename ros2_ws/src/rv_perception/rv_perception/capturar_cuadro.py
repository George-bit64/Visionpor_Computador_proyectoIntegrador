"""Utilidad: guarda UN cuadro crudo y UNO de depuración como PNG y termina.

Escribe ``cuadro_<mundo>_<stamp>.png`` y ``depuracion_<mundo>_<stamp>.png`` en ``directorio_salida``. Sirve para
verificar la geometría de cámara (T1-5) y para las figuras del documento. Sus parámetros salen de la sección
``capturar_cuadro`` de ``config/percepcion.yaml`` (instalado en el share del paquete); el nombre del mundo se da
con ``-p mundo:=<nombre>`` (solo etiqueta el archivo).

Uso:  ros2 run rv_perception capturar_cuadro --ros-args -p mundo:=pista_ovalada
"""
import os
import sys
import time
from typing import Optional

import cv2
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

NOMBRE_NODO = "capturar_cuadro"
ETIQUETA_SIN_MUNDO = "sin_mundo"     # etiqueta del archivo si no se da -p mundo:=
FORMATO_STAMP = "%Y%m%d_%H%M%S"      # sello de tiempo de pared del nombre del archivo
PERIODO_REVISION_S = 0.2             # s entre revisiones de la espera de la imagen de depuración
CODIGO_ERROR = 1


def cargar_parametros_yaml() -> list:
    """Lee la sección ``capturar_cuadro`` de ``config/percepcion.yaml`` del share del paquete.

    Entradas: ninguna. Salida: lista de ``Parameter`` para pasar como overrides del nodo. Lanza RuntimeError si el
    archivo o la sección no existen (no hay valores ocultos).
    """
    ruta = os.path.join(get_package_share_directory("rv_perception"), "config", "percepcion.yaml")
    try:
        with open(ruta, encoding="utf-8") as f:
            seccion = yaml.safe_load(f)[NOMBRE_NODO]["ros__parameters"]
    except (OSError, KeyError, TypeError) as exc:
        raise RuntimeError(f"no se pudo leer la sección '{NOMBRE_NODO}' de {ruta}: {exc}") from exc
    return [Parameter(k, value=v) for k, v in seccion.items()]


class CapturarCuadro(Node):
    """Se suscribe una vez a la imagen cruda y a la de depuración (si existe), guarda los PNG y termina."""

    def __init__(self, parametros: list):
        """Declara parámetros sin valor por defecto (vienen del YAML) y crea las suscripciones.

        Entrada: lista de Parameter leída del YAML. Salida: ninguna.
        """
        super().__init__(NOMBRE_NODO, parameter_overrides=parametros)
        self.declare_parameter("topico_imagen", Parameter.Type.STRING)
        self.declare_parameter("topico_depuracion", Parameter.Type.STRING)
        self.declare_parameter("directorio_salida", Parameter.Type.STRING)
        self.declare_parameter("espera_depuracion_s", Parameter.Type.DOUBLE)
        self.declare_parameter("mundo", ETIQUETA_SIN_MUNDO)
        self.directorio = self.get_parameter("directorio_salida").value
        self.espera_s = self.get_parameter("espera_depuracion_s").value
        self.mundo = self.get_parameter("mundo").value
        self.puente = CvBridge()
        self.cruda = None
        self.depuracion = None
        self.t_cruda: Optional[float] = None
        self.terminado = False
        self.create_subscription(Image, self.get_parameter("topico_imagen").value, self.al_cruda,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter("topico_depuracion").value, self.al_depuracion,
                                 qos_profile_sensor_data)
        self.create_timer(PERIODO_REVISION_S, self.revisar)

    def _a_bgr(self, msg: Image):
        """Convierte un Image a BGR uint8 (None si falla). Entrada: msg; salida: ndarray o None."""
        try:
            return self.puente.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            self.get_logger().error(f"cv_bridge falló: {exc}")
            return None

    def al_cruda(self, msg: Image) -> None:
        """Guarda el primer cuadro crudo recibido y marca el instante. Entrada: msg; salida: ninguna."""
        if self.cruda is None:
            self.cruda = self._a_bgr(msg)
            self.t_cruda = time.monotonic()

    def al_depuracion(self, msg: Image) -> None:
        """Guarda el primer cuadro de depuración recibido. Entrada: msg; salida: ninguna."""
        if self.depuracion is None:
            self.depuracion = self._a_bgr(msg)

    def revisar(self) -> None:
        """Escribe los PNG cuando hay cuadro crudo y (hay depuración o venció la espera), y marca el fin."""
        if self.cruda is None or self.terminado:
            return
        if self.depuracion is None and time.monotonic() - self.t_cruda < self.espera_s:
            return
        os.makedirs(self.directorio, exist_ok=True)
        stamp = time.strftime(FORMATO_STAMP)
        for prefijo, img in (("cuadro", self.cruda), ("depuracion", self.depuracion)):
            if img is None:
                self.get_logger().warn(f"no llegó la imagen '{prefijo}'; no se guarda")
                continue
            ruta = os.path.join(self.directorio, f"{prefijo}_{self.mundo}_{stamp}.png")
            cv2.imwrite(ruta, img)
            self.get_logger().info(f"guardado {ruta}")
        self.terminado = True


def main():
    """Punto de entrada: espera, guarda los PNG y sale (código 1 si no se pudo cargar el YAML)."""
    rclpy.init()
    codigo = 0
    nodo = None
    try:
        nodo = CapturarCuadro(cargar_parametros_yaml())
        while rclpy.ok() and not nodo.terminado:
            rclpy.spin_once(nodo, timeout_sec=PERIODO_REVISION_S)
    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        rclpy.logging.get_logger(NOMBRE_NODO).fatal(str(exc))
        codigo = CODIGO_ERROR
    finally:
        if nodo is not None:
            nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(codigo)


if __name__ == "__main__":
    main()
