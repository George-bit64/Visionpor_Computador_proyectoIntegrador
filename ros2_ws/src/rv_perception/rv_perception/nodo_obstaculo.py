"""Nodo ROS 2 de detección de obstáculo: cámara → ``/rv/obstaculo`` = ``[detectado, x_norm, area_norm]``.

Suscribe ``topico_imagen`` (QoS de sensor, best-effort) y publica en CADA cuadro un ``std_msgs/Float32MultiArray``
(QoS fiable, depth 10) con tres elementos: detectado (0,0 ó 1,0), x_norm en [-1, 1] (+ = derecha) y area_norm
(fracción de la imagen). La lógica de visión está en ``vision_obstaculo``. Es un nodo aparte de ``nodo_percepcion``
(RNF-04): se puede reemplazar sin tocar el seguidor de carril. Todos los parámetros se declaran SIN valor por defecto
y se cargan de ``config/percepcion.yaml`` (clave ``nodo_obstaculo``).

Uso:  ros2 run rv_perception nodo_obstaculo --ros-args --params-file <percepcion.yaml> -p use_sim_time:=true
"""
import statistics
import sys
import time
from typing import Dict, List

import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

from rv_perception import vision_obstaculo as vo

PROFUNDIDAD_PUBLICADORES = 10    # depth del publicador fiable
MS_POR_S = 1000.0                # conversión de s a ms
PORCENTAJE = 100.0               # conversión de fracción a %
PERCENTIL_P95 = 0.95             # percentil reportado del tiempo de proceso
CODIGO_ERROR = 1                 # código de salida si falla el arranque

# nombre → tipo (el tipo evita el valor por defecto: la declaración queda "sin inicializar")
TIPOS: Dict[str, Parameter.Type] = {
    "topico_imagen": Parameter.Type.STRING,
    "topico_obstaculo": Parameter.Type.STRING,
    "publicar_depuracion": Parameter.Type.BOOL,
    "topico_depuracion": Parameter.Type.STRING,
    "roi_obst_fila_sup_frac": Parameter.Type.DOUBLE,
    "h_bajo_1": Parameter.Type.INTEGER,
    "h_alto_1": Parameter.Type.INTEGER,
    "h_bajo_2": Parameter.Type.INTEGER,
    "h_alto_2": Parameter.Type.INTEGER,
    "s_min": Parameter.Type.INTEGER,
    "v_min": Parameter.Type.INTEGER,
    "morf_kernel_px": Parameter.Type.INTEGER,
    "area_min_norm": Parameter.Type.DOUBLE,
    "periodo_log_s": Parameter.Type.DOUBLE,
}
# parámetros que no pertenecen a la visión (tópicos, depuración y registro)
NO_VISION = {"topico_imagen", "topico_obstaculo", "publicar_depuracion", "topico_depuracion", "periodo_log_s"}


class NodoObstaculo(Node):
    """Nodo ``nodo_obstaculo``: imagen → ``[detectado, x_norm, area_norm]`` en cada cuadro."""

    def __init__(self):
        """Declara y lee los parámetros, valida, crea publicadores/suscriptor y el temporizador de log.

        Lanza RuntimeError si falta algún parámetro y ValueError si alguno es inválido.
        """
        super().__init__("nodo_obstaculo")
        valores = self._cargar_parametros()
        for nombre, valor in valores.items():
            self.get_logger().info(f"parámetro {nombre} = {valor}")
        self.p = vo.ParametrosObstaculo(**{k: v for k, v in valores.items() if k not in NO_VISION})
        self.publicar_depuracion = valores["publicar_depuracion"]
        self.puente = CvBridge()
        self._reiniciar_contadores()

        qos_pub = QoSProfile(depth=PROFUNDIDAD_PUBLICADORES, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_obstaculo = self.create_publisher(Float32MultiArray, valores["topico_obstaculo"], qos_pub)
        self.pub_depuracion = self.create_publisher(Image, valores["topico_depuracion"], qos_pub)
        self.create_subscription(Image, valores["topico_imagen"], self.al_recibir, qos_profile_sensor_data)
        # temporizador con reloj de pared: los FPS y tiempos se reportan en tiempo real, no en tiempo simulado
        self.create_timer(valores["periodo_log_s"], self.informar, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"Escuchando {valores['topico_imagen']} (best-effort); publica {valores['topico_obstaculo']}")

    def _cargar_parametros(self) -> dict:
        """Declara cada parámetro sin valor por defecto y lo lee.

        Entradas: ninguna. Salida: diccionario nombre → valor. Lanza RuntimeError listando los que faltan o tienen
        tipo erróneo (normalmente porque no se cargó ``config/percepcion.yaml``).
        """
        faltan, valores = [], {}
        for nombre, tipo in TIPOS.items():
            try:
                self.declare_parameter(nombre, tipo)
                valores[nombre] = self.get_parameter(nombre).value
            except Exception as exc:  # parámetro sin valor o de tipo incorrecto
                faltan.append(f"{nombre} ({type(exc).__name__})")
            else:
                if valores[nombre] is None:
                    faltan.append(f"{nombre} (sin valor)")
        if faltan:
            raise RuntimeError("Faltan parámetros o tienen tipo erróneo: " + ", ".join(faltan)
                               + ". ¿Se cargó config/percepcion.yaml (clave nodo_obstaculo) con --params-file?")
        return valores

    def _reiniciar_contadores(self) -> None:
        """Pone a cero los acumuladores del periodo de log. Sin entradas ni salidas."""
        self.n_entrada = 0
        self.n_procesados = 0
        self.n_detectados = 0
        self.t_proceso_ms: List[float] = []
        self.areas: List[float] = []
        self.t_ini = time.perf_counter()

    def al_recibir(self, msg: Image) -> None:
        """Detecta el obstáculo en un cuadro y publica ``[detectado, x_norm, area_norm]``.

        Entrada: sensor_msgs/Image. Salida: ninguna (publica). Los errores de cv_bridge se registran sin matar el nodo.
        El tiempo de proceso va desde la entrada al callback hasta publicar ``/rv/obstaculo`` (sin la depuración).
        """
        t_entrada = time.perf_counter()
        self.n_entrada += 1
        try:
            bgr = self.puente.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            self.get_logger().error(f"cv_bridge no pudo convertir el cuadro: {exc}")
            return
        res = vo.detectar_obstaculo(bgr, self.p)
        self.pub_obstaculo.publish(Float32MultiArray(data=[float(res.detectado), float(res.x_norm), float(res.area_norm)]))
        self.t_proceso_ms.append((time.perf_counter() - t_entrada) * MS_POR_S)
        if self.publicar_depuracion:
            try:
                salida = self.puente.cv2_to_imgmsg(vo.dibujar_depuracion_obstaculo(bgr, res, self.p), encoding="bgr8")
                salida.header = msg.header
                self.pub_depuracion.publish(salida)
            except CvBridgeError as exc:
                self.get_logger().error(f"cv_bridge no pudo publicar la depuración: {exc}")
        self.n_procesados += 1
        if res.detectado:
            self.n_detectados += 1
            self.areas.append(res.area_norm)

    @staticmethod
    def _p95(valores: List[float]) -> float:
        """Percentil 95 de una lista no vacía. Entrada: valores (cualquier unidad). Salida: valor en la misma unidad."""
        ordenados = sorted(valores)
        return ordenados[min(len(ordenados) - 1, int(PERCENTIL_P95 * len(ordenados)))]

    def informar(self) -> None:
        """Registra FPS, t_proceso medio/p95 (ms), % de cuadros con detección y área media (fracción de imagen)."""
        dt = time.perf_counter() - self.t_ini
        if self.n_procesados == 0:
            self.get_logger().warn("Aún no se procesan cuadros: ¿está corriendo la simulación?")
        else:
            area_media = statistics.fmean(self.areas) if self.areas else 0.0
            self.get_logger().info(
                f"FPS entrada={self.n_entrada / dt:.1f} procesados={self.n_procesados / dt:.1f} "
                f"t_proceso media={statistics.fmean(self.t_proceso_ms):.2f} ms p95={self._p95(self.t_proceso_ms):.2f} ms | "
                f"cuadros con detección={PORCENTAJE * self.n_detectados / self.n_procesados:.1f} % "
                f"área media={area_media:.5f}")
        self._reiniciar_contadores()


def main():
    """Punto de entrada: crea el nodo, lo ejecuta y sale con código distinto de 0 si falla el arranque."""
    rclpy.init()
    codigo = 0
    nodo = None
    try:
        nodo = NodoObstaculo()
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, ValueError) as exc:
        if nodo is not None:
            nodo.get_logger().fatal(str(exc))
        else:
            rclpy.logging.get_logger("nodo_obstaculo").fatal(str(exc))
        codigo = CODIGO_ERROR
    finally:
        if nodo is not None:
            nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(codigo)


if __name__ == "__main__":
    main()
