"""Nodo ROS 2 de percepción: cámara → error lateral normalizado y validez de pista.

Suscribe ``topico_imagen`` (QoS de sensor, best-effort) y publica en cada cuadro ``std_msgs/Float32`` en
``topico_error`` y ``std_msgs/Bool`` en ``topico_pista_valida``. La lógica de visión está en ``vision_carril``.
Todos los parámetros se declaran SIN valor por defecto y se cargan de ``config/percepcion.yaml``: si falta alguno
el nodo falla al arrancar con un mensaje claro.

Uso:  ros2 launch rv_perception percepcion.launch.py [mundo:=pista_ovalada.sdf] [gui:=false]
"""
import statistics
import sys
import time
from typing import Dict, List, Optional

import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32

from rv_perception import vision_carril as vc

PROFUNDIDAD_PUBLICADORES = 10    # depth de los publicadores fiables (el control decidirá)
MS_POR_S = 1000.0                # conversión de s a ms
PORCENTAJE = 100.0               # conversión de fracción a %
PERCENTIL_P95 = 0.95             # percentil reportado del tiempo de proceso
CODIGO_ERROR = 1                 # código de salida si falla el arranque

# nombre → tipo (el tipo evita el valor por defecto: la declaración queda "sin inicializar")
TIPOS: Dict[str, Parameter.Type] = {
    "topico_imagen": Parameter.Type.STRING,
    "topico_error": Parameter.Type.STRING,
    "topico_pista_valida": Parameter.Type.STRING,
    "publicar_depuracion": Parameter.Type.BOOL,
    "topico_depuracion": Parameter.Type.STRING,
    "camara_altura_m": Parameter.Type.DOUBLE,
    "camara_pitch_rad": Parameter.Type.DOUBLE,
    "camara_hfov_rad": Parameter.Type.DOUBLE,
    "ancho_carril_m": Parameter.Type.DOUBLE,
    "ancho_linea_m": Parameter.Type.DOUBLE,
    "canal": Parameter.Type.STRING,
    "sat_max": Parameter.Type.INTEGER,
    "gauss_kernel_px": Parameter.Type.INTEGER,
    "gauss_sigma": Parameter.Type.DOUBLE,
    "metodo_umbral": Parameter.Type.STRING,
    "otsu_contraste_min": Parameter.Type.INTEGER,
    "adapt_bloque_px": Parameter.Type.INTEGER,
    "adapt_c": Parameter.Type.DOUBLE,
    "morf_kernel_px": Parameter.Type.INTEGER,
    "morf_iteraciones": Parameter.Type.INTEGER,
    "roi_fila_sup_frac": Parameter.Type.DOUBLE,
    "roi_fila_inf_frac": Parameter.Type.DOUBLE,
    "n_franjas": Parameter.Type.INTEGER,
    "pesos_franjas": Parameter.Type.DOUBLE_ARRAY,
    "area_min_frac": Parameter.Type.DOUBLE,
    "sep_par_min_frac": Parameter.Type.DOUBLE,
    "sep_par_max_frac": Parameter.Type.DOUBLE,
    "min_franjas_validas": Parameter.Type.INTEGER,
    "periodo_log_s": Parameter.Type.DOUBLE,
}
# parámetros que no pertenecen a la visión (tópicos, depuración y registro)
NO_VISION = {"topico_imagen", "topico_error", "topico_pista_valida", "publicar_depuracion", "topico_depuracion",
             "periodo_log_s"}


class NodoPercepcion(Node):
    """Nodo ``nodo_percepcion``: imagen → error lateral normalizado [-1, 1] y bandera de pista válida."""

    def __init__(self):
        """Declara y lee todos los parámetros, valida, crea publicadores/suscriptor y el temporizador de log.

        Lanza RuntimeError si falta algún parámetro y ValueError si alguno es inválido.
        """
        super().__init__("nodo_percepcion")
        valores = self._cargar_parametros()
        for nombre, valor in valores.items():
            self.get_logger().info(f"parámetro {nombre} = {valor}")
        self.p = vc.ParametrosPercepcion(**{k: (tuple(v) if k == "pesos_franjas" else v)
                                            for k, v in valores.items() if k not in NO_VISION})
        self.publicar_depuracion = valores["publicar_depuracion"]
        self.periodo_log_s = valores["periodo_log_s"]

        self.puente = CvBridge()
        self.previo: Optional[vc.ResultadoPercepcion] = None
        self.lado_previo: List[Optional[bool]] = [None] * self.p.n_franjas   # True = respaldo izquierdo, None = sin respaldo
        self.validado_con_imagen = False
        self._reiniciar_contadores()

        qos_pub = QoSProfile(depth=PROFUNDIDAD_PUBLICADORES, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_error = self.create_publisher(Float32, valores["topico_error"], qos_pub)
        self.pub_valida = self.create_publisher(Bool, valores["topico_pista_valida"], qos_pub)
        self.pub_depuracion = self.create_publisher(Image, valores["topico_depuracion"], qos_pub)
        self.create_subscription(Image, valores["topico_imagen"], self.al_recibir, qos_profile_sensor_data)
        # temporizador con reloj de pared: los FPS y tiempos se reportan en tiempo real, no en tiempo simulado
        self.create_timer(self.periodo_log_s, self.informar, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"Escuchando {valores['topico_imagen']} (best-effort); FPS y tiempos en reloj de pared")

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
                               + ". ¿Se cargó config/percepcion.yaml con --params-file o desde el launch?")
        return valores

    def _reiniciar_contadores(self) -> None:
        """Pone a cero los acumuladores del periodo de log. Sin entradas ni salidas."""
        self.n_entrada = 0
        self.n_procesados = 0
        self.n_validos = 0
        self.t_total_ms: List[float] = []      # desde la entrada al callback hasta publicar /rv/pista_valida
        self.t_vision_ms: List[float] = []     # solo vc.procesar_cuadro
        self.contrastes: List[float] = []      # contraste de Otsu por cuadro (niveles de gris)
        self.n_franjas_par = 0                 # franjas con las dos líneas (AUD-OT02b H-10)
        self.n_franjas_una = 0                 # franjas con una sola línea (respaldo)
        self.n_franjas_total = 0               # franjas evaluadas en el periodo
        self.cambios_lado = 0                  # cambios izq↔der del respaldo entre cuadros consecutivos
        self.t_ini = time.perf_counter()

    def al_recibir(self, msg: Image) -> None:
        """Procesa un cuadro y publica error, validez y (opcional) la imagen de depuración.

        Entrada: sensor_msgs/Image. Salida: ninguna (publica). Los errores de cv_bridge se registran sin matar el nodo.
        ``t_total`` va desde la entrada al callback (antes de ``imgmsg_to_cv2``) hasta publicar ``/rv/pista_valida``;
        ``t_vision`` es solo ``procesar_cuadro``. La depuración se publica después y queda fuera de ambos (AUD-OT02 H-05).
        """
        t_entrada = time.perf_counter()
        self.n_entrada += 1
        try:
            bgr = self.puente.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            self.get_logger().error(f"cv_bridge no pudo convertir el cuadro: {exc}")
            return
        if not self.validado_con_imagen:
            vc.validar_parametros(self.p, bgr.shape[1], bgr.shape[0])
            self.validado_con_imagen = True
        t_ini_vision = time.perf_counter()
        resultado = vc.procesar_cuadro(bgr, self.previo, self.p)
        t_fin_vision = time.perf_counter()
        self.previo = resultado
        self.pub_error.publish(Float32(data=resultado.error))
        self.pub_valida.publish(Bool(data=resultado.pista_valida))
        t_publicado = time.perf_counter()
        if self.publicar_depuracion:
            try:
                salida = self.puente.cv2_to_imgmsg(vc.dibujar_depuracion(bgr, resultado, self.p), encoding="bgr8")
                salida.header = msg.header
                self.pub_depuracion.publish(salida)
            except CvBridgeError as exc:
                self.get_logger().error(f"cv_bridge no pudo publicar la depuración: {exc}")
        self.t_total_ms.append((t_publicado - t_entrada) * MS_POR_S)
        self.t_vision_ms.append((t_fin_vision - t_ini_vision) * MS_POR_S)
        if resultado.contraste is not None:
            self.contrastes.append(resultado.contraste)
        self.n_procesados += 1
        self.n_validos += int(resultado.pista_valida)
        self._contar_franjas(resultado)

    def _contar_franjas(self, resultado: vc.ResultadoPercepcion) -> None:
        """Acumula la evidencia dinámica de H-10: franjas con par, con una línea y cambios de lado del respaldo.

        Entrada: resultado del cuadro. Salida: ninguna. Un cambio de lado es que, en la misma franja, el respaldo de
        una sola línea pase de izquierda a derecha (o al revés) entre dos cuadros consecutivos con respaldo.
        """
        for i, (x_izq, x_der) in enumerate(resultado.lineas_por_franja):
            self.n_franjas_total += 1
            if x_izq is not None and x_der is not None:
                self.n_franjas_par += 1
                lado = None
            elif x_izq is not None or x_der is not None:
                self.n_franjas_una += 1
                lado = x_izq is not None
            else:
                lado = None
            if lado is not None and self.lado_previo[i] is not None and lado != self.lado_previo[i]:
                self.cambios_lado += 1
            self.lado_previo[i] = lado

    @staticmethod
    def _p95(valores: List[float]) -> float:
        """Percentil 95 de una lista no vacía. Entrada: valores (cualquier unidad). Salida: valor en la misma unidad."""
        ordenados = sorted(valores)
        return ordenados[min(len(ordenados) - 1, int(PERCENTIL_P95 * len(ordenados)))]

    def informar(self) -> None:
        """Registra FPS, media y p95 de t_total y t_vision (ms), contraste, % de pista válida y contadores de H-10."""
        dt = time.perf_counter() - self.t_ini
        if self.n_procesados == 0:
            self.get_logger().warn("Aún no se procesan cuadros: ¿está corriendo la simulación?")
        else:
            self.get_logger().info(
                f"FPS entrada={self.n_entrada / dt:.1f} procesados={self.n_procesados / dt:.1f} "
                f"t_total media={statistics.fmean(self.t_total_ms):.2f} ms p95={self._p95(self.t_total_ms):.2f} ms | "
                f"t_vision media={statistics.fmean(self.t_vision_ms):.2f} ms p95={self._p95(self.t_vision_ms):.2f} ms | "
                f"contraste min={min(self.contrastes):.1f} medio={statistics.fmean(self.contrastes):.1f} niveles | "
                f"pista válida={PORCENTAJE * self.n_validos / self.n_procesados:.1f} % | "
                f"franjas con par={PORCENTAJE * self.n_franjas_par / self.n_franjas_total:.1f} % "
                f"con una línea={PORCENTAJE * self.n_franjas_una / self.n_franjas_total:.1f} % "
                f"cambios de lado del respaldo={self.cambios_lado}")
        self._reiniciar_contadores()


def main():
    """Punto de entrada: crea el nodo, lo ejecuta y sale con código distinto de 0 si falla el arranque."""
    rclpy.init()
    codigo = 0
    nodo = None
    try:
        nodo = NodoPercepcion()
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, ValueError) as exc:
        if nodo is not None:
            nodo.get_logger().fatal(str(exc))
        else:
            rclpy.logging.get_logger("nodo_percepcion").fatal(str(exc))
        codigo = CODIGO_ERROR
    finally:
        if nodo is not None:
            nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(codigo)


if __name__ == "__main__":
    main()
