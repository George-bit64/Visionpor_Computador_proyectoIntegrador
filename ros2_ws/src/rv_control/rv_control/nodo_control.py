"""Nodo ROS 2 de control: ÚNICO publicador de ``/cmd_vel`` y de ``/rv/estado``.

Suscribe ``/rv/error_lateral``, ``/rv/pista_valida`` y ``/rv/obstaculo`` (QoS fiable, depth 10). El ciclo de control se
ejecuta en el callback de ``/rv/pista_valida`` (último tópico que publica la percepción en cada cuadro): arma la
entrada de la FSM (módulo ``fsm_rebase``), calcula ω con el PID (módulo ``controlador``) o con el modo de búsqueda/cero
que pida la FSM y publica un ``Twist`` y un ``String`` con el formato
``ESTADO;e=+0.123;e_obj=-0.570;v=0.150;w=+0.210``.

Un temporizador de vigilancia (RF-11) detiene el vehículo si faltan datos o la pista se pierde; es el ÚNICO
temporizador del paquete y no interviene en ninguna transición del rebase. Los parámetros se declaran SIN valor
por defecto y se cargan de ``config/control.yaml``: si falta alguno el nodo falla al arrancar con un mensaje claro.
El nodo no usa ninguna otra fuente de información que los tres tópicos de percepción.

Uso:  ros2 launch rv_control demo.launch.py [mundo:=pista_ovalada.sdf] [gui:=false]
"""
import statistics
import sys
import time
from typing import Dict, List, Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

from rv_control import controlador as ctl
from rv_control import fsm_rebase as fsm
from rv_control.vigilancia import ArmadoVigilancia

PROFUNDIDAD_QOS = 10             # depth de suscriptores y publicadores fiables
MS_POR_S = 1000.0                # conversión de s a ms
PORCENTAJE = 100.0               # conversión de fracción a %
PERCENTIL_P95 = 0.95             # percentil reportado de t_control
CODIGO_ERROR = 1                 # código de salida si falla el arranque
INDICE_DETECTADO, INDICE_X, INDICE_AREA = 0, 1, 2      # posiciones de /rv/obstaculo = [detectado, x_norm, area_norm]
LONGITUD_OBSTACULO = 3           # elementos esperados de /rv/obstaculo
UMBRAL_DETECTADO = 0.5           # el campo "detectado" llega como 0,0 ó 1,0

# nombre → tipo (el tipo evita el valor por defecto: la declaración queda "sin inicializar")
TIPOS: Dict[str, Parameter.Type] = {
    "topico_error": Parameter.Type.STRING,
    "topico_pista_valida": Parameter.Type.STRING,
    "topico_obstaculo": Parameter.Type.STRING,
    "topico_cmd_vel": Parameter.Type.STRING,
    "topico_estado": Parameter.Type.STRING,
    "kp": Parameter.Type.DOUBLE,
    "ki": Parameter.Type.DOUBLE,
    "kd": Parameter.Type.DOUBLE,
    "alfa_derivada": Parameter.Type.DOUBLE,
    "integral_max": Parameter.Type.DOUBLE,
    "escalar_kp_con_v": Parameter.Type.BOOL,
    "omega_max": Parameter.Type.DOUBLE,
    "dt_min_s": Parameter.Type.DOUBLE,
    "dt_max_s": Parameter.Type.DOUBLE,
    "v_crucero": Parameter.Type.DOUBLE,
    "v_rebase": Parameter.Type.DOUBLE,
    "v_recuperacion": Parameter.Type.DOUBLE,
    "omega_busqueda": Parameter.Type.DOUBLE,
    "t_sin_datos_max_s": Parameter.Type.DOUBLE,
    "t_pista_perdida_max_s": Parameter.Type.DOUBLE,
    "periodo_vigilancia_s": Parameter.Type.DOUBLE,
    "n_datos_armar_vigilancia": Parameter.Type.INTEGER,
    "n_cuadros_confirmar_obstaculo": Parameter.Type.INTEGER,
    "area_inicio_rebase": Parameter.Type.DOUBLE,
    "e_max_inicio_rebase": Parameter.Type.DOUBLE,
    "n_cuadros_recta": Parameter.Type.INTEGER,
    "x_corredor_max": Parameter.Type.DOUBLE,
    "x_lado_umbral": Parameter.Type.DOUBLE,
    "lado_preferido": Parameter.Type.STRING,
    "e_desplazamiento": Parameter.Type.DOUBLE,
    "banda_e_lateral": Parameter.Type.DOUBLE,
    "n_cuadros_lateral": Parameter.Type.INTEGER,
    "area_paso_min": Parameter.Type.DOUBLE,
    "n_cuadros_libre": Parameter.Type.INTEGER,
    "distancia_ciega_m": Parameter.Type.DOUBLE,
    "distancia_rampa_m": Parameter.Type.DOUBLE,
    "banda_e_estable": Parameter.Type.DOUBLE,
    "n_cuadros_estable": Parameter.Type.INTEGER,
    "n_cuadros_pista_recuperada": Parameter.Type.INTEGER,
    "obstaculo_edad_max_s": Parameter.Type.DOUBLE,
    "periodo_log_s": Parameter.Type.DOUBLE,
}
CAMPOS_PID = ("kp", "ki", "kd", "alfa_derivada", "integral_max", "escalar_kp_con_v", "omega_max", "dt_min_s",
              "dt_max_s", "v_crucero")
CAMPOS_FSM = ("v_crucero", "v_rebase", "v_recuperacion", "n_cuadros_confirmar_obstaculo", "area_inicio_rebase",
              "e_max_inicio_rebase", "n_cuadros_recta", "x_corredor_max", "x_lado_umbral", "lado_preferido", "e_desplazamiento", "banda_e_lateral",
              "n_cuadros_lateral", "area_paso_min", "n_cuadros_libre", "distancia_ciega_m", "distancia_rampa_m",
              "banda_e_estable", "n_cuadros_estable", "n_cuadros_pista_recuperada")


def formatear_estado(estado: fsm.Estado, e: float, e_obj: float, v: float, w: float) -> str:
    """Formatea ``/rv/estado``: ``ESTADO;e=+0.123;e_obj=-0.570;v=0.150;w=+0.210``.

    Entradas: estado, e y e_obj (adimensionales), v (m/s) y w (rad/s). Salida: cadena del mensaje.
    """
    return f"{estado.value};e={e:+.3f};e_obj={e_obj:+.3f};v={v:.3f};w={w:+.3f}"


class NodoControl(Node):
    """Nodo ``nodo_control``: percepción → FSM de rebase + PID → ``/cmd_vel`` y ``/rv/estado``."""

    def __init__(self):
        """Declara y lee los parámetros, valida, crea publicadores, suscriptores y el temporizador de vigilancia.

        Lanza RuntimeError si falta algún parámetro y ValueError si alguno es inválido.
        """
        super().__init__("nodo_control")
        v = self._cargar_parametros()
        for nombre, valor in v.items():
            self.get_logger().info(f"parámetro {nombre} = {valor}")
        self.v = v
        self.pid = ctl.ControladorPID(ctl.ParametrosControl(**{k: v[k] for k in CAMPOS_PID}))
        self.fsm = fsm.FSMRebase(fsm.ParametrosFSM(**{k: v[k] for k in CAMPOS_FSM}))
        if v["omega_busqueda"] <= 0.0 or min(v["t_sin_datos_max_s"], v["t_pista_perdida_max_s"],
                                              v["periodo_vigilancia_s"], v["obstaculo_edad_max_s"]) <= 0.0:
            raise ValueError("omega_busqueda, t_sin_datos_max_s, t_pista_perdida_max_s, periodo_vigilancia_s y "
                             "obstaculo_edad_max_s deben ser positivos")

        self.e = 0.0
        self.obst = (False, 0.0, 0.0)                # (detectado, x_norm, area_norm)
        self.t_obst: Optional[float] = None          # tiempo de simulación de la última llegada de /rv/obstaculo (s)
        self.t_primer_dato: Optional[float] = None   # tiempo de la primera /rv/pista_valida (s)
        self.t_ultimo_dato: Optional[float] = None   # tiempo de la última /rv/pista_valida (s)
        self.t_ultima_valida: Optional[float] = None # tiempo de la última /rv/pista_valida = True (s)
        self.t_ciclo_previo: Optional[float] = None
        self.n_datos = 0                             # mensajes de /rv/pista_valida recibidos
        self.armado = ArmadoVigilancia(v["n_datos_armar_vigilancia"])
        self.v_cmd_previa = 0.0                      # velocidad que el propio nodo publicó en el ciclo anterior (m/s)
        self.estado_previo = self.fsm.estado
        self._reiniciar_contadores()

        qos = QoSProfile(depth=PROFUNDIDAD_QOS, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_cmd = self.create_publisher(Twist, v["topico_cmd_vel"], qos)
        self.pub_estado = self.create_publisher(String, v["topico_estado"], qos)
        self.create_subscription(Float32, v["topico_error"], self.al_error, qos)
        self.create_subscription(Float32MultiArray, v["topico_obstaculo"], self.al_obstaculo, qos)
        self.create_subscription(Bool, v["topico_pista_valida"], self.al_pista_valida, qos)
        # RF-11: vigilancia de datos; no interviene en el rebase
        self.create_timer(v["periodo_vigilancia_s"], self.vigilar)
        self.get_logger().info(f"Ciclo de control en {v['topico_pista_valida']}; único publicador de {v['topico_cmd_vel']}")

    def _cargar_parametros(self) -> dict:
        """Declara cada parámetro sin valor por defecto y lo lee.

        Entradas: ninguna. Salida: diccionario nombre → valor. Lanza RuntimeError listando los que faltan o tienen
        tipo erróneo (normalmente porque no se cargó ``config/control.yaml``).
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
                               + ". ¿Se cargó config/control.yaml con --params-file o desde el launch?")
        return valores

    def _reiniciar_contadores(self) -> None:
        """Pone a cero los acumuladores del periodo de log (reloj de pared). Sin entradas ni salidas."""
        self.n_ciclos = 0
        self.n_saturados = 0
        self.t_control_ms: List[float] = []
        self.t_log = time.perf_counter()

    def _ahora_s(self) -> float:
        """Tiempo de simulación actual (con ``use_sim_time``). Salida: s."""
        return self.get_clock().now().nanoseconds / 1e9

    def _comprobar_reloj(self, t: float) -> None:
        """Si el reloj de simulación retrocede, olvida las marcas de tiempo y desarma la vigilancia. Entrada: t (s)."""
        if not self.armado.retrocedio(t):
            return
        self.get_logger().warn(f"RF-11: el reloj retrocedió (ahora={t:.3f} s); vigilancia desarmada")
        self.armado.reiniciar()
        self.t_primer_dato = self.t_ultimo_dato = self.t_ultima_valida = None
        self.t_ciclo_previo = self.t_obst = None

    def al_error(self, msg: Float32) -> None:
        """Guarda el último error lateral. Entrada: Float32 (adimensional)."""
        self.e = float(msg.data)

    def al_obstaculo(self, msg: Float32MultiArray) -> None:
        """Guarda el último ``[detectado, x_norm, area_norm]`` con su tiempo de llegada. Entrada: Float32MultiArray."""
        if len(msg.data) != LONGITUD_OBSTACULO:
            self.get_logger().error(f"/rv/obstaculo con {len(msg.data)} elementos; se esperaban {LONGITUD_OBSTACULO}")
            return
        self.obst = (msg.data[INDICE_DETECTADO] >= UMBRAL_DETECTADO, float(msg.data[INDICE_X]),
                     float(msg.data[INDICE_AREA]))
        self.t_obst = self._ahora_s()

    def al_pista_valida(self, msg: Bool) -> None:
        """Ciclo de control: FSM + PID → publica ``Twist`` y ``String``. Entrada: Bool (pista válida del cuadro).

        Se ejecuta una vez por cuadro de percepción. ``distancia_cmd_m`` = v que este nodo publicó en el ciclo anterior
        × Δt de simulación (acotado a ``dt_max_s``): es lo que el nodo comanda, no un sensor.
        """
        t_ini = time.perf_counter()
        t = self._ahora_s()
        v = self.v
        self.n_datos += 1
        self._comprobar_reloj(t)
        if self.armado.registrar(t):                 # con el reloj en 0 (sin /clock) no se guardan marcas de tiempo
            if self.t_primer_dato is None:
                self.t_primer_dato = t
            self.t_ultimo_dato = t
            if msg.data:
                self.t_ultima_valida = t
        dt = 0.0 if self.t_ciclo_previo is None else min(max(t - self.t_ciclo_previo, 0.0), v["dt_max_s"])
        self.t_ciclo_previo = t
        if self.t_obst is None:
            obst_fresco = False
        else:
            obst_fresco = (t - self.t_obst) <= v["obstaculo_edad_max_s"]
        entrada = fsm.EntradaFSM(e=self.e, pista_valida=bool(msg.data), obst_detectado=self.obst[0],
                                 x_norm=self.obst[1], area_norm=self.obst[2], obst_fresco=obst_fresco,
                                 distancia_cmd_m=self.v_cmd_previa * dt)
        salida = self.fsm.actualizar(entrada)
        if salida.estado is not self.estado_previo:
            self.get_logger().info(f"transición {self.estado_previo.value} → {salida.estado.value} "
                                   f"(e={self.e:+.3f}, e_obj={salida.e_obj:+.3f})")
            self.pid.reiniciar()
            self.estado_previo = salida.estado
        if salida.modo_omega is fsm.ModoOmega.PID:
            omega = self.pid.calcular(self.e, salida.e_obj, salida.v, t)
        elif salida.modo_omega is fsm.ModoOmega.BUSQUEDA:
            omega = v["omega_busqueda"] * salida.signo_busqueda
        else:
            omega = 0.0
        self._publicar(salida, omega)
        self.v_cmd_previa = salida.v
        self.n_ciclos += 1
        self.n_saturados += int(abs(omega) >= v["omega_max"])
        self.t_control_ms.append((time.perf_counter() - t_ini) * MS_POR_S)
        if time.perf_counter() - self.t_log >= v["periodo_log_s"]:
            self.informar()

    def _publicar(self, salida: fsm.SalidaFSM, omega: float) -> None:
        """Publica el ``Twist`` y el estado. Entradas: salida de la FSM y ω (rad/s). Salida: ninguna."""
        cmd = Twist()
        cmd.linear.x = float(salida.v)
        cmd.angular.z = float(omega)
        self.pub_cmd.publish(cmd)
        self.pub_estado.publish(String(data=formatear_estado(salida.estado, self.e, salida.e_obj, salida.v, omega)))

    def vigilar(self) -> None:
        """RF-11: vigilancia de datos; no interviene en el rebase.

        Si no llega ``/rv/pista_valida`` durante ``t_sin_datos_max_s`` o la pista permanece inválida durante
        ``t_pista_perdida_max_s`` (tiempos de simulación), publica un ``Twist`` nulo y fuerza PARADA_SEGURA.
        Sin entradas ni salidas.
        """
        t = self._ahora_s()
        self._comprobar_reloj(t)
        if self.t_ultimo_dato is None:
            return                                  # aún no llegó ningún dato con el reloj de simulación en marcha
        v = self.v
        t_valida = self.t_ultima_valida if self.t_ultima_valida is not None else self.t_primer_dato
        sin_datos = self.armado.armada and (t - self.t_ultimo_dato) > v["t_sin_datos_max_s"]
        sin_pista = (t - t_valida) > v["t_pista_perdida_max_s"]
        if not (sin_datos or sin_pista):
            return
        if self.fsm.estado is not fsm.Estado.PARADA_SEGURA:
            motivo = "sin datos de percepción" if sin_datos else "pista perdida"
            self.get_logger().warn(f"RF-11: {motivo}; PARADA_SEGURA (ahora={t:.3f} s, t_ultimo_dato={self.t_ultimo_dato:.3f} s, "
                                   f"t_primer_dato={self.t_primer_dato:.3f} s, datos={self.n_datos})")
            self.fsm.forzar_parada()
            self.pid.reiniciar()
            self.estado_previo = self.fsm.estado
        self.v_cmd_previa = 0.0
        self.pub_cmd.publish(Twist())
        self.pub_estado.publish(String(data=formatear_estado(fsm.Estado.PARADA_SEGURA, self.e, 0.0, 0.0, 0.0)))

    @staticmethod
    def _p95(valores: List[float]) -> float:
        """Percentil 95 de una lista no vacía. Entrada: valores (cualquier unidad). Salida: valor en la misma unidad."""
        ordenados = sorted(valores)
        return ordenados[min(len(ordenados) - 1, int(PERCENTIL_P95 * len(ordenados)))]

    def informar(self) -> None:
        """Registra Hz del ciclo, t_control media/p95 (ms), estado, rebases completos/abortados y % de ω saturado."""
        dt = time.perf_counter() - self.t_log
        if self.n_ciclos:
            self.get_logger().info(
                f"ciclo={self.n_ciclos / dt:.1f} Hz t_control media={statistics.fmean(self.t_control_ms):.3f} ms "
                f"p95={self._p95(self.t_control_ms):.3f} ms | estado={self.fsm.estado.value} "
                f"rebases completos={self.fsm.rebases_completos} abortados={self.fsm.rebases_abortados} | "
                f"ω saturado={PORCENTAJE * self.n_saturados / self.n_ciclos:.1f} % de los ciclos")
        self._reiniciar_contadores()

    def destroy_node(self):
        """Publica un ``Twist`` nulo antes de destruir el nodo (el vehículo no queda con la última orden)."""
        try:
            self.pub_cmd.publish(Twist())
        except Exception:  # el contexto ya puede estar cerrado al apagar
            pass
        super().destroy_node()


def main():
    """Punto de entrada: crea el nodo, lo ejecuta y sale con código distinto de 0 si falla el arranque."""
    rclpy.init()
    codigo = 0
    nodo = None
    try:
        nodo = NodoControl()
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, ValueError) as exc:
        if nodo is not None:
            nodo.get_logger().fatal(str(exc))
        else:
            rclpy.logging.get_logger("nodo_control").fatal(str(exc))
        codigo = CODIGO_ERROR
    finally:
        if nodo is not None:
            nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(codigo)


if __name__ == "__main__":
    main()
