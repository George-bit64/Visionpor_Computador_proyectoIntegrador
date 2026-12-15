"""Módulo PURO del controlador de giro (PID sobre el error lateral), sin dependencias de ROS.

Ley de control (la misma de la Sec. IX del informe y del README):

    e_c(k) = e(k) − e_obj(k)
    ω(k)   = sat_{±ω_max}[ k_p,ef·e_c(k) + k_i·I(k) + k_d·D(k) ]       con  ω > 0 ⇔ e_c > 0
    k_p,ef = k_p·v/v_crucero            si ``escalar_kp_con_v`` (misma curvatura por unidad de e a cualquier velocidad)
    I(k)   = sat_{±integral_max}[ I(k−1) + e_c(k)·Δt ]                  (no integra mientras ω está saturado)
    D(k)   = α·(e_c(k) − e_c(k−1))/Δt + (1 − α)·D(k−1)                  (filtro exponencial de la derivada)

Convención (contrato técnico §6, riesgo #1): e > 0 ⇔ el vehículo está a la DERECHA del centro del carril; entonces
ω > 0 (giro a la izquierda, ``angular.z`` positivo). Si Δt ∉ [``dt_min_s``, ``dt_max_s``] se congela D y no se integra
(protege contra saltos del reloj de simulación). Δt es la diferencia de tiempo de SIMULACIÓN entre ciclos.
Unidades: e y e_obj adimensionales en [-1, 1]; v en m/s; t en s; ω en rad/s.
"""
from dataclasses import dataclass
from typing import Optional

SIGNO_POSITIVO = 1.0             # saturación simétrica: límite superior = +límite, inferior = −límite


@dataclass(frozen=True)
class ParametrosControl:
    """Parámetros del PID (todos provienen de ``config/control.yaml``, sin valores por defecto).

    kp: rad/s por unidad de e a ``v_crucero``. ki: rad/s² por unidad de e·s. kd: rad por unidad de e/s.
    alfa_derivada: factor del filtro exponencial en [0, 1] (0 = derivada congelada, 1 = sin filtro).
    integral_max: |I| máximo (unidad de e·s). escalar_kp_con_v: usa kp·v/v_crucero. omega_max: saturación (rad/s).
    dt_min_s, dt_max_s: Δt válido de simulación (s). v_crucero: velocidad de referencia de kp (m/s).
    """
    kp: float
    ki: float
    kd: float
    alfa_derivada: float
    integral_max: float
    escalar_kp_con_v: bool
    omega_max: float
    dt_min_s: float
    dt_max_s: float
    v_crucero: float

    def __post_init__(self):
        """Valida los parámetros; lanza ``ValueError`` con un mensaje claro si alguno es inválido."""
        if min(self.kp, self.ki, self.kd) < 0.0:
            raise ValueError("kp, ki y kd deben ser >= 0")
        if not 0.0 <= self.alfa_derivada <= 1.0:
            raise ValueError(f"alfa_derivada={self.alfa_derivada} debe estar en [0, 1]")
        if self.integral_max <= 0.0 or self.omega_max <= 0.0 or self.v_crucero <= 0.0:
            raise ValueError("integral_max, omega_max y v_crucero deben ser positivos")
        if not 0.0 < self.dt_min_s < self.dt_max_s:
            raise ValueError(f"se exige 0 < dt_min_s < dt_max_s (recibido {self.dt_min_s} y {self.dt_max_s})")


def _saturar(valor: float, limite: float) -> float:
    """Satura ``valor`` a [−limite, +limite]. Entradas: valor y límite (misma unidad). Salida: valor saturado."""
    return max(-limite, min(limite, valor))


class ControladorPID:
    """PID con anti-windup por saturación, filtro de la derivada y protección contra saltos del reloj."""

    def __init__(self, p: ParametrosControl):
        """Crea el controlador con el estado en cero. Entrada: parámetros validados. Salida: ninguna."""
        self.p = p
        self.reiniciar()

    def reiniciar(self) -> None:
        """Borra I, D y la memoria del ciclo anterior (se llama en cada cambio de estado de la FSM).

        Al borrar también e_c(k−1) y t(k−1), el primer ciclo posterior no deriva ni integra: así un salto de e_obj
        no produce un pico de derivada. Sin entradas ni salidas.
        """
        self.integral = 0.0
        self.derivada = 0.0
        self._e_c_previo: Optional[float] = None
        self._t_previo: Optional[float] = None

    def calcular(self, e: float, e_obj: float, v: float, t: float) -> float:
        """Calcula la velocidad angular de un ciclo.

        Entradas: e (error lateral medido, adimensional), e_obj (objetivo, adimensional), v (velocidad lineal
        comandada, m/s) y t (tiempo de simulación del ciclo, s). Salida: ω en rad/s, saturada a ±``omega_max``,
        con ω > 0 ⇔ e − e_obj > 0. No lanza excepciones por Δt inválido: congela D e I.
        """
        p = self.p
        e_c = e - e_obj
        dt = None if self._t_previo is None else t - self._t_previo
        dt_valido = dt is not None and p.dt_min_s <= dt <= p.dt_max_s
        if dt_valido:
            self.derivada = p.alfa_derivada * (e_c - self._e_c_previo) / dt + (1.0 - p.alfa_derivada) * self.derivada
        self._e_c_previo, self._t_previo = e_c, t
        kp_ef = p.kp * v / p.v_crucero if p.escalar_kp_con_v else p.kp
        if dt_valido:
            integral_candidata = _saturar(self.integral + e_c * dt, p.integral_max)
            sin_saturar = kp_ef * e_c + p.ki * integral_candidata + p.kd * self.derivada
            if abs(sin_saturar) <= p.omega_max:         # anti-windup: no integra mientras ω está saturado
                self.integral = integral_candidata
        return _saturar(kp_ef * e_c + p.ki * self.integral + p.kd * self.derivada, p.omega_max)
