"""Módulo PURO de la máquina de estados del rebase (sin ROS y SIN reloj interno).

Cada transición la dispara una condición VISUAL (``/rv/obstaculo``, ``/rv/error_lateral``, ``/rv/pista_valida``)
contada en cuadros. La única magnitud geométrica es ``distancia_cmd_m`` (velocidad que el propio nodo comanda × Δt del
ciclo): no es un sensor ni un tiempo fijo, escala con la velocidad. La FSM decide el modo y el objetivo de error
(``e_obj``); el PID del nodo de control calcula ω. Convención: e > 0 ⇔ vehículo a la derecha del centro; pasar por la
izquierda del obstáculo es ``e_obj < 0``.

Tabla de transiciones (idéntica al README de ``rv_control``):

    SEGUIR_PISTA     → EVADIR_OBSTACULO   obstáculo grande en el corredor ``n_cuadros_confirmar_obstaculo`` cuadros
                                          Y |e| ≤ e_max_inicio_rebase ``n_cuadros_recta`` cuadros (solo en recta)
    EVADIR_OBSTACULO → AVANZAR_LATERAL    |e − e_obj| ≤ banda_e_lateral durante ``n_cuadros_lateral`` cuadros
    EVADIR/AVANZAR   → REINCORPORAR       obstáculo sin verse ``n_cuadros_libre`` cuadros (con espera ciega si salió
                                          por el borde inferior; sin ella si se perdió lejos: rebase abortado)
    REINCORPORAR     → SEGUIR_PISTA       e_obj = 0 y |e| ≤ banda_e_estable durante ``n_cuadros_estable`` cuadros
    cualquiera*      → RECUPERAR_PISTA    pista_valida = False
    RECUPERAR_PISTA  → REINCORPORAR/SEGUIR   pista_valida = True durante ``n_cuadros_pista_recuperada`` cuadros
    cualquiera       → PARADA_SEGURA      lo fuerza la vigilancia del nodo (RF-11) con ``forzar_parada()``
    PARADA_SEGURA    → SEGUIR_PISTA       pista_valida = True durante ``n_cuadros_pista_recuperada`` cuadros
    (* salvo PARADA_SEGURA)
"""
from dataclasses import dataclass
from enum import Enum

LADOS = ("izquierda", "derecha")
SIGNO_IZQUIERDA = -1.0           # pasar por la izquierda del obstáculo ⇒ e_obj < 0 (vehículo a la izquierda del eje)
SIGNO_DERECHA = 1.0              # pasar por la derecha ⇒ e_obj > 0
MIN_CUADROS = 1                  # menor número de cuadros admitido en un contador


class Estado(Enum):
    """Estados de la maniobra de rebase."""
    SEGUIR_PISTA = "SEGUIR_PISTA"
    EVADIR_OBSTACULO = "EVADIR_OBSTACULO"
    AVANZAR_LATERAL = "AVANZAR_LATERAL"
    REINCORPORAR = "REINCORPORAR"
    RECUPERAR_PISTA = "RECUPERAR_PISTA"
    PARADA_SEGURA = "PARADA_SEGURA"      # materializa RF-11


class ModoOmega(Enum):
    """Cómo debe calcular ω el nodo de control."""
    PID = "PID"                  # PID sobre e − e_obj
    BUSQUEDA = "BUSQUEDA"        # ω = omega_busqueda · signo_busqueda
    CERO = "CERO"                # ω = 0


ESTADOS_REBASE = (Estado.EVADIR_OBSTACULO, Estado.AVANZAR_LATERAL, Estado.REINCORPORAR)


@dataclass(frozen=True)
class ParametrosFSM:
    """Parámetros de la FSM (todos provienen de ``config/control.yaml``, sin valores por defecto).

    Velocidades en m/s; e y bandas adimensionales; áreas como fracción de la imagen; distancias en m comandados;
    ``n_*`` en cuadros; ``lado_preferido``: "izquierda" | "derecha".
    """
    v_crucero: float
    v_rebase: float
    v_recuperacion: float
    n_cuadros_confirmar_obstaculo: int
    area_inicio_rebase: float
    e_max_inicio_rebase: float
    n_cuadros_recta: int
    x_corredor_max: float
    x_lado_umbral: float
    lado_preferido: str
    e_desplazamiento: float
    banda_e_lateral: float
    n_cuadros_lateral: int
    area_paso_min: float
    n_cuadros_libre: int
    distancia_ciega_m: float
    distancia_rampa_m: float
    banda_e_estable: float
    n_cuadros_estable: int
    n_cuadros_pista_recuperada: int

    def __post_init__(self):
        """Valida los parámetros; lanza ``ValueError`` con un mensaje claro si alguno es inválido."""
        if not 0.0 < self.v_rebase <= self.v_crucero:
            raise ValueError(f"se exige 0 < v_rebase <= v_crucero (recibido {self.v_rebase} y {self.v_crucero})")
        if self.v_recuperacion <= 0.0:
            raise ValueError("v_recuperacion debe ser positiva")
        if not 0.0 < self.e_desplazamiento < 1.0:
            raise ValueError(f"e_desplazamiento={self.e_desplazamiento} debe estar en (0, 1)")
        if self.area_paso_min <= self.area_inicio_rebase:
            raise ValueError("se exige area_paso_min > area_inicio_rebase")
        if self.lado_preferido not in LADOS:
            raise ValueError(f"lado_preferido='{self.lado_preferido}' debe ser uno de {LADOS}")
        enteros = (self.n_cuadros_confirmar_obstaculo, self.n_cuadros_recta, self.n_cuadros_lateral, self.n_cuadros_libre,
                   self.n_cuadros_estable, self.n_cuadros_pista_recuperada)
        if any(int(n) != n or n < MIN_CUADROS for n in enteros):
            raise ValueError(f"todos los n_cuadros_* deben ser enteros >= {MIN_CUADROS}")
        if not 0.0 < self.e_max_inicio_rebase < self.e_desplazamiento:
            raise ValueError("se exige 0 < e_max_inicio_rebase < e_desplazamiento")
        if self.distancia_ciega_m < 0.0 or self.distancia_rampa_m <= 0.0:
            raise ValueError("distancia_ciega_m debe ser >= 0 y distancia_rampa_m > 0")
        if min(self.x_corredor_max, self.x_lado_umbral, self.banda_e_lateral, self.banda_e_estable) < 0.0:
            raise ValueError("x_corredor_max, x_lado_umbral y las bandas de e deben ser >= 0")


@dataclass(frozen=True)
class EntradaFSM:
    """Entrada de un ciclo (un cuadro).

    e: error lateral (adimensional). pista_valida: validez de la pista. obst_detectado, x_norm, area_norm: del detector
    (x_norm adimensional en [-1, 1], + = derecha; area_norm fracción de la imagen). obst_fresco: el último
    ``/rv/obstaculo`` es reciente. distancia_cmd_m: velocidad comandada × Δt del ciclo (m; no es un sensor).
    """
    e: float
    pista_valida: bool
    obst_detectado: bool
    x_norm: float
    area_norm: float
    obst_fresco: bool
    distancia_cmd_m: float


@dataclass(frozen=True)
class SalidaFSM:
    """Salida de un ciclo: estado, velocidad lineal (m/s), objetivo de error, modo de ω y signo de la búsqueda.

    signo_busqueda (±1) es el signo del último e válido; solo lo usa el modo BUSQUEDA (ω > 0 gira a la izquierda).
    """
    estado: Estado
    v: float
    e_obj: float
    modo_omega: ModoOmega
    signo_busqueda: float = SIGNO_DERECHA


class FSMRebase:
    """Máquina de estados del rebase. No conoce el tiempo: solo cuadros y la distancia que el nodo comanda."""

    def __init__(self, p: ParametrosFSM):
        """Crea la FSM en SEGUIR_PISTA con los contadores en cero. Entrada: parámetros validados."""
        self.p = p
        self.rebases_completos = 0
        self.rebases_abortados = 0
        self.estado = Estado.SEGUIR_PISTA
        self._signo_busqueda = SIGNO_DERECHA
        self._reiniciar_episodio()

    def _reiniciar_episodio(self) -> None:
        """Pone a cero los contadores y la memoria del rebase en curso. Sin entradas ni salidas."""
        self._c_confirmar = 0
        self._c_recta = 0
        self._c_lateral = 0
        self._c_libre = 0
        self._c_estable = 0
        self._c_recuperada = 0
        self._area_max = 0.0             # mayor area_norm visto en el episodio (ver nota en ``_libre_detectado``)
        self._e_obj_rebase = 0.0         # objetivo lateral del rebase en curso (con signo)
        self._distancia = 0.0            # m comandados desde que se entró en REINCORPORAR
        self._abortado = False
        self._viene_de_rebase = False

    def forzar_parada(self) -> None:
        """Fuerza PARADA_SEGURA (vigilancia RF-11 del nodo). Sin entradas ni salidas."""
        self._reiniciar_episodio()
        self.estado = Estado.PARADA_SEGURA

    def _salida(self) -> SalidaFSM:
        """Construye la salida del estado actual. Salida: SalidaFSM."""
        p, s = self.p, self.estado
        if s is Estado.SEGUIR_PISTA:
            return SalidaFSM(s, p.v_crucero, 0.0, ModoOmega.PID)
        if s in (Estado.EVADIR_OBSTACULO, Estado.AVANZAR_LATERAL):
            return SalidaFSM(s, p.v_rebase, self._e_obj_rebase, ModoOmega.PID)
        if s is Estado.REINCORPORAR:
            if self._distancia <= p.distancia_ciega_m:
                e_obj = self._e_obj_rebase
            else:
                restante = 1.0 - (self._distancia - p.distancia_ciega_m) / p.distancia_rampa_m
                e_obj = self._e_obj_rebase * max(0.0, restante)
            return SalidaFSM(s, p.v_rebase, e_obj, ModoOmega.PID)
        if s is Estado.RECUPERAR_PISTA:
            return SalidaFSM(s, p.v_recuperacion, 0.0, ModoOmega.BUSQUEDA, self._signo_busqueda)
        return SalidaFSM(s, 0.0, 0.0, ModoOmega.CERO)

    def _elegir_lado(self, x_norm: float) -> float:
        """Elige el lado de paso una sola vez. Entrada: x_norm (+ = obstáculo a la derecha de la imagen).
        Salida: e_obj del rebase (adimensional, con signo): obstáculo a la derecha ⇒ se pasa por la izquierda."""
        if x_norm >= self.p.x_lado_umbral:
            signo = SIGNO_IZQUIERDA
        elif x_norm <= -self.p.x_lado_umbral:
            signo = SIGNO_DERECHA
        else:
            signo = SIGNO_IZQUIERDA if self.p.lado_preferido == "izquierda" else SIGNO_DERECHA
        return signo * self.p.e_desplazamiento

    def actualizar(self, ent: EntradaFSM) -> SalidaFSM:
        """Avanza un ciclo: evalúa las transiciones del estado actual y devuelve la salida del estado resultante.

        Entrada: EntradaFSM. Salida: SalidaFSM. Una sola transición por ciclo.
        """
        p = self.p
        if ent.pista_valida:
            self._signo_busqueda = SIGNO_DERECHA if ent.e >= 0.0 else SIGNO_IZQUIERDA
        if self.estado is Estado.PARADA_SEGURA:
            self._c_recuperada = self._c_recuperada + 1 if ent.pista_valida else 0
            if self._c_recuperada >= p.n_cuadros_pista_recuperada:
                self._reiniciar_episodio()
                self.estado = Estado.SEGUIR_PISTA
            return self._salida()
        if self.estado is Estado.RECUPERAR_PISTA:
            self._c_recuperada = self._c_recuperada + 1 if ent.pista_valida else 0
            if self._c_recuperada >= p.n_cuadros_pista_recuperada:
                self._c_recuperada = 0
                self._c_estable = 0
                if self._viene_de_rebase:        # la espera ciega se conserva entera: la posición del obstáculo se ignora
                    self._distancia = 0.0
                    self.estado = Estado.REINCORPORAR
                else:
                    self._reiniciar_episodio()
                    self.estado = Estado.SEGUIR_PISTA
            return self._salida()
        if not ent.pista_valida:
            self._viene_de_rebase = self.estado in ESTADOS_REBASE
            self._c_recuperada = 0
            self.estado = Estado.RECUPERAR_PISTA
            return self._salida()
        if self.estado is Estado.SEGUIR_PISTA:
            self._ciclo_seguir(ent)
        elif self.estado in (Estado.EVADIR_OBSTACULO, Estado.AVANZAR_LATERAL):
            self._ciclo_evadir(ent)
        elif self.estado is Estado.REINCORPORAR:
            self._ciclo_reincorporar(ent)
        return self._salida()

    def _ciclo_seguir(self, ent: EntradaFSM) -> None:
        """SEGUIR_PISTA: confirma un obstáculo grande en el corredor y que el vehículo está en recta.

        El rebase solo arranca con |e| ≤ e_max_inicio_rebase durante ``n_cuadros_recta`` cuadros seguidos: en curva |e|
        es grande, el cubo se ve corrido y el lado de paso se elegiría mal (D-09). Entrada: EntradaFSM.
        """
        p = self.p
        visible = ent.obst_fresco and ent.obst_detectado
        en_corredor = visible and ent.area_norm >= p.area_inicio_rebase and abs(ent.x_norm) <= p.x_corredor_max
        self._c_confirmar = self._c_confirmar + 1 if en_corredor else 0
        self._c_recta = self._c_recta + 1 if abs(ent.e) <= p.e_max_inicio_rebase else 0
        if self._c_confirmar >= p.n_cuadros_confirmar_obstaculo and self._c_recta >= p.n_cuadros_recta:
            self._reiniciar_episodio()
            self._e_obj_rebase = self._elegir_lado(ent.x_norm)
            self._area_max = ent.area_norm
            self.estado = Estado.EVADIR_OBSTACULO

    def _ciclo_evadir(self, ent: EntradaFSM) -> None:
        """EVADIR_OBSTACULO / AVANZAR_LATERAL: vigila que el obstáculo siga visible y que se logre el desplazamiento.

        Nota (desviación de la OT-04, ver informe): se usa el MAYOR area_norm visto en el episodio y no el último, porque
        al salir por el borde inferior la caja queda recortada y su área cae antes de desaparecer; el último valor
        confundiría una salida real con una pérdida lejana.
        """
        p = self.p
        if ent.obst_fresco:
            if ent.obst_detectado:
                self._c_libre = 0
                self._area_max = max(self._area_max, ent.area_norm)
            else:
                self._c_libre += 1
        if self._c_libre >= p.n_cuadros_libre:
            self._c_estable = 0
            if self._area_max >= p.area_paso_min:
                self._distancia = 0.0                       # salió por el borde inferior: espera ciega completa
            else:
                self._distancia = p.distancia_ciega_m       # se perdió lejos: rampa sin espera
                self._abortado = True
                self.rebases_abortados += 1
            self.estado = Estado.REINCORPORAR
            return
        if self.estado is Estado.EVADIR_OBSTACULO:
            en_banda = abs(ent.e - self._e_obj_rebase) <= p.banda_e_lateral
            self._c_lateral = self._c_lateral + 1 if en_banda else 0
            if self._c_lateral >= p.n_cuadros_lateral:
                self.estado = Estado.AVANZAR_LATERAL

    def _ciclo_reincorporar(self, ent: EntradaFSM) -> None:
        """REINCORPORAR: acumula la distancia comandada y espera que e se estabilice con e_obj = 0."""
        p = self.p
        self._distancia += max(0.0, ent.distancia_cmd_m)
        e_obj_en_cero = self._distancia >= p.distancia_ciega_m + p.distancia_rampa_m
        estable = e_obj_en_cero and abs(ent.e) <= p.banda_e_estable
        self._c_estable = self._c_estable + 1 if estable else 0
        if self._c_estable >= p.n_cuadros_estable:
            if not self._abortado:
                self.rebases_completos += 1
            self._reiniciar_episodio()
            self.estado = Estado.SEGUIR_PISTA
