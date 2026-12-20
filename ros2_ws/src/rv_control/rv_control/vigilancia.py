"""Módulo PURO (sin ROS) que decide cuándo se arma la vigilancia de «sin datos» de RF-11.

Con ``use_sim_time`` el reloj del nodo vale 0 hasta que llega ``/clock``; los cuadros recibidos en ese intervalo quedarían
marcados con t = 0 y el primer salto del reloj parecería un hueco de datos. La vigilancia solo se arma tras recibir
``n_datos_armar`` cuadros con el reloj ya en marcha, y se desarma si el reloj retrocede.
"""


class ArmadoVigilancia:
    """Cuenta los cuadros recibidos con reloj válido y detecta retrocesos del reloj."""

    def __init__(self, n_datos_armar: int):
        """Entrada: cuadros con reloj > 0 necesarios para armar (entero >= 1). Lanza ``ValueError`` si es inválido."""
        if n_datos_armar < 1:
            raise ValueError("n_datos_armar_vigilancia debe ser un entero >= 1")
        self.n_datos_armar = n_datos_armar
        self.reiniciar()

    def reiniciar(self) -> None:
        """Desarma y olvida los cuadros contados. Sin entradas ni salidas."""
        self._cuadros = 0
        self._t_ultimo = None

    def retrocedio(self, t: float) -> bool:
        """¿El reloj retrocedió respecto del último cuadro contado? Entrada: t (s de simulación). Salida: bool."""
        return self._t_ultimo is not None and t < self._t_ultimo

    def registrar(self, t: float) -> bool:
        """Cuenta un cuadro. Entrada: t (s de simulación). Salida: True si el reloj es válido (> 0) y el cuadro cuenta."""
        if t <= 0.0:
            return False
        self._cuadros += 1
        self._t_ultimo = t
        return True

    @property
    def armada(self) -> bool:
        """True cuando ya llegaron ``n_datos_armar`` cuadros con el reloj en marcha."""
        return self._cuadros >= self.n_datos_armar
