import numpy as np


class GaitGenerator:
    def __init__(
        self,
        dt=0.01,
        step_length=0.08,
        step_height=0.04,
        phase_offsets=[0.0, 0.5, 0.5, 0.0],
    ):
        """
        Generador de paso cíclico para SpotMini.

        :param dt: Paso de tiempo de simulación (segundos).
        :param step_length: Longitud de paso (metros).
        :param step_height: Altura máxima del paso (metros).
        :param phase_offsets: Offset de fase para [FL, FR, BL, BR].
        """
        self.dt = dt
        self.step_length = step_length
        self.step_height = step_height
        self.phase_offsets = np.array(phase_offsets)  # [FL, FR, BL, BR]
        self.phases = np.zeros(4)  # Fase actual de cada pata
        self.leg_names = ["FL", "FR", "BL", "BR"]

    def update(self):
        """
        Actualiza la fase de cada pata.
        """
        self.phases = (self.phases + self.dt) % 1.0

    def get_foot_positions(self):
        """
        Calcula la posición deseada de cada pie relativa al cuerpo.

        :return: Diccionario con posiciones [x, y, z] para cada pata.
        """
        foot_positions = {}
        for i, leg_name in enumerate(self.leg_names):
            phase = (self.phases[i] + self.phase_offsets[i]) % 1.0

            if phase < 0.5:
                # Fase de apoyo: pie en tierra, moviéndose hacia atrás
                x = -self.step_length * (phase / 0.5)  # De 0 a -step_length
                z = 0.0
            else:
                # Fase de oscilación: pie en aire, moviéndose hacia adelante
                t = (phase - 0.5) / 0.5  # De 0.0 a 1.0
                x = -self.step_length + self.step_length * (
                    2 * t
                )  # De -step_length a +step_length
                # Trayectoria semicircular para z
                z = self.step_height * np.sin(np.pi * t)  # Sube y baja

            # INVERTIR DIRECCIONES PARA QUE EL ROBOT AVANCE
            x = -x  # <- ¡Esta es la clave!

            # Coordenadas relativas al cuerpo
            # Asumimos que y=0 (no hay movimiento lateral por ahora)
            foot_positions[leg_name] = np.array(
                [x, 0.0, -z]
            )  # Z negativo = hacia abajo

        return foot_positions
