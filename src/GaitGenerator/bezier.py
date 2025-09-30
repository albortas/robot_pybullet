import numpy as np


class BezierGait:
    def __init__(self, dt, step_length=0.08, step_height=0.04, swing_height_ratio=0.5):
        """
        Generador de trayectorias de Bézier para pies.

        :param dt: Paso de tiempo.
        :param step_length: Longitud total del paso (X).
        :param step_height: Altura máxima del paso (Z).
        :param swing_height_ratio: Controla qué tan alto es el arco (0.0 a 1.0).
        """
        self.dt = dt
        self.step_length = step_length
        self.step_height = step_height
        self.swing_height_ratio = swing_height_ratio

    def calculate_bezier_curve(self, phase, start, end, height):
        """
        Calcula posición en curva de Bézier cúbica.

        :param phase: 0.0 a 1.0 (fase de oscilación).
        :param start: Posición inicial [x, z].
        :param end: Posición final [x, z].
        :param height: Altura máxima deseada.
        :return: [x, z] en la curva.
        """
        t = phase  # 0.0 a 1.0

        # Puntos de control
        P0 = np.array(start)  # Inicio
        P3 = np.array(end)  # Fin

        # Puntos de control intermedios (forman un arco)
        P1 = P0 + np.array([self.step_length * 0.3, height * self.swing_height_ratio])
        P2 = P3 - np.array([self.step_length * 0.3, height * self.swing_height_ratio])

        # Ecuación de Bézier cúbica
        B = (
            (1 - t) ** 3 * P0
            + 3 * (1 - t) ** 2 * t * P1
            + 3 * (1 - t) * t**2 * P2
            + t**3 * P3
        )
        return B

    def get_swing_trajectory(self, phase, step_length, step_height):
        """
        Genera trayectoria de oscilación con Bézier.

        :param phase: 0.0 a 1.0 (solo fase de oscilación).
        :return: [x, z] relativo.
        """
        # Inicio: pie atrás
        start = [-step_length / 2, 0.0]
        # Fin: pie adelante
        end = [step_length / 2, 0.0]
        # Altura máxima
        height = step_height

        xz = self.calculate_bezier_curve(phase, start, end, height)
        return xz[0], -xz[1]  # Z negativo = hacia abajo

    def get_foot_position(self, phase, step_length, step_height):
        """
        Devuelve posición completa del pie según fase.

        :param phase: 0.0 a 1.0 (fase completa del paso).
        :return: [x, y, z] relativo al cuerpo.
        """

        if phase < 0.5:
            # Fase de apoyo: pie en tierra, moviéndose hacia ADELANTE (para empujar el cuerpo hacia ATRÁS)
            # Pero como queremos que el cuerpo avance, ¡invertimos el movimiento del pie!
            x = step_length * (
                phase / 0.5
            )  # De 0 a +step_length → EMPUJA CUERPO HACIA ATRÁS → ¡NO QUEREMOS ESO!
            # ¡INVERTIMOS PARA QUE EMPUJE HACIA ADELANTE!
            x = (
                -x
            )  # Ahora va de 0 a -step_length → pie se mueve hacia atrás → cuerpo avanza
            z = 0.0
        else:
            # Fase de oscilación: usar Bézier
            swing_phase = (phase - 0.5) / 0.5  # 0.0 a 1.0
            x, z = self.get_swing_trajectory(swing_phase, step_length, step_height)
            # En oscilación, el pie debe moverse hacia adelante (positivo) en el aire
            # Pero en nuestra Bézier, start=-L/2, end=+L/2 → ya es correcto
            # No invertimos aquí
        return np.array([x, 0.0, z])
