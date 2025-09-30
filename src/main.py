import argparse
import copy
import os
import time

import numpy as np
import pybullet as p
import pybullet_data

# Importamos la clase LegIK
from src.GaitGenerator import bezier_gait
from src.GaitGenerator.bezier_gait import BezierGait  # ¡Ahora usamos el original!
from src.kinematics.SpotKinematics import SpotModel


def main():
    # Argumentos de linea de comandos
    parser = argparse.ArgumentParser(description="Simulador Spot con sliders")
    parser.add_argument(
        "-r",
        "--rack",
        action="store_true",
        help="Fijar el robot en un rack (no se cae)",
    )
    args = parser.parse_args()

    # 1. Conectar con el simulador (modo GUI)
    physics_client = p.connect(p.GUI)

    # 2. Añadir la ruta de assets de PyBullet (para el plano)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())

    # 3. Establecer gravedad
    p.setGravity(0, 0, -9.81)

    # 4. Cargar el plano
    plane_id = p.loadURDF("plane.urdf")

    # 5. Obtener la ruta del archivo URDF
    current_dir = os.path.dirname(os.path.abspath(__file__))
    urdf_path = os.path.join(current_dir, "urdf", "spot.urdf")

    if not os.path.exists(urdf_path):
        print(f"❌ Error: No se encuentra el archivo URDF en {urdf_path}")
        p.disconnect()
        return

    print(f"✅ Cargando URDF desde: {urdf_path}")

    # 6. Cargar el robot
    base_position = [0, 0, 0.8] if args.rack else [0, 0, 0.5]
    use_fixed_base = args.rack  # ¡Aquí esta la magia!

    robot_id = p.loadURDF(
        urdf_path,
        basePosition=base_position,
        useFixedBase=use_fixed_base,
        # flags=p.URDF_USE_SELF_COLLISION,
    )

    if robot_id < 0:
        print(f"❌ Error al cargar el robot.")
        p.disconnect()
        return

    print("✅ Robot cargado correctamente.")

    # Mapeo de nombres de articulaciones a indices
    joint_name_to_id = {}
    num_joints = p.getNumJoints(robot_id)
    for i in range(num_joints):
        joint_info = p.getJointInfo(robot_id, i)
        name = joint_info[1].decode("utf-8")
        joint_name_to_id[name] = i

    # Crear el modelo cinematico de Spot
    spot = SpotModel()

    # Genedor de paso
    dt = 1.0 / 240.0  # Igual que la simulación
    bezier_gait = BezierGait(dt=dt, Tswing=0.15)  # Swing time = 0.15s

    # Creamos sliders para posición y orientación del cuerpo
    control_sliders = {
        "step_length": p.addUserDebugParameter("Step Length", -0.1, 0.1, 0.06),
        "lateral_fraction": p.addUserDebugParameter("Lateral Fraction", -1.0, 1.0, 0.0),
        "yaw_rate": p.addUserDebugParameter("Yaw Rate", -1.0, 1.0, 0.0),
        "step_velocity": p.addUserDebugParameter("Step Velocity", 0.1, 1.0, 0.5),
        "body_z": p.addUserDebugParameter("Body Height", -0.15, 0.1, 0.0),
        "body_pitch": p.addUserDebugParameter("Body Pitch", -0.3, 0.3, 0.0),
    }

    # Mapeo: nombre de pata -> [hip, upper_leg, lower_leg]
    joint_map = {
        "FL": [
            "motor_front_left_hip",
            "motor_front_left_upper_leg",
            "motor_front_left_lower_leg",
        ],
        "FR": [
            "motor_front_right_hip",
            "motor_front_right_upper_leg",
            "motor_front_right_lower_leg",
        ],
        "BL": [
            "motor_back_left_hip",
            "motor_back_left_upper_leg",
            "motor_back_left_lower_leg",
        ],
        "BR": [
            "motor_back_right_hip",
            "motor_back_right_upper_leg",
            "motor_back_right_lower_leg",
        ],
    }

    # Nombres de patas en el orden para SpotModel.IK()
    leg_names_ordered = ["FL", "FR", "BL", "BR"]

    # Copiar profunda de WorldToFoot para no modificar el original
    T_bf0 = spot.WorldToFoot
    T_bf_curr = copy.deepcopy(T_bf0)

    # 8. Bucle de simulación
    # mode = "rack" if args.rack else "suelo"
    print("\n▶️  Usa los sliders en la GUI para mover las articulaciones.")
    print("   Presiona Ctrl+C para salir.")
    try:
        t = 0
        while True:
            # Leer parametros desde sliders
            step_length = p.readUserDebugParameter(control_sliders["step_length"])
            lateral_fraction = p.readUserDebugParameter(
                control_sliders["lateral_fraction"]
            )
            yaw_rate = p.readUserDebugParameter(control_sliders["yaw_rate"])
            step_velocity = p.readUserDebugParameter(control_sliders["step_velocity"])
            body_z = p.readUserDebugParameter(control_sliders["body_z"])
            body_pitch = p.readUserDebugParameter(control_sliders["body_pitch"])

            # Posicion y orientación del cuerpo
            pos = np.array([0.0, 0.0, body_z])
            orn = np.array([0.0, body_pitch, 0.0])

            # Simular contactos (1 = en tierra, 0 = en aire)
            # En mode rack no hay contacto real, así que lo simulamos
            contacts = [1, 1, 1, 1]  # Todos en tierra (ajustable)

            # Generar trayectorias con BezierGait
            T_bf = bezier_gait.GenerateTrajectory(
                L=step_length,
                LateralFraction=lateral_fraction,
                YawRate=yaw_rate,
                vel=step_velocity,
                T_bf_=T_bf0,
                T_bf_curr=T_bf_curr,
                clearance_height=0.04,
                penetration_depth=0.005,
                contacts=contacts,
                dt=dt,
            )

            # Acualizar T_bf_curr para la proxima iteración
            T_bf_curr = copy.deepcopy(T_bf)

            # Calcular cinemática inversa completa
            joint_angles = spot.IK(orn, pos, T_bf)  # ¡4 x 3!

            # Aplicar ángulos a PyBullet
            for i, leg_name in enumerate(leg_names_ordered):
                for j, joint_name in enumerate(joint_map[leg_name]):
                    if joint_name in joint_name_to_id:
                        joint_id = joint_name_to_id[joint_name]
                        p.setJointMotorControl2(
                            robot_id,
                            joint_id,
                            p.POSITION_CONTROL,
                            targetPosition=joint_angles[i][j],
                            force=50.0,
                        )

            p.stepSimulation()
            time.sleep(dt)
            t += dt
    except KeyboardInterrupt:
        print("\n🛑 Simulación detenida por el usuario.")
    finally:
        p.disconnect()
        print("👋 PyBullet desconectado.")


if __name__ == "__main__":
    main()
