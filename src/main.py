import argparse
import os
import time

import numpy as np
import pybullet as p
import pybullet_data

# Importamos la clase LegIK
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

    # Creamos sliders para posición y orientación del cuerpo
    body_sliders = {
        "x": p.addUserDebugParameter("Body_X", -0.3, 0.3, 0.0),
        "y": p.addUserDebugParameter("Body_Y", -0.3, 0.3, 0.0),
        "z": p.addUserDebugParameter("Body_Z", -0.2, 0.2, 0.0),
        "roll": p.addUserDebugParameter("Roll", -0.8, 0.8, 0.0),
        "pitch": p.addUserDebugParameter("Pitch", -0.8, 0.8, 0.0),
        "yaw": p.addUserDebugParameter("Yaw", -1.5, 1.5, 0.0),
    }

    # Creamos sliders para posición de pies RELATIVA al cuerpo
    foot_sliders = {}
    for leg_name in ["FL", "FR", "BL", "BR"]:
        foot_sliders[leg_name] = {
            "x": p.addUserDebugParameter(f"{leg_name}_X", -0.2, 0.2, 0.0),
            "y": p.addUserDebugParameter(f"{leg_name}_Y", -0.2, 0.2, 0.0),
            "z": p.addUserDebugParameter(f"{leg_name}_Z", -0.3, 0.0, -0.2),
        }

    # Definir las 4 patas con su tipo (LEFT/RIGHT) y offset desde base_link
    # Estos offset son estimados - ajustados según tu URDF si es necesario

    legs = {
        "FL": {"type": "LEFT", "offset": [0.0915, 0.0394, 0.022]},  # Front Left
        "FR": {"type": "RIGHT", "offset": [0.0915, -0.0394, 0.022]},  # Front Right
        "BL": {"type": "LEFT", "offset": [-0.1365, 0.0394, 0.022]},  # Back Left
        "BR": {"type": "RIGHT", "offset": [-0.1365, -0.0394, 0.022]},  # Back Right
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

    # 8. Bucle de simulación
    # mode = "rack" if args.rack else "suelo"
    print("\n▶️  Usa los sliders en la GUI para mover las articulaciones.")
    print("   Presiona Ctrl+C para salir.")
    try:
        while True:
            # Leer posición y orientación del cuerpo
            pos = np.array(
                [
                    p.readUserDebugParameter(body_sliders["x"]),
                    p.readUserDebugParameter(body_sliders["y"]),
                    p.readUserDebugParameter(body_sliders["z"]),
                ]
            )
            orn = np.array(
                [
                    p.readUserDebugParameter(body_sliders["roll"]),
                    p.readUserDebugParameter(body_sliders["pitch"]),
                    p.readUserDebugParameter(body_sliders["yaw"]),
                ]
            )

            # Construir T_bf: transformaciones de cuerpo al pie
            T_bf = {}
            Rb = np.eye(3)  # Por simplicidad, no rotamos los pies localmente

            for leg_name in leg_names_ordered:
                # Leer posicion deseada del pie desde foot_sliders
                x = p.readUserDebugParameter(foot_sliders[leg_name]["x"])
                y = p.readUserDebugParameter(foot_sliders[leg_name]["y"])
                z = p.readUserDebugParameter(foot_sliders[leg_name]["z"])
                p_bf = np.array([x, y, z])
                T_bf[leg_name] = spot.WorldToFoot[
                    leg_name
                ].copy()  # Copiamos la original
                # Reemplazamos solo la parte de traslación
                T_bf[leg_name][0:3, 3] = (
                    p_bf
                    + spot.WorldToFoot[leg_name][0:3, 3]
                    - np.array([0, 0, -spot.height])
                )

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
            time.sleep(1.0 / 240.0)  # Simular a 240 Hz
    except KeyboardInterrupt:
        print("\n🛑 Simulación detenida por el usuario.")
    finally:
        p.disconnect()
        print("👋 PyBullet desconectado.")


if __name__ == "__main__":
    main()
