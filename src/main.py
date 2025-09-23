import argparse
import os
import time

import pybullet as p
import pybullet_data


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
        flags=p.URDF_USE_SELF_COLLISION,
    )

    if robot_id < 0:
        print(f"❌ Error al cargar el robot.")
        p.disconnect()
        return

    print("✅ Robot cargado correctamente.")

    # 7 Recopilar articulaciones controlables
    joint_names = []
    joint_ids = []
    sliders = []  # Para guardar los IDs de los sliders

    num_joints = p.getNumJoints(robot_id)
    print(f"🦾 Detectadas {num_joints} articulaciones: ")

    for i in range(num_joints):
        joint_info = p.getJointInfo(robot_id, i)
        joint_name = joint_info[1].decode("utf-8")
        joint_type = joint_info[2]

        # Solo consideramos articulaciones móviles: revolute o prismatic
        if joint_type == p.JOINT_REVOLUTE or joint_type == p.JOINT_PRISMATIC:
            joint_names.append(joint_name)
            joint_ids.append(i)

            # Obtener limites (si estan definidos)
            lower_limit = joint_info[8]
            upper_limit = joint_info[9]

            # Si no hay limites definidos, usar -pi a pi
            if lower_limit == 0 and upper_limit == 0:
                lower_limit = -3.14
                upper_limit = 3.14

            # Crear sliders
            sliders_id = p.addUserDebugParameter(
                joint_name, lower_limit, upper_limit, 0.0  # valor inicial
            )
            sliders.append(sliders_id)

            print(
                f"   Slider {len(sliders)}: {joint_name} ({lower_limit:.2f} a {upper_limit:.2f})"
            )

    print(f"🎛️  {len(sliders)} sliders creados para control manual.")

    # 8. Bucle de simulación
    mode = "rack" if args.rack else "suelo"
    print("\n▶️  Usa los sliders en la GUI para mover las articulaciones.")
    print("   Presiona Ctrl+C para salir.")
    try:
        while True:
            # Leer cada slider y aplicar la posicion a la articulación
            for i, joint_id in enumerate(joint_ids):
                target_pos = p.readUserDebugParameter(sliders[i])
                p.setJointMotorControl2(
                    bodyUniqueId=robot_id,
                    jointIndex=joint_id,
                    controlMode=p.POSITION_CONTROL,
                    targetPosition=target_pos,
                    force=50.0,  # Fuerza maxima(ajustar si es necesario)
                    positionGain=0.5,
                    velocityGain=1.0,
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
