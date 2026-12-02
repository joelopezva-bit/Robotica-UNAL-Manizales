import math
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def crear_pose_mapa(navigator: BasicNavigator, x: float, y: float, yaw_deg: float) -> PoseStamped:
    """Construye un PoseStamped en el marco 'map' a partir de (x, y) en metros y yaw en grados."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0

    yaw_rad = math.radians(yaw_deg)
    pose.pose.orientation.x = 0.0
    pose.pose.orientation.y = 0.0
    pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
    pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
    return pose


def main():
    rclpy.init()
    navigator = BasicNavigator()

    # 1. Pose inicial del TurtleBot3 Waffle en turtlebot3_world (marco 'map')
    pose_inicial = crear_pose_mapa(navigator, x=-2.0, y=-0.5, yaw_deg=0.0)
    navigator.setInitialPose(pose_inicial)

    print("[INFO] Esperando a que Nav2 y AMCL estén completamente activos...")
    navigator.waitUntilNav2Active()
    print("[INFO] Nav2 activo. Iniciando ruta de inspección por 3 estaciones.")

    # 2. Definición de las 3 estaciones de inspección (x [m], y [m], yaw [°])
    estaciones = [
        {"id": "P1_ESTACION_NORTE", "x": 0.5,  "y": -1.5, "yaw": 90.0},
        {"id": "P2_ESTACION_ESTE",  "x": 1.8,  "y": 0.5,  "yaw": 180.0},
        {"id": "P3_ESTACION_OESTE", "x": -0.5, "y": 1.5,  "yaw": -90.0},
    ]

    # 3. Patrullaje secuencial con parada y estabilización en cada estación
    for est in estaciones:
        print(f"\n[NAV] Enviando meta hacia {est['id']} -> (x={est['x']}, y={est['y']}, yaw={est['yaw']}°)")
        meta = crear_pose_mapa(navigator, est["x"], est["y"], est["yaw"])
        navigator.goToPose(meta)

        while not navigator.isTaskComplete():
            feedback = navigator.getFeedback()
            if feedback:
                dist = feedback.distance_remaining
                print(f"      Distancia restante a {est['id']}: {dist:.2f} m", end="\r")
            time.sleep(0.2)

        resultado = navigator.getResult()
        if resultado == TaskResult.SUCCEEDED:
            print(f"\n[OK] {est['id']} alcanzada. Estabilizando robot (1.0 s) para captura visual...")
            time.sleep(1.0)
        elif resultado == TaskResult.CANCELED:
            print(f"\n[WARN] Navegación hacia {est['id']} cancelada.")
        else:
            print(f"\n[ERROR] No se pudo alcanzar {est['id']} (Estado: {resultado}). Continuando...")

    print("\n[INFO] Misión de navegación de Fase 3 completada.")
    navigator.lifecycleShutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
