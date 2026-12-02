import csv
import math
import os
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Trigger
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def calcular_yaw_hacia_objetivo(x_robot: float, y_robot: float, x_obj: float, y_obj: float) -> float:
    """Calcula el ángulo yaw [grados] para orientar la cámara frontal hacia el objetivo."""
    return math.degrees(math.atan2(y_obj - y_robot, x_obj - x_robot))


def crear_pose_stamped(navigator: BasicNavigator, x: float, y: float, yaw_deg: float) -> PoseStamped:
    """Construye un mensaje PoseStamped en el marco global 'map' a partir de (x, y, yaw en grados)."""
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


def solicitar_inspeccion_visual(navigator: BasicNavigator, cliente_vision) -> dict:
    """Invoca el servicio /inspect_station en vision_node y espera el diagnóstico de 5 frames."""
    if not cliente_vision.wait_for_service(timeout_sec=3.0):
        return {
            "inspection_status": "ERROR_VISION",
            "color_label": "SIN_SERVICIO",
            "frame_votes": "0/5",
            "avg_pixels": 0,
            "image_path": "N/A",
        }

    req = Trigger.Request()
    futuro = cliente_vision.call_async(req)
    rclpy.spin_until_future_complete(navigator, futuro, timeout_sec=15.0)

    if futuro.done() and futuro.result() is not None:
        resp = futuro.result()
        partes = resp.message.split('|')
        if len(partes) == 5:
            return {
                "inspection_status": partes[0],
                "color_label": partes[1],
                "frame_votes": partes[2],
                "avg_pixels": int(partes[3]),
                "image_path": partes[4],
            }

    return {
        "inspection_status": "TIMEOUT_VISION",
        "color_label": "NINGUNO",
        "frame_votes": "0/5",
        "avg_pixels": 0,
        "image_path": "N/A",
    }


def main():
    rclpy.init()
    navigator = BasicNavigator()
    cliente_vision = navigator.create_client(Trigger, '/inspect_station')

    # Carpeta y ruta del reporte CSV de la misión
    dir_resultados = os.path.expanduser('~/robot_inspeccion_ws/resultados')
    os.makedirs(dir_resultados, exist_ok=True)
    ruta_csv = os.path.join(dir_resultados, 'reporte_mision.csv')
    mission_id = time.strftime('M_%Y%m%d_%H%M%S')

    # [ESTADO: INIT] Pose inicial del TurtleBot3 Waffle en turtlebot3_world
    pose_inicial = crear_pose_stamped(navigator, x=-2.0, y=-0.5, yaw_deg=0.0)
    navigator.setInitialPose(pose_inicial)

    print("=" * 94)
    print(f"  FASE 4: MISIÓN INTEGRADA NAV2 + OPENCV (ID: {mission_id})")
    print("=" * 94)
    print("[INIT] Esperando activación de Nav2 y localización AMCL...")
    navigator.waitUntilNav2Active()
    print("[INIT] Nav2 activo. Verificando conexión con nodo de visión (/inspect_station)...")
    if cliente_vision.wait_for_service(timeout_sec=5.0):
        print("[INIT] Nodo de visión OpenCV conectado y listo.\n")
    else:
        print("[WARN] /inspect_station aún no disponible. Asegúrate de correr vision_node.\n")

    # Coordenadas de los cilindros objetivo y poses óptimas de inspección
    cil1_x, cil1_y = 0.00, 0.00  # Cilindro Central (Panel ROJO -> ALERTA)
    cil2_x, cil2_y = 0.00, 1.10  # Cilindro Norte (Panel VERDE -> NORMAL)

    p1_x, p1_y = -0.55, -0.55
    p2_x, p2_y =  0.00,  0.55

    estaciones = [
        {
            "station_id": "P1",
            "descripcion": "Estación 1 - Cilindro Central (49 cm)",
            "x": p1_x,
            "y": p1_y,
            "yaw": calcular_yaw_hacia_objetivo(p1_x, p1_y, cil1_x, cil1_y),  # 45.0°
        },
        {
            "station_id": "P2",
            "descripcion": "Estación 2 - Cilindro Norte (26 cm)",
            "x": p2_x,
            "y": p2_y,
            "yaw": calcular_yaw_hacia_objetivo(p2_x, p2_y, cil2_x, cil2_y),  # 90.0°
        },
    ]

    tiempo_limite = 300.0
    registros_csv = []

    for est in estaciones:
        # [ESTADO: NAVIGATING]
        meta = crear_pose_stamped(navigator, est["x"], est["y"], est["yaw"])
        print(f"[NAVIGATING] Rumbo a {est['descripcion']} -> ({est['x']:+.2f}, {est['y']:+.2f}, {est['yaw']:.1f}°)")

        t_inicio = time.time()
        navigator.goToPose(meta)
        ultimo_aviso = 0.0

        while not navigator.isTaskComplete():
            tiempo_transcurrido = time.time() - t_inicio
            feedback = navigator.getFeedback()

            if feedback and (tiempo_transcurrido - ultimo_aviso) >= 4.0:
                dist = getattr(feedback, 'distance_remaining', None)
                if dist is not None:
                    print(f"             Distancia restante: {dist:.2f} m ({tiempo_transcurrido:.1f} s)")
                ultimo_aviso = tiempo_transcurrido

            if tiempo_transcurrido > tiempo_limite:
                print(f"[ERROR] Tiempo límite excedido en {est['station_id']}. Cancelando meta...")
                navigator.cancelTask()
                break

            time.sleep(0.2)

        duracion_nav = round(time.time() - t_inicio, 2)
        resultado = navigator.getResult()

        if resultado == TaskResult.SUCCEEDED:
            nav_status = "REACHED"
            print(f"[STABILIZING] Meta {est['station_id']} alcanzada en {duracion_nav:.2f} s. Estabilizando chasis (1.2 s)...")
            time.sleep(1.2)

            # [ESTADOS: CAPTURING -> ANALYZING -> SAVING]
            print(f"[CAPTURING]   Solicitando análisis visual de 5 fotogramas a OpenCV...")
            diag = solicitar_inspeccion_visual(navigator, cliente_vision)
            print(
                f"[ANALYZING]   Diagnóstico {est['station_id']}: {diag['inspection_status']} "
                f"(Color: {diag['color_label']} | Votos: {diag['frame_votes']} | Píxeles: {diag['avg_pixels']})"
            )
            print(f"[SAVING]      Evidencia guardada en: {diag['image_path']}")
        else:
            nav_status = "CANCELED" if resultado == TaskResult.CANCELED else "FAILED"
            print(f"[ERROR]       No se alcanzó {est['station_id']} (Estado: {nav_status}).")
            diag = {
                "inspection_status": "NO_INSPECCIONADO",
                "color_label": "N/A",
                "frame_votes": "0/5",
                "avg_pixels": 0,
                "image_path": "N/A",
            }

        registros_csv.append({
            "mission_id": mission_id,
            "station_id": est["station_id"],
            "timestamp": time.strftime('%Y-%m-%d %H:%M:%S'),
            "pose_x": est["x"],
            "pose_y": est["y"],
            "yaw_deg": round(est["yaw"], 1),
            "nav_status": nav_status,
            "nav_time_s": duracion_nav,
            "inspection_status": diag["inspection_status"],
            "color_label": diag["color_label"],
            "frame_votes": diag["frame_votes"],
            "avg_pixels": diag["avg_pixels"],
            "image_path": diag["image_path"],
        })
        print("[NEXT]        Preparando transición...\n" + "-" * 94)

    # Escritura del archivo CSV de auditoría de misión
    archivo_nuevo = not os.path.exists(ruta_csv)
    campos = [
        "mission_id", "station_id", "timestamp", "pose_x", "pose_y", "yaw_deg",
        "nav_status", "nav_time_s", "inspection_status", "color_label",
        "frame_votes", "avg_pixels", "image_path"
    ]
    with open(ruta_csv, mode='a', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=campos)
        if archivo_nuevo:
            writer.writeheader()
        writer.writerows(registros_csv)

    # Resumen final en consola
    print("\n" + "=" * 94)
    print(f"  RESUMEN DE MISIÓN AUTÓNOMA COMPLETADA (Reporte CSV: {ruta_csv})")
    print("=" * 94)
    for r in registros_csv:
        print(
            f"• {r['station_id']} | Nav: {r['nav_status']} ({r['nav_time_s']} s) | "
            f"Visión: {r['inspection_status']} [{r['color_label']}] (Votos: {r['frame_votes']})"
        )
    print("=" * 94)

    cliente_vision.destroy()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
