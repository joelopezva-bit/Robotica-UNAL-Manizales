import csv
import math
import os
import subprocess
import time
from collections import Counter
from datetime import datetime

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.node import Node
from sensor_msgs.msg import Image


def calcular_yaw_hacia_objetivo(x_robot: float, y_robot: float, x_obj: float, y_obj: float) -> float:
    """Calcula el ángulo yaw [grados] para apuntar la cámara frontal al objetivo."""
    return math.degrees(math.atan2(y_obj - y_robot, x_obj - x_robot))


def crear_pose_stamped(navigator: BasicNavigator, x: float, y: float, yaw_deg: float) -> PoseStamped:
    """Construye un mensaje PoseStamped en el marco global 'map'."""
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


def colocar_marcas_escenario():
    """
    Inserta automáticamente en Gazebo Harmonic dos placas sin colisión física:
      - Marca AZUL en el Cilindro Central (0.00, 0.00) mirando hacia P1 (-0.55, -0.55)
      - Marca ROJA en el Cilindro Noroeste (-1.10, 1.10) mirando hacia P2 (-1.55, 0.55)
    """
    marcas = [
        {
            "nombre": "marca_azul_p1",
            "x": -0.115,
            "y": -0.115,
            "z": 0.16,
            "yaw": 0.7854,  # 45.0°
            "rgba": "0.0 0.35 1.0 1.0",
            "ancho": 0.26,
        },
        {
            "nombre": "marca_roja_p2",
            "x": -1.203,
            "y": 0.975,
            "z": 0.16,
            "yaw": 0.8851,  # 50.71° perpendicular hacia P2 (-1.55, 0.55)
            "rgba": "0.95 0.0 0.0 1.0",
            "ancho": 0.28,
        },
    ]

    for m in marcas:
        sdf_xml = f"""
        <sdf version="1.8">
          <model name="{m['nombre']}">
            <static>true</static>
            <link name="link">
              <visual name="visual">
                <geometry>
                  <box><size>0.01 {m['ancho']} 0.26</size></box>
                </geometry>
                <material>
                  <ambient>{m['rgba']}</ambient>
                  <diffuse>{m['rgba']}</diffuse>
                  <specular>0.1 0.1 0.1 1.0</specular>
                </material>
              </visual>
            </link>
          </model>
        </sdf>
        """
        cmd = [
            "ros2", "run", "ros_gz_sim", "create",
            "-string", sdf_xml,
            "-name", m["nombre"],
            "-x", str(m["x"]),
            "-y", str(m["y"]),
            "-z", str(m["z"]),
            "-Y", str(m["yaw"]),
        ]
        subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


class CamaraInspectora(Node):
    """Nodo auxiliar suscrito a /camera/image_raw para captura sincronizada en paradas."""

    def __init__(self, topic_camara: str = '/camera/image_raw'):
        super().__init__('camara_inspectora_fase4')
        self.bridge = CvBridge()
        self.ultimo_frame = None
        self.contador_frames = 0

        self.sub = self.create_subscription(
            Image,
            topic_camara,
            self._callback_imagen,
            10
        )

    def _callback_imagen(self, msg: Image):
        try:
            self.ultimo_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.contador_frames += 1
        except CvBridgeError as e:
            self.get_logger().error(f'Error de conversión cv_bridge: {e}')

    def esperar_camara_activa(self, timeout: float = 15.0) -> bool:
        t0 = time.time()
        while (time.time() - t0) < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.ultimo_frame is not None:
                return True
        return False

    def capturar_rafaga(self, num_frames: int = 5, intervalo: float = 0.35, timeout: float = 10.0):
        """Captura N fotogramas frescos consecutivos tras detener el robot."""
        frames_capturados = []
        id_anterior = self.contador_frames
        t0 = time.time()

        while len(frames_capturados) < num_frames and (time.time() - t0) < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.ultimo_frame is not None and self.contador_frames > id_anterior:
                frame_640 = cv2.resize(self.ultimo_frame, (640, 480), interpolation=cv2.INTER_AREA)
                frames_capturados.append(frame_640)
                id_anterior = self.contador_frames
                time.sleep(intervalo)

        return frames_capturados


def analizar_fotograma(frame_bgr):
    """
    Procesa un fotograma (640x480) en espacio HSV sobre una ROI central.
    Clasificaciones: ROJO -> ALERTA | AZUL -> NORMAL | Otro -> SIN_MARCADOR.
    """
    if frame_bgr is None or frame_bgr.size == 0:
        return "IMAGEN_INVALIDA", "NONE", 0.0, frame_bgr, np.zeros((480, 640), dtype=np.uint8)

    alto, ancho = frame_bgr.shape[:2]
    vista_orig = frame_bgr.copy()

    x1, y1 = int(ancho * 0.28), int(alto * 0.25)
    x2, y2 = int(ancho * 0.72), int(alto * 0.85)
    roi = frame_bgr[y1:y2, x1:x2]
    area_roi = float((x2 - x1) * (y2 - y1))

    hsv_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    hsv_full = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)

    m_r1 = cv2.inRange(hsv_roi, np.array([0, 110, 80]), np.array([10, 255, 255]))
    m_r2 = cv2.inRange(hsv_roi, np.array([170, 110, 80]), np.array([180, 255, 255]))
    mask_rojo = cv2.bitwise_or(m_r1, m_r2)

    mask_azul = cv2.inRange(hsv_roi, np.array([100, 120, 80]), np.array([130, 255, 255]))

    kernel = np.ones((5, 5), np.uint8)
    mask_rojo = cv2.morphologyEx(mask_rojo, cv2.MORPH_OPEN, kernel)
    mask_azul = cv2.morphologyEx(mask_azul, cv2.MORPH_OPEN, kernel)

    pct_rojo = (cv2.countNonZero(mask_rojo) / area_roi) * 100.0
    pct_azul = (cv2.countNonZero(mask_azul) / area_roi) * 100.0

    if pct_rojo >= 3.0 and pct_rojo >= pct_azul:
        estado = "ALERTA"
        color_label = f"ROJO ({pct_rojo:.1f}%)"
        color_bgr = (0, 0, 255)
        pct_dom = pct_rojo
        f_r1 = cv2.inRange(hsv_full, np.array([0, 110, 80]), np.array([10, 255, 255]))
        f_r2 = cv2.inRange(hsv_full, np.array([170, 110, 80]), np.array([180, 255, 255]))
        mascara_vis = cv2.morphologyEx(cv2.bitwise_or(f_r1, f_r2), cv2.MORPH_OPEN, kernel)
    elif pct_azul >= 3.0:
        estado = "NORMAL"
        color_label = f"AZUL ({pct_azul:.1f}%)"
        color_bgr = (255, 130, 0)
        pct_dom = pct_azul
        mascara_vis = cv2.morphologyEx(
            cv2.inRange(hsv_full, np.array([100, 120, 80]), np.array([130, 255, 255])),
            cv2.MORPH_OPEN,
            kernel,
        )
    else:
        estado = "SIN_MARCADOR"
        color_label = "NEUTRO/GRIS"
        color_bgr = (0, 215, 255)
        pct_dom = 0.0
        mascara_vis = np.zeros((alto, ancho), dtype=np.uint8)

    contornos, _ = cv2.findContours(mascara_vis, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for cnt in contornos:
        if cv2.contourArea(cnt) > 400:
            bx, by, bw, bh = cv2.boundingRect(cnt)
            cv2.rectangle(vista_orig, (bx, by), (bx + bw, by + bh), color_bgr, 3)

    cv2.rectangle(vista_orig, (x1, y1), (x2, y2), (0, 255, 255), 2)
    return estado, color_label, pct_dom, vista_orig, mascara_vis


def mostrar_y_cerrar_ventanas(vista_orig, mascara_bin, duracion_seg: float = 4.0):
    """
    Muestra 'Vista Original' y 'Mascara HSV' en la zona derecha de la pantalla
    durante 'duracion_seg' y las cierra limpiamente antes de continuar.
    """
    disp_orig = cv2.resize(vista_orig, (440, 330), interpolation=cv2.INTER_AREA)
    disp_mask = cv2.resize(mascara_bin, (440, 330), interpolation=cv2.INTER_NEAREST)

    cv2.namedWindow("Vista Original", cv2.WINDOW_NORMAL)
    cv2.namedWindow("Mascara HSV", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Vista Original", 440, 330)
    cv2.resizeWindow("Mascara HSV", 440, 330)

    cv2.moveWindow("Vista Original", 650, 80)
    cv2.moveWindow("Mascara HSV", 1110, 80)

    cv2.imshow("Vista Original", disp_orig)
    cv2.imshow("Mascara HSV", disp_mask)

    pasos = max(1, int(duracion_seg / 0.05))
    for _ in range(pasos):
        cv2.waitKey(50)

    cv2.destroyAllWindows()
    for _ in range(8):
        cv2.waitKey(15)


def navegar_con_reintento(navigator: BasicNavigator, camara: CamaraInspectora, est: dict, timeout_seg: float = 400.0):
    """Envía la meta a Nav2 con limpieza de costmaps y un reintento automático."""
    meta = crear_pose_stamped(navigator, est["x"], est["y"], est["yaw"])
    t_inicio = time.time()

    for intento in (1, 2):
        if intento == 2:
            print(f"[RETRY] Limpiando costmaps y reintentando rumbo a {est['id']}...")
            navigator.clearAllCostmaps()
            time.sleep(1.0)
            meta = crear_pose_stamped(navigator, est["x"], est["y"], est["yaw"])

        navigator.goToPose(meta)
        ultimo_log = 0.0

        while not navigator.isTaskComplete():
            rclpy.spin_once(camara, timeout_sec=0.05)
            dt = time.time() - t_inicio
            feedback = navigator.getFeedback()

            if feedback and (dt - ultimo_log) >= 5.0:
                dist = getattr(feedback, 'distance_remaining', None)
                if dist is not None:
                    print(f"             Distancia restante a {est['id']}: {dist:.2f} m ({dt:.1f} s)")
                ultimo_log = dt

            if dt > timeout_seg:
                print(f"[ERROR] Timeout de navegación en {est['id']}. Cancelando...")
                navigator.cancelTask()
                return False, time.time() - t_inicio, "NAV_TIMEOUT"

        res = navigator.getResult()
        if res == TaskResult.SUCCEEDED:
            return True, time.time() - t_inicio, "OK"

    return False, time.time() - t_inicio, f"NAV_ERROR_{res}"


def main():
    rclpy.init()

    dir_resultados = os.path.expanduser('~/robot_inspeccion_ws/resultados')
    dir_imagenes = os.path.join(dir_resultados, 'imagenes')
    os.makedirs(dir_imagenes, exist_ok=True)

    mission_id = datetime.now().strftime('M_%Y%m%d_%H%M%S')
    ruta_csv = os.path.join(dir_resultados, f'reporte_{mission_id}.csv')

    navigator = BasicNavigator()
    camara = CamaraInspectora('/camera/image_raw')

    print("=" * 90)
    print(f"  FASE 4: MISIÓN DE INSPECCIÓN AUTÓNOMA EN 2 ESTACIONES ({mission_id})")
    print("=" * 90)
    print("[INIT] Insertando marca AZUL (P1) y marca ROJA (P2) en el escenario Gazebo...")
    colocar_marcas_escenario()
    time.sleep(1.0)

    pose_inicial = crear_pose_stamped(navigator, x=-2.0, y=-0.5, yaw_deg=0.0)
    navigator.setInitialPose(pose_inicial)

    print("[INIT] Esperando activación de Nav2 y localización AMCL...")
    navigator.waitUntilNav2Active()
    print("[OK]   Nav2 activo.")

    print("[INIT] Verificando flujo de imágenes en /camera/image_raw...")
    if camara.esperar_camara_activa(timeout=15.0):
        print("[OK]   Cámara activa y recibiendo fotogramas.\n")
    else:
        print("[WARN] No se recibieron imágenes en /camera/image_raw.\n")

    # P1 frente a Cilindro Central (0.00, 0.00) | P2 en corredor amplio Oeste frente a Cilindro Noroeste (-1.10, 1.10)
    estaciones = [
        {
            "id": "P1",
            "nombre": "Estación 1 - Cilindro Central (Marca Azul)",
            "x": -0.55,
            "y": -0.55,
            "yaw": calcular_yaw_hacia_objetivo(-0.55, -0.55, 0.00, 0.00),   # 45.0°
            "tiempo_visor": 4.0,
        },
        {
            "id": "P2",
            "nombre": "Estación 2 - Cilindro Noroeste (Marca Roja)",
            "x": -1.55,
            "y": 0.55,
            "yaw": calcular_yaw_hacia_objetivo(-1.55, 0.55, -1.10, 1.10),   # 50.7°
            "tiempo_visor": 5.0,
        },
    ]

    tiempo_estabilizacion = 2.0
    num_frames_votacion = 5
    filas_reporte = []

    for est in estaciones:
        print(f"[NAVIGATING] Rumbo a {est['id']} - {est['nombre']} ({est['x']:+.2f}, {est['y']:+.2f}, {est['yaw']:.1f}°)")
        llego, duracion_nav, error_nav = navegar_con_reintento(navigator, camara, est, timeout_seg=400.0)

        if not llego:
            nav_status = "NO_ALCANZADA"
            insp_status = "NO_INSPECCIONADA"
            votos_str = "0/5"
            color_str = "N/A"
            ruta_img_rel = "SIN_IMAGEN"
            error_code = error_nav
            print(f"[FALLO] {est['id']} no alcanzada ({error_code}).\n")
        else:
            nav_status = "REACHED"
            print(f"[STABILIZING] {est['id']} alcanzada en {duracion_nav:.1f} s. Estabilizando {tiempo_estabilizacion:.1f} s...")
            t_stab = time.time()
            while (time.time() - t_stab) < tiempo_estabilizacion:
                rclpy.spin_once(camara, timeout_sec=0.1)

            print(f"[CAPTURING] Capturando {num_frames_votacion} fotogramas consecutivos...")
            frames = camara.capturar_rafaga(num_frames=num_frames_votacion, intervalo=0.35, timeout=10.0)

            if len(frames) == 0:
                insp_status = "IMAGEN_INVALIDA"
                votos_str = "0/5"
                color_str = "SIN_SENAL"
                ruta_img_rel = "SIN_IMAGEN"
                error_code = "CAMERA_TIMEOUT"
                print(f"[WARN] No se obtuvieron fotogramas en {est['id']}.\n")
            else:
                print(f"[ANALYZING] Procesando {len(frames)} fotogramas en espacio HSV y ejecutando votación...")
                votos = []
                ultimo_color = "NEUTRO/GRIS"
                mejor_orig = frames[-1].copy()
                mejor_raw = frames[-1].copy()
                mejor_mascara = np.zeros(frames[-1].shape[:2], dtype=np.uint8)

                for idx, frm in enumerate(frames, start=1):
                    estado_f, col_f, _, img_anot, mask_vis = analizar_fotograma(frm)
                    votos.append(estado_f)
                    ultimo_color = col_f
                    mejor_orig = img_anot
                    mejor_raw = frm
                    mejor_mascara = mask_vis
                    print(f"            Frame {idx}/{len(frames)} -> Estado: {estado_f:<12} | Detección: {col_f}")

                conteo = Counter(votos)
                ganador, num_votos = conteo.most_common(1)[0]
                insp_status = ganador if num_votos >= 3 else "INDETERMINADO"
                votos_str = f"{num_votos}/{len(frames)}"
                color_str = ultimo_color
                error_code = "OK"

                if insp_status == "ALERTA":
                    color_banner = (0, 0, 210)
                    mensaje_alarma = f"{est['id']} | ESTADO: ALERTA! - {color_str} ({votos_str})"
                elif insp_status == "NORMAL":
                    color_banner = (0, 150, 0)
                    mensaje_alarma = f"{est['id']} | ESTADO: NORMAL - {color_str} ({votos_str})"
                else:
                    color_banner = (0, 140, 220)
                    mensaje_alarma = f"{est['id']} | ESTADO: {insp_status} ({votos_str})"

                cv2.rectangle(mejor_orig, (0, 0), (mejor_orig.shape[1], 36), color_banner, -1)
                cv2.putText(mejor_orig, mensaje_alarma, (10, 24),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)

                mostrar_y_cerrar_ventanas(mejor_orig, mejor_mascara, duracion_seg=est["tiempo_visor"])

                nombre_raw = f"{mission_id}_{est['id']}_raw.png"
                nombre_orig = f"{mission_id}_{est['id']}_vista_original.png"
                nombre_mask = f"{mission_id}_{est['id']}_mascara_hsv.png"
                cv2.imwrite(os.path.join(dir_imagenes, nombre_raw), mejor_raw)
                cv2.imwrite(os.path.join(dir_imagenes, nombre_orig), mejor_orig)
                cv2.imwrite(os.path.join(dir_imagenes, nombre_mask), mejor_mascara)
                ruta_img_rel = f"imagenes/{nombre_orig}"

                if insp_status == "ALERTA":
                    print(f"\n  >>> [ALARMA DE SEGURIDAD {est['id']}] ¡ESTADO: ALERTA! Detectado {color_str} ({votos_str}) <<<")
                elif insp_status == "NORMAL":
                    print(f"\n  >>> [DIAGNÓSTICO {est['id']}] ESTADO: NORMAL. Detectado {color_str} ({votos_str}) <<<")
                else:
                    print(f"\n  >>> [DIAGNÓSTICO {est['id']}] ESTADO: {insp_status} ({votos_str}) <<<")
                print(f"[SAVING] Evidencias guardadas: {nombre_orig} y {nombre_mask}\n")

        filas_reporte.append({
            "mission_id": mission_id,
            "station_id": est["id"],
            "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "pose_x": f"{est['x']:.2f}",
            "pose_y": f"{est['y']:.2f}",
            "yaw_deg": f"{est['yaw']:.1f}",
            "nav_duration_s": f"{duracion_nav:.2f}",
            "nav_status": nav_status,
            "inspection_status": insp_status,
            "color_label": color_str,
            "frame_votes": votos_str,
            "image_path": ruta_img_rel,
            "error_code": error_code,
        })

    campos_csv = [
        "mission_id", "station_id", "timestamp", "pose_x", "pose_y", "yaw_deg",
        "nav_duration_s", "nav_status", "inspection_status", "color_label",
        "frame_votes", "image_path", "error_code"
    ]
    with open(ruta_csv, mode='w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=campos_csv)
        writer.writeheader()
        writer.writerows(filas_reporte)

    print("=" * 90)
    print("  RESUMEN FINAL DE MISIÓN INTEGRADA (2 ESTACIONES: P1 Y P2)")
    print("=" * 90)
    for fila in filas_reporte:
        print(f"• {fila['station_id']} | Nav: {fila['nav_status']:<8} ({fila['nav_duration_s']}s) | "
              f"Diagnóstico: {fila['inspection_status']:<8} | Detección: {fila['color_label']:<15} | Votos: {fila['frame_votes']}")
    print("-" * 90)
    print(f"[CSV] Reporte automático guardado en: {ruta_csv}")
    print("=" * 90)

    camara.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
