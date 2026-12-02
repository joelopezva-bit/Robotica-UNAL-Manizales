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
    return math.degrees(math.atan2(y_obj - y_robot, x_obj - x_robot))


def crear_pose_stamped(navigator: BasicNavigator, x: float, y: float, yaw_deg: float) -> PoseStamped:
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


def colocar_marca_p1():
    """Inserta la placa AZUL en el Cilindro Central (0.00, 0.00) mirando hacia P1."""
    sdf_xml = """
    <sdf version="1.8">
      <model name="marca_azul_demo_p1">
        <static>true</static>
        <link name="link">
          <visual name="visual">
            <geometry>
              <box><size>0.01 0.26 0.26</size></box>
            </geometry>
            <material>
              <ambient>0.0 0.35 1.0 1.0</ambient>
              <diffuse>0.0 0.35 1.0 1.0</diffuse>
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
        "-name", "marca_azul_demo_p1",
        "-x", "-0.115",
        "-y", "-0.115",
        "-z", "0.16",
        "-Y", "0.7854",
    ]
    subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


class CamaraInspectora(Node):
    def __init__(self, topic_camara: str = '/camera/image_raw'):
        super().__init__('camara_demo_en_vivo')
        self.bridge = CvBridge()
        self.ultimo_frame = None
        self.contador_frames = 0
        self.sub = self.create_subscription(Image, topic_camara, self._callback_imagen, 10)

    def _callback_imagen(self, msg: Image):
        try:
            self.ultimo_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.contador_frames += 1
        except CvBridgeError as e:
            self.get_logger().error(f'Error cv_bridge: {e}')

    def esperar_camara_activa(self, timeout: float = 15.0) -> bool:
        t0 = time.time()
        while (time.time() - t0) < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.ultimo_frame is not None:
                return True
        return False

    def capturar_rafaga(self, num_frames: int = 5, intervalo: float = 0.35, timeout: float = 10.0):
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
        estado, color_label, color_bgr = "ALERTA", f"ROJO ({pct_rojo:.1f}%)", (0, 0, 255)
        f_r1 = cv2.inRange(hsv_full, np.array([0, 110, 80]), np.array([10, 255, 255]))
        f_r2 = cv2.inRange(hsv_full, np.array([170, 110, 80]), np.array([180, 255, 255]))
        mascara_vis = cv2.morphologyEx(cv2.bitwise_or(f_r1, f_r2), cv2.MORPH_OPEN, kernel)
    elif pct_azul >= 3.0:
        estado, color_label, color_bgr = "NORMAL", f"AZUL ({pct_azul:.1f}%)", (255, 130, 0)
        mascara_vis = cv2.morphologyEx(
            cv2.inRange(hsv_full, np.array([100, 120, 80]), np.array([130, 255, 255])),
            cv2.MORPH_OPEN,
            kernel,
        )
    else:
        estado, color_label, color_bgr = "SIN_MARCADOR", "NEUTRO/GRIS", (0, 215, 255)
        mascara_vis = np.zeros((alto, ancho), dtype=np.uint8)

    contornos, _ = cv2.findContours(mascara_vis, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for cnt in contornos:
        if cv2.contourArea(cnt) > 400:
            bx, by, bw, bh = cv2.boundingRect(cnt)
            cv2.rectangle(vista_orig, (bx, by), (bx + bw, by + bh), color_bgr, 3)

    cv2.rectangle(vista_orig, (x1, y1), (x2, y2), (0, 255, 255), 2)
    return estado, color_label, vista_orig, mascara_vis


def main():
    rclpy.init()

    dir_demo = os.path.expanduser('~/robot_inspeccion_ws/resultados/demo_vivo')
    os.makedirs(dir_demo, exist_ok=True)
    demo_id = datetime.now().strftime('DEMO_%H%M%S')
    ruta_csv = os.path.join(dir_demo, f'reporte_{demo_id}.csv')

    navigator = BasicNavigator()
    camara = CamaraInspectora('/camera/image_raw')

    print("=" * 84)
    print(f"  DEMOSTRACIÓN EN VIVO — INSPECCIÓN AUTÓNOMA ESTACIÓN P1 ({demo_id})")
    print("=" * 84)
    colocar_marca_p1()
    time.sleep(0.8)

    pose_inicial = crear_pose_stamped(navigator, x=-2.0, y=-0.5, yaw_deg=0.0)
    navigator.setInitialPose(pose_inicial)

    print("[INIT] Sincronizando Nav2 y AMCL...")
    navigator.waitUntilNav2Active()
    camara.esperar_camara_activa(timeout=15.0)
    print("[OK]   Sistema listo. Iniciando navegación autónoma hacia P1.\n")

    x_p1, y_p1 = -0.55, -0.55
    yaw_p1 = calcular_yaw_hacia_objetivo(x_p1, y_p1, 0.00, 0.00)  # 45.0°
    meta_p1 = crear_pose_stamped(navigator, x_p1, y_p1, yaw_p1)

    t0 = time.time()
    navigator.goToPose(meta_p1)
    ultimo_log = 0.0

    while not navigator.isTaskComplete():
        rclpy.spin_once(camara, timeout_sec=0.05)
        dt = time.time() - t0
        fb = navigator.getFeedback()
        if fb and (dt - ultimo_log) >= 5.0:
            dist = getattr(fb, 'distance_remaining', None)
            if dist is not None:
                print(f"[NAVIGATING] Distancia restante a P1: {dist:.2f} m ({dt:.1f} s)")
            ultimo_log = dt

    duracion = time.time() - t0
    if navigator.getResult() == TaskResult.SUCCEEDED:
        print(f"\n[STABILIZING] P1 alcanzada en {duracion:.1f} s. Estabilizando cámara (2.0 s)...")
        t_stab = time.time()
        while (time.time() - t_stab) < 2.0:
            rclpy.spin_once(camara, timeout_sec=0.1)

        print("[CAPTURING] Capturando ráfaga de 5 fotogramas en /camera/image_raw...")
        frames = camara.capturar_rafaga(num_frames=5, intervalo=0.35)

        votos = []
        color_final = "N/A"
        img_final = frames[-1]
        mask_final = np.zeros(frames[-1].shape[:2], dtype=np.uint8)

        for i, frm in enumerate(frames, start=1):
            est_f, col_f, img_a, msk_v = analizar_fotograma(frm)
            votos.append(est_f)
            color_final = col_f
            img_final = img_a
            mask_final = msk_v
            print(f"            Frame {i}/5 -> Estado: {est_f:<10} | Detección: {col_f}")

        ganador, n_votos = Counter(votos).most_common(1)[0]
        diagnostico = ganador if n_votos >= 3 else "INDETERMINADO"

        cv2.rectangle(img_final, (0, 0), (img_final.shape[1], 36), (0, 150, 0), -1)
        cv2.putText(img_final, f"DEMO P1 | ESTADO: {diagnostico} - {color_final} ({n_votos}/5)",
                    (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)

        ruta_img = os.path.join(dir_demo, f'{demo_id}_P1_procesada.png')
        cv2.imwrite(ruta_img, img_final)

        with open(ruta_csv, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(["demo_id", "station", "pose", "nav_s", "diagnostico", "deteccion", "votos", "evidencia"])
            writer.writerow([demo_id, "P1", f"({x_p1}, {y_p1}, {yaw_p1:.0f}°)", f"{duracion:.2f}",
                             diagnostico, color_final, f"{n_votos}/5", ruta_img])

        print("\n" + "=" * 84)
        print(f"  [DIAGNÓSTICO EN VIVO P1] ESTADO: {diagnostico} | {color_final} | Votos: {n_votos}/5")
        print(f"  [EVIDENCIA CSV] {ruta_csv}")
        print("=" * 84)

        # Mostrar resultado 6 segundos en pantalla para el docente y cerrar limpio
        disp_orig = cv2.resize(img_final, (440, 330), interpolation=cv2.INTER_AREA)
        disp_mask = cv2.resize(mask_final, (440, 330), interpolation=cv2.INTER_NEAREST)
        cv2.namedWindow("Demo En Vivo - Vista Original", cv2.WINDOW_NORMAL)
        cv2.namedWindow("Demo En Vivo - Mascara HSV", cv2.WINDOW_NORMAL)
        cv2.moveWindow("Demo En Vivo - Vista Original", 650, 80)
        cv2.moveWindow("Demo En Vivo - Mascara HSV", 1110, 80)
        cv2.imshow("Demo En Vivo - Vista Original", disp_orig)
        cv2.imshow("Demo En Vivo - Mascara HSV", disp_mask)
        for _ in range(120):
            cv2.waitKey(50)
        cv2.destroyAllWindows()
        for _ in range(8):
            cv2.waitKey(15)

    camara.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
