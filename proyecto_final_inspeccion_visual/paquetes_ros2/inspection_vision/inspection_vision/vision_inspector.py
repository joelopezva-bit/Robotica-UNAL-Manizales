import os
import time
from collections import Counter
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger
from cv_bridge import CvBridge


class VisionInspectorNode(Node):
    def __init__(self):
        super().__init__('vision_inspector')
        self.bridge = CvBridge()
        self.ultimo_frame = None
        self.frame_id = 0
        self.contador_inspecciones = 0

        # Carpeta de salida para capturas de evidencia (Semana 4)
        self.dir_imagenes = os.path.expanduser('~/robot_inspeccion_ws/resultados/imagenes')
        os.makedirs(self.dir_imagenes, exist_ok=True)

        # Suscriptor a la cámara RGB del TurtleBot3 Waffle
        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        # Servicio de inspección sincronizada llamado por patrulla_nav2 al llegar a cada parada
        self.srv_inspeccion = self.create_service(
            Trigger,
            '/inspect_station',
            self.handle_inspect_station
        )

        self.umbral_pixeles = 3500
        self.get_logger().info('==============================================================')
        self.get_logger().info('  NODO DE VISIÓN OPENCV (FASE 4) ACTIVO')
        self.get_logger().info('  Tópico cámara : /camera/image_raw')
        self.get_logger().info('  Servicio ROS2 : /inspect_station (Votación 5 fotogramas)')
        self.get_logger().info(f'  Evidencias    : {self.dir_imagenes}')
        self.get_logger().info('==============================================================')

    def image_callback(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.ultimo_frame = frame
            self.frame_id += 1

            # Vista previa ligera en tiempo real
            estado_actual, color_lbl, pixeles, preview = self.analizar_frame(frame)
            cv2.putText(
                preview,
                f"Vista en vivo | {estado_actual} ({color_lbl}: {pixeles} px)",
                (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                (255, 255, 255),
                2
            )
            cv2.imshow('Camara Waffle - Inspector Visual (Fase 4)', preview)
            cv2.waitKey(1)
        except Exception as e:
            self.get_logger().error(f'Error procesando fotograma: {e}')

    def analizar_frame(self, bgr_img):
        """Clasifica un fotograma mediante segmentación HSV (Rojo=ALERTA, Verde=NORMAL)."""
        anotada = bgr_img.copy()
        hsv = cv2.cvtColor(bgr_img, cv2.COLOR_BGR2HSV)

        # Doble rango HSV para color ROJO (ALERTA)
        mask_rojo1 = cv2.inRange(hsv, np.array([0, 120, 70]), np.array([10, 255, 255]))
        mask_rojo2 = cv2.inRange(hsv, np.array([170, 120, 70]), np.array([180, 255, 255]))
        mask_rojo = cv2.bitwise_or(mask_rojo1, mask_rojo2)

        # Rango HSV para color VERDE (NORMAL)
        mask_verde = cv2.inRange(hsv, np.array([35, 80, 70]), np.array([85, 255, 255]))

        # Limpieza morfológica ligera para eliminar ruido
        kernel = np.ones((5, 5), np.uint8)
        mask_rojo = cv2.morphologyEx(mask_rojo, cv2.MORPH_OPEN, kernel)
        mask_verde = cv2.morphologyEx(mask_verde, cv2.MORPH_OPEN, kernel)

        px_rojo = int(cv2.countNonZero(mask_rojo))
        px_verde = int(cv2.countNonZero(mask_verde))

        if px_rojo >= self.umbral_pixeles and px_rojo >= px_verde:
            estado = 'ALERTA'
            color_lbl = 'ROJO'
            pixeles = px_rojo
            mascara_activa = mask_rojo
            bgr_caja = (0, 0, 255)
        elif px_verde >= self.umbral_pixeles and px_verde > px_rojo:
            estado = 'NORMAL'
            color_lbl = 'VERDE'
            pixeles = px_verde
            mascara_activa = mask_verde
            bgr_caja = (0, 200, 0)
        else:
            estado = 'SIN_MARCADOR'
            color_lbl = 'NINGUNO'
            pixeles = max(px_rojo, px_verde)
            mascara_activa = None
            bgr_caja = (0, 215, 255)

        # Dibujar contorno del objetivo detectado sobre la imagen anotada
        if mascara_activa is not None:
            contornos, _ = cv2.findContours(mascara_activa, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contornos:
                c_mayor = max(contornos, key=cv2.contourArea)
                x, y, w, h = cv2.boundingRect(c_mayor)
                cv2.rectangle(anotada, (x, y), (x + w, y + h), bgr_caja, 3)
                cv2.putText(
                    anotada,
                    f"{estado} [{color_lbl}] ({pixeles} px)",
                    (x, max(y - 10, 25)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    bgr_caja,
                    2
                )

        return estado, color_lbl, pixeles, anotada

    def handle_inspect_station(self, request, response):
        """Captura 5 fotogramas distintos, vota el diagnóstico y guarda las evidencias."""
        self.contador_inspecciones += 1
        num_ins = self.contador_inspecciones
        self.get_logger().info(f'[INSPECCIÓN #{num_ins}] Iniciando captura de 5 fotogramas...')

        if self.ultimo_frame is None:
            response.success = False
            response.message = 'IMAGEN_INVALIDA|NINGUNO|0/5|0|sin_imagen'
            self.get_logger().warn('[INSPECCIÓN] No se han recibido fotogramas desde /camera/image_raw.')
            return response

        votos = []
        detalles = []
        ultimo_id_visto = -1
        ultima_anotada = None
        ultima_cruda = None

        # Recolectar 5 fotogramas consecutivos
        intentos = 0
        while len(votos) < 5 and intentos < 50:
            intentos += 1
            if self.ultimo_frame is not None and self.frame_id != ultimo_id_visto:
                ultimo_id_visto = self.frame_id
                frame_actual = self.ultimo_frame.copy()
                estado, color_lbl, pixeles, anotada = self.analizar_frame(frame_actual)
                votos.append(estado)
                detalles.append((estado, color_lbl, pixeles))
                ultima_anotada = anotada
                ultima_cruda = frame_actual
                self.get_logger().info(
                    f'   -> Frame {len(votos)}/5: {estado} ({color_lbl}, {pixeles} px)'
                )
            time.sleep(0.12)

        if len(votos) == 0:
            response.success = False
            response.message = 'IMAGEN_INVALIDA|NINGUNO|0/5|0|timeout_camara'
            return response

        # Votación mayoritaria (>= 3/5)
        conteo = Counter(votos)
        estado_ganador, num_votos = conteo.most_common(1)[0]
        if num_votos < 3:
            estado_ganador = 'INDETERMINADO'

        # Obtener color y promedio de píxeles de los frames ganadores
        colores_ganadores = [d[1] for d in detalles if d[0] == estado_ganador]
        color_final = colores_ganadores[0] if colores_ganadores else 'NINGUNO'
        px_promedio = int(np.mean([d[2] for d in detalles]))

        # Estampar sello de diagnóstico final y guardar evidencia cruda + anotada
        timestamp_str = time.strftime('%Y%m%d_%H%M%S')
        nombre_base = f'estacion_{num_ins:02d}_{estado_ganador}_{timestamp_str}'
        ruta_cruda = os.path.join(self.dir_imagenes, f'{nombre_base}_raw.png')
        ruta_anotada = os.path.join(self.dir_imagenes, f'{nombre_base}_anotada.png')

        cv2.rectangle(ultima_anotada, (0, 435), (640, 480), (20, 20, 20), -1)
        cv2.putText(
            ultima_anotada,
            f"DIAGNOSTICO: {estado_ganador} | Votos: {num_votos}/{len(votos)} | Prom: {px_promedio} px",
            (12, 463),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.56,
            (255, 255, 255),
            2
        )

        cv2.imwrite(ruta_cruda, ultima_cruda)
        cv2.imwrite(ruta_anotada, ultima_anotada)

        self.get_logger().info(
            f'[RESULTADO #{num_ins}] {estado_ganador} ({color_final}) | Votos: {num_votos}/{len(votos)} | Guardado: {nombre_base}_anotada.png'
        )

        response.success = True
        response.message = f'{estado_ganador}|{color_final}|{num_votos}/{len(votos)}|{px_promedio}|{ruta_anotada}'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = VisionInspectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
