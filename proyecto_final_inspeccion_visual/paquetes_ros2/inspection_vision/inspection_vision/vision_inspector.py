import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np


class VisionInspector(Node):
    def __init__(self):
        super().__init__('vision_inspector')
        # 1. Se declara como SUSCRIPTOR al canal de la camara
        self.subscription = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10)
        self.bridge = CvBridge()
        self.get_logger().info("Nodo de vision iniciado. Esperando imagenes (Rojo/Azul)...")

    def image_callback(self, msg):
        try:
            # 2. Conversion de mensaje ROS a matriz BGR manipulable
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")

            # 3. Conversion al espacio HSV para reducir impacto de iluminacion
            hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

            # 4. Espectro matematico de los colores ROJO (2 rangos) y AZUL (1 rango)
            lower_red1 = np.array([0, 100, 100])
            upper_red1 = np.array([10, 255, 255])
            lower_red2 = np.array([160, 100, 100])
            upper_red2 = np.array([179, 255, 255])

            lower_blue = np.array([100, 100, 100])
            upper_blue = np.array([130, 255, 255])

            # 5. Aplicacion de las mascaras de filtrado cromatico
            mask_red1 = cv2.inRange(hsv, lower_red1, upper_red1)
            mask_red2 = cv2.inRange(hsv, lower_red2, upper_red2)
            mask_red = cv2.bitwise_or(mask_red1, mask_red2)

            mask_blue = cv2.inRange(hsv, lower_blue, upper_blue)
            mask_total = cv2.bitwise_or(mask_red, mask_blue)

            # 6. Conteo de pixeles activos y toma de decision (Umbral: 5000 px)
            red_pixels = cv2.countNonZero(mask_red)
            blue_pixels = cv2.countNonZero(mask_blue)

            if red_pixels > 5000 and red_pixels >= blue_pixels:
                self.get_logger().info(
                    f"Panel ROJO detectado! (Pixeles: {red_pixels}) - ESTADO: ALERTA"
                )
            elif blue_pixels > 5000:
                self.get_logger().info(
                    f"Panel AZUL detectado! (Pixeles: {blue_pixels}) - ESTADO: NORMAL"
                )

            # 7. Visualizacion en ventanas de depuracion de OpenCV
            cv2.imshow("Vista Original", cv_image)
            cv2.imshow("Mascara HSV", mask_total)
            cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(f"Error procesando imagen: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = VisionInspector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
