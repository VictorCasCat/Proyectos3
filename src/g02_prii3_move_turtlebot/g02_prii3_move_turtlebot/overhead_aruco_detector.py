import time

import cv2
import numpy as np
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray


class OverheadArucoDetector(Node):

    def __init__(self):
        super().__init__('overhead_aruco_detector')

        self.bridge = CvBridge()

        self.dictionary = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_100
        )

        self.parameters = cv2.aruco.DetectorParameters_create()

        # Coordenadas reales de los ArUco fijos del tablero
        self.reference_world = {
            20: (0.6, 1.4),
            21: (2.4, 1.4),
            22: (0.6, 0.6),
            23: (2.4, 0.6)
        }

        self.homography = None

        self.aruco_publishers = {}
        self.last_seen = {}

        self.subscription = self.create_subscription(
            Image,
            '/overhead_camera/image_raw',
            self.image_callback,
            10
        )

        self.timer = self.create_timer(
            0.5,
            self.remove_lost_markers
        )

        self.get_logger().info(
            'Detector ArUco cenital iniciado'
        )

    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(
            msg,
            desired_encoding='bgr8'
        )

        gray = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2GRAY
        )

        corners, ids, rejected = cv2.aruco.detectMarkers(
            gray,
            self.dictionary,
            parameters=self.parameters
        )

        if ids is None:
            cv2.imshow(
                'Camara cenital - ArUco',
                frame
            )
            cv2.waitKey(1)
            return

        ids_flat = ids.flatten()

        centers = {}

        # Calcular el centro en píxeles de cada ArUco
        for marker_id, marker_corners in zip(ids_flat, corners):

            points = marker_corners[0]

            center_x = np.mean(points[:, 0])
            center_y = np.mean(points[:, 1])

            centers[int(marker_id)] = (
                float(center_x),
                float(center_y)
            )

        # Si vemos los cuatro ArUco fijos,
        # calculamos la transformación píxel -> metros
        if all(i in centers for i in [20, 21, 22, 23]):

            image_points = np.array([
                centers[20],
                centers[21],
                centers[22],
                centers[23]
            ], dtype=np.float32)

            world_points = np.array([
                self.reference_world[20],
                self.reference_world[21],
                self.reference_world[22],
                self.reference_world[23]
            ], dtype=np.float32)

            self.homography, _ = cv2.findHomography(
                image_points,
                world_points
            )

        cv2.aruco.drawDetectedMarkers(
            frame,
            corners,
            ids
        )

        for marker_id in ids_flat:

            marker_id = int(marker_id)

            # ArUco fijos 20-23
            if marker_id in self.reference_world:

                x, y = self.reference_world[marker_id]

            # ArUco de robots 51-59
            elif 51 <= marker_id <= 59:

                if self.homography is None:
                    continue

                pixel_x, pixel_y = centers[marker_id]

                pixel = np.array(
                    [[[pixel_x, pixel_y]]],
                    dtype=np.float32
                )

                world = cv2.perspectiveTransform(
                    pixel,
                    self.homography
                )

                x = float(world[0][0][0])
                y = float(world[0][0][1])

            else:
                continue

            self.publish_aruco(
                marker_id,
                x,
                y
            )

            pixel_x, pixel_y = centers[marker_id]

            cv2.putText(
                frame,
                f'ID {marker_id} X={x:.2f} Y={y:.2f}',
                (
                    int(pixel_x) - 60,
                    int(pixel_y) - 20
                ),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                2
            )

        cv2.imshow(
            'Camara cenital - ArUco',
            frame
        )

        cv2.waitKey(1)

    def publish_aruco(self, marker_id, x, y):

        # Si es la primera vez que aparece este ID,
        # creamos su topic
        if marker_id not in self.aruco_publishers:

            topic = f'/overhead_camera/aruco_{marker_id}'

            self.aruco_publishers[marker_id] = self.create_publisher(
                Float32MultiArray,
                topic,
                10
            )

            self.get_logger().info(
                f'Creado topic {topic}'
            )

        message = Float32MultiArray()

        message.data = [
            float(marker_id),
            float(x),
            float(y)
        ]

        self.aruco_publishers[marker_id].publish(
            message
        )

        self.last_seen[marker_id] = time.monotonic()

    def remove_lost_markers(self):

        now = time.monotonic()

        lost = []

        for marker_id, last_time in self.last_seen.items():

            if now - last_time > 1.0:
                lost.append(marker_id)

        for marker_id in lost:

            self.destroy_publisher(
                self.aruco_publishers[marker_id]
            )

            del self.aruco_publishers[marker_id]
            del self.last_seen[marker_id]

            self.get_logger().info(
                f'ArUco {marker_id} ya no se detecta'
            )


def main(args=None):

    rclpy.init(args=args)

    node = OverheadArucoDetector()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        cv2.destroyAllWindows()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
