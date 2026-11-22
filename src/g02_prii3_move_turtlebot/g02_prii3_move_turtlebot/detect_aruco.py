import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from std_msgs.msg import Int32

import cv2
import numpy as np


class ArucoDetector(Node):

    def __init__(self):
        super().__init__('aruco_detector')

        self.bridge = CvBridge()

        self.id_publisher = self.create_publisher(
            Int32,
            '/aruco_id',
            10
        )

        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        # ArUco 5x5
        self.dictionary = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_5X5_250
        )

        self.parameters = cv2.aruco.DetectorParameters_create()

        self.get_logger().info('Detector ArUco iniciado')
        self.get_logger().info('Esperando imagen de /camera/image_raw...')

    def image_callback(self, msg):

        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )
        except Exception as e:
            self.get_logger().error(f'Error convirtiendo imagen: {e}')
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        
        gray = cv2.resize(
            gray,
            None,
            fx=2.0,
            fy=2.0,
            interpolation=cv2.INTER_CUBIC
        )   

        corners, ids, rejected = cv2.aruco.detectMarkers(
            gray,
            self.dictionary,
            parameters=self.parameters
        )

        if ids is not None:

            ids = ids.flatten()

            for marker_id in ids:
                self.get_logger().info(
                    f'ArUco detectado: ID {marker_id}'
                )
            
                msg_id = Int32()
                msg_id.data = int(marker_id)
                self.id_publisher.publish(msg_id)

    #        cv2.aruco.drawDetectedMarkers(
   #             frame,
  #              corners,
 #               ids.reshape(-1, 1)
#            )

        cv2.imshow('Detector ArUco', frame)
        cv2.waitKey(1)


def main(args=None):

    rclpy.init(args=args)

    node = ArucoDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
