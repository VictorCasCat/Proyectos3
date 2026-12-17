import cv2
import numpy as np
import rclpy

from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Image


class VisualServoing(Node):

    def __init__(self):
        super().__init__('visual_servoing')

        self.bridge = CvBridge()

        self.dictionary = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_100
        )

        self.parameters = cv2.aruco.DetectorParameters_create()

        self.subscription = self.create_subscription(
            Image,
            '/overhead_camera/image_raw',
            self.image_callback,
            10
        )

        self.debug_publisher = self.create_publisher(
            Image,
            '/visual_servoing/debug_image',
            10
        )

        self.cmd_publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.robot_id = 52

        self.targets = [
            23,
            21,
            20,
            22
        ]

        self.target_index = 0

        self.k_w = 1.2
        self.k_v = 0.0008

        self.max_angular_speed = 0.5
        self.max_linear_speed = 0.10

        self.angle_tolerance = 0.20

        self.arrival_threshold = 50.0
        self.occlusion_threshold = 90.0

        self.factor_giro = -1.0

        self.finished = False

        self.last_log_time = 0.0

        self.last_target_center = None

        self.get_logger().info(
            'FASE 4 - Ruta completa iniciada'
        )

        self.get_logger().info(
            f'Primer objetivo: ArUco {self.targets[0]}'
        )

    def normalize_angle(self, angle):

        while angle > np.pi:
            angle -= 2.0 * np.pi

        while angle < -np.pi:
            angle += 2.0 * np.pi

        return angle

    def stop_robot(self):

        cmd = Twist()

        cmd.linear.x = 0.0
        cmd.angular.z = 0.0

        self.cmd_publisher.publish(cmd)

    def next_target(self):

        current = self.targets[self.target_index]

        self.stop_robot()

        self.get_logger().info(
            f'ARUCO {current} ALCANZADO'
        )

        self.target_index += 1

        self.last_target_center = None

        if self.target_index >= len(self.targets):

            self.finished = True

            self.stop_robot()

            self.get_logger().info(
                'RUTA COMPLETA FINALIZADA'
            )

            return

        next_id = self.targets[self.target_index]

        self.get_logger().info(
            f'Siguiente objetivo: ArUco {next_id}'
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

        robot_center = None
        robot_front = None
        target_center = None

        if not self.finished:
            target_id = self.targets[self.target_index]
        else:
            target_id = None

        if ids is not None:

            ids_flat = ids.flatten()

            cv2.aruco.drawDetectedMarkers(
                frame,
                corners,
                ids
            )

            for marker_id, marker_corners in zip(
                ids_flat,
                corners
            ):

                marker_id = int(marker_id)

                points = marker_corners[0]

                center = np.mean(
                    points,
                    axis=0
                )

                center_x = int(center[0])
                center_y = int(center[1])

                cv2.circle(
                    frame,
                    (center_x, center_y),
                    6,
                    (0, 0, 255),
                    -1
                )

                cv2.putText(
                    frame,
                    f'ID {marker_id}',
                    (center_x + 10, center_y - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 0),
                    2
                )

                if marker_id == self.robot_id:

                    robot_center = center

                    p0 = points[0]
                    p1 = points[1]
                    p2 = points[2]
                    p3 = points[3]

                    left_mid = (
                        p0 + p3
                    ) / 2.0

                    right_mid = (
                        p1 + p2
                    ) / 2.0

                    marker_x = (
                        right_mid - left_mid
                    )

                    norm = np.linalg.norm(
                        marker_x
                    )

                    if norm > 0.0:

                        marker_x = (
                            marker_x / norm
                        )

                        robot_front = -marker_x

                        arrow_length = 80

                        end = (
                            robot_center
                            + robot_front
                            * arrow_length
                        )

                        cv2.arrowedLine(
                            frame,
                            (
                                int(robot_center[0]),
                                int(robot_center[1])
                            ),
                            (
                                int(end[0]),
                                int(end[1])
                            ),
                            (255, 0, 0),
                            4,
                            tipLength=0.25
                        )

                if marker_id == target_id:

                    target_center = center

                    self.last_target_center = center.copy()

                    cv2.circle(
                        frame,
                        (
                            int(center[0]),
                            int(center[1])
                        ),
                        12,
                        (0, 255, 255),
                        3
                    )

        if self.finished:

            self.stop_robot()

        elif (
            robot_center is not None
            and robot_front is not None
        ):

            if target_center is None:

                if self.last_target_center is not None:

                    distance_last = np.linalg.norm(
                        self.last_target_center
                        - robot_center
                    )

                    if distance_last < self.occlusion_threshold:

                        self.get_logger().info(
                            f'ArUco {target_id} tapado por el robot'
                        )

                        self.next_target()

                    else:

                        self.stop_robot()

                else:

                    self.stop_robot()

            else:

                error_vector = (
                    target_center
                    - robot_center
                )

                distance_error = np.linalg.norm(
                    error_vector
                )

                target_angle = np.arctan2(
                    error_vector[1],
                    error_vector[0]
                )

                robot_angle = np.arctan2(
                    robot_front[1],
                    robot_front[0]
                )

                angle_error = self.normalize_angle(
                    target_angle
                    - robot_angle
                )

                cv2.line(
                    frame,
                    (
                        int(robot_center[0]),
                        int(robot_center[1])
                    ),
                    (
                        int(target_center[0]),
                        int(target_center[1])
                    ),
                    (0, 255, 255),
                    2
                )

                if distance_error < self.arrival_threshold:

                    self.next_target()

                else:

                    cmd = Twist()

                    angular = (
                        self.factor_giro
                        * self.k_w
                        * angle_error
                    )

                    angular = np.clip(
                        angular,
                        -self.max_angular_speed,
                        self.max_angular_speed
                    )

                    if abs(angle_error) > self.angle_tolerance:

                        linear = 0.0

                    else:

                        linear = (
                            self.k_v
                            * distance_error
                        )

                        linear = min(
                            linear,
                            self.max_linear_speed
                        )

                    cmd.linear.x = float(linear)
                    cmd.angular.z = float(angular)

                    self.cmd_publisher.publish(cmd)

                    now = (
                        self.get_clock()
                        .now()
                        .nanoseconds
                        / 1e9
                    )

                    if now - self.last_log_time > 0.5:

                        self.get_logger().info(
                            f'Objetivo {target_id} | '
                            f'Error = {distance_error:.1f} px | '
                            f'Rumbo = {angle_error:.2f} rad | '
                            f'v = {linear:.3f} | '
                            f'w = {angular:.3f}'
                        )

                        self.last_log_time = now

                cv2.putText(
                    frame,
                    f'Error: {distance_error:.1f} px',
                    (30, 40),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 255, 255),
                    2
                )

        else:

            self.stop_robot()

        if not self.finished:

            cv2.putText(
                frame,
                f'Objetivo: ID {target_id}',
                (30, 75),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 255),
                2
            )

        else:

            cv2.putText(
                frame,
                'RUTA COMPLETA',
                (30, 75),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 0),
                2
            )

        debug_msg = self.bridge.cv2_to_imgmsg(
            frame,
            encoding='bgr8'
        )

        debug_msg.header = msg.header

        self.debug_publisher.publish(
            debug_msg
        )

        cv2.imshow(
            'Visual Servoing - Debug',
            frame
        )

        cv2.waitKey(1)


def main(args=None):

    rclpy.init(args=args)

    node = VisualServoing()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.stop_robot()

    finally:

        node.stop_robot()

        cv2.destroyAllWindows()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
