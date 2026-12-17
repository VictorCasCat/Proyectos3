from math import sin, cos
from time import sleep

import rclpy

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


class VisitFourArucos(Node):

    def __init__(self):
        super().__init__('visit_four_arucos')

        self.client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose'
        )

        self.get_logger().info(
            'Nodo de visita a los cuatro ArUco iniciado'
        )

    def send_goal(self, x, y, yaw, name):

        self.get_logger().info(
            f'Preparando objetivo {name}: '
            f'X={x:.2f}, Y={y:.2f}, yaw={yaw:.2f}'
        )

        # Esperar a que Nav2 tenga disponible la Action
        self.client.wait_for_server()

        goal = NavigateToPose.Goal()

        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = (
            self.get_clock().now().to_msg()
        )

        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.position.z = 0.0

        # Convertimos yaw a quaternion
        goal.pose.pose.orientation.x = 0.0
        goal.pose.pose.orientation.y = 0.0
        goal.pose.pose.orientation.z = sin(yaw / 2.0)
        goal.pose.pose.orientation.w = cos(yaw / 2.0)

        # Enviar objetivo
        send_future = self.client.send_goal_async(goal)

        rclpy.spin_until_future_complete(
            self,
            send_future
        )

        goal_handle = send_future.result()

        if goal_handle is None:
            self.get_logger().error(
                f'No se pudo enviar el objetivo {name}'
            )
            return False

        if not goal_handle.accepted:
            self.get_logger().error(
                f'Nav2 rechazo el objetivo {name}'
            )
            return False

        self.get_logger().info(
            f'Objetivo {name} aceptado'
        )

        # Esperar a que Nav2 termine
        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(
            self,
            result_future
        )

        result = result_future.result()

        if result is None:
            self.get_logger().error(
                f'No se recibio resultado para {name}'
            )
            return False

        if result.status == GoalStatus.STATUS_SUCCEEDED:

            self.get_logger().info(
                f'Objetivo {name} alcanzado'
            )

            return True

        self.get_logger().error(
            f'No se pudo alcanzar {name}. '
            f'Estado: {result.status}'
        )

        return False

    def run_sequence(self):

        # Nombre, X, Y, Yaw
        goals = [
            ('ARUCO 23', 0.60, 1.40, 0.0),
            ('ARUCO 21', 0.60, 0.60, 0.0),
            ('ARUCO 20', 2.40, 0.60, 0.0),
            ('ARUCO 22', 2.40, 1.40, 0.0),
            ('CENTRO',   1.50, 1.00, 0.0)
        ]

        self.get_logger().info(
            'Comenzando recorrido automatico'
        )

        for name, x, y, yaw in goals:

            success = self.send_goal(
                x,
                y,
                yaw,
                name
            )

            if not success:
                self.get_logger().error(
                    f'Recorrido detenido en {name}'
                )
                return

            # Pequeña parada en cada ArUco
            sleep(1.0)

        self.get_logger().info(
            'Los cuatro ArUco han sido visitados '
            'y el robot ha vuelto al centro'
        )


def main(args=None):

    rclpy.init(args=args)

    node = VisitFourArucos()

    try:
        node.run_sequence()

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
