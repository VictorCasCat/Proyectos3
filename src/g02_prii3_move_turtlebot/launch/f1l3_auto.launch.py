from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable, TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    gazebo = ExecuteProcess(
        cmd=[
            'ros2', 'launch',
            'f1l3_gazebo',
            'f1l3_world.launch.py'
        ],
        output='screen'
    )

    navigation = ExecuteProcess(
        cmd=[
            'ros2', 'launch',
            'turtlebot3_navigation2',
            'navigation2.launch.py',
            'use_sim_time:=True',
            'map:=/home/victor/mapa_f1l3.yaml'
        ],
        output='screen'
    )

    start_navigation = TimerAction(
        period=5.0,
        actions=[navigation]
    )

    aruco_detector = Node(
        package='g02_prii3_move_turtlebot',
        executable='detect_aruco',
        name='aruco_detector',
        output='screen',
        parameters=[
            {'use_sim_time': True}
        ]
    )

    start_detector = TimerAction(
        period=15.0,
        actions=[aruco_detector]
    )
    navigate = Node(
        package='g02_prii3_move_turtlebot',
        executable='navigate_to_door',
        name='navigate_to_door',
        output='screen',
        parameters=[
            {
                'use_sim_time': True,

                # Puerta
                'goal_x': 3.20,
                'goal_y': 1.10,
                'goal_yaw': 1.57,

                # Destino final
                'final_x': 3.11,
                'final_y': 13.0,
                'final_yaw': 0.0,
            }
        ]
    )

    start_auto_navigation = TimerAction(
        period=30.0,
        actions=[navigate]
    ) 

    return LaunchDescription([

        SetEnvironmentVariable(
            'TURTLEBOT3_MODEL',
            'burger'
        ),

        gazebo,
        start_navigation,
        start_detector,
        start_auto_navigation,
    ])
