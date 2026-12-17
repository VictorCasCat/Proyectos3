from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable, TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    # 1. Mundo Eurobot + TurtleBot3
    gazebo = ExecuteProcess(
        cmd=[
            'ros2',
            'launch',
            'eurobot_gazebo',
            'eurobot_world.launch.py'
        ],
        output='screen'
    )

    # 2. Nav2 preparado específicamente para Eurobot
    navigation = ExecuteProcess(
        cmd=[
            'ros2',
            'launch',
            'eurobot_gazebo',
            'navigation.launch.py'
        ],
        output='screen'
    )

    start_navigation = TimerAction(
        period=5.0,
        actions=[navigation]
    )

    # 3. Recorrido automático por los cuatro ArUco
    visit_arucos = Node(
        package='g02_prii3_move_turtlebot',
        executable='visit_four_arucos',
        name='visit_four_arucos',
        output='screen',
        parameters=[
            {'use_sim_time': True}
        ]
    )

    start_visit = TimerAction(
        period=30.0,
        actions=[visit_arucos]
    )

    return LaunchDescription([
        SetEnvironmentVariable(
            'TURTLEBOT3_MODEL',
            'waffle'
        ),

        gazebo,
        start_navigation,
        start_visit
    ])
