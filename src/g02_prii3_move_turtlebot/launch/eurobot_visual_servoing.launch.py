from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable, TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    gazebo = ExecuteProcess(
        cmd=[
            'ros2',
            'launch',
            'eurobot_gazebo',
            'eurobot_world.launch.py',
            'aruco:=52'
        ],
        output='screen'
    )

    visual_servoing = Node(
        package='g02_prii3_move_turtlebot',
        executable='visual_servoing',
        name='visual_servoing',
        output='screen',
        parameters=[
            {'use_sim_time': True}
        ]
    )

    start_visual_servoing = TimerAction(
        period=5.0,
        actions=[visual_servoing]
    )

    return LaunchDescription([
        SetEnvironmentVariable(
            'TURTLEBOT3_MODEL',
            'waffle'
        ),
        gazebo,
        start_visual_servoing
    ])
