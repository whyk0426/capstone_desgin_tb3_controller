from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='capstone_design_tb3_controller',
            namespace='Lima',
            executable='tb3_controller',
            output='screen',
            parameters=[
                {'robot_name': 'Lima'},
            ]
        ),

        Node(
            package='capstone_design_tb3_controller',
            namespace='Alpha',
            executable='tb3_controller',
            output='screen',
            parameters=[
                {'robot_name': 'Alpha'},
            ]
        ),

        Node(
            package='capstone_design_tb3_controller',
            executable='tf_broadcaster',
            parameters=[{'use_sim_time': True}
                        ],
        )

    ])