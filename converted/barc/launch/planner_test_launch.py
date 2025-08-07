from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('lf', default_value='0.125'),
        DeclareLaunchArgument('lr', default_value='0.125'),
        DeclareLaunchArgument('m', default_value='1.98'),
        DeclareLaunchArgument('Iz', default_value='0.03'),
        DeclareLaunchArgument('Cf', default_value='60.0'),
        DeclareLaunchArgument('Cr', default_value='60.0'),
        DeclareLaunchArgument('mu', default_value='0.05'),
        DeclareLaunchArgument('trackShape', default_value='L_shape'),

        Node(
            package='barc',
            executable='planner_main',
            name='TrajectoryPlanner',
            output='screen',
            parameters=[
                {'Planning_Track': 1},
                {'max_vel': 4.4},
                {'min_vel': 0.9},
                {'N': 40},
                {'Frequency': 20},
                {'halfWidth': 0.3},
                {'Visualization': 1},
                {'Testing': 1},
            ]
        ),
    ])
