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
                {'max_vel': 5.0},
                {'min_vel': 0.9},
                {'N': 40},
                {'Frequency': 20},
                {'halfWidth': 0.2},
                {'Visualization': 0},
                {'Testing': 0},
            ]
        ),

        Node(
            package='barc',
            executable='visualizer',
            name='visualization',
            output='screen',
            parameters=[{'plotGPS': True}]
        ),

        Node(
            package='barc',
            executable='simulator',
            name='simulator',
            output='screen',
            parameters=[
                {'dt': 0.005},
                {'init_vx': 0.2},
                {'gps_freq_update': 1000.0},
                {'lowLevelDyn': False},
                {'delay_df': 0.0},
                {'delay_a': 0.0},
                {'mu': 0.05},
                {'B': 6.0},
                {'C': 1.6},
                {'c_f': 0.8},
                {'n_bound': 0.5},
                {'x_std': 0.000},
                {'y_std': 0.000},
                {'psi_std': 0.000},
                {'v_std': 0.000},
                {'psiDot_std': 0.000},
                {'ax_std': 0.0},
                {'ay_std': 0.0},
            ]
        ),

        Node(
            package='barc',
            executable='state_estimator',
            name='state_estimator',
            output='screen',
            parameters=[
                {'delay_df': 0.0},
                {'delay_a': 0.0},
                {'thReset': 0.5},
                {'vSwitch': 1.3},
                {'psiSwitch': 1.2},
            ]
        ),

        Node(
            package='barc',
            executable='controller_main',
            name='control',
            output='screen',
            parameters=[
                {'mode': 'simulations'},
                {'saveData': True},
                {'N': 8},
            ]
        ),
    ])
