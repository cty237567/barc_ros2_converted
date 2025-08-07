from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('barc')
    config_file = os.path.join(pkg_dir, '..', '..', 'src', 'barc', 'config', 'barc_params.yaml')
    
    return LaunchDescription([
        # Vehicle Simulator
        Node(
            package='barc',
            executable='vehicleSimulator.py',
            name='simulator',
            parameters=[config_file],
            output='screen'
        ),
        
        # State Estimator
        Node(
            package='barc',
            executable='stateEstimator.py',
            name='state_estimator',
            parameters=[config_file],
            output='screen'
        ),
        
        # Trajectory Planner
        Node(
            package='barc',
            executable='TrajectoryPlanner.py',
            name='trajectory_planner',
            parameters=[config_file],
            output='screen'
        ),
        
        # Main Controller
        Node(
            package='barc',
            executable='controllerMain.py',
            name='controller',
            parameters=[config_file],
            output='screen'
        ),
    ])
