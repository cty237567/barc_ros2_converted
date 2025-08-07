from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'barc'

setup(
    name=package_name,
    version='0.4.1',
    # This will correctly find the 'barc' directory with all your python code
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Install launch files if you have any
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        # CORRECTED: Install all .mat data files (removed /src/)
        (os.path.join('share', package_name, 'data'), glob('barc/data/Planner_Refs/*.mat')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='BARC team',
    maintainer_email='jon.gonzales@berkeley.edu',
    description='Berkeley Autonomous Race Car (ROS 2 Port)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # CORRECTED entry points with proper naming
            'planner_main=barc.plannerMain:main',
            'controller_main=barc.controllerMain:main',
            'trajectory_planner=barc.TrajectoryPlanner:main',
            'state_estimator=barc.stateEstimator:main',
            'visualizer=barc.plotCarTrajectory:main',
            'simulator=barc.vehicleSimulator:main',
        ],
    },
)
