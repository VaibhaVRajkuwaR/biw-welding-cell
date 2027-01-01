import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from biw_cell import models, moveit_setup


def generate_launch_description():
    moveit = moveit_setup.moveit_parameters(models.urdf())
    sim = os.path.join(get_package_share_directory('biw_cell'), 'launch', 'sim.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(sim)),
        Node(package='moveit_ros_move_group', executable='move_group',
             output='screen', parameters=[moveit]),
        Node(package='rviz2', executable='rviz2', parameters=[moveit]),
    ])
