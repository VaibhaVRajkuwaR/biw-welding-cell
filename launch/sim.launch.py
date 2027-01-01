import os

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, ExecuteProcess
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from biw_cell import models, moveit_setup


def generate_launch_description():
    world = '/tmp/biw_cell.sdf'
    controllers = '/tmp/biw_controllers.yaml'
    with open(world, 'w') as f:
        f.write(models.world())
    with open(controllers, 'w') as f:
        f.write(moveit_setup.controllers_yaml())
    urdf = models.urdf(controllers)

    return LaunchDescription([
        AppendEnvironmentVariable(
            'GZ_SIM_SYSTEM_PLUGIN_PATH',
            os.path.join(get_package_prefix('gz_ros2_control'), 'lib')),
        ExecuteProcess(cmd=['gz', 'sim', '-r', world], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                        '/world/biw_cell/set_pose@ros_gz_interfaces/srv/SetEntityPose']),        
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True,
                          'robot_description': ParameterValue(urdf, value_type=str)}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-name', 'robots', '-topic', '/robot_description']),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', 'handler_controller', 'welder_controller',
                        '--controller-manager-timeout', '120']),
    ])
