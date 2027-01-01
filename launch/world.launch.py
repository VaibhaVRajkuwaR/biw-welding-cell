from launch import LaunchDescription
from launch.actions import ExecuteProcess

from biw_cell import models


def generate_launch_description():
    path = '/tmp/biw_cell.sdf'
    with open(path, 'w') as f:
        f.write(models.world())
    return LaunchDescription([
        ExecuteProcess(cmd=['gz', 'sim', '-r', path], output='screen'),
    ])
