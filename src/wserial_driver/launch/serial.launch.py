from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_dir = get_package_share_directory('rm_serial_driver')
    param_file = os.path.join(pkg_dir, 'config', 'serial.yaml')

    return LaunchDescription([
        Node(
            package='wserial_driver',
            executable='serial_node',
            name='serial_node',
            output='screen',
            parameters=[param_file]
        )
    ])