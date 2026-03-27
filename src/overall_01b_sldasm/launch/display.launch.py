from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('overall_01b_sldasm')
    urdf_file = os.path.join(pkg_share, 'urdf', 'Overall_01b.SLDASM.urdf')
    rviz_file = os.path.join(pkg_share, 'urdf.rviz')

    return LaunchDescription([
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui'
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': open(urdf_file).read()}]
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_file]
        )
    ])
