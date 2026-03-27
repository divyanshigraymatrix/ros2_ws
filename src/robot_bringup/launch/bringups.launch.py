from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os
from tf2_ros import transform
import xacro

def generate_launch_description():

    xacro_file = os.path.join(get_package_share_directory('robot_description'), 'urdf', 'humanoid_mobile_robot.urdf.xacro')

    doc = xacro.process_file(xacro_file)
    robot_description = {'robot_description': doc.toxml()}

    robot_state_publisher_node = Node(
        package= 'robot_state_publisher',
        executable='robot_state_publisher',
        parameters = [robot_description]
    )

    # rplidar_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(
    #             get_package_share_directory('rplidar_ros'),
    #             'launch',
    #             'rplidar_a2m12_launch.py'
    #         )
    #     ),
    #     launch_arguments={
    #         'serial_port': '/dev/ttyUSB0',
    #         'serial_baudrate': '256000',
    #         'frame_id': 'laser'
    #     }.items()
    # )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('slam_toolbox'),
                'launch',
                'online_async_launch.py'
            )
        )
    )

    # nav2_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(
    #             get_package_share_directory('nav2_bringup'),
    #             'launch',
    #             'navigation_launch.py'
    #         )
    #     ),
    #     launch_arguments={
    #         'use_sim_time':'false',
    #         'autostart': 'true'
    #     }.items()
    # )
    
    return LaunchDescription([

        # rplidar_launch,

        #Static tf 
        # Node(
        #     package='tf2_ros',
        #     executable='static_transform_publisher',
        #     arguments=['0', '0', '0.07', '0', '0', '0', 'base_link', 'laser']
        # ),

        # Node(
        #     package='tf2_ros',
        #     executable='static_transform_publisher',
        #     arguments=['0.2', '0', '0.10', '0', '0', '0', 'base_link', 'ultrasonic_front']
        # ),
       
        # #Camera driver
        # Node(
        #     package='camera_perception',
        #     executable='camera_node',
        #     name='camera_node',
        #     output='screen'
        # ),

        # #Camera Peception
        # Node(
        #     package='camera_perception',
        #     executable='object_detection_node',
        #     name='object_detection_node',
        #     output='screen'
        # ),

        # #Enocder Node
        # Node(
        #     package='robot_hardware',
        #     executable='encoder_node',
        #     name='encoder_node'
        # ),

        # Node(
        #     package='robot_hardware',
        #     executable='odometry_node',
        #     name='odometry_node'
        # ),

        # Node(
        #     package='robot_hardware',
        #     executable='diff_drive_node',
        #     name='diff_drive_node'
        # ),

        # #Ultrasonic
        # Node(
        #     package='ultrasonic_sensor',
        #     executable='ultrasonic_node',
        #     name='ultrasonic_node'
        # ),

        # #Motor driver
        # Node(
        #     package='robot_hardware',
        #     executable='motor_driver_node',
        #     name='motor_driver_node'
        # ),

        slam_launch,

        robot_state_publisher_node,

        # nav2_launch


    ])