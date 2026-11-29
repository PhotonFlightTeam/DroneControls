from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='photon_flight_database_3D',
            executable='Conversion_node',
            name='lidar_3d_conversion',
            output='screen'),

        Node(
            package='photon_flight_database_3D',
            executable='Query_subscriber',
            name='lidar_query',
            output='screen'),

        Node(
            package='photon_flight_internet',
            executable='internet_publisher_node',
            name='internet_check',
            output='screen'),
    ])
