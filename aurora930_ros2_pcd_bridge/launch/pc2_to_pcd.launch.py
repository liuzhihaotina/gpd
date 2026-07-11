from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    topic_name = LaunchConfiguration('topic_name')
    output_dir = LaunchConfiguration('output_dir')
    file_prefix = LaunchConfiguration('file_prefix')
    save_every_frame = LaunchConfiguration('save_every_frame')
    queue_size = LaunchConfiguration('queue_size')

    return LaunchDescription([
        DeclareLaunchArgument('topic_name', default_value='/aurora/points2'),
        DeclareLaunchArgument('output_dir', default_value='/tmp/aurora930_pcd'),
        DeclareLaunchArgument('file_prefix', default_value='aurora930'),
        DeclareLaunchArgument('save_every_frame', default_value='true'),
        DeclareLaunchArgument('queue_size', default_value='10'),
        Node(
            package='aurora930_ros2_pcd_bridge',
            executable='pc2_to_pcd_node',
            name='aurora930_pc2_to_pcd_node',
            output='screen',
            parameters=[{
                'topic_name': topic_name,
                'output_dir': output_dir,
                'file_prefix': file_prefix,
                'save_every_frame': save_every_frame,
                'queue_size': queue_size,
            }],
        ),
    ])
