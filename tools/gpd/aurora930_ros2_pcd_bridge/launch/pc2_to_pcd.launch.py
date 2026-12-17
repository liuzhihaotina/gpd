from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # I/O args
    io_args = [
        DeclareLaunchArgument('topic_name', default_value='/aurora/points2'),
        DeclareLaunchArgument('output_dir', default_value='/ws/tools/gpd/aurora930_ros2_pcd_bridge/pcd'),
        DeclareLaunchArgument('file_prefix', default_value='aurora930'),
        DeclareLaunchArgument('save_every_frame', default_value='true'),
        DeclareLaunchArgument('queue_size', default_value='10'),
        DeclareLaunchArgument('save_raw', default_value='false'),
        # RGB image capture, synced with each point cloud frame
        DeclareLaunchArgument('save_image', default_value='true'),
        DeclareLaunchArgument('image_topic', default_value='/aurora/rgb/image_raw'),
    ]

    # Post-processing args (PCL pipeline)
    filter_args = [
        DeclareLaunchArgument('enable_filtering', default_value='true'),
        # CropBox (workspace clipping), meters
        DeclareLaunchArgument('enable_crop', default_value='true'),
        DeclareLaunchArgument('crop_min_x', default_value='-0.5'),
        DeclareLaunchArgument('crop_max_x', default_value='0.5'),
        DeclareLaunchArgument('crop_min_y', default_value='-0.5'),
        DeclareLaunchArgument('crop_max_y', default_value='0.5'),
        DeclareLaunchArgument('crop_min_z', default_value='0.0'),
        DeclareLaunchArgument('crop_max_z', default_value='1.5'),
        # VoxelGrid downsample
        DeclareLaunchArgument('enable_voxel', default_value='true'),
        DeclareLaunchArgument('voxel_leaf', default_value='0.003'),
        # Statistical Outlier Removal
        DeclareLaunchArgument('enable_sor', default_value='true'),
        DeclareLaunchArgument('sor_mean_k', default_value='30'),
        DeclareLaunchArgument('sor_stddev', default_value='1.0'),
        # Radius Outlier Removal
        DeclareLaunchArgument('enable_ror', default_value='false'),
        DeclareLaunchArgument('ror_radius', default_value='0.02'),
        DeclareLaunchArgument('ror_min_neighbors', default_value='8'),
        # Planar (table) removal
        DeclareLaunchArgument('enable_plane_removal', default_value='false'),
        DeclareLaunchArgument('plane_dist_thresh', default_value='0.01'),
        DeclareLaunchArgument('plane_max_iter', default_value='100'),
    ]

    param_names = [
        'topic_name', 'output_dir', 'file_prefix', 'save_every_frame',
        'queue_size', 'save_raw',
        'save_image', 'image_topic',
        'enable_filtering',
        'enable_crop', 'crop_min_x', 'crop_max_x', 'crop_min_y', 'crop_max_y',
        'crop_min_z', 'crop_max_z',
        'enable_voxel', 'voxel_leaf',
        'enable_sor', 'sor_mean_k', 'sor_stddev',
        'enable_ror', 'ror_radius', 'ror_min_neighbors',
        'enable_plane_removal', 'plane_dist_thresh', 'plane_max_iter',
    ]

    params = {name: LaunchConfiguration(name) for name in param_names}

    node = Node(
        package='aurora930_ros2_pcd_bridge',
        executable='pc2_to_pcd_node',
        name='aurora930_pc2_to_pcd_node',
        output='screen',
        parameters=[params],
    )

    return LaunchDescription(io_args + filter_args + [node])
