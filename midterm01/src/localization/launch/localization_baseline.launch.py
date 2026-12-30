import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('localization')
    arguments = [
        DeclareLaunchArgument('data_path', default_value='/root/data/Track3', description='Track directory'),
        DeclareLaunchArgument('ply_path', default_value=PathJoinSubstitution([LaunchConfiguration('data_path'), 'raw_ply'])),
        DeclareLaunchArgument('init_guess_file', default_value=PathJoinSubstitution([LaunchConfiguration('data_path'), 'init_guess.txt'])),
        DeclareLaunchArgument('save_path', default_value='/root/midterm/src/localization/result/'),
        DeclareLaunchArgument('save_file', default_value='Track3_baseline.txt'),
        DeclareLaunchArgument('matcher', default_value='ndt', description='icp | gicp | ndt | ms_ndt | robust_icp | kiss_icp'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='Empty = config/baseline_params_<data_path 目錄名>.yaml'),
        DeclareLaunchArgument('max_frames', default_value='0', description='只處理前 N 幀；0 = 全部'),
        DeclareLaunchArgument('log_level', default_value='info'),
    ]

    def create_nodes(context):
        data_path = LaunchConfiguration('data_path').perform(context).rstrip('/')
        params_file_path = LaunchConfiguration('params_file').perform(context) or os.path.join(
            pkg_share, 'config', 'baseline_params_' + os.path.basename(data_path) + '.yaml')
        if not os.path.exists(params_file_path):
            raise RuntimeError('找不到參數檔 %s；請新增該 track 的 yaml 或用 params_file:=<path> 指定' % params_file_path)

        return [Node(
            package='localization', executable='localization_baseline',
            name='image_point_cloud_localizer', output='screen',
            arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
            parameters=[
                params_file_path,
                {
                    'map_path': LaunchConfiguration('data_path'),
                    'map_file': 'map.pcd',
                    'map_cache_file': 'map_downsampled_1m.pcd',
                    'ply_path': LaunchConfiguration('ply_path'),
                    'init_guess_file': LaunchConfiguration('init_guess_file'),
                    'save_path': LaunchConfiguration('save_path'),
                    'save_file': LaunchConfiguration('save_file'),
                    'matcher': LaunchConfiguration('matcher'),
                    'max_frames': ParameterValue(LaunchConfiguration('max_frames'), value_type=int),
                },
            ],
        )]

    return LaunchDescription(arguments + [OpaqueFunction(function=create_nodes)])
