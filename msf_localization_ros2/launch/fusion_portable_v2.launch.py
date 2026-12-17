import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('msf_localization_ros2')

    filter_type_arg = DeclareLaunchArgument(
        'filter_type',
        default_value='',
        description='Kalman filter: LKF, EKF, UKF or ESKF. '
                    'Empty: use filter_type from fusion_portable_v2.yaml.',
    )

    return LaunchDescription([
        filter_type_arg,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', 'msf_localization_ros2.launch.py')
            ),
            launch_arguments={
                'config_file': os.path.join(pkg_share, 'config', 'fusion_portable_v2.yaml'),
                'filter_type': LaunchConfiguration('filter_type'),
            }.items(),
        ),
    ])
