import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SUPPORTED_FILTERS = ('LKF', 'EKF', 'UKF', 'ESKF')


def launch_setup(context, *args, **kwargs):
    config_file = LaunchConfiguration('config_file').perform(context)
    filter_type = LaunchConfiguration('filter_type').perform(context).strip().upper()

    parameters = [config_file]

    # optional override of the filter_type set in the parameter file
    if filter_type:
        if filter_type not in SUPPORTED_FILTERS:
            raise RuntimeError(
                f"Unknown filter_type '{filter_type}'. "
                f"Supported: {', '.join(SUPPORTED_FILTERS)}")
        parameters.append({'filter_type': filter_type})

    reference_node = Node(
        package='msf_localization_ros2',
        executable='msf_localization_ros2',
        name='msf_localization_ros2_node',
        output='screen',
        emulate_tty=True,
        parameters=parameters,
    )

    return [reference_node]


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('msf_localization_ros2')
    default_config = os.path.join(pkg_share, 'config', 'params.yaml')

    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Package parameters.',
    )

    filter_type_arg = DeclareLaunchArgument(
        'filter_type',
        default_value='',
        description='Kalman filter: LKF, EKF, UKF or ESKF. '
                    'Empty: use filter_type from config_file.',
    )

    rviz_config = os.path.join(
        get_package_share_directory('msf_localization_ros2'),
        'rviz',
        'rviz.rviz'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=[
            '-d',
            rviz_config
        ]
    )

    return LaunchDescription([
        config_file_arg,
        filter_type_arg,
        OpaqueFunction(function=launch_setup),
        rviz_node
    ])
