from launch import LaunchDescription
from launch.actions import LogInfo
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from sentinel_description.mounts import load_mounts, unconfirmed_mounts


def generate_launch_description():
    model = PathJoinSubstitution([FindPackageShare('sentinel_description'), 'urdf', 'sentinel.urdf.xacro'])
    unconfirmed = unconfirmed_mounts(load_mounts())
    status = ('Sensor mounts not yet confirmed on the robot: ' + '; '.join(unconfirmed)
              if unconfirmed else 'All sensor mounts are confirmed on the robot.')
    return LaunchDescription([
        LogInfo(msg=status),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher', output='screen',
            parameters=[{'robot_description': ParameterValue(Command(['xacro ', model]), value_type=str)}],
        ),
    ])
