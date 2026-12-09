"""Starts one adapter per Nemo: /nemo1 ... /nemo5.

Control parameters (gains, level, ESC protection, offsets) come from the shared file
nemo_interfaces/config/nemo_params.yaml, the one the simulator reads too. Pass params:=<path>
to use another copy.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SHARED = os.path.join(get_package_share_directory('nemo_interfaces'), 'config', 'nemo_params.yaml')
DEFAULTS = {'params': SHARED, 'sim': 'true', 'broker_host': 'host.docker.internal',
            'broker_port': '1883', 'metres_per_unit': '0.005'}


def value(name, kind):
    return ParameterValue(LaunchConfiguration(name), value_type=kind)


def generate_launch_description():
    arguments = [DeclareLaunchArgument(k, default_value=v) for k, v in DEFAULTS.items()]
    nodes = [Node(package='nemo_adapter', executable='adapter', namespace=f'nemo{i}', output='screen',
                  parameters=[LaunchConfiguration('params'),       # shared control parameters
                              {'robot': f'Nemo{i}',                # then what is specific to this run
                               'sim': value('sim', bool),
                               'broker_host': LaunchConfiguration('broker_host'),
                               'broker_port': value('broker_port', int),
                               'metres_per_unit': value('metres_per_unit', float)}])
             for i in range(1, 6)]
    return LaunchDescription(arguments + nodes)
