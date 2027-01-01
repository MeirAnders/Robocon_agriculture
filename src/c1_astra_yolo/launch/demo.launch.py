"""Only sample mode starts a data source. Real drivers are launched independently."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from c1_astra_yolo.settings import share


def start(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('sample', 'live'):
        raise ValueError('mode must be sample or live')
    fake = mode == 'sample'
    args = {'simulated': fake, 'rig_file': ParameterValue(LaunchConfiguration('rig_file'), value_type=str),
            'use_tf': ParameterValue(LaunchConfiguration('use_tf'), value_type=bool)}
    for key, value_type in [('standoff_m', float), ('allow_bottle', bool)]:
        if LaunchConfiguration(key).perform(context):
            args[key] = ParameterValue(LaunchConfiguration(key), value_type=value_type)
    nodes = [Node(package='c1_astra_yolo', executable='tracker',
                  name='cup_sample_tracker' if fake else 'cup_tracker', output='screen',
                  parameters=[LaunchConfiguration('params_file'), args])]
    if fake:
        nodes.append(Node(package='c1_astra_yolo', executable='sample_sensors', output='screen',
                          parameters=[{'sample_fault': ParameterValue(
                              LaunchConfiguration('sample_fault'), value_type=str)}]))
    nodes.append(Node(package='rqt_image_view', executable='rqt_image_view',
                      arguments=['/demo/cup/overlay' if fake else '/cup/overlay'],
                      condition=IfCondition(LaunchConfiguration('show'))))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='sample'),
        DeclareLaunchArgument('sample_fault', default_value='none'),
        DeclareLaunchArgument('show', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=str(share() / 'config/tracker.yaml')),
        DeclareLaunchArgument('rig_file', default_value=''),
        DeclareLaunchArgument('use_tf', default_value='false'),
        DeclareLaunchArgument('standoff_m', default_value=''),
        DeclareLaunchArgument('allow_bottle', default_value=''),
        OpaqueFunction(function=start),
    ])
