"""Physical drivers only. Do not launch a second instance of a running driver."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, filename, arguments):
    source = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(AnyLaunchDescriptionSource(str(source)),
                                    launch_arguments=arguments.items())


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    nodes = []
    if arg('c1') == 'true':
        nodes.append(include('sllidar_ros2', 'sllidar_c1_launch.py',
                             dict(serial_port=arg('port'), serial_baudrate='460800',
                                  frame_id='laser')))
    if arg('depth') == 'true':
        nodes.append(include('astra_camera', 'astra.launch.xml',
                             dict(enable_depth='true', enable_color='false', enable_ir='false',
                                  enable_point_cloud='false', enable_colored_point_cloud='false',
                                  depth_registration='false')))
    if arg('rgb') == 'true':
        opts = dict(video_device=arg('video'), image_width=640, image_height=480,
                    framerate=30.0, camera_name='astra_pro_rgb', frame_id='astra_rgb_optical_frame')
        calib = Path(arg('rgb_yaml')).expanduser()
        if calib.is_file():
            opts['camera_info_url'] = calib.resolve().as_uri()
        else:
            print(f'RGB calibration not found at {calib}. Check /rgb/camera_info before tracking.')
        if arg('pixel_format'):
            opts['pixel_format'] = arg('pixel_format')
        nodes.append(Node(package='usb_cam', executable='usb_cam_node_exe', namespace='rgb',
                          parameters=[opts], output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('video', default_value='/dev/video0'),
        DeclareLaunchArgument('pixel_format', default_value=''),
        DeclareLaunchArgument('rgb_yaml',
                              default_value='~/Desktop/camera_info/astra_pro_rgb_640x480.yaml'),
        *[DeclareLaunchArgument(k, default_value='true', choices=['true', 'false'])
          for k in ('c1', 'depth', 'rgb')],
        OpaqueFunction(function=start),
    ])
