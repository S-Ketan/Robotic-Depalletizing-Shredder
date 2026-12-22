"""Start the RealSense camera and the tag detector together.

  ros2 launch object_detection camera.launch.py                 # with the camera window
  ros2 launch object_detection camera.launch.py window:=false
  ros2 launch object_detection camera.launch.py profile:=1280,720,15   # with a USB 3 cable
  ros2 launch object_detection camera.launch.py depth:=false           # no height measurement (USB 2)
Depth is on by default: the detector measures the object's height from the depth image
(aligned to the colour image). Needs a USB 3 connection.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    profile = LaunchConfiguration('profile')
    window = LaunchConfiguration('window')
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])),
        launch_arguments={
            'rgb_camera.color_profile': profile,
            'enable_depth': LaunchConfiguration('depth'),        # depth = object height
            'align_depth.enable': LaunchConfiguration('depth'),  # depth pixels match the colour pixels
            'depth_module.depth_profile': LaunchConfiguration('depth_profile'),
        }.items())
    detector = dict(package='object_detection', executable='tag_detector',
                    output='screen', emulate_tty=True)
    no_depth = PythonExpression(["'--no-depth' if '", LaunchConfiguration('depth'), "' == 'false' else ''"])
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='640,480,15',
                              description='colour width,height,fps (640,480,15 works on USB 2)'),
        DeclareLaunchArgument('window', default_value='true', description='show the camera window'),
        DeclareLaunchArgument('depth', default_value='true', description='measure the object height (USB 3)'),
        DeclareLaunchArgument('depth_profile', default_value='848,480,15', description='depth width,height,fps'),
        camera,
        Node(**detector, arguments=[no_depth], condition=IfCondition(window)),
        Node(**detector, arguments=['--no-window', no_depth], condition=UnlessCondition(window)),
    ])
