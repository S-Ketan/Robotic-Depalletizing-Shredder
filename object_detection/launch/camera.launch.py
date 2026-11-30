"""Start the RealSense camera and the tag detector together.

  ros2 launch object_detection camera.launch.py                 # with the camera window
  ros2 launch object_detection camera.launch.py window:=false
  ros2 launch object_detection camera.launch.py profile:=1280,720,15   # with a USB 3 cable
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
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
            'enable_depth': LaunchConfiguration('depth'),   # tags only need the colour image
        }.items())
    detector = dict(package='object_detection', executable='tag_detector',
                    output='screen', emulate_tty=True)
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='640,480,15',
                              description='colour width,height,fps (640,480,15 works on USB 2)'),
        DeclareLaunchArgument('window', default_value='true', description='show the camera window'),
        DeclareLaunchArgument('depth', default_value='false', description='also stream depth'),
        camera,
        Node(**detector, condition=IfCondition(window)),
        Node(**detector, arguments=['--no-window'], condition=UnlessCondition(window)),
    ])
