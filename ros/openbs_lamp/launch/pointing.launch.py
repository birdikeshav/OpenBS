"""Hand tracker + lamp controller.

    ros2 launch openbs_lamp pointing.launch.py               # camera already running
    ros2 launch openbs_lamp pointing.launch.py camera:=true  # also start rs_launch.py
    ros2 launch openbs_lamp pointing.launch.py hop:=true     # also the hopper (cam adapter)
    ros2 service call /lamp/hop std_srvs/srv/Trigger          # then hop (hop_left / hop_right)

hand_tracker runs under the Python of the vision venv (MediaPipe and its newer
scipy/OpenCV live there, not in the system Python the rest of the Pi uses):
    python3 -m venv --system-site-packages ~/.venvs/openbs-vision
    ~/.venvs/openbs-vision/bin/pip install mediapipe==0.10.18
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    rs_launch = os.path.join(
        get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='false',
                              description='also start the RealSense driver'),
        DeclareLaunchArgument('image_topic', default_value='/camera/camera/color/image_raw'),
        DeclareLaunchArgument('hop', default_value='false',
                              description='start the hopper (needs the second Waveshare adapter)'),
        DeclareLaunchArgument('hop_sim', default_value='false',
                              description='hopper with fake cams, for testing without the adapter'),
        DeclareLaunchArgument('vision_python',
                              default_value=os.path.expanduser('~/.venvs/openbs-vision/bin/python3'),
                              description='Python with MediaPipe, used to run hand_tracker'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(rs_launch),
                                 condition=IfCondition(LaunchConfiguration('camera'))),
        Node(package='openbs_lamp', executable='hand_tracker', name='hand_tracker', output='screen',
             prefix=LaunchConfiguration('vision_python'),
             parameters=[{'image_topic': LaunchConfiguration('image_topic')}]),
        Node(package='openbs_lamp', executable='lamp_controller', output='screen'),
        Node(package='openbs_lamp', executable='hopper', output='screen',
             parameters=[{'sim': ParameterValue(LaunchConfiguration('hop_sim'), value_type=bool)}],
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('hop'), "' == 'true' or '",
                                                     LaunchConfiguration('hop_sim'), "' == 'true'"]))),
    ])
