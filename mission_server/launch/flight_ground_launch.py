"""Ground station for the simple flight stack (qdrone2_flight): joystick and, optionally, mocap.

Examples:
  ros2 launch qdrone2_mission_server flight_ground_launch.py                       # joystick + mocap
  ros2 launch qdrone2_mission_server flight_ground_launch.py use_vrpn:=false       # joystick only
  ros2 launch qdrone2_mission_server flight_ground_launch.py \
      vrpn_server_address:=192.168.2.10:3883 motion_capture_system:=optitrack tracker_name:=RigidBody

The joystick mapping (axes, inversion, switches) is in config/flight_joystick.yaml, or in
joystick_params_file. Find the axes of your transmitter with
  ros2 run qdrone2_mission_server flight_joystick_node.py --ros-args -p check:=true
Works on ROS 2 Eloquent (node_executable / node_name / node_namespace) and Foxy+.
"""
import inspect
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

_P = inspect.signature(Node.__init__).parameters
_EXE = 'executable' if 'executable' in _P else 'node_executable'
_NAME = 'name' if 'name' in _P else 'node_name'
_NS = 'namespace' if 'namespace' in _P else 'node_namespace'


def _true(s):
    return str(s).strip().lower() in ('1', 'true', 'yes', 'on')


def _setup(context):
    a = context.launch_configurations
    nodes = [Node(package='qdrone2_mission_server', output='screen',
                  parameters=[os.path.expanduser(a['joystick_params_file']),
                              {'controller_number': int(a['controller_number'])}],
                  **{_EXE: 'flight_joystick_node.py', _NAME: 'flight_joystick', _NS: 'mission'})]
    if _true(a['use_vrpn']):
        nodes.append(Node(package='qdrone2_mission_server', output='screen',
                          parameters=[{'server_address': a['vrpn_server_address'],
                                       'motion_capture_system': a['motion_capture_system'],
                                       'tracker_names': [a['tracker_name']]}],
                          **{_EXE: 'vrpn_server.py', _NAME: 'vrpn_server', _NS: 'mission/mocap'}))
    return nodes


def generate_launch_description():
    share = get_package_share_directory('qdrone2_mission_server')
    return LaunchDescription([
        DeclareLaunchArgument('use_vrpn', default_value='true'),
        DeclareLaunchArgument('controller_number', default_value='1'),
        DeclareLaunchArgument('joystick_params_file', default_value=os.path.join(share, 'config', 'flight_joystick.yaml')),
        DeclareLaunchArgument('vrpn_server_address', default_value='192.168.2.227:3883'),
        DeclareLaunchArgument('motion_capture_system', default_value='optitrack'),
        DeclareLaunchArgument('tracker_name', default_value='RigidBody'),
        OpaqueFunction(function=_setup),
    ])
