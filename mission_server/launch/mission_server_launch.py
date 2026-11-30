"""Launch the Mission Server nodes ported from QD2_MissionCtrl_2021a.slx.

Example:
  ros2 launch qdrone2_mission_server mission_server_launch.py \
      joystick_uri:=tcpip://0.0.0.0:18999 \
      vrpn_server_address:=192.168.2.10:3883 motion_capture_system:=optitrack
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
import inspect

from launch_ros.actions import Node

# Eloquent: node_executable / node_name / node_namespace; Foxy and later: executable / name / namespace
_NODE_ARGS = inspect.signature(Node.__init__).parameters
_EXE = 'executable' if 'executable' in _NODE_ARGS else 'node_executable'
_NAME = 'name' if 'name' in _NODE_ARGS else 'node_name'
_NS = 'namespace' if 'namespace' in _NODE_ARGS else 'node_namespace'


def _as_bool(s):
    return str(s).strip().lower() in ('1', 'true', 'yes', 'on')


def _setup(context):
    a = context.launch_configurations
    nodes = []
    if _as_bool(a['use_joystick']):
        nodes.append(Node(
            package='qdrone2_mission_server', output='screen',
            parameters=[{'uri': a['joystick_uri'],
                         'controller_number': int(a['controller_number'])}],
            **{_EXE: 'joytsick_node.py', _NAME: 'host_joystick', _NS: 'mission'}))
    if _as_bool(a['use_vrpn']):
        nodes.append(Node(
            package='qdrone2_mission_server', output='screen',
            parameters=[{'server_address': a['vrpn_server_address'],
                         'motion_capture_system': a['motion_capture_system'],
                         'tracker_names': [a['tracker_name']]}],
            **{_EXE: 'vrpn_server.py', _NAME: 'vrpn_server', _NS: 'mission/mocap'}))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_joystick', default_value='true'),
        DeclareLaunchArgument('use_vrpn', default_value='true'),
        DeclareLaunchArgument('joystick_uri', default_value='',
                              description='Network location of the host joystick node'),
        DeclareLaunchArgument('controller_number', default_value='1'),
        DeclareLaunchArgument('vrpn_server_address', default_value='192.168.2.227:3883',
                              description='VRPN server host:port'),
        DeclareLaunchArgument('motion_capture_system', default_value='optitrack',
                              description='generic | optitrack | vicon | qualisys | phasespace (or 0-4)'),
        DeclareLaunchArgument('tracker_name', default_value='RigidBody'),
        OpaqueFunction(function=_setup),
    ])
