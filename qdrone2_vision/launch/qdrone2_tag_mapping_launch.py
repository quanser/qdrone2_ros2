"""Build an AprilTag map of the room with the QDrone 2 cameras (qdrone2_tag_mapping).

The node collects keyframes from every camera while the drone is carried through
the room, and solves the pose of every tag by bundle adjustment when asked:
  ros2 param set /qdrone2_tag_mapping solve true

Configuration files (first one found is used):
  cameras_file   ~/qdrone2_calibration/cameras.yaml, else <share>/qdrone2_vision/config/cameras.yaml
  tag_map_file   ~/qdrone2_calibration/tag_list.yaml, else <share>/qdrone2_vision/config/tag_list.yaml
Output (output_dir, default ~/qdrone2_calibration):
  tag_map_ba.yaml           the map
  tag_map_detections.txt    every keyframe (appended), for an offline solve

Examples:
  ros2 launch qdrone2_vision qdrone2_tag_mapping_launch.py
  ros2 launch qdrone2_vision qdrone2_tag_mapping_launch.py tag_map_file:="" default_tag_size:=0.16 anchor_id:=12
  ros2 launch qdrone2_vision qdrone2_tag_mapping_launch.py \
      detections_input:=~/qdrone2_calibration/tag_map_detections.txt    (offline solve, no cameras)

Works on ROS 2 Eloquent (node_executable / node_name) and Foxy+ (executable / name).
"""
import inspect
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CALIB_DIR = os.path.expanduser('~/qdrone2_calibration')


def _node(**kw):
    """launch_ros Node with the argument names of the installed ROS 2 distribution."""
    sig = inspect.signature(Node.__init__).parameters
    if 'executable' not in sig and 'executable' in kw:
        kw['node_executable'] = kw.pop('executable')
    if 'name' not in sig and 'name' in kw:
        kw['node_name'] = kw.pop('name')
    return Node(**kw)


def _default(name):
    """Default path of a config file: the user's calibrated copy in CALIB_DIR if present, else the package copy."""
    user =os.path.join(CALIB_DIR, name)
    if os.path.isfile(user):
        return user
    return os.path.join(get_package_share_directory('qdrone2_vision'), 'config', name)


def _setup(context):
    """Resolve the launch arguments to strings (OpaqueFunction runs after the arguments are known), so
    that '~' can be expanded and the output folder created before the node starts."""
    get =lambda k: LaunchConfiguration(k).perform(context).strip()  # noqa: E731
    out_dir = os.path.expanduser(get('output_dir'))
    if out_dir and not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    params = {
        'cameras_file': os.path.expanduser(get('cameras_file')),
        'tag_map_file': os.path.expanduser(get('tag_map_file')),
        'default_tag_size': float(get('default_tag_size') or 0.0),
        'anchor.id': int(get('anchor_id') or -1),
        'map_output': os.path.join(out_dir, 'tag_map_ba.yaml'),
        'detections_file': os.path.join(out_dir, 'tag_map_detections.txt'),
        'detections_input': os.path.expanduser(get('detections_input')),
    }
    # Parameter sources are applied in list order, later ones win: the params_file YAML first, then the
    # values derived from the launch arguments above.
    plist = []
    extra =os.path.expanduser(get('params_file'))
    if extra:
        plist.append(extra)
    plist.append(params)
    msg = 'cameras: %s\ntags: %s\nmap output: %s' % (
        params['cameras_file'], params['tag_map_file'] or '(none, default_tag_size %.3f m)' % params['default_tag_size'],
        params['map_output'])
    if params['detections_input']:
        msg += '\noffline solve from %s' % params['detections_input']
    return [LogInfo(msg=msg),
            _node(package='qdrone2_vision', executable='qdrone2_tag_mapping', name='qdrone2_tag_mapping',
                  output='screen', emulate_tty=True, parameters=plist)]


def generate_launch_description():
    args = [
        DeclareLaunchArgument('cameras_file', default_value=_default('cameras.yaml'),
                              description='cameras YAML (intrinsics files + T_body_camera)'),
        DeclareLaunchArgument('tag_map_file', default_value=_default('tag_list.yaml'),
                              description='tag ids and sizes, optional fixed anchors ("" = none)'),
        DeclareLaunchArgument('default_tag_size', default_value='0.0',
                              description='size (m) of tags not in tag_map_file (0 = default_tag_size of the file, else ignore them)'),
        DeclareLaunchArgument('anchor_id', default_value='-1',
                              description='tag that defines the world frame (-1 = fixed tags of tag_map_file)'),
        DeclareLaunchArgument('output_dir', default_value=CALIB_DIR,
                              description='folder for tag_map_ba.yaml and tag_map_detections.txt'),
        DeclareLaunchArgument('detections_input', default_value='',
                              description='offline: solve from this detections file instead of the cameras'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(
                                  get_package_share_directory('qdrone2_vision'), 'config', 'qdrone2_tag_mapping.yaml'),
                              description='YAML with more qdrone2_tag_mapping parameters'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=_setup)])
