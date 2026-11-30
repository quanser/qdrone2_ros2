"""Run QD2_DroneStack_PID_2021a on the QDrone 2 with a ROS 2 node in place of the Simulink mission server.

What this launch does (all on the drone, workspace sourced, quarc_target_manager running):
  1. Starts qdrone2_hardware_node. It listens on `uri` (default tcpip://localhost:18001) and
     forwards the mission server topics to the model.
  2. Waits `model_start_delay` seconds, stops any copy of the model that is still running
     (quarc_run -q), then loads and runs the model (quarc_run -r) with -URI_Host <uri>, so the
     model's Stream Client connects to the node.
  3. On exit (Ctrl-C), if stop_model_on_exit is true, stops the model with quarc_run -q.

Why this order: the model stops itself if it cannot reach its stream server within about 3 s
of starting (communication issue in IDLE -> EMERGENCY STOP -> DISABLE). The node therefore
has to be listening first.

Ground station (start BEFORE this launch, the model stops itself in IDLE without mocap tracking):
  ros2 launch qdrone2_mission_server mission_server_launch.py tracker_name:=RigidBody
  ros2 run qdrone2_mission_server circle_trajectory.py      # or any /mission/desired_pose publisher

Examples:
  ros2 launch qdrone2_hardware hardware.launch.py
  ros2 launch qdrone2_hardware hardware.launch.py tracker_name:=QDrone2
  ros2 launch qdrone2_hardware hardware.launch.py start_model:=false    # model started from Simulink / by hand
  ros2 launch qdrone2_hardware hardware.launch.py stop_model_on_exit:=false

WARNING: stopping the model cuts the motors. Land and disarm before Ctrl-C. Even with
stop_model_on_exit:=false the model loses its stream link when the node exits and goes to its
EMERGENCY STOP state (throttle ramps to zero), then stops itself.

Works on ROS 2 Eloquent (node_executable / node_name) and Foxy+ (executable / name).
"""
import inspect
import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnShutdown
from launch_ros.actions import Node

PACKAGE = 'qdrone2_hardware'
# quarc_run identifies a running model by its name (no extension) for -q (stop) ...
MODEL_NAME = 'QD2_DroneStack_PID_2021a'
# ... and loads it from the file built for the QDrone 2 target (quarc_linux_qdrone2.tlc).
MODEL_FILE = MODEL_NAME + '.rt-linux_qdrone2'


def _node(**kw):
    """Create a launch_ros Node on any ROS 2 version.

    Eloquent names the arguments node_executable / node_name; Foxy and later use executable /
    name. The new names are renamed when the installed launch_ros does not know them.
    """
    sig = inspect.signature(Node.__init__).parameters
    for new, old in (('executable', 'node_executable'), ('name', 'node_name')):
        if new not in sig and new in kw:
            kw[old] = kw.pop(new)
    return Node(**kw)


def _true(s):
    """Launch arguments are strings: accept 1 / true / yes / on (any case) as true."""
    return str(s).strip().lower() in ('1', 'true', 'yes', 'on')


def _stop_cmd(target_uri):
    """Shell command that stops the model on the QUARC target manager at target_uri."""
    return 'quarc_run -q -t %s %s' % (target_uri, MODEL_NAME)


def _override_file(node_name, params):
    """Write parameter overrides as a ROS 2 parameter file and return its path.

    `params` uses dotted names ('topics.pose'); they are written as nested YAML
    (topics: {pose: ...}), the form every ROS 2 version reads, including Eloquent, where
    dotted keys passed in a launch dictionary are not reliably applied.
    """
    import tempfile
    import yaml
    tree = {}
    for key, value in params.items():
        d = tree
        parts = key.split('.')
        for part in parts[:-1]:
            d = d.setdefault(part, {})
        d[parts[-1]] = value
    fd, path = tempfile.mkstemp(prefix=node_name + '_overrides_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump({node_name: {'ros__parameters': tree}}, f, default_flow_style=False)
    return path


def _setup(context):
    """Build the node and (optionally) the delayed model start from the resolved arguments.

    Runs inside an OpaqueFunction so the argument values are available as plain strings and the
    model file can be checked before anything is started.
    """
    a = context.launch_configurations
    uri = a['uri'].strip()
    target = a['target_uri'].strip()
    tracker = a['tracker_name'].strip()
    actions = []

    # ---------------------------------------------------------------- the ROS node
    # Parameters: the YAML file first, then overrides from the launch arguments (later files
    # win). The pose topics follow the vrpn_server.py naming: /mission/mocap/<tracker>/...
    pose_topic = '/mission/mocap/%s/pose_6dof' % tracker
    track_topic = '/mission/mocap/%s/is_tracking' % tracker
    params = [os.path.expanduser(a['params_file']), _override_file('qdrone2_hardware', {
        'uri': uri,
        'topics.pose': pose_topic,
        'topics.is_tracking': track_topic,
    })]
    actions.append(LogInfo(msg='mocap topics: %s, %s (tracker_name:=%s must match the vrpn_server tracker)'
                               % (pose_topic, track_topic, tracker)))
    actions.append(_node(package=PACKAGE, executable='qdrone2_hardware_node', name='qdrone2_hardware',
                         output='screen', emulate_tty=True, parameters=params))

    # ---------------------------------------------------------------- the RT model
    if _true(a['start_model']):
        # Refuse to continue without the real executable (rt/ ships only a placeholder note),
        # so a missing build is reported here instead of as a quarc_run error later.
        mf = os.path.expanduser(a['model_file'])
        if not os.path.isfile(mf):
            raise RuntimeError(
                'model executable %s not found. Build QD2_DroneStack_PID_2021a.slx for the QDrone 2 target '
                '(quarc_linux_qdrone2.tlc) and copy %s into rt/ (see rt/README.md), or pass model_file:=..., '
                'or start_model:=false' % (mf, MODEL_FILE))
        # One shell command, two steps:
        #   quarc_run -q ...   stop a copy left running by an earlier session (output discarded,
        #                      it fails harmlessly when nothing is running)
        #   quarc_run -r ...   load and run the model on the local target manager (-t)
        #       -d %d, -uri tcpip://%m:17001
        #                      directory and external-mode URI options (quarc_run expands the
        #                      %d / %m placeholders)
        #       -URI_Host <uri>         model argument read by Communication/Model Argument: the
        #                               address the model's Stream Client connects to
        # -URI_Host replaces the model's built-in default (tcpip://192.168.2.12:18001, the
        # ground station in the Simulink setup).
        cmd = ('{stop} > /dev/null 2>&1; quarc_run -r -t {t} {f} -d %d -uri tcpip://%m:17001 -URI_Host {u}'
               .format(stop=_stop_cmd(target), t=target, f=mf, u=uri))
        # Delay so the node is already listening when the model starts (see module docstring).
        delay = float(a['model_start_delay'])
        actions.append(TimerAction(period=delay, actions=[
            LogInfo(msg='starting %s on %s (-URI_Host %s)' % (MODEL_NAME, target, uri)),
            ExecuteProcess(cmd=[cmd], shell=True, name=MODEL_NAME, output='screen'),
        ]))
        msg = 'RT model: %s, started %.1f s after the node' % (mf, delay)
    else:
        msg = 'RT model: not started here (start_model:=false); run it with -URI_Host %s' % uri
    return [LogInfo(msg=msg)] + actions


def _shutdown(context):
    """On launch shutdown (Ctrl-C), stop the model if this launch started it and stopping is enabled.

    quarc_run returns quickly, so it runs synchronously here; subprocess.call keeps Python 3.6
    (the drone's version) compatible. Stopping the model cuts the motors immediately.
    """
    a = context.launch_configurations
    if _true(a['start_model']) and _true(a['stop_model_on_exit']):
        subprocess.call(_stop_cmd(a['target_uri'].strip()), shell=True,
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)   # Python 3.6: no capture_output
        return [LogInfo(msg='model %s stopped' % MODEL_NAME)]
    return [LogInfo(msg='model %s not stopped by the launch. Stop it by hand: %s'
                        % (MODEL_NAME, _stop_cmd(a['target_uri'].strip())))]


def generate_launch_description():
    share = get_package_share_directory(PACKAGE)
    return LaunchDescription([
        # Stream address. The node listens on it and the model receives it as -URI_Host.
        DeclareLaunchArgument('uri', default_value='tcpip://localhost:18001',
                              description='stream URI the node listens on and the model connects to (-URI_Host)'),
        # false: only the node starts; run the model yourself (Simulink external mode or quarc_run)
        # with -URI_Host set to `uri`.
        DeclareLaunchArgument('start_model', default_value='true', description='start the RT model with quarc_run'),
        # Default: the copy installed from rt/ by colcon.
        DeclareLaunchArgument('model_file', default_value=os.path.join(share, 'rt', MODEL_FILE)),
        # QUARC target manager on the drone (quarc_target_manager service).
        DeclareLaunchArgument('target_uri', default_value='tcpip://localhost:17000',
                              description='QUARC target manager on the drone'),
        DeclareLaunchArgument('model_start_delay', default_value='2.0',
                              description='s between the node start and the model start'),
        DeclareLaunchArgument('stop_model_on_exit', default_value='true',
                              description='quarc_run -q when the launch exits (cuts the motors)'),
        # vrpn_server.py tracker name; selects /mission/mocap/<tracker_name>/pose_6dof and /is_tracking.
        DeclareLaunchArgument('tracker_name', default_value='RigidBody', description='vrpn_server tracker name'),
        # Node parameters (watchdogs, safety limits, topics); see config/hardware.yaml.
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'hardware.yaml')),
        OpaqueFunction(function=_setup),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=_shutdown)])),
    ])
