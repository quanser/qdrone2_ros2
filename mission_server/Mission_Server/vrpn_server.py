#!/usr/bin/env python3
"""
vrpn_server node
================

ROS 2 port of the "Localization Data Server (VRPN)" and "Measurement
Conditioning" subsystems found in rt_models/QD2_MissionCtrl_2021a.slx
(MISSION CONTROL QDRONE POSITION CONTROL).

The node connects to a VRPN server (OptiTrack Motive, VICON Tracker,
Qualisys QTM, PhaseSpace, ...) with ``quanser.devices.VRPNClient`` (Python
wrapper of the Quanser Devices C API), converts each tracker from the VRPN
measurement frame into the Research Studio Frame (RSF) using the mapping of
the selected motion capture system, and publishes the 6 DOF pose
(x, y, z, roll, pitch, yaw) and the tracking status of every tracked object.

Motion capture system mapping (``motion_capture_system`` parameter)
-------------------------------------------------------------------
Taken from the For Each subsystem "Convention Correction: Motive Frame to
Research Studio Frame".  Three frames are involved:

  TNF  Tool Native Frame       frame the mocap software measures in
  VF   VRPN Measurement Frame  frame of the data streamed over VRPN
  RSF  Research Studio Frame   frame used by all Quanser example models

  R_Tool : columns are the TNF basis vectors expressed in the RSF
  R_VRPN : columns are the VF  basis vectors expressed in the TNF

  index  system        R_Tool                     R_VRPN
  0      Generic       I                          I
  1      OptiTrack     [0 0 -1; -1 0 0; 0 1 0]    I
  2      VICON         I                          I
  3      Qualisys      I                          [0 0 1; 1 0 0; 0 1 0]
  4      PhaseSpace    [0 0 1; 1 0 0; 0 1 0]      I
  other  Generic (Multiport Switch default port)

  VF_R_RSF = R_Tool * R_VRPN
  xyz_RSF  = VF_R_RSF * xyz_VF
  R_RSF    = VF_R_RSF * R(q_VF) * R_Tool'
  [roll, pitch, yaw] = Euler angles of R_RSF, relative Z-Y-X

Measurement conditioning (``apply_conditioning`` parameter, default true)
------------------------------------------------------------------------
  z      -= height_offset (0.07 m, rigid body reference above the ground)
  x, y, z saturated to [-2, 2] x [-2, 2] x [0, 5] m
  yaw     unwrapped (continuous across +/- pi)

Topics, for every tracker ``<name>`` (``<name>`` sanitised for ROS):
  <name>/pose          geometry_msgs/PoseStamped        RSF pose (frame_id param)
  <name>/pose_6dof     std_msgs/Float64MultiArray       [x, y, z, roll, pitch, yaw]  (m, rad)
  <name>/is_tracking   std_msgs/Bool                    tracked object status
  <name>/status        std_msgs/String                  see "Tracker status" below
and for the server:
  server_status        std_msgs/String                  see "Server status" below

Server status (logged on every change and in the periodic summary):
  UNREACHABLE       the host could not be resolved or did not answer on the port
  NO_VRPN_SERVER    the host answered but nothing listens on the VRPN port
                    (server not running, VRPN streaming disabled, wrong port)
  REACHABLE         the VRPN port is open, but no tracker has sent data yet
  STREAMING         at least one tracker is sending data
  CLIENT_ERROR      the Quanser VRPN client could not be opened / read
The reachability probe is a TCP connect to host:port (VRPN servers listen on
TCP and UDP on the same port). It is a diagnostic only: data arriving always
wins, so a server that only answers over UDP still shows STREAMING.

Tracker status: VRPN has no "unknown tracker" reply; a server simply never
sends data for a name it does not have. So, per tracker:
  WAITING       connected, no data yet, still within ``tracker_discovery_timeout``
  NOT_FOUND     no data for ``tracker_discovery_timeout`` seconds: the name is not
                defined on the server (names are case sensitive), or the rigid
                body exists but is not visible / not enabled for streaming
  TRACKING      new samples are arriving within ``tracking_timeout`` seconds
  LOST          the tracker was found earlier but has stopped sending data
                (occluded, out of the volume, disabled)
  DISCONNECTED  no VRPN client (see server status)
The model uses the VRPN "new data" flag directly as isTracking; is_tracking is
true only in TRACKING.

Parameters:
  server_address         VRPN server "host:port" (default localhost:3883)
  motion_capture_system  0..4 or name: generic, optitrack, vicon, qualisys,
                         phasespace (default 0 / generic, as in the model)
  tracker_names          VRPN tracker names (default ['RigidBody'], Motive)
  tracker_sensors        Sensor index to read for each tracker (default 0)
  rate_hz                Read rate (default 62.5 Hz = model step 1 ms x 16)
  frame_id               frame_id of the published poses (default 'rsf')
  quaternion_order       Element order of VRPNTrackerMeasurements.quat:
                         'wxyz' (Hamilton, QUARC default) or 'xyzw' (JPL)
  tracking_timeout       Seconds without new data before LOST (default 0.1)
  tracker_discovery_timeout  Seconds without any data before NOT_FOUND (default 3.0)
  status_period          Seconds between status summaries in the log, 0 = off (5.0)
  probe_timeout          Timeout of the TCP reachability probe (default 1.0 s)
  diagnose_not_found     When a tracker is NOT_FOUND, ask the server directly (vrpn_probe)
                         which devices it publishes and whether they stream (default true)
  apply_conditioning     Apply the model's Measurement Conditioning (true)
  height_offset          Rigid body reference height (default 0.07 m)
  position_lower_limits  [-2.0, -2.0, 0.0]
  position_upper_limits  [ 2.0,  2.0, 5.0]

Structure of this file:
  * module level constants and helpers: motion capture system table, quaternion / rotation / Euler
    conversions, the VF -> RSF convention correction and the yaw unwrapper;
  * VrpnServerNode: a single ROS 2 timer (_step) polls the Quanser VRPN client at rate_hz, converts and
    publishes every tracker, keeps the per tracker and server status up to date and logs a periodic
    summary. The only other thread is the optional vrpn_probe diagnosis (see _start_diagnosis).
"""

import array
import math
import re
import socket
import threading
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, Float64MultiArray, MultiArrayDimension, String

from quanser.devices import VRPNClient, VRPNTrackerMeasurements

# vrpn_probe is optional: it is only used to diagnose trackers that stay NOT_FOUND. When it is missing,
# the node works normally and simply skips that diagnosis.
try:  # installed next to this script (lib/qdrone2_mission_server)
    import vrpn_probe
except ImportError:  # pragma: no cover
    vrpn_probe = None


# --------------------------------------------------------------------------
# Motion capture system mapping (from QD2_MissionCtrl_2021a.slx)
# --------------------------------------------------------------------------
_I3 = np.eye(3)

# R_Tool: columns are the basis vectors of the TNF expressed in the RSF
R_TOOL_OPTITRACK = np.array([[0.0, 0.0, -1.0],
                             [-1.0, 0.0, 0.0],
                             [0.0, 1.0, 0.0]])
R_TOOL_PHASESPACE = np.array([[0.0, 0.0, 1.0],
                              [1.0, 0.0, 0.0],
                              [0.0, 1.0, 0.0]])
# R_VRPN: columns are the basis vectors of the VF expressed in the TNF
# (model value: [0 1 0; 0 0 1; 1 0 0]')
R_VRPN_QUALISYS = np.array([[0.0, 1.0, 0.0],
                            [0.0, 0.0, 1.0],
                            [1.0, 0.0, 0.0]]).T

# Index -> mapping table, same order as the Multiport Switch ports of the Simulink model. VICON already
# streams in a z-up frame that matches the RSF, so it uses identities like Generic.
MOCAP_SYSTEMS = {
    0: {'name': 'generic', 'R_Tool': _I3, 'R_VRPN': _I3},
    1: {'name': 'optitrack', 'R_Tool': R_TOOL_OPTITRACK, 'R_VRPN': _I3},
    2: {'name': 'vicon', 'R_Tool': _I3, 'R_VRPN': _I3},
    3: {'name': 'qualisys', 'R_Tool': _I3, 'R_VRPN': R_VRPN_QUALISYS},
    4: {'name': 'phasespace', 'R_Tool': R_TOOL_PHASESPACE, 'R_VRPN': _I3},
}
# Lower case names accepted by the motion_capture_system parameter, mapped to the table index above.
MOCAP_ALIASES = {
    'generic': 0, 'default': 0, 'none': 0,
    'optitrack': 1, 'motive': 1,
    'vicon': 2,
    'qualisys': 3, 'qtm': 3,
    'phasespace': 4, 'phase_space': 4, 'phase space': 4,
}


def resolve_mocap_system(value):
    """Return (index, entry) for an int index or a system name.

    Unknown indices fall back to Generic, like the Multiport Switch
    default data port in the model.

    Args:
        value: int index (0..4), or a string holding either a number ('3') or a name / alias from
            MOCAP_ALIASES (case insensitive, surrounding spaces ignored).

    Returns:
        (idx, entry) where idx is the resolved integer (kept even when it is unknown, for logging) and
        entry is the MOCAP_SYSTEMS dict with keys 'name', 'R_Tool' and 'R_VRPN'.

    Raises:
        ValueError: the string is neither a number nor a known name.
    """
    if isinstance(value, str):
        key = value.strip().lower()
        # Numeric strings (also negative ones) are treated as indices; ROS launch files often pass
        # parameters as strings.
        if key.lstrip('-').isdigit():
            idx = int(key)
        elif key in MOCAP_ALIASES:
            idx = MOCAP_ALIASES[key]
        else:
            raise ValueError(
                f"Unknown motion capture system '{value}'. "
                f"Use 0-4 or one of {sorted(set(MOCAP_ALIASES))}")
    else:
        idx = int(value)
    return idx, MOCAP_SYSTEMS.get(idx, MOCAP_SYSTEMS[0])


# --------------------------------------------------------------------------
# Math helpers (QUARC quaternion / Euler conventions)
# --------------------------------------------------------------------------
def quat_wxyz_to_rot(q):
    """Hamilton quaternion [w, x, y, z] -> rotation matrix (normalised).

    The quaternion is normalised first, so slightly non-unit input from the mocap stream is accepted.
    The returned 3x3 matrix maps body coordinates into the reference frame (active rotation,
    v_ref = R @ v_body). A zero quaternion (no valid data) gives the identity.
    """
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        return np.eye(3)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_euler_zyx(R):
    """Relative Z-Y-X Euler angles, returned as (roll, pitch, yaw).

    Convention: R = Rz(yaw) @ Ry(pitch) @ Rx(roll) (yaw about z first, then pitch about the new y, then
    roll about the new x). All angles in rad: yaw and roll in (-pi, pi], pitch in [-pi/2, pi/2].
    Near pitch = +/-pi/2 (gimbal lock) yaw and roll are not separable; this is not handled specially.
    """
    # Read the angles from the first column (yaw, pitch) and the last row (roll) of
    # Rz(yaw) Ry(pitch) Rx(roll). hypot() keeps pitch well conditioned instead of using asin(-R[2, 0]).
    yaw = math.atan2(R[1, 0], R[0, 0])
    pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
    roll = math.atan2(R[2, 1], R[2, 2])
    return roll, pitch, yaw


def rot_to_quat_xyzw(R):
    """Rotation matrix -> quaternion (x, y, z, w) for geometry_msgs.

    Standard Shepperd style conversion: the branch is chosen by the largest of the trace and the
    diagonal elements, so the square root argument is never small and the division stays well
    conditioned. The result is a unit Hamilton quaternion in ROS element order (x, y, z, w).
    """
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    # Case 1: trace positive, w is the largest component.
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    # Cases 2 to 4: x, y or z is the largest component (largest diagonal element).
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return x, y, z, w


def vf_to_rsf(xyz_vf, q_vf_wxyz, R_tool, R_vrpn):
    """Convention correction from the VRPN frame to the Research Studio Frame.

    Returns (xyz_rsf [3], R_rsf [3x3], (roll, pitch, yaw)).

    Args:
        xyz_vf: position [x, y, z] of the rigid body in the VRPN measurement frame (m).
        q_vf_wxyz: orientation as a Hamilton quaternion [w, x, y, z] in the VRPN frame.
        R_tool: TNF -> RSF basis change (see MOCAP_SYSTEMS).
        R_vrpn: VF -> TNF basis change (see MOCAP_SYSTEMS).

    Returns:
        xyz_rsf: position in the RSF (x, y on the floor, z up), metres.
        R_rsf: body orientation in the RSF, mapping body axes (x forward, z up) to RSF axes.
        (roll, pitch, yaw): Z-Y-X Euler angles of R_rsf in rad (see rot_to_euler_zyx).
    """
    # Total basis change from the VRPN frame to the RSF.
    vf_R_rsf = R_tool @ R_vrpn
    xyz_rsf = vf_R_rsf @ np.asarray(xyz_vf, dtype=float)
    # Orientation: express the measured rotation in the RSF (left factor) and also re-express the body
    # axes, which the mocap software defines in its own tool convention, in the RSF convention (right
    # factor R_tool'), so that a level drone facing +x of the RSF gives R_rsf = I.
    R_rsf = vf_R_rsf @ quat_wxyz_to_rot(q_vf_wxyz) @ R_tool.T
    return xyz_rsf, R_rsf, rot_to_euler_zyx(R_rsf)


class YawUnwrapper:
    """QUARC 'Inverse Modulus' (modulus 2*pi): makes yaw continuous.

    atan2 returns yaw wrapped to (-pi, pi]. When consecutive raw samples jump by more than pi, the
    jump is assumed to be a wrap and a multiple of 2*pi is accumulated in an offset, so the output keeps
    counting turns (for example 3.1 -> -3.1 rad becomes 3.1 -> 3.18 rad). This assumes the true yaw
    changes by less than pi between two samples. One instance is kept per tracker.
    """

    def __init__(self):
        """Start with no previous sample and zero offset (the first output equals the input)."""
        self._prev = None
        self._offset = 0.0

    def __call__(self, yaw):
        """Return the unwrapped yaw (rad) for a new raw yaw sample in (-pi, pi]."""
        if self._prev is not None:
            d = yaw - self._prev
            if d > math.pi:
                self._offset -= 2.0 * math.pi
            elif d < -math.pi:
                self._offset += 2.0 * math.pi
        self._prev = yaw
        return yaw + self._offset


# --------------------------------------------------------------------------
# Node
# --------------------------------------------------------------------------
class VrpnServerNode(Node):
    """ROS 2 node that reads VRPN trackers and publishes their RSF pose and status.

    See the module docstring for topics, parameters and the status values. Everything except the
    vrpn_probe diagnosis runs in the timer callback _step on the executor thread.
    """

    def __init__(self):
        """Declare and read the parameters, create the publishers, probe the server and open the client."""
        super().__init__('vrpn_server')

        def desc(text):
            return ParameterDescriptor(description=text)

        self.declare_parameter('server_address', 'localhost:3883',
                               desc('VRPN server network address host:port'))
        self.declare_parameter('motion_capture_system', 0,
                               desc('0 generic, 1 optitrack, 2 vicon, 3 qualisys, '
                                    '4 phasespace (index or name)'))
        self.declare_parameter('tracker_names', ['RigidBody'],
                               desc('VRPN tracker names to read'))
        self.declare_parameter('tracker_sensors', [0],
                               desc('Sensor index to read for each tracker'))
        self.declare_parameter('rate_hz', 62.5, desc('Read rate'))
        self.declare_parameter('frame_id', 'rsf', desc('frame_id of the published poses'))
        self.declare_parameter('quaternion_order', 'wxyz',
                               desc("Order of VRPNTrackerMeasurements.quat: 'wxyz' or 'xyzw'"))
        self.declare_parameter('tracking_timeout', 0.1,
                               desc('Seconds without new data before a tracker is LOST'))
        self.declare_parameter('tracker_discovery_timeout', 3.0,
                               desc('Seconds without any data before a tracker is reported NOT_FOUND'))
        self.declare_parameter('status_period', 5.0,
                               desc('Seconds between status summaries in the log (0 = off)'))
        self.declare_parameter('probe_timeout', 1.0,
                               desc('Timeout of the TCP reachability probe of the VRPN server (s)'))
        self.declare_parameter('diagnose_not_found', True,
                               desc('Run vrpn_probe when a tracker is NOT_FOUND to list the server devices'))
        self.declare_parameter('apply_conditioning', True,
                               desc("Apply the model's Measurement Conditioning"))
        self.declare_parameter('height_offset', 0.07,
                               desc('Rigid body reference height above the ground (m)'))
        self.declare_parameter('position_lower_limits', [-2.0, -2.0, 0.0],
                               desc('Lower saturation limits for x, y, z (m)'))
        self.declare_parameter('position_upper_limits', [2.0, 2.0, 5.0],
                               desc('Upper saturation limits for x, y, z (m)'))

        gp = self.get_parameter
        self.server_address = gp('server_address').value
        self.host, self.port = self._split_address(self.server_address)
        self.mocap_index, mocap = resolve_mocap_system(gp('motion_capture_system').value)
        self.mocap_name = mocap['name']
        self.R_tool = mocap['R_Tool']
        self.R_vrpn = mocap['R_VRPN']

        self.tracker_names = list(gp('tracker_names').value)
        # tracker_sensors may be shorter than tracker_names: pad it by repeating the last value (or 0 if
        # empty), then trim it to one sensor index per tracker.
        sensors = list(gp('tracker_sensors').value)
        if len(sensors) < len(self.tracker_names):
            sensors += [sensors[-1] if sensors else 0] * (len(self.tracker_names) - len(sensors))
        self.tracker_sensors = [int(s) for s in sensors[:len(self.tracker_names)]]

        rate_hz = float(gp('rate_hz').value)
        self.frame_id = gp('frame_id').value
        order = gp('quaternion_order').value.lower()
        if order not in ('wxyz', 'xyzw'):
            raise ValueError("quaternion_order must be 'wxyz' or 'xyzw'")
        # True when the client delivers [x, y, z, w]; _process then reorders to [w, x, y, z].
        self.quat_is_jpl = order == 'xyzw'
        self.tracking_timeout = float(gp('tracking_timeout').value)
        self.discovery_timeout = float(gp('tracker_discovery_timeout').value)
        self.status_period = float(gp('status_period').value)
        self.probe_timeout = float(gp('probe_timeout').value)
        self.diagnose = bool(gp('diagnose_not_found').value)
        # The vrpn_probe diagnosis runs at most once per node lifetime, in a background thread.
        self._diag_thread = None
        self._diag_done = False
        self.apply_conditioning = bool(gp('apply_conditioning').value)
        self.height_offset = float(gp('height_offset').value)
        self.pos_lo = np.array(gp('position_lower_limits').value, dtype=float)
        self.pos_hi = np.array(gp('position_upper_limits').value, dtype=float)

        # Per-tracker state and publishers
        # 'last_new' / 'first_new' are time.monotonic() stamps of the latest / first sample with the VRPN
        # "new data" flag set (None = never). 'pose6' is the last published [x, y, z, roll, pitch, yaw].
        self.trackers = []
        for name, sensor in zip(self.tracker_names, self.tracker_sensors):
            # Mocap names may contain spaces, dashes, etc. ROS topic names only allow letters, digits and
            # underscores and must not start with a digit, so the name is sanitised for the topic.
            topic = re.sub(r'[^A-Za-z0-9_]', '_', name)
            if not topic or topic[0].isdigit():
                topic = 't_' + topic
            self.trackers.append({
                'name': name,
                'sensor': sensor,
                'topic': topic,
                'last_new': None,
                'first_new': None,
                'status': None,
                'samples': 0,          # samples since the last summary
                'unwrap': YawUnwrapper(),
                'pose6': None,
                'pub_pose': self.create_publisher(PoseStamped, f'{topic}/pose', 10),
                'pub_6dof': self.create_publisher(Float64MultiArray, f'{topic}/pose_6dof', 10),
                'pub_track': self.create_publisher(Bool, f'{topic}/is_tracking', 10),
                'pub_status': self.create_publisher(String, f'{topic}/status', 10),
            })
        self.pub_server_status = self.create_publisher(String, 'server_status', 10)

        self.get_logger().info(
            f"vrpn_server: server {self.server_address}, motion capture system "
            f"{self.mocap_index} ({self.mocap_name}), {rate_hz:g} Hz, trackers: "
            + ', '.join(f"'{n}' (sensor {s})" for n, s in zip(self.tracker_names, self.tracker_sensors)))

        self.client = None
        self.measurements = []
        self.server_status = None
        self.server_detail = ''
        self.connected_at = None       # monotonic time the client was opened
        self.last_probe = None
        self.last_connect_attempt = None
        self.last_summary = time.monotonic()
        self.any_data = False

        # Check the network first so that the log explains a failure before the client is opened.
        self._probe(log_always=True)
        self._connect()

        self.timer = self.create_timer(1.0 / rate_hz, self._step)

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _split_address(address):
        """Split a VRPN address into (host, port) for the TCP reachability probe.

        Accepts 'host', 'host:port', 'tcp://host:port', 'Tracker0@host:port' and '[ipv6]:port'.
        A missing or invalid port gives the VRPN default 3883; an empty host gives 'localhost'.
        The full original string is still what is passed to the Quanser client.
        """
        a = address.strip()
        for prefix in ('tcpip://', 'udp://', 'tcp://'):
            if a.lower().startswith(prefix):
                a = a[len(prefix):]
        if '@' in a:                      # Tracker0@host:port form
            a = a.split('@', 1)[1]
        if a.startswith('['):              # [ipv6]:port
            host, _, rest = a[1:].partition(']')
            port = rest.lstrip(':')
        elif a.count(':') == 1:
            host, port = a.split(':')
        else:
            # No port, or a bare IPv6 address with several ':' (taken as host only).
            host, port = a, ''
        try:
            port = int(port) if port else 3883
        except ValueError:
            port = 3883
        return host or 'localhost', port

    def _set_server_status(self, status, detail, level='info'):
        """Store the server status and detail text; log only when the status value changes.

        level selects the logger method ('info', 'warn' or 'error'). The status is published on
        server_status every step by _step.
        """
        changed = status != self.server_status
        self.server_status, self.server_detail = status, detail
        if changed:
            log = {'info': self.get_logger().info, 'warn': self.get_logger().warn,
                   'error': self.get_logger().error}[level]
            log(f'VRPN server {self.host}:{self.port}: {status} - {detail}')

    def _probe(self, log_always=False):
        """TCP reachability check of host:port. Diagnostic only.

        Resolves the host and opens (then immediately closes) a TCP connection with probe_timeout.
        The outcome is mapped to UNREACHABLE (DNS failure, timeout, other socket error), NO_VRPN_SERVER
        (connection refused) or REACHABLE. A STREAMING or CLIENT_ERROR status is not overwritten by a
        successful probe, because data arriving (or a client failure) is more informative.
        This call blocks the timer callback for up to probe_timeout seconds.

        Args:
            log_always: when the server is already STREAMING, still log that it is reachable.

        Returns:
            True when the TCP connection succeeded.
        """
        self.last_probe = time.monotonic()
        try:
            addr = socket.gethostbyname(self.host)
        except OSError as exc:
            self._set_server_status('UNREACHABLE', f"cannot resolve host '{self.host}' ({exc})", 'error')
            return False
        try:
            with socket.create_connection((addr, self.port), timeout=self.probe_timeout):
                pass
        except ConnectionRefusedError:
            self._set_server_status(
                'NO_VRPN_SERVER',
                f'host {addr} answered but nothing is listening on port {self.port}: start the '
                'VRPN server / enable VRPN streaming in the mocap software, or check the port', 'error')
            return False
        except socket.timeout:
            self._set_server_status(
                'UNREACHABLE',
                f'no answer from {addr}:{self.port} within {self.probe_timeout:g} s: check the '
                'IP address, network/Wi-Fi and the firewall on the mocap PC', 'error')
            return False
        except OSError as exc:
            self._set_server_status('UNREACHABLE', f'{addr}:{self.port} unreachable ({exc})', 'error')
            return False
        if self.server_status == 'CLIENT_ERROR' and self.client is None:
            pass  # keep reporting the client error; the network itself is fine
        elif self.server_status != 'STREAMING':
            self._set_server_status(
                'REACHABLE', f'VRPN port open on {addr}:{self.port}, waiting for tracker data')
        elif log_always:
            self.get_logger().info(f'VRPN server {self.host}:{self.port} reachable')
        return True

    # ------------------------------------------------------------------ VRPN
    def _connect(self):
        """Open the Quanser VRPN client for all trackers.

        Only tracker devices are opened (analog, button and dial devices are None). On failure the
        status becomes CLIENT_ERROR and _step retries every 2 s. On success one
        VRPNTrackerMeasurements buffer is allocated per tracker and the discovery timers restart.
        """
        self.last_connect_attempt = time.monotonic()
        try:
            client = VRPNClient()
            # Number of sensors to allocate per tracker: enough to include the requested sensor index.
            num_sensors = array.array('I', [s + 1 for s in self.tracker_sensors])
            client.open(self.server_address,
                        None, None,          # analog devices, channels
                        None, None,          # button devices, buttons
                        None, None,          # dial devices, channels
                        self.tracker_names, num_sensors)
            # Select, for each tracker, the single sensor whose measurement read() fills in.
            client.initialize(None, None, None, [[s] for s in self.tracker_sensors])
            self.client = client
            self.measurements = [VRPNTrackerMeasurements() for _ in self.tracker_names]
            self.connected_at = time.monotonic()
            for trk in self.trackers:
                trk['first_new'] = trk['last_new'] = None
            self.get_logger().info(
                f'VRPN client opened for {self.server_address}; waiting up to '
                f'{self.discovery_timeout:g} s for data from each tracker')
        except Exception as exc:  # noqa: BLE001  (Quanser raises DeviceError)
            self.client = None
            self.connected_at = None
            self._set_server_status('CLIENT_ERROR', f'could not open the VRPN client: {exc}. Retrying every 2 s',
                                    'error')

    def _disconnect(self):
        """Close the VRPN client (errors ignored) and mark the node as disconnected."""
        if self.client is not None:
            try:
                self.client.close()
            except Exception:  # noqa: BLE001
                pass
        self.client = None
        self.connected_at = None

    # ------------------------------------------------------------------ status
    def _tracker_status(self, trk, t_mono):
        """Return the status string of one tracker at monotonic time t_mono (s).

        DISCONNECTED without a client; WAITING / NOT_FOUND if no sample has ever arrived since the
        client was opened (split by discovery_timeout); TRACKING / LOST otherwise (split by
        tracking_timeout since the last new sample).
        """
        if self.client is None:
            return 'DISCONNECTED'
        if trk['last_new'] is None:
            waited = t_mono - (self.connected_at or t_mono)
            return 'WAITING' if waited < self.discovery_timeout else 'NOT_FOUND'
        if (t_mono - trk['last_new']) <= self.tracking_timeout:
            return 'TRACKING'
        return 'LOST'

    def _announce(self, trk, status, t_mono):
        """Log a tracker status transition with a human readable explanation.

        Called by _step only when the status changes. For NOT_FOUND the hint depends on what else is
        known (other trackers streaming, server reachable or not) and the vrpn_probe diagnosis is
        started. t_mono is unused but kept for a uniform signature.
        """
        name = f"tracker '{trk['name']}' (sensor {trk['sensor']})"
        log = self.get_logger()
        if status == 'TRACKING':
            # First data after (re)connecting: report it as FOUND with the first pose, so a wrong frame
            # or offset is visible immediately. Coming back from LOST is just "TRACKING again".
            if trk['status'] in (None, 'WAITING', 'NOT_FOUND', 'DISCONNECTED'):
                p = trk['pose6']
                log.info(f'{name}: FOUND, receiving data. Pose [x y z] = '
                         f'[{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}] m, yaw {math.degrees(p[5]):.1f} deg '
                         f"-> topics {trk['topic']}/...")
            else:
                log.info(f'{name}: TRACKING again')
        elif status == 'NOT_FOUND':
            others = [o['name'] for o in self.trackers if o['last_new'] is not None]
            if others:
                hint = (f'The server is streaming {others}, so the connection works: check that '
                        f"'{trk['name']}' matches the rigid body name exactly (case sensitive) and "
                        'that the rigid body is enabled')
            elif self.server_status in ('REACHABLE', 'STREAMING'):
                hint = ('The VRPN port is open but no tracker sends data: check the rigid body name '
                        '(case sensitive), that it is enabled and visible to the cameras, and that '
                        'VRPN streaming is on in the mocap software')
            else:
                hint = f'The server itself is {self.server_status}: {self.server_detail}'
            log.warn(f'{name}: NOT FOUND - no data after {self.discovery_timeout:g} s. {hint}')
            self._start_diagnosis()
        elif status == 'LOST':
            log.warn(f'{name}: LOST - was found, but no new data for more than '
                     f'{self.tracking_timeout:g} s (occluded, out of the volume or disabled)')
        elif status == 'WAITING':
            log.info(f'{name}: requested from the server, waiting for data')

    # ------------------------------------------------------------------ diagnosis
    def _start_diagnosis(self):
        """Start the one-shot vrpn_probe diagnosis in a daemon thread, if enabled and not done yet.

        The probe listens to the server for about 2 s, which would stall the timer callback, so it runs
        in its own thread. No lock is used: the thread only reads tracker_names / trackers (whose
        'last_new' fields may be updated concurrently by _step, a benign race for logging) and writes
        _diag_done / _diag_thread, which _step only reads through this method.
        """
        if not self.diagnose or self._diag_done or self._diag_thread is not None:
            return
        if vrpn_probe is None:
            self._diag_done = True
            self.get_logger().warn('vrpn_probe.py is not installed next to vrpn_server.py; '
                                   'skipping the server device listing')
            return
        self.get_logger().info(
            f'Asking {self.host}:{self.port} directly which devices it publishes (vrpn_probe, ~2 s)...')
        self._diag_thread = threading.Thread(target=self._run_diagnosis, daemon=True)
        self._diag_thread.start()

    def _run_diagnosis(self):
        """Thread body: run vrpn_probe, log its report and a specific hint for every missing tracker.

        For each tracker that never delivered data, the device list the server advertises tells which
        case applies: name not published, published but silent, wrong sensor index, or streaming to the
        probe but not to the Quanser client (a network / firewall problem on the return path).
        """
        log = self.get_logger()
        try:
            res = vrpn_probe.probe(self.host, self.port, listen_time=2.0,
                                   connect_timeout=max(1.0, self.probe_timeout))
            for line in vrpn_probe.format_report(res, self.tracker_names):
                log.info(line)
            if not res['ok']:
                return
            advertised = res['senders']
            for trk in self.trackers:
                if trk['last_new'] is not None:
                    continue
                n = trk['name']
                st = advertised.get(n)
                if st is None:
                    names = sorted(advertised) or ['(none)']
                    log.warn(f"'{n}' does not exist on the server. Devices it publishes: {names}. "
                             'Set tracker_names to one of them (exact spelling, case and spaces).')
                elif not st['messages']:
                    log.warn(f"'{n}' exists on the server but sends no data: the rigid body is not "
                             'tracked (not visible / disabled) or frame broadcasting is off in the '
                             'mocap software.')
                elif st['sensors'] and trk['sensor'] not in st['sensors']:
                    log.warn(f"'{n}' streams sensor(s) {sorted(st['sensors'])}, but sensor "
                             f"{trk['sensor']} was requested: fix tracker_sensors.")
                else:
                    log.warn(
                        f"'{n}' IS streaming from the server (the probe receives it over TCP), but the "
                        'Quanser VRPN client gets nothing. A normal VRPN client asks the server to open '
                        'a connection back to this computer, and that is failing. Check: '
                        '(1) the firewall on this computer allows incoming TCP/UDP from the mocap PC '
                        '(sudo ufw status); (2) this computer\'s hostname resolves to its network IP, '
                        'not 127.0.1.1 (getent hosts $(hostname); fix /etc/hosts); (3) the mocap PC '
                        'can ping this computer. You can also try server_address:=tcp://'
                        f'{self.host}:{self.port}')
        except Exception as exc:  # noqa: BLE001
            log.warn(f'vrpn_probe failed: {exc}')
        finally:
            self._diag_done = True
            self._diag_thread = None

    def _summary(self, t_mono):
        """Log one line with the server status and, per tracker, its status, sample rate and pose.

        The rate is the number of new samples since the previous summary divided by the elapsed time;
        the per tracker sample counters are reset here.
        """
        dt = max(1e-6, t_mono - self.last_summary)
        self.last_summary = t_mono
        parts = []
        for trk in self.trackers:
            rate = trk['samples'] / dt
            trk['samples'] = 0
            st = trk['status']
            if st == 'TRACKING':
                p = trk['pose6']
                parts.append(f"'{trk['name']}' TRACKING {rate:.0f} Hz "
                             f'[{p[0]:.2f} {p[1]:.2f} {p[2]:.2f}] m yaw {math.degrees(p[5]):.0f} deg')
            elif st == 'LOST':
                parts.append(f"'{trk['name']}' LOST for {t_mono - trk['last_new']:.1f} s")
            else:
                parts.append(f"'{trk['name']}' {st}")
        self.get_logger().info(f'[{self.server_status}] ' + ' | '.join(parts))

    # ------------------------------------------------------------------ loop
    def _step(self):
        """Timer callback at rate_hz: read VRPN, publish every tracker, update and publish the status.

        Two clocks are used: the ROS clock for message stamps, and time.monotonic() for all timeouts
        (not affected by sim time or system clock changes).
        """
        now = self.get_clock().now()
        t_mono = time.monotonic()

        # Reconnect at most every 2 s while there is no client, then read all trackers in one call.
        # The last argument (False) makes read() non-blocking; meas.new tells whether a sample is fresh.
        if self.client is None and (self.last_connect_attempt is None
                                    or t_mono - self.last_connect_attempt >= 2.0):
            self._connect()
        if self.client is not None:
            try:
                self.client.read(None, None, None, self.measurements, False)
            except Exception as exc:  # noqa: BLE001
                self._set_server_status('CLIENT_ERROR', f'VRPN read failed: {exc}. Reconnecting', 'error')
                self._disconnect()

        stamp = now.to_msg()
        streaming = False
        # Without a client there are no measurement buffers: iterate with None so that the status and
        # is_tracking topics are still published (DISCONNECTED / false).
        for trk, meas in zip(self.trackers, self.measurements or [None] * len(self.trackers)):
            if self.client is not None and meas is not None and meas.new:
                if trk['first_new'] is None:
                    trk['first_new'] = t_mono
                trk['last_new'] = t_mono
                trk['samples'] += 1
                trk['pose6'], R_rsf, xyz = self._process(trk, meas)
                self._publish_pose(trk, stamp, xyz, R_rsf)
            # The server counts as streaming if any tracker had data within the last second (or within
            # tracking_timeout if that is longer).
            if trk['last_new'] is not None and t_mono - trk['last_new'] <= max(1.0, self.tracking_timeout):
                streaming = True

            status = self._tracker_status(trk, t_mono)
            if status != trk['status']:
                self._announce(trk, status, t_mono)
                trk['status'] = status
            tracking = status == 'TRACKING'

            trk['pub_track'].publish(Bool(data=tracking))
            trk['pub_status'].publish(String(data=status))
            # pose_6dof is republished every step with the last known pose (also while LOST), like the
            # sample-and-hold output of the Simulink model; consumers should gate it with is_tracking.
            if trk['pose6'] is not None:
                msg = Float64MultiArray()
                msg.layout.dim = [MultiArrayDimension(
                    label='x,y,z,roll,pitch,yaw', size=6, stride=6)]
                msg.data = [float(v) for v in trk['pose6']]
                trk['pub_6dof'].publish(msg)

        # server status: data wins over the probe
        if streaming:
            if self.server_status != 'STREAMING':
                found = [trk['name'] for trk in self.trackers if trk['last_new'] is not None]
                self._set_server_status('STREAMING', f'receiving data for {found}')
        elif self.client is not None and self.server_status == 'STREAMING':
            self._set_server_status('REACHABLE', 'no tracker data for more than 1 s', 'warn')
        elif (self.server_status != 'STREAMING' and self.last_probe is not None
              and t_mono - self.last_probe >= max(2.0, self.status_period)):
            self._probe()   # re-check reachability while nothing arrives

        self.pub_server_status.publish(String(data=self.server_status or 'UNKNOWN'))
        if self.status_period > 0 and t_mono - self.last_summary >= self.status_period:
            self._summary(t_mono)

    def _process(self, trk, meas):
        """Convert one VRPN measurement to the RSF and apply the measurement conditioning.

        Args:
            trk: tracker state dict (its YawUnwrapper is used).
            meas: VRPNTrackerMeasurements with pos (m, VRPN frame) and quat (order per quaternion_order).

        Returns:
            (pose6, R_rsf, xyz): pose6 = [x, y, z, roll, pitch, yaw] (m, rad) after conditioning,
            R_rsf the 3x3 RSF orientation (not affected by yaw unwrapping) and xyz the conditioned
            position as a numpy array.
        """
        q = list(meas.quat)
        q_wxyz = [q[3], q[0], q[1], q[2]] if self.quat_is_jpl else q
        xyz, R_rsf, (roll, pitch, yaw) = vf_to_rsf(
            list(meas.pos), q_wxyz, self.R_tool, self.R_vrpn)

        # Measurement Conditioning subsystem: remove the height of the rigid body reference point so that
        # z = 0 when the drone sits on the floor, clamp the position to the flight volume, and unwrap
        # yaw so the controllers never see a 2*pi jump.
        if self.apply_conditioning:
            xyz = xyz + np.array([0.0, 0.0, -self.height_offset])
            xyz = np.minimum(np.maximum(xyz, self.pos_lo), self.pos_hi)
            yaw = trk['unwrap'](yaw)

        return [xyz[0], xyz[1], xyz[2], roll, pitch, yaw], R_rsf, xyz

    def _publish_pose(self, trk, stamp, xyz, R_rsf):
        """Publish <name>/pose as PoseStamped in frame_id: position xyz (m) and R_rsf as a quaternion."""
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(v) for v in xyz)
        qx, qy, qz, qw = rot_to_quat_xyzw(R_rsf)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        trk['pub_pose'].publish(msg)

    def destroy_node(self):
        """Close the VRPN client before destroying the ROS node."""
        self._disconnect()
        super().destroy_node()


def main(args=None):
    """Entry point: spin VrpnServerNode until Ctrl+C, then clean up."""
    rclpy.init(args=args)
    node = VrpnServerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
