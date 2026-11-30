#!/usr/bin/env python3
"""
host_joystick node
==================

ROS 2 port of the "JOYSTICK_FRSKY" subsystem found in
rt_models/QD2_MissionCtrl_2021a.slx
(MISSION CONTROL QDRONE POSITION CONTROL > JOYSTICK_FRSKY).

In the Simulink model the joystick is a QUARC *Host Game Controller* whose
network location is given by the ``-Host_Joystick`` model argument
(default ``tcpip://localhost:18999``).  This node reproduces that behaviour
with the Quanser SDK:

  * the physical controller is read with ``quanser.devices.GameController``
    (Python wrapper of the Quanser Devices C API, ``game_controller_*``);
  * the processed joystick signals are served on the network location given
    by the ``uri`` parameter with a ``quanser.communications.Stream`` server
    (Python wrapper of the Quanser Communications C API, ``stream_*``), so
    any Quanser stream client (QUARC Stream Client block, C/Python stream
    client, the QDrone 2) can connect to it;
  * the same signals are published on ROS 2 topics.

Signal mapping (FrSky Taranis, "Quanser V4" firmware), taken from the
FrSKYMapping and "Initialization and Conditioning" subsystems:

  Emergency abort : button 1 held  >= 0.2 s            (not gated)
  Arm / disarm    : button 2                           (gated by joystick issue)
  Takeoff / land  : Rz >= -0.5                         (gated by joystick issue)
  Turn   (%)      : y axis, dead zone +/-0.01          (gated by joystick issue)
  Forward (%)     : z axis, dead zone +/-0.01          (gated by joystick issue)
  Leader/follower : slider 1 >= 0.4                    (display only in model)
  Joystick issue  : x, y, z, Rx, Ry, Rz all == -1 for >= 0.2 s
                    (radio off / receiver lost)
  Valid signal    : output is held at zero until the first new sample
                    from the controller is received ("Pulse Check").

Stream payload (7 doubles, identical to Mux1 in the model):
  [arm, takeoff_land, estop, joystick_issue, joystick_issue, forward, turn]

Topics (relative to the node namespace):
  joy                  sensor_msgs/Joy              raw axes + 32 buttons
  joystick/signals     std_msgs/Float64MultiArray   7-element payload above
  joystick/commands    std_msgs/Float64MultiArray   [forward, turn]  (-1..1)
  joystick/arm         std_msgs/Bool
  joystick/takeoff     std_msgs/Bool
  joystick/estop       std_msgs/Bool
  joystick/issue       std_msgs/Bool
  joystick/leader_follower std_msgs/Bool

Parameters:
  uri                  Network location the node listens on
                       (default tcpip://localhost:18999, the model's
                       Host_Joystick default).  Use tcpip://0.0.0.0:<port>
                       or the machine's host name to accept remote clients.
  serve_stream         Enable the Quanser stream server (default true)
  controller_number    Game controller number (default 1, as in the model)
  rate_hz              Polling / publishing rate (default 200 Hz)
  frame_id             frame_id used in sensor_msgs/Joy (default "joystick")
  deadzone             Command dead zone half width (default 0.01)
  issue_hold_time      Time all axes must read -1 to flag an issue (0.2 s)
  estop_hold_time      Time button 1 must be held to trigger E-stop (0.2 s)
  takeoff_threshold    Rz threshold for takeoff (default -0.5)
  leader_follower_threshold  Slider 1 threshold (default 0.4)

Notes:
  * The topics are relative, so with the mission server launch (namespace ``/mission``) the payload
    appears as ``/mission/joystick/signals``.
  * All axes are normalised by the Quanser game controller API to [-1, 1]. "Turn" and "Forward" are
    percentages of the maximum command in that range (1.0 = 100 %).
  * Booleans in the payload are encoded as 0.0 / 1.0 doubles, as in the Simulink model.
  * Everything runs in the single timer callback ``_step``; no extra threads or locks are used. The
    stream server is non-blocking (accept and send never wait for a client).
  * The node name is ``host_joystick`` although the file is called joytsick_node.py (sic).
"""

import numpy as np

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Float64MultiArray, MultiArrayDimension

from quanser.devices import GameController
from quanser.communications import Stream, StreamError


class HoldThreshold:
    """Equivalent of the QUARC 'Threshold' block (operator >=, duration).

    Output becomes true once the input has satisfied ``u >= threshold``
    continuously for at least ``duration`` seconds, and false as soon as the
    condition stops holding.

    In this node the inputs are 0.0 / 1.0 flags compared against 0.5, so the class acts as a
    "held for at least duration seconds" debouncer.
    """

    def __init__(self, threshold, duration):
        """threshold: comparison value for u; duration: required hold time (s)."""
        self.threshold = threshold
        self.duration = duration
        # Time (s) at which u >= threshold started to hold, None while it does not hold.
        self._since = None

    def reset(self):
        """Forget the hold start, so the duration is counted again from the next true input."""
        self._since = None

    def update(self, u, t):
        """Feed sample u at time t (s, any monotonic time base); return the debounced bool output."""
        if u >= self.threshold:
            if self._since is None:
                self._since = t
            return (t - self._since) >= self.duration
        self._since = None
        return False


def dead_zone(u, lower, upper):
    """Simulink Dead Zone block: zero inside [lower, upper], shifted outside.

    The output is continuous: outside the band the edge value is subtracted, so the output starts at
    0 at the band edge (for example with +/-0.01, u = 0.5 gives 0.49). The full stick range therefore
    maps to slightly less than +/-1.
    """
    if u > upper:
        return u - upper
    if u < lower:
        return u - lower
    return 0.0


class HostJoystickNode(Node):
    """Reads the FrSky transmitter, applies the model's mapping and serves / publishes the signals."""

    # Bit positions in the GameController 'buttons' bit mask (0-based), button 1 is bit 0.
    BUTTON_ESTOP = 0   # Simulink "E-Stop Selector" index 1  (1-based)
    BUTTON_ARM = 1     # Simulink "Arm selector"    index 2  (1-based)

    def __init__(self):
        """Declare and read the parameters, create the publishers, open the controller and the server."""
        super().__init__('host_joystick')

        def desc(text):
            return ParameterDescriptor(description=text)

        self.declare_parameter('uri', 'tcpip://localhost:18999',
                               desc('Network location (Quanser URI) this node listens on'))
        self.declare_parameter('serve_stream', True,
                               desc('Serve the joystick signals on a Quanser stream server'))
        self.declare_parameter('controller_number', 1,
                               desc('Game controller number (1 = first controller)'))
        self.declare_parameter('rate_hz', 200.0, desc('Polling and publishing rate'))
        self.declare_parameter('frame_id', 'joystick', desc('frame_id for sensor_msgs/Joy'))
        self.declare_parameter('deadzone', 0.01, desc('Command dead zone half width'))
        self.declare_parameter('issue_hold_time', 0.2,
                               desc('Seconds all axes must read -1 before flagging a joystick issue'))
        self.declare_parameter('estop_hold_time', 0.2,
                               desc('Seconds button 1 must be held to trigger the emergency abort'))
        self.declare_parameter('takeoff_threshold', -0.5, desc('Rz threshold for takeoff/land'))
        self.declare_parameter('leader_follower_threshold', 0.4,
                               desc('Slider 1 threshold for leader/follower start'))

        gp = self.get_parameter
        self.uri = gp('uri').value
        self.serve_stream = gp('serve_stream').value
        self.controller_number = int(gp('controller_number').value)
        rate_hz = float(gp('rate_hz').value)
        self.frame_id = gp('frame_id').value
        self.deadzone = float(gp('deadzone').value)
        self.takeoff_threshold = float(gp('takeoff_threshold').value)
        self.lf_threshold = float(gp('leader_follower_threshold').value)

        # Both detectors take 0/1 flags, hence the 0.5 threshold.
        self.issue_detector = HoldThreshold(0.5, float(gp('issue_hold_time').value))
        self.estop_detector = HoldThreshold(0.5, float(gp('estop_hold_time').value))

        # Model state
        self.valid_signal = False       # "Pulse Check": first new sample received
        self.mapping = {                # FrSKYMapping outputs (held while disabled)
            'estop': 0.0, 'turn': 0.0, 'forward': 0.0,
            'arm': 0.0, 'takeoff': 0.0, 'leader_follower': False,
        }

        # Publishers
        self.pub_joy = self.create_publisher(Joy, 'joy', 10)
        self.pub_signals = self.create_publisher(Float64MultiArray, 'joystick/signals', 10)
        self.pub_commands = self.create_publisher(Float64MultiArray, 'joystick/commands', 10)
        self.pub_arm = self.create_publisher(Bool, 'joystick/arm', 10)
        self.pub_takeoff = self.create_publisher(Bool, 'joystick/takeoff', 10)
        self.pub_estop = self.create_publisher(Bool, 'joystick/estop', 10)
        self.pub_issue = self.create_publisher(Bool, 'joystick/issue', 10)
        self.pub_lf = self.create_publisher(Bool, 'joystick/leader_follower', 10)

        # Game controller (Quanser Devices API)
        self.controller = GameController()
        self.controller_open = False
        self._open_controller()

        # Stream server (Quanser Communications API)
        self.server = None
        self.stream_clients = []
        # Reused send buffer for the 7-double payload (avoids an allocation per step).
        self.send_buffer = np.zeros(7, dtype=np.float64)
        if self.serve_stream:
            self._open_server()

        self.timer = self.create_timer(1.0 / rate_hz, self._step)
        self.get_logger().info(
            f'host_joystick running: controller {self.controller_number}, '
            f'stream {"on " + self.uri if self.serve_stream else "off"}, {rate_hz:.0f} Hz')

    # ------------------------------------------------------------------ setup
    def _open_controller(self):
        """Try to open the game controller; on failure log (throttled) and let _step retry next cycle."""
        try:
            self.controller.open(self.controller_number)
            self.controller_open = True
            self.get_logger().info(f'Opened game controller {self.controller_number}')
        except Exception as exc:  # noqa: BLE001  (Quanser raises DeviceError)
            self.controller_open = False
            self.get_logger().error(
                f'Could not open game controller {self.controller_number}: {exc}. '
                'Retrying every second.', throttle_duration_sec=1.0)

    def _open_server(self):
        """Start a non-blocking Quanser stream server on self.uri (self.server stays None on failure)."""
        try:
            self.server = Stream()
            self.server.listen(self.uri, True)   # non-blocking accept
            self.get_logger().info(f'Listening for stream clients on {self.uri}')
        except StreamError as exc:
            self.get_logger().error(f'Could not listen on {self.uri}: {exc}')
            self.server = None

    def _accept_clients(self):
        """Accept at most one pending stream client per call (non-blocking) and add it to the list.

        1460 bytes (one Ethernet TCP segment) is used for both the send and receive buffer sizes.
        """
        if self.server is None:
            return
        try:
            client = self.server.accept(1460, 1460)
        except StreamError:
            return              # -ErrorCode.WOULD_BLOCK: nobody waiting
        if client is not None:
            self.stream_clients.append(client)
            self.get_logger().info(f'Stream client connected ({len(self.stream_clients)} total)')

    def _send(self, payload):
        """Send the 7-double payload to every connected client and drop clients whose send fails.

        flush() pushes the data out immediately so clients receive one sample per step.
        """
        if not self.stream_clients:
            return
        self.send_buffer[:] = payload
        alive = []
        for client in self.stream_clients:
            try:
                client.send_double_array(self.send_buffer, len(self.send_buffer))
                client.flush()
                alive.append(client)
            except StreamError:
                try:
                    client.close()
                except StreamError:
                    pass
                self.get_logger().warn('Stream client disconnected')
        self.stream_clients = alive

    # ------------------------------------------------------------------ loop
    def _step(self):
        """Timer callback at rate_hz: poll the controller, run the model logic, publish and stream.

        The order of the blocks below follows the Simulink subsystems: Signal Error Check, Pulse
        Check, FrSKYMapping, Initialization and Conditioning.
        """
        # Node clock time in seconds, used as the time base of the hold detectors.
        t = self.get_clock().now().nanoseconds * 1e-9

        # poll() returns the current state and whether it is a new sample since the last poll.
        if not self.controller_open:
            self._open_controller()
            state, is_new = None, False
        else:
            try:
                state, is_new = self.controller.poll()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'Game controller poll failed: {exc}',
                                        throttle_duration_sec=1.0)
                state, is_new = None, False

        if state is None:
            # Treat a missing controller like the model's -1 "no signal" axes.
            axes = [-1.0] * 6
            sliders = [0.0, 0.0]
            buttons = 0
        else:
            # Channel layout of the FrSky Taranis ("Quanser V4" firmware) as seen by the game controller
            # API: axes x, y, z, Rx, Ry, Rz in [-1, 1], two sliders, buttons as a bit mask.
            axes = [state.x, state.y, state.z, state.rx, state.ry, state.rz]
            sliders = list(state.sliders)[:2]
            buttons = int(state.buttons)

        # --- Signal Error Check: all six axes == -1 for >= 0.2 s
        # When the radio is off or the receiver loses the link, the receiver reports every axis at its
        # minimum (-1). A real stick position never puts all six channels there at once.
        all_minus_one = 1.0 if all(a == -1.0 for a in axes) else 0.0
        issue = self.issue_detector.update(all_minus_one, t)

        # --- Pulse Check: enable conditioning after the first new sample
        if is_new and not self.valid_signal:
            self.valid_signal = True
            self.estop_detector.reset()   # StatesWhenEnabling = reset

        # --- FrSKYMapping (enabled subsystem, outputs held while disabled)
        # While there is an issue the mapping keeps its last values (and the E-stop hold timer is not
        # updated); the gating to zero happens in the conditioning step below.
        if not issue and state is not None:
            estop_btn = 1.0 if buttons & (1 << self.BUTTON_ESTOP) else 0.0
            self.mapping['estop'] = 1.0 if self.estop_detector.update(estop_btn, t) else 0.0
            self.mapping['arm'] = 1.0 if buttons & (1 << self.BUTTON_ARM) else 0.0
            self.mapping['turn'] = axes[1]       # y  -> Roll (%)
            self.mapping['forward'] = axes[2]    # z  -> Pitch (%)
            self.mapping['takeoff'] = 1.0 if axes[5] >= self.takeoff_threshold else 0.0
            self.mapping['leader_follower'] = sliders[0] >= self.lf_threshold

        # --- Initialization and Conditioning (enabled by Pulse Check)
        # Multiply by not_issue to force arm, takeoff and motion commands to 0 on a joystick issue.
        # The E-stop is intentionally not gated, so an abort already latched by the mapping stays
        # visible. Before the first valid sample everything is 0.
        if self.valid_signal:
            not_issue = 0.0 if issue else 1.0
            arm = self.mapping['arm'] * not_issue
            takeoff = self.mapping['takeoff'] * not_issue
            estop = self.mapping['estop']
            issue_f = 1.0 if issue else 0.0
            turn = dead_zone(self.mapping['turn'], -self.deadzone, self.deadzone) * not_issue
            forward = dead_zone(self.mapping['forward'], -self.deadzone, self.deadzone) * not_issue
        else:
            arm = takeoff = estop = issue_f = turn = forward = 0.0

        # Same order as Mux1 in the model; the issue flag is intentionally present twice.
        payload = [arm, takeoff, estop, issue_f, issue_f, forward, turn]

        # --- Publish
        # sensor_msgs/Joy: 6 axes followed by the 2 sliders, and the button bit mask expanded to 32 ints.
        stamp = self.get_clock().now().to_msg()
        joy = Joy()
        joy.header.stamp = stamp
        joy.header.frame_id = self.frame_id
        joy.axes = [float(a) for a in axes] + [float(s) for s in sliders]
        joy.buttons = [(buttons >> i) & 1 for i in range(32)]
        self.pub_joy.publish(joy)

        sig = Float64MultiArray()
        sig.layout.dim = [MultiArrayDimension(
            label='arm,takeoff,estop,issue,issue,forward,turn', size=7, stride=7)]
        sig.data = payload
        self.pub_signals.publish(sig)

        cmd = Float64MultiArray()
        cmd.layout.dim = [MultiArrayDimension(label='forward,turn', size=2, stride=2)]
        cmd.data = [forward, turn]
        self.pub_commands.publish(cmd)

        self.pub_arm.publish(Bool(data=bool(arm)))
        self.pub_takeoff.publish(Bool(data=bool(takeoff)))
        self.pub_estop.publish(Bool(data=bool(estop)))
        self.pub_issue.publish(Bool(data=bool(issue_f)))
        self.pub_lf.publish(Bool(data=bool(self.mapping['leader_follower'])))

        if issue:
            self.get_logger().warn('Mission Control: Joystick Disconnected',
                                   throttle_duration_sec=2.0)

        # --- Stream server
        if self.server is not None:
            self._accept_clients()
            self._send(payload)

    # ------------------------------------------------------------------ teardown
    def destroy_node(self):
        """Close the stream clients, the server and the controller (errors ignored), then the node."""
        for client in self.stream_clients:
            try:
                client.shutdown()
                client.close()
            except StreamError:
                pass
        if self.server is not None:
            try:
                self.server.close()
            except StreamError:
                pass
        if self.controller_open:
            try:
                self.controller.close()
            except Exception:  # noqa: BLE001
                pass
        super().destroy_node()


def main(args=None):
    """Entry point: spin HostJoystickNode until Ctrl+C, then clean up."""
    rclpy.init(args=args)
    node = HostJoystickNode()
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
