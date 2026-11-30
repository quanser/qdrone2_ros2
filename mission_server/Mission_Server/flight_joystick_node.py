#!/usr/bin/env python3
"""
flight_joystick_node: FrSky Taranis -> stick commands for qdrone2_flight
==========================================================================

Reads the transmitter with the Quanser GameController API and publishes everything the simple
flight stack (qdrone2_flight package) needs: the four sticks, the arm / takeoff / E-stop switches,
and the flight-mode and speed-mode switches.

    ros2 run qdrone2_mission_server flight_joystick_node.py --ros-args -r __ns:=/mission
    ros2 run qdrone2_mission_server flight_joystick_node.py --ros-args -p check:=true   # find the axes

Output (relative to the namespace, /mission with the launch file):
  joystick/flight   std_msgs/Float64MultiArray
                    [arm, takeoff, estop, issue, roll, pitch, throttle, yaw, flight_mode, speed_mode]
                    roll +1 = right, pitch +1 = forward, throttle +1 = up (centre = hold height),
                    yaw +1 = turn right; flight_mode 0 ALTITUDE / 1 POSITION / 2 AUTO;
                    speed_mode 0 slow / 1 fast (-1 = no switch configured)
  joystick/signals  the 7-value payload of joytsick_node.py, so the old flight stack keeps working
  joy               sensor_msgs/Joy (raw axes and buttons)

Stick layout. The node maps channels by function (roll, pitch, throttle, yaw), so the layout is set
on the transmitter (Taranis: RADIO SETUP -> Mode). The lab Taranis uses Mode 2: left stick = throttle
(not spring loaded) and yaw, right stick = pitch and roll. Which game-controller axis carries which function depends on the receiver
firmware: run with check:=true, move one stick at a time and set axes.* / invert.* accordingly
(the defaults follow the Quanser V4 firmware: y roll, z pitch; throttle and yaw are the remaining
stick axes x and rx).

The throttle stick of a Taranis usually does not spring back to the centre. The flight stack treats
the middle (+-15 %) as "hold the height", so leave it in the middle while hovering; `throttle_center`
corrects a stick whose middle is not at 0.

Safety logic (as joytsick_node.py): the E-stop needs button 1 held for estop_hold_time; a radio
that is off or out of range (all axes at -1 for issue_hold_time) sets `issue`, which makes the
flight stack hold and land; before the first valid sample everything is 0.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64MultiArray, MultiArrayDimension
from quanser.devices import GameController

AXES = ['x', 'y', 'z', 'rx', 'ry', 'rz', 'slider0', 'slider1']


class Hold:
    """True once the condition has held for `duration` seconds."""

    def __init__(self, duration):
        self.duration = duration
        self.since = None

    def update(self, cond, t):
        if not cond:
            self.since = None
            return False
        if self.since is None:
            self.since = t
        return t - self.since >= self.duration


class FlightJoystick(Node):
    """Polls the controller at rate_hz and publishes the flight command array."""

    def __init__(self):
        super().__init__('flight_joystick')
        p = self.declare_parameter
        p('controller_number', 1)
        p('rate_hz', 100.0)
        p('check', False)
        # channel functions -> controller axes (one of AXES)
        p('axes.roll', 'y')
        p('axes.pitch', 'z')
        p('axes.throttle', 'x')
        p('axes.yaw', 'rx')
        p('axes.takeoff', 'rz')
        p('axes.flight_mode', 'ry')          # 3-position switch; '' = none (flight stack default)
        p('axes.speed_mode', 'slider0')      # 2-position switch (slow / fast); '' = none
        p('invert.roll', False)
        p('invert.pitch', False)
        p('invert.throttle', False)
        p('invert.yaw', False)
        p('invert.flight_mode', False)
        p('invert.speed_mode', False)
        p('throttle_center', 0.0)
        p('takeoff_threshold', -0.5)          # takeoff switch axis above this = takeoff
        p('button_estop', 1)                  # 1-based
        p('button_arm', 2)
        p('estop_hold_time', 0.2)
        p('issue_hold_time', 0.2)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.number = int(g('controller_number'))
        self.check = bool(g('check'))
        self.ax = {k: g('axes.' + k) for k in ('roll', 'pitch', 'throttle', 'yaw', 'takeoff', 'flight_mode', 'speed_mode')}
        for k, v in self.ax.items():
            if v and v not in AXES:
                raise ValueError(f'axes.{k} = {v}: use one of {AXES} or ""')
        self.inv = {k: -1.0 if g('invert.' + k) else 1.0 for k in ('roll', 'pitch', 'throttle', 'yaw', 'flight_mode', 'speed_mode')}
        self.thr_center = float(g('throttle_center'))
        self.takeoff_thr = float(g('takeoff_threshold'))
        self.b_estop = int(g('button_estop')) - 1
        self.b_arm = int(g('button_arm')) - 1
        self.estop_hold = Hold(float(g('estop_hold_time')))
        self.issue_hold = Hold(float(g('issue_hold_time')))
        self.valid = False
        self.estop = False
        self.last_check = None
        self.pub = self.create_publisher(Float64MultiArray, 'joystick/flight', 10)
        self.pub_old = self.create_publisher(Float64MultiArray, 'joystick/signals', 10)
        self.pub_joy = self.create_publisher(Joy, 'joy', 10)
        self.gc = GameController()
        self.open = False
        self.timer = self.create_timer(1.0 / float(g('rate_hz')), self.step)
        self.get_logger().info('flight joystick: ' + ', '.join(f'{k} = {v or "-"}' for k, v in self.ax.items()) +
                               (' | CHECK MODE: move one stick or switch at a time' if self.check else ''))

    def step(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        if not self.open:
            try:
                self.gc.open(self.number)
                self.open = True
                self.get_logger().info(f'game controller {self.number} open')
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'cannot open game controller {self.number}: {e}', throttle_duration_sec=2.0)
                return
        try:
            st, new = self.gc.poll()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'poll failed: {e}', throttle_duration_sec=2.0)
            return
        vals = {'x': st.x, 'y': st.y, 'z': st.z, 'rx': st.rx, 'ry': st.ry, 'rz': st.rz,
                'slider0': st.sliders[0], 'slider1': st.sliders[1]}
        buttons = int(st.buttons)
        if self.check:
            self.report(vals, buttons)
        issue = self.issue_hold.update(all(vals[a] == -1.0 for a in AXES[:6]), t)
        if new and not self.valid:
            self.valid = True
        if not issue:
            self.estop = self.estop_hold.update(bool(buttons & (1 << self.b_estop)), t)

        def a(k):
            name = self.ax[k]
            return max(-1.0, min(1.0, self.inv.get(k, 1.0) * vals[name])) if name else 0.0

        def two(k):
            if not self.ax[k]:
                return -1.0
            return 1.0 if a(k) > 0.0 else 0.0

        def three(k):
            if not self.ax[k]:
                return -1.0
            v = a(k)
            return 0.0 if v < -0.33 else (2.0 if v > 0.33 else 1.0)

        ok = self.valid and not issue
        arm = 1.0 if ok and buttons & (1 << self.b_arm) else 0.0
        takeoff = 1.0 if ok and self.ax['takeoff'] and vals[self.ax['takeoff']] >= self.takeoff_thr else 0.0
        estop = 1.0 if self.valid and self.estop else 0.0
        roll, pitch, yaw = (a('roll'), a('pitch'), a('yaw')) if ok else (0.0, 0.0, 0.0)
        thr = max(-1.0, min(1.0, a('throttle') - self.thr_center)) if ok else 0.0
        data = [arm, takeoff, estop, 1.0 if issue else 0.0, roll, pitch, thr, yaw, three('flight_mode'), two('speed_mode')]
        m = Float64MultiArray()
        m.layout.dim = [MultiArrayDimension(label='arm,takeoff,estop,issue,roll,pitch,throttle,yaw,flight_mode,speed_mode',
                                            size=10, stride=10)]
        m.data = data
        self.pub.publish(m)
        o = Float64MultiArray()
        o.layout.dim = [MultiArrayDimension(label='arm,takeoff,estop,issue,issue,forward,turn', size=7, stride=7)]
        o.data = [arm, takeoff, estop, data[3], data[3], pitch, roll]
        self.pub_old.publish(o)
        j = Joy()
        j.header.stamp = self.get_clock().now().to_msg()
        j.axes = [float(vals[k]) for k in AXES]
        j.buttons = [(buttons >> i) & 1 for i in range(32)]
        self.pub_joy.publish(j)
        if issue:
            self.get_logger().warn('radio signal lost (all axes at -1)', throttle_duration_sec=2.0)

    def report(self, vals, buttons):
        """Check mode: log the axes that moved by more than 0.3 since the last report, and buttons."""
        if self.last_check is None:
            self.last_check = (dict(vals), buttons)
            return
        moved = [f'{k} {self.last_check[0][k]:+.2f} -> {v:+.2f}' for k, v in vals.items() if abs(v - self.last_check[0][k]) > 0.3]
        if moved or buttons != self.last_check[1]:
            pressed = [str(i + 1) for i in range(32) if buttons & (1 << i)]
            self.get_logger().info('moved: ' + (', '.join(moved) or '-') + ' | buttons down: ' + (' '.join(pressed) or '-'))
            self.last_check = (dict(vals), buttons)


def main():
    rclpy.init()
    node = FlightJoystick()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.gc.close()
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
