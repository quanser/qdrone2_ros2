#!/usr/bin/env python3
"""
circle_trajectory node
======================

Publishes a desired pose for the QDrone 2 flight stack that flies a circle at
a fixed height when the ``motion`` parameter is true, and hovers at the circle
centre when it is false.

    ros2 run qdrone2_mission_server circle_trajectory.py
    ros2 param set /circle_trajectory motion true     # start circling
    ros2 param set /circle_trajectory motion false    # slow down, return to the centre

Output (what qdrone2_flight_stack subscribes to as topics.desired_pose and
topics.desired_feedforward):
  /mission/desired_pose         std_msgs/Float64MultiArray  [x, y, z, yaw]  (m, rad, RSF)
  /mission/desired_feedforward  std_msgs/Float64MultiArray  [vx, vy, vz, yaw_rate, ax, ay, az, yaw_acc]
                                (m/s, rad/s, m/s^2, rad/s^2, RSF): exact derivatives of the
                                setpoint, used by the flight stack's feed-forward
  ~/state                 std_msgs/String             HOVER | ENTER | CIRCLE | STOPPING | RETURN | HOLD
  ~/pose                  geometry_msgs/PoseStamped   same setpoint, for RViz

Behaviour
  HOVER     setpoint at (center, height). This is also the takeoff target.
  ENTER     motion became true: smooth straight move (quintic profile: zero
            speed and acceleration at both ends) from the hover point to the
            start of the circle.
  CIRCLE    angular speed ramps up to 2*pi/period (ramp_time), then constant.
  STOPPING  motion became false: angular speed ramps down to zero.
  RETURN    smooth straight move back to the hover point, then HOVER.
  HOLD      the flight stack left FLIGHT (state 5) while moving (auto-land,
            emergency, standby): the setpoint freezes where it was so the drone
            lands in place. Back to HOVER once the flight stack is on the
            ground (state 0, 1 or 2). To circle again, set motion false and
            then true, so a new flight never starts circling by itself.

Motion only starts while the flight stack reports FLIGHT (fsm_state 5) on
``fsm_state_topic``; set ``require_flight_state`` false to test without it.

Radius, centre, height and period can be changed while circling: radius,
centre and height move at most ``max_shift_speed`` m/s, the angular speed at
the ramp rate, so the setpoint never jumps. The circle is kept inside
``max_extent`` (the flight stack saturates references at +/-2 m by default).

Parameters
  motion                false   start / stop circling (run time)
  radius                0.5     m
  height                1.0     m
  center                [0, 0]  m (x, y, RSF)
  period                10.0    s per revolution (0.31 m/s at r = 0.5)
  direction             1       1 counter-clockwise, -1 clockwise (seen from above)
  start_angle           0.0     rad, where the circle is entered
  yaw_mode              hold    hold (keep the heading the drone had on the ground) | fixed (use
                                yaw) | tangent (nose along the path) | center (nose to the centre)
  yaw                   0.0     rad, yaw for yaw_mode fixed (and hold, until a pose arrives)
  pose_topic            /mission/mocap/RigidBody/pose_6dof   measured pose, for yaw_mode hold
  max_yaw_rate          1.0     rad/s, yaw setpoint rate limit
  ramp_time             3.0     s to reach / leave full angular speed
  entry_speed           0.25    m/s average speed of the ENTER / RETURN moves
  max_shift_speed       0.2     m/s rate limit for radius / centre / height changes
  max_extent            1.8     m, |x| and |y| limit of the circle
  min_height, max_height 0.3, 2.0  m
  rate_hz               100.0
  desired_topic         /mission/desired_pose
  feedforward_topic     /mission/desired_feedforward
  fsm_state_topic       /qdrone2_flight_stack/fsm_state
  require_flight_state  true

Trajectory math (see _leg_step and the CIRCLE / STOPPING branch of _step)
  Straight moves:  p(t) = p0 + (p1 - p0) * s(t / T), with the quintic s(u) = 10u^3 - 15u^4 + 6u^5.
                   v = (p1 - p0) * s'(u) / T,  a = (p1 - p0) * s''(u) / T^2  (chain rule, u = t / T).
  Circle:          p = c + r [cos(theta), sin(theta)],  theta' = omega,  omega' = omega_dot (ramp).
                   v = r omega [-sin, cos]
                   a = r omega_dot [-sin, cos] - r omega^2 [cos, sin]  (tangential + centripetal).
  The angular speed omega is ramped linearly (constant angular acceleration |omega_max| / ramp_time),
  so the tangential acceleration is bounded and the centripetal one grows smoothly.
  The z / yaw feed-forward terms are finite differences of the setpoint, and az, yaw_acc are always 0.

All timing uses time.monotonic() in a single timer callback; parameters are re-read every step, so
changes made with "ros2 param set" take effect on the next step. No extra threads or locks are used.
"""
import math
import time

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray, Int32, MultiArrayDimension, String

# qdrone2_flight_stack FSM state values (published as std_msgs/Int32 on fsm_state_topic).
FLIGHT = 5
ON_GROUND = (0, 1, 2)


def smootherstep(u):
    """Quintic 0..1 profile and its first two derivatives with respect to u.

    Zero velocity and zero acceleration at both ends.

    s(u) = 6u^5 - 15u^4 + 10u^3, ds = 30u^2 (1 - u)^2, dds = 60u (1 - u)(1 - 2u).
    u is clamped to [0, 1], so for u >= 1 the result is (1, 0, 0). The derivatives are with respect to u;
    divide by T (and T^2) to get time derivatives when u = t / T.
    """
    u = min(max(u, 0.0), 1.0)
    # Horner form of the polynomials above.
    s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
    ds = 30.0 * u * u * (1.0 - u) * (1.0 - u)
    dds = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u)
    return s, ds, dds


def approach(value, target, max_step):
    """Move value toward target by at most max_step (>= 0) without overshooting; returns the new value.

    Used as a rate limiter: called every step with max_step = rate * dt.
    """
    if target > value:
        return min(target, value + max_step)
    return max(target, value - max_step)


class CircleTrajectory(Node):
    """Circle / hover setpoint generator with a small state machine (see the module docstring)."""

    # (name, default, description) of every ROS parameter; all are declared in __init__ and read on
    # demand with _p(), so they can be changed at run time.
    PARAMS = [
        ('motion', False, 'Start (true) or stop (false) the circle. Run time.'),
        ('radius', 0.5, 'Circle radius (m)'),
        ('height', 1.0, 'Flight height (m)'),
        ('center', [0.0, 0.0], 'Circle centre [x, y] (m)'),
        ('period', 10.0, 'Seconds per revolution'),
        ('direction', 1, '1 counter-clockwise, -1 clockwise (seen from above)'),
        ('start_angle', 0.0, 'Angle where the circle is entered (rad)'),
        ('yaw_mode', 'hold', 'hold | fixed | tangent | center'),
        ('yaw', 0.0, 'Yaw for yaw_mode fixed, and for hold until a pose arrives (rad)'),
        ('pose_topic', '/mission/mocap/RigidBody/pose_6dof', 'Measured pose [x y z roll pitch yaw], for yaw_mode hold'),
        ('max_yaw_rate', 1.0, 'Yaw setpoint rate limit (rad/s)'),
        ('ramp_time', 3.0, 'Seconds to reach / leave full angular speed'),
        ('entry_speed', 0.25, 'Average speed of the ENTER / RETURN moves (m/s)'),
        ('max_shift_speed', 0.2, 'Rate limit for radius / centre / height changes (m/s)'),
        ('max_extent', 1.8, '|x| and |y| limit of the trajectory (m)'),
        ('min_height', 0.3, 'Lowest allowed height (m)'),
        ('max_height', 2.0, 'Highest allowed height (m)'),
        ('rate_hz', 100.0, 'Publish rate (Hz)'),
        ('desired_topic', '/mission/desired_pose', 'Flight stack desired pose topic'),
        ('feedforward_topic', '/mission/desired_feedforward',
         'Velocity / acceleration feed-forward topic (empty = do not publish)'),
        ('fsm_state_topic', '/qdrone2_flight_stack/fsm_state', 'Flight stack FSM state topic'),
        ('require_flight_state', True, 'Only move while the flight stack is in FLIGHT (state 5)'),
        ('frame_id', 'rsf', 'frame_id of ~/pose'),
    ]

    def __init__(self):
        """Declare the parameters, create publishers / subscriptions and start in HOVER at the centre."""
        super().__init__('circle_trajectory')
        for name, default, text in self.PARAMS:
            self.declare_parameter(name, default, ParameterDescriptor(description=text))

        rate = float(self._p('rate_hz'))
        self.pub = self.create_publisher(Float64MultiArray, self._p('desired_topic'), 10)
        ff_topic = str(self._p('feedforward_topic'))
        self.pub_ff = self.create_publisher(Float64MultiArray, ff_topic, 10) if ff_topic else None
        self.vel = [0.0, 0.0]     # setpoint velocity / acceleration (x, y), exact where known
        self.acc = [0.0, 0.0]
        self.vz = self.yaw_rate = 0.0
        # Latest flight stack FSM state (None until the first message) and measured yaw (rad, unwrapped,
        # from pose_6dof); hold_yaw is the heading captured on the ground for yaw_mode hold.
        self.pub_state = self.create_publisher(String, '~/state', 10)
        self.pub_pose = self.create_publisher(PoseStamped, '~/pose', 10)
        self.fsm = None
        self.create_subscription(Int32, self._p('fsm_state_topic'), self._on_fsm, 10)
        self.measured_yaw = None
        self.hold_yaw = None
        self.create_subscription(Float64MultiArray, self._p('pose_topic'), self._on_pose, 10)

        # smoothed geometry (follows the parameters at max_shift_speed)
        g = self._targets()
        self.cx, self.cy, self.r, self.z = g['cx'], g['cy'], g['r'], g['z']
        # setpoint and trajectory state
        self.x, self.y = self.cx, self.cy
        self.yaw_sp = g['yaw']
        # theta: current angle on the circle (rad, from +x of the RSF, counter-clockwise positive);
        # omega: current angular speed (rad/s, signed by direction).
        self.theta = 0.0
        self.omega = 0.0
        self.state = 'HOVER'
        self.leg = None            # (x0, y0, duration, elapsed) for ENTER / RETURN
        # (stored as a dict: x0, y0 start, x1, y1 end, T duration in s, t elapsed in s)
        self.last_t = time.monotonic()
        self.last_warn = {}        # warning key -> monotonic time it was last logged (_warn_once)
        self.rearm_needed = False   # after HOLD, motion must be set false then true again
        self.timer = self.create_timer(1.0 / rate, self._step)
        self.get_logger().info(
            f"circle_trajectory: hovering at ({self.cx:.2f}, {self.cy:.2f}, {self.z:.2f}) m, "
            f"publishing {self._p('desired_topic')} at {rate:g} Hz. "
            "Start with: ros2 param set /circle_trajectory motion true")

    # ------------------------------------------------------------------ params
    def _p(self, name):
        """Current value of parameter name."""
        return self.get_parameter(name).value

    def _warn_once(self, key, text, period=5.0):
        """Log warning text at most once per period seconds for a given key (avoids log flooding)."""
        now = time.monotonic()
        if now - self.last_warn.get(key, -1e9) >= period:
            self.last_warn[key] = now
            self.get_logger().warn(text)

    def _targets(self):
        """Read the geometry parameters and return validated targets.

        Returns a dict with cx, cy (centre, m, clamped to +/-max_extent), r (radius, m, reduced so the
        whole circle stays inside +/-max_extent in x and y), z (height, m, clamped to
        [min_height, max_height]), omega (target angular speed, rad/s, signed by direction, period at
        least 0.5 s), yaw (rad) and yaw_mode (lower case string).
        """
        ext = abs(float(self._p('max_extent')))
        # Pad with zeros so a short or empty 'center' list still gives two values.
        c = list(self._p('center')) + [0.0, 0.0]
        cx, cy = float(c[0]), float(c[1])
        cx = min(max(cx, -ext), ext)
        cy = min(max(cy, -ext), ext)
        r = max(0.0, float(self._p('radius')))
        # Largest radius that keeps the circle inside the square [-ext, ext]^2 for this centre.
        r_max = max(0.0, ext - max(abs(cx), abs(cy)))
        if r > r_max:
            self._warn_once('radius', f'radius {r:.2f} m with centre ({cx:.2f}, {cy:.2f}) leaves '
                                      f'+/-{ext:.2f} m; using {r_max:.2f} m')
            r = r_max
        zmin, zmax = float(self._p('min_height')), float(self._p('max_height'))
        z = min(max(float(self._p('height')), zmin), zmax)
        period = float(self._p('period'))
        if period <= 0.5:
            self._warn_once('period', f'period {period:g} s is too short; using 0.5 s')
            period = 0.5
        direction = -1.0 if int(self._p('direction')) < 0 else 1.0
        return {'cx': cx, 'cy': cy, 'r': r, 'z': z, 'omega': direction * 2.0 * math.pi / period,
                'yaw': float(self._p('yaw')), 'yaw_mode': str(self._p('yaw_mode')).lower()}

    def _on_fsm(self, msg):
        """Store the flight stack FSM state (std_msgs/Int32)."""
        self.fsm = int(msg.data)

    def _on_pose(self, msg):
        """Store the measured yaw (rad) from a pose_6dof message [x, y, z, roll, pitch, yaw]."""
        if len(msg.data) >= 6:
            self.measured_yaw = float(msg.data[5])

    # ------------------------------------------------------------------ helpers
    def _set_state(self, s, why=''):
        """Change the state machine state and log the transition (with an optional reason)."""
        if s != self.state:
            self.get_logger().info(f'{self.state} -> {s}' + (f': {why}' if why else ''))
            self.state = s

    def _start_leg(self, x1, y1):
        """Start a smooth straight move from the current setpoint to (x1, y1) (m, RSF).

        The duration is chosen so the average speed is entry_speed / 1.5, which keeps the peak speed of
        the quintic profile (1.875 x average) near 1.25 x entry_speed; at least 1 s.
        """
        dist = math.hypot(x1 - self.x, y1 - self.y)
        dur = max(1.0, 1.5 * dist / max(0.05, float(self._p('entry_speed'))))
        self.leg = {'x0': self.x, 'y0': self.y, 'x1': x1, 'y1': y1, 'T': dur, 't': 0.0}

    def _leg_step(self, dt):
        """Advance the current straight move by dt seconds; update x, y, vel, acc. Returns True when done.

        Velocity and acceleration are the exact time derivatives of the quintic profile (chain rule
        with u = t / T); they are set to zero once the move is complete.
        """
        L = self.leg
        L['t'] += dt
        T = L['T']
        s, ds, dds = smootherstep(L['t'] / T)
        dx, dy = L['x1'] - L['x0'], L['y1'] - L['y0']
        self.x = L['x0'] + dx * s
        self.y = L['y0'] + dy * s
        done = L['t'] >= T
        k1, k2 = (0.0, 0.0) if done else (ds / T, dds / (T * T))
        self.vel = [dx * k1, dy * k1]
        self.acc = [dx * k2, dy * k2]
        return done

    def _circle_point(self):
        """Point (x, y) on the current (smoothed) circle at angle theta (m, RSF)."""
        return self.cx + self.r * math.cos(self.theta), self.cy + self.r * math.sin(self.theta)

    # ------------------------------------------------------------------ loop
    def _step(self):
        """Timer callback at rate_hz: update geometry, run the state machine, yaw, feed-forward, publish."""
        now = time.monotonic()
        # dt is clamped to 0.1 s so a stalled executor does not make the setpoint jump.
        dt = min(max(now - self.last_t, 0.0), 0.1)
        self.last_t = now
        g = self._targets()
        x_prev, y_prev, z_prev, yaw_prev = self.x, self.y, self.z, self.yaw_sp
        state_prev = self.state
        motion = bool(self._p('motion'))
        ramp = max(0.1, float(self._p('ramp_time')))
        alpha = abs(g['omega']) / ramp            # angular acceleration (rad/s^2)
        shift = float(self._p('max_shift_speed')) * dt

        # geometry follows the parameters smoothly
        # (each of centre x, centre y, radius and height moves at most max_shift_speed m/s)
        self.cx = approach(self.cx, g['cx'], shift)
        self.cy = approach(self.cy, g['cy'], shift)
        self.r = approach(self.r, g['r'], shift)
        self.z = approach(self.z, g['z'], shift)

        flying = (self.fsm == FLIGHT) or not bool(self._p('require_flight_state'))
        # Explain (rate limited) why motion=true does not start anything yet.
        if motion and not flying and self.state == 'HOVER':
            if self.fsm is None:
                self._warn_once('nofsm', 'motion is true but nothing received on '
                                         f"{self._p('fsm_state_topic')}; waiting (is the flight stack running?)")
            else:
                self._warn_once('notflying', f'motion is true but the flight stack is in state {self.fsm}, '
                                             'not FLIGHT (5); the circle starts once the drone is flying')

        # flight stack left FLIGHT while moving: freeze the setpoint
        if (self.state in ('ENTER', 'CIRCLE', 'STOPPING', 'RETURN') and bool(self._p('require_flight_state'))
                and self.fsm != FLIGHT):
            self.omega = 0.0
            self.leg = None
            self._set_state('HOLD', f'flight stack in state {self.fsm}; holding the setpoint')
            self.rearm_needed = True

        # ---- state machine
        if self.state == 'HOLD':
            if self.fsm in ON_GROUND or self.fsm is None:
                self.x, self.y = self.cx, self.cy
                self._set_state('HOVER', 'drone on the ground; setpoint back to the centre')

        elif self.state == 'HOVER':
            self.x = approach(self.x, self.cx, shift)
            self.y = approach(self.y, self.cy, shift)
            # Re-arm logic after HOLD: motion must be seen false once before a new start is accepted.
            if not motion:
                self.rearm_needed = False
            elif self.rearm_needed:
                self._warn_once('rearm', 'the circle was interrupted (flight stack left FLIGHT); set motion '
                                         'false and then true again to restart it', 10.0)
            if motion and flying and not self.rearm_needed:
                # Start: move to the circle point at start_angle with omega = 0. The log line reports
                # tangential speed v = |omega| r and centripetal acceleration v |omega| = omega^2 r.
                self.theta = float(self._p('start_angle'))
                self.omega = 0.0
                self._start_leg(*self._circle_point())
                v = abs(g['omega']) * g['r']
                self._set_state('ENTER', f"radius {g['r']:.2f} m, height {g['z']:.2f} m, "
                                         f"{2 * math.pi / abs(g['omega']):.1f} s/rev, {v:.2f} m/s, "
                                         f"centripetal {v * abs(g['omega']):.2f} m/s^2")

        elif self.state == 'ENTER':
            self.leg['x1'], self.leg['y1'] = self._circle_point()   # follow centre/radius changes
            if self._leg_step(dt):
                self.leg = None
                self._set_state('CIRCLE')
            elif not motion:
                self.leg = None
                self._start_leg(self.cx, self.cy)
                self._set_state('RETURN', 'motion turned off')

        elif self.state in ('CIRCLE', 'STOPPING'):
            # CIRCLE ramps omega up to the target, STOPPING ramps it down to 0 (constant angular
            # acceleration alpha). theta is integrated with the explicit Euler method.
            if self.state == 'CIRCLE' and not motion:
                self._set_state('STOPPING', 'motion turned off')
            elif self.state == 'STOPPING' and motion:
                self._set_state('CIRCLE', 'motion turned on again')
            target = g['omega'] if self.state == 'CIRCLE' else 0.0
            new_omega = approach(self.omega, target, alpha * dt)
            omega_dot = (new_omega - self.omega) / dt if dt > 0 else 0.0
            self.omega = new_omega
            self.theta += self.omega * dt
            self.x, self.y = self._circle_point()
            # Analytic derivatives of p = c + r [cos(theta), sin(theta)] (r treated as constant):
            #   v = r w [-sin, cos],  a = r w_dot [-sin, cos] - r w^2 [cos, sin]
            c, s_ = math.cos(self.theta), math.sin(self.theta)
            w, r = self.omega, self.r
            self.vel = [-r * w * s_, r * w * c]
            self.acc = [-r * omega_dot * s_ - r * w * w * c, r * omega_dot * c - r * w * w * s_]
            if self.state == 'STOPPING' and self.omega == 0.0:
                self._start_leg(self.cx, self.cy)
                self._set_state('RETURN')

        elif self.state == 'RETURN':
            # The end point follows the (possibly moving) centre.
            self.leg['x1'], self.leg['y1'] = self.cx, self.cy
            if self._leg_step(dt):
                self.leg = None
                self._set_state('HOVER')

        # yaw
        mode = g['yaw_mode']
        on_ground = self.fsm is None or self.fsm in ON_GROUND
        if on_ground and self.state == 'HOVER' and self.measured_yaw is not None:
            # follow the drone's heading while it sits on the ground (no turn at takeoff)
            self.hold_yaw = self.measured_yaw
        hold = self.hold_yaw if self.hold_yaw is not None else g['yaw']
        # Desired yaw: tangent = direction of travel (theta +/- 90 deg depending on the direction of
        # rotation), center = pointing from the drone to the centre (theta + 180 deg).
        if self.state in ('CIRCLE', 'STOPPING') and mode == 'tangent':
            want = self.theta + math.copysign(math.pi / 2, g['omega'])
        elif self.state in ('CIRCLE', 'STOPPING') and mode == 'center':
            want = self.theta + math.pi
        elif mode == 'fixed':
            want = g['yaw']
        else:  # hold (and tangent / center outside the circle)
            want = hold
        if on_ground and self.state == 'HOVER':
            # on the ground the setpoint simply follows (no rate limit), on the same
            # 2*pi branch as the measured (unwrapped) yaw so the drone never spins round
            if self.measured_yaw is not None:
                m = self.measured_yaw
                want = m + math.atan2(math.sin(want - m), math.cos(want - m))
            self.yaw_sp = want
        # keep yaw continuous (the flight stack yaw reference is unwrapped)
        # err is the shortest signed angle from yaw_sp to want, in (-pi, pi] (atan2 of sin / cos wraps
        # it); yaw_sp moves toward want by at most max_yaw_rate * dt and is never wrapped itself.
        err = math.atan2(math.sin(want - self.yaw_sp), math.cos(want - self.yaw_sp)) \
            if not (on_ground and self.state == 'HOVER') else 0.0
        max_dyaw = abs(float(self._p('max_yaw_rate'))) * dt
        self.yaw_sp += min(max(err, -max_dyaw), max_dyaw)

        # feed-forward: exact for ENTER / CIRCLE / STOPPING / RETURN (set above);
        # HOVER / HOLD and state changes use the finite difference, without acceleration
        if dt > 0:
            moving = self.state in ('ENTER', 'CIRCLE', 'STOPPING', 'RETURN') and state_prev == self.state
            if not moving:
                self.vel = [(self.x - x_prev) / dt, (self.y - y_prev) / dt]
                self.acc = [0.0, 0.0]
                if self.state == 'HOLD':
                    self.vel = [0.0, 0.0]
            # z and yaw only change through rate limiters, so a finite difference is exact enough.
            # On the ground the yaw setpoint just tracks the measurement, which is not a commanded
            # motion, hence no yaw rate feed-forward there.
            self.vz = (self.z - z_prev) / dt
            self.yaw_rate = 0.0 if on_ground else (self.yaw_sp - yaw_prev) / dt

        self._publish()

    def _publish(self):
        """Publish the setpoint, the feed-forward (if enabled), the state string and the RViz pose.

        The RViz pose orientation is a pure yaw rotation about z: q = (0, 0, sin(yaw / 2), cos(yaw / 2)).
        """
        m = Float64MultiArray()
        m.layout.dim = [MultiArrayDimension(label='x,y,z,yaw', size=4, stride=4)]
        m.data = [float(self.x), float(self.y), float(self.z), float(self.yaw_sp)]
        self.pub.publish(m)
        if self.pub_ff is not None:
            f = Float64MultiArray()
            f.layout.dim = [MultiArrayDimension(label='vx,vy,vz,yaw_rate,ax,ay,az,yaw_acc', size=8, stride=8)]
            f.data = [float(self.vel[0]), float(self.vel[1]), float(self.vz), float(self.yaw_rate),
                      float(self.acc[0]), float(self.acc[1]), 0.0, 0.0]
            self.pub_ff.publish(f)
        self.pub_state.publish(String(data=self.state))
        p = PoseStamped()
        p.header.stamp = self.get_clock().now().to_msg()
        p.header.frame_id = str(self._p('frame_id'))
        p.pose.position.x, p.pose.position.y, p.pose.position.z = m.data[0], m.data[1], m.data[2]
        p.pose.orientation.z = math.sin(self.yaw_sp / 2.0)
        p.pose.orientation.w = math.cos(self.yaw_sp / 2.0)
        self.pub_pose.publish(p)


def main(args=None):
    """Entry point: spin CircleTrajectory until Ctrl+C, then clean up."""
    rclpy.init(args=args)
    node = CircleTrajectory()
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
