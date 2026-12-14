"""ROS 2 base driver: /cmd_vel in, both drive sides out, /odom + TF from the encoders.

Differential (skid-steer) drive on a TB6612FNG, one quadrature encoder per
side, using the GPIO classes in hardware.py.

Per control tick (control_rate, default 50 Hz):
    1. Read encoder counts -> per-wheel distance and filtered speed.
    2. Integrate odometry (x, y, yaw); publish nav_msgs/Odometry on /odom and,
       if publish_tf, the odom -> base_footprint transform.
    3. Turn the latest Twist into left/right wheel speeds, apply the speed and
       acceleration limits, and set each side's duty with feedforward + PI on
       the measured wheel speed (or feedforward only if closed_loop is false).

Sign convention after the *_invert parameters: positive wheel speed and
positive counts both mean the wheel drives the robot forward.

Safety:
    * No /cmd_vel for cmd_timeout seconds -> wheel targets go to 0.
    * Linear/angular speed caps, a wheel acceleration limit and a duty cap.
    * Runaway guard: a wheel that keeps turning against its command (wrong
      invert setting, swapped wires) latches a fault and stops the motors
      until the node is restarted.
    * On shutdown, Ctrl+C, SIGTERM, SIGHUP or an exception: PWM 0, all IN
      pins LOW, STBY LOW.
"""

import math
import signal
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from my_robot_base import hardware as hw

SIDES = ('left', 'right')
STOP_EPS_MPS = 0.005        # wheel targets below this count as "stop"
RUNAWAY_MIN_TARGET = 0.05   # m/s; runaway guard only acts above this target
RUNAWAY_MIN_SPEED = 0.03    # m/s; ...and when the wrong-way speed exceeds this


class WheelSide:
    """Speed measurement and feedforward + PI speed control for one side.

    Holds no GPIO handles of its own; the caller passes encoder counts in and
    sends the returned duty to the driver.
    """

    def __init__(self, metres_per_count, motor_invert, encoder_invert, gains):
        """Set up one side.

        Args:
            metres_per_count (float): wheel travel per encoder count in m, > 0
                (2*pi*wheel_radius / counts_per_rev).
            motor_invert (bool): flip the duty sign so positive duty drives
                the robot forward.
            encoder_invert (bool): flip the count sign so forward travel
                gives positive counts.
            gains (dict): 'duty_per_mps' (%/(m/s), >= 0), 'min_duty'
                (%, 0..100, static-friction offset), 'kp' (%/(m/s), >= 0),
                'ki' (%/m, >= 0), 'i_limit' (%, >= 0, integrator clamp),
                'max_duty' (%, 0..100), 'speed_alpha' (EMA factor, 0 < a <= 1),
                'closed_loop' (bool).
        """
        self.metres_per_count = metres_per_count
        self.motor_sign = -1.0 if motor_invert else 1.0
        self.encoder_sign = -1 if encoder_invert else 1
        self.g = gains
        self.last_count = None
        self.speed = 0.0          # filtered wheel speed, m/s
        self.integral = 0.0       # PI integrator, % duty
        self.wrong_way_s = 0.0    # time spent turning against the command, s

    def update_speed(self, raw_count, dt):
        """Convert a new cumulative encoder count into distance and speed.

        Args:
            raw_count (int): cumulative count from QuadratureEncoder.read().
            dt (float): time since the previous call in s, > 0.

        Returns:
            float: distance travelled since the previous call in m (signed,
            positive = forward). 0.0 on the first call.
        """
        count = raw_count * self.encoder_sign
        if self.last_count is None:
            self.last_count = count
            return 0.0
        distance = (count - self.last_count) * self.metres_per_count
        self.last_count = count
        a = self.g['speed_alpha']
        self.speed += a * (distance / dt - self.speed)
        return distance

    def compute_duty(self, target, dt):
        """Feedforward + PI duty for a target wheel speed.

        Args:
            target (float): target wheel speed in m/s (signed, positive = forward).
            dt (float): control period in s, > 0.

        Returns:
            float: signed duty in percent for TB6612.set_duty(),
            -max_duty..max_duty, with the motor_invert sign applied.
        """
        g = self.g
        if abs(target) < STOP_EPS_MPS:
            self.integral = 0.0
            return 0.0
        duty = g['duty_per_mps'] * target + math.copysign(g['min_duty'], target)
        if g['closed_loop']:
            error = target - self.speed
            self.integral = max(-g['i_limit'], min(g['i_limit'], self.integral + g['ki'] * error * dt))
            duty += g['kp'] * error + self.integral
        # Never let the controller push the wheel against its own target.
        duty = max(0.0, duty) if target > 0 else min(0.0, duty)
        duty = max(-g['max_duty'], min(g['max_duty'], duty))
        return duty * self.motor_sign

    def check_runaway(self, target, dt, limit_s):
        """Track how long the wheel turns against its command.

        Args:
            target (float): current target wheel speed in m/s.
            dt (float): control period in s, > 0.
            limit_s (float): allowed wrong-way time in s, > 0.

        Returns:
            bool: True if the wheel has turned the wrong way for longer than
            limit_s (fault), else False.
        """
        wrong = (abs(target) > RUNAWAY_MIN_TARGET and abs(self.speed) > RUNAWAY_MIN_SPEED
                 and target * self.speed < 0)
        self.wrong_way_s = self.wrong_way_s + dt if wrong else 0.0
        return self.wrong_way_s > limit_s


class BaseDriver(Node):
    """ROS 2 node that owns the motor driver and encoders."""

    def __init__(self):
        """Declare parameters, open the GPIO hardware and start the control timer.

        Raises:
            RuntimeError: if the GPIO header chip cannot be opened.
            lgpio.error: if a GPIO line cannot be claimed.
        """
        super().__init__('base_driver')
        p = self._declare_params()
        self.p = p
        self.metres_per_count = 2.0 * math.pi * p['wheel_radius'] / p['counts_per_rev']

        gains = {k: p[k] for k in ('duty_per_mps', 'min_duty', 'kp', 'ki', 'i_limit',
                                   'max_duty', 'speed_alpha', 'closed_loop')}
        self.sides = {s: WheelSide(self.metres_per_count, p[f'{s}_motor_invert'],
                                   p[f'{s}_encoder_invert'], gains) for s in SIDES}

        # Hardware: driver first, so STBY and every IN/PWM pin are LOW before
        # the encoders are set up.
        self.chip = None
        self.driver = None
        self.encoders = {}
        try:
            self.chip, label = hw.open_header_chip()
            self.driver = hw.TB6612(self.chip, hw.STBY_PIN, hw.MOTOR_PINS)
            for s in SIDES:
                a, b = hw.ENCODER_PINS[s]
                self.encoders[s] = hw.QuadratureEncoder(self.chip, a, b, pull_up=p['encoder_pull_up'])
        except Exception:
            # main() never sees a half-built node, so clean up here.
            self.shutdown_hardware()
            raise
        self.driver.enable()

        self.x = self.y = self.yaw = 0.0
        self.cmd = (0.0, 0.0)                    # (linear m/s, angular rad/s), clamped
        self.last_cmd_time = None
        self.targets = {s: 0.0 for s in SIDES}   # acceleration-limited wheel targets, m/s
        self.fault = False
        self.last_tick = time.monotonic()

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self) if p['publish_tf'] else None
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd_vel, 10)
        self.create_timer(1.0 / p['control_rate'], self._control_step)
        self.get_logger().info(
            f'base_driver up on {label}: {p["counts_per_rev"]:g} counts/rev, '
            f'r={p["wheel_radius"]:g} m, sep={p["wheel_separation"]:g} m, '
            f'{"closed" if p["closed_loop"] else "open"} loop at {p["control_rate"]:g} Hz')

    def _declare_params(self):
        """Declare all ROS parameters with defaults and return their values.

        Returns:
            dict: parameter name -> value. Units: metres, seconds, m/s, rad/s,
            percent duty. Ranges are documented in config/base_params.yaml.

        Raises:
            ValueError: if a value is out of its valid range.
        """
        defaults = {
            'wheel_radius': 0.0325, 'wheel_separation': 0.14, 'counts_per_rev': 584.5,
            'control_rate': 50.0, 'cmd_timeout': 0.5,
            'max_linear': 0.3, 'max_angular': 1.5, 'max_wheel_accel': 0.5,
            'max_duty': 60.0, 'duty_per_mps': 59.0, 'min_duty': 8.0,
            'closed_loop': True, 'kp': 40.0, 'ki': 60.0, 'i_limit': 30.0, 'speed_alpha': 0.3,
            'runaway_time': 0.5,
            'left_motor_invert': True, 'right_motor_invert': True,
            'left_encoder_invert': False, 'right_encoder_invert': True,
            'encoder_pull_up': True,
            'odom_frame': 'odom', 'base_frame': 'base_footprint', 'publish_tf': True,
        }
        p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        positive = ('wheel_radius', 'wheel_separation', 'counts_per_rev', 'control_rate',
                    'cmd_timeout', 'max_linear', 'max_angular', 'max_wheel_accel', 'runaway_time')
        for k in positive:
            if not p[k] > 0:
                raise ValueError(f'parameter {k} must be > 0, got {p[k]}')
        if not 0 < p['max_duty'] <= 100 or not 0 <= p['min_duty'] < p['max_duty']:
            raise ValueError('need 0 <= min_duty < max_duty <= 100')
        if not 0 < p['speed_alpha'] <= 1:
            raise ValueError('speed_alpha must be in (0, 1]')
        return p

    def _on_cmd_vel(self, msg):
        """Store the latest velocity command, clamped to the speed caps.

        Args:
            msg (geometry_msgs.msg.Twist): linear.x in m/s (forward +),
                angular.z in rad/s (left/CCW +). Other fields are ignored.
        """
        v = max(-self.p['max_linear'], min(self.p['max_linear'], msg.linear.x))
        w = max(-self.p['max_angular'], min(self.p['max_angular'], msg.angular.z))
        self.cmd = (v, w)
        self.last_cmd_time = time.monotonic()

    def _control_step(self):
        """Timer callback: measure, publish odometry, then drive the motors."""
        now = time.monotonic()
        dt = now - self.last_tick
        self.last_tick = now
        if dt <= 0.0:
            return

        # 1. Measure
        dist = {s: self.sides[s].update_speed(self.encoders[s].read()[0], dt) for s in SIDES}

        # 2. Odometry (midpoint integration)
        sep = self.p['wheel_separation']
        ds = (dist['left'] + dist['right']) / 2.0
        dyaw = (dist['right'] - dist['left']) / sep
        self.x += ds * math.cos(self.yaw + dyaw / 2.0)
        self.y += ds * math.sin(self.yaw + dyaw / 2.0)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        v_meas = (self.sides['left'].speed + self.sides['right'].speed) / 2.0
        w_meas = (self.sides['right'].speed - self.sides['left'].speed) / sep
        self._publish_odometry(v_meas, w_meas)

        # 3. Drive
        if self.fault:
            return
        fresh = self.last_cmd_time is not None and now - self.last_cmd_time < self.p['cmd_timeout']
        v, w = self.cmd if fresh else (0.0, 0.0)
        wanted = {'left': v - w * sep / 2.0, 'right': v + w * sep / 2.0}
        step = self.p['max_wheel_accel'] * dt
        for s in SIDES:
            t = self.targets[s]
            self.targets[s] = t + max(-step, min(step, wanted[s] - t))
            if self.sides[s].check_runaway(self.targets[s], dt, self.p['runaway_time']):
                self._latch_fault(s)
                return
        for s in SIDES:
            self.driver.set_duty(s, self.sides[s].compute_duty(self.targets[s], dt))

    def _publish_odometry(self, v, w):
        """Publish nav_msgs/Odometry and, if enabled, the odom -> base TF.

        Args:
            v (float): measured forward speed of the base in m/s.
            w (float): measured yaw rate of the base in rad/s.
        """
        stamp = self.get_clock().now().to_msg()
        qz, qw = math.sin(self.yaw / 2.0), math.cos(self.yaw / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.p['odom_frame']
        odom.child_frame_id = self.p['base_frame']
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        # Diagonal covariances: x, y, yaw are estimated; z/roll/pitch are not
        # measured on a planar robot, so they get a huge variance.
        for cov in (odom.pose.covariance, odom.twist.covariance):
            for i, var in enumerate((1e-3, 1e-3, 1e6, 1e6, 1e6, 1e-2)):
                cov[i * 7] = var
        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.p['odom_frame']
            tf.child_frame_id = self.p['base_frame']
            tf.transform.translation.x = self.x
            tf.transform.translation.y = self.y
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf)

    def _latch_fault(self, side):
        """Stop both motors and refuse further motion until restart.

        Args:
            side (str): the side that turned against its command.
        """
        self.fault = True
        self.driver.shutdown()
        self.get_logger().error(
            f'{side} wheel turned against its command for more than '
            f'{self.p["runaway_time"]:g} s. Motors stopped. Check {side}_motor_invert / '
            f'{side}_encoder_invert (they must agree), then restart the node.')

    def shutdown_hardware(self):
        """Put the driver in its safe state and release the GPIO chip.

        Safe to call more than once and on a partly initialised node.
        """
        if self.driver is not None:
            self.driver.shutdown()
        for enc in self.encoders.values():
            enc.close()
        self.encoders = {}
        if self.chip is not None:
            hw.lgpio.gpiochip_close(self.chip)
            self.chip = None


def _raise_exit(signum, frame):
    """Signal handler: turn SIGHUP (SSH hang-up) into SystemExit so cleanup runs.

    Args:
        signum (int): received signal number.
        frame (frame | None): current stack frame (unused).

    Raises:
        SystemExit: always, with exit code 128 + signum.
    """
    raise SystemExit(128 + signum)


def main(args=None):
    """Run the base driver node until shutdown, then make the motors safe.

    Args:
        args (list[str] | None): ROS command-line arguments; None = sys.argv.
    """
    rclpy.init(args=args)
    signal.signal(signal.SIGHUP, _raise_exit)   # rclpy already handles SIGINT/SIGTERM
    node = None
    try:
        node = BaseDriver()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        if node is not None:
            node.shutdown_hardware()
            node.get_logger().info('Driver safe: PWM 0, all IN pins LOW, STBY LOW.')
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
