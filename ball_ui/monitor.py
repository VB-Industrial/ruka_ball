"""ROS telemetry and target bridge. Camera measurements go directly to ruka_cv."""
import logging
import math
import re
import threading
import time


class Monitor:
    def __init__(self):
        self.samples = {}
        self.done = threading.Event()
        self.lock = threading.RLock()
        self.prepare()

    def calibration_command(self, value):
        # A request alone does not establish a new origin.
        with self.lock:
            if value == 0 and self.collecting:
                self.pending = True

    def calibration_log(self, name, message):
        if name != 'ruka_ball_controller':
            return
        with self.lock:
            if message == 'Calibration enabled':
                self.collecting = True
                self.pending = False
                return
            if not message.startswith('Calibration finished.'):
                return
            found = re.search(r'Camera offsets: x=(-?\d+(?:\.\d+)?) px, y=(-?\d+(?:\.\d+)?) px', message)
            self.pending = True
            if found:
                self.zero = tuple(map(float, found.groups()))
                self.collecting = self.pending = False
                self.generation += 1
                self.samples.pop('twist', None)

    def calibration(self):
        with self.lock:
            return self.generation, self.zero, self.collecting, self.pending

    def request_calibration(self):
        from std_msgs.msg import Int16
        with self.lock:
            if self.pending or self.calibration_pub.get_subscription_count() < 2:
                return False
            self.calibration_pub.publish(Int16(data=0 if self.collecting else 1))
            self.pending = True
            return True

    def update(self, name, value):
        with self.lock:
            self.samples[name] = (time.monotonic(), value)

    def state(self):
        with self.lock:
            now = time.monotonic()
            fresh = {k: v for k, (stamp, v) in self.samples.items() if now - stamp < 1}
        if 'graph' not in fresh:
            return dict(ros=False, observation='unknown')
        seen = fresh['graph']
        data = dict(ros=True, camera='camera' in fresh, pixels=fresh.get('camera'),
                    changing='movement' in fresh, duplicate=seen > 1,
                    observation='external' if seen else 'stopped')
        with self.lock:
            if 'lastPid' in self.samples:
                data['lastPid'] = self.samples['lastPid'][1]
        data['stream'] = 'twist' in fresh
        data['joint45'] = fresh.get('joint45')
        if data['stream']:
            data['filtered'], data['speed'], data['sample'] = fresh['twist']
        return data

    def camera(self, pixels):
        # The stock detector repeats the last point when tracking is lost.
        # A change is evidence of an update, not proof of detection.
        now = time.monotonic()
        with self.lock:
            last = self.samples.get('camera')
            if last and now-last[0] < 1 and last[1] != pixels:
                self.samples['movement'] = now, True
            self.samples['camera'] = now, pixels

    def prepare(self):
        with self.lock:
            self.zero = None
            self.collecting = True  # start_calibration() in stock main()
            self.pending = False
            self.generation = 0
            for name in ('twist', 'lastPid', 'joint45'):
                self.samples.pop(name, None)

    def connected(self):
        return self.goal.get_subscription_count() >= 1

    def publish(self, xy):
        from geometry_msgs.msg import Point
        self.goal.publish(Point(x=xy[0], y=xy[1]))

    def publish_pid(self, gains):
        from geometry_msgs.msg import Twist
        if self.pid.get_subscription_count() < 1:
            return False
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.linear.z = map(float, gains[:3])
        msg.angular.x, msg.angular.y, msg.angular.z = map(float, gains[3:])
        self.pid.publish(msg)
        self.update("lastPid", gains)
        return True

    def run(self):
        try:
            import rclpy
            from geometry_msgs.msg import Point, PointStamped, Twist, TwistStamped
            from sensor_msgs.msg import JointState
            from rclpy.qos import qos_profile_sensor_data as qos
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node('ball_ui_monitor', start_parameter_services=False)
            from rclpy.executors import SingleThreadedExecutor
            executor = SingleThreadedExecutor()
            executor.add_node(node)

            from rcl_interfaces.msg import Log
            from std_msgs.msg import Int16
            # Volatile subscriptions avoid replaying another process's offset.
            node.create_subscription(Log, '/rosout',
                                     lambda msg: self.calibration_log(msg.name, msg.msg), 100)
            node.create_subscription(Int16, '/calibration_enable',
                                     lambda msg: self.calibration_command(msg.data), 10)
            self.calibration_pub = node.create_publisher(Int16, '/calibration_enable', 1)
            self.pid = node.create_publisher(Twist, '/PID', 1)

            self.goal = node.create_publisher(Point, '/goto_x_y', 1)

            def detection(msg):
                p = msg.point
                if math.isfinite(p.x) and math.isfinite(p.y):
                    self.camera([p.x, p.y])

            def angles(msg):
                if list(msg.name) == ['x_4', 'y_5'] and len(msg.position) == 2:
                    if all(math.isfinite(x) for x in msg.position):
                        self.update('joint45', list(map(math.degrees, msg.position)))

            def twist(msg):
                p = msg.twist.angular
                if math.isfinite(p.x) and math.isfinite(p.y):
                    speed = math.hypot(msg.twist.linear.x, msg.twist.linear.y)
                    if math.isfinite(speed):
                        self.update('twist', ([p.x, p.y], speed, time.monotonic()))

            node.create_subscription(PointStamped, '/ball_center', detection, qos)
            node.create_subscription(JointState, '/joint_state', angles, qos)
            node.create_subscription(TwistStamped, '/ball_twist', twist, qos)
            while rclpy.ok() and not self.done.is_set():
                self.update('graph', node.get_node_names().count('ruka_ball_controller'))
                until = time.monotonic() + .25
                while time.monotonic() < until:
                    executor.spin_once(timeout_sec=.1)
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            logging.exception('ROS monitor unavailable')
