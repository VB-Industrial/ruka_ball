"""ROS telemetry and target bridge. Camera measurements go directly to ruka_cv."""
import logging
import math
import threading
import time


class Monitor:
    def __init__(self):
        self.samples = {}
        self.done = threading.Event()
        self.lock = threading.Lock()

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
        data = dict(ros=True, camera='camera' in fresh or 'detection' in fresh,
                    observation='external' if seen else 'stopped')
        if 'detection' in fresh:
            data['valid'] = fresh['detection'] is not None
            data['pixels'] = fresh['detection']
        if 'joints' in fresh:
            data['joints'] = fresh['joints']
        data['duplicate'] = seen > 1
        if 'gains' in fresh:
            data['actualPid'] = fresh['gains']
        if 'status' in fresh:
            x, y, active = fresh['status']
            data['engaged'] = active == 1.
            data['applied'] = [x, y]
        if seen:
            data['stream'] = 'twist' in fresh
            data['joint45'] = fresh.get('joint45')
            if data['stream']:
                data['filtered'], data['speed'], data['sample'] = fresh['twist']
        return data

    def prepare(self):
        with self.lock:
            self.samples.pop('twist', None)
            self.samples.pop('status', None)
            self.samples.pop('joints', None)

    def connected(self):
        return self.goal.get_subscription_count() == 1

    def publish(self, xy):
        from geometry_msgs.msg import Point
        self.goal.publish(Point(x=xy[0], y=xy[1]))

    def publish_pid(self, gains):
        from geometry_msgs.msg import Twist
        if self.pid.get_subscription_count() != 1:
            return False
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.linear.z = map(float, gains[:3])
        msg.angular.x, msg.angular.y, msg.angular.z = map(float, gains[3:])
        self.pid.publish(msg)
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

            self.pid = node.create_publisher(Twist, '/ball_ui/PID', 1)

            def gains(msg):
                values = [msg.linear.x, msg.linear.y, msg.linear.z,
                          msg.angular.x, msg.angular.y, msg.angular.z]
                if all(math.isfinite(v) for v in values):
                    self.update('gains', values)

            node.create_subscription(Twist, '/ball_ui/pid_state', gains, qos)
            self.goal = node.create_publisher(Point, '/ball_ui/goto_x_y', 1)
            node.create_subscription(Point, '/ball_ui/status',
                                     lambda msg: self.update('status', (msg.x, msg.y, msg.z)), qos)

            def detection(msg):
                p = msg.point
                valid = msg.header.frame_id == 'camera' and p.z == 1 and all(
                    math.isfinite(x) for x in (p.x, p.y))
                self.update('detection', [p.x, p.y] if valid else None)

            def feedback(msg):
                if (list(msg.name) == list('123456') and len(msg.position) == 6
                        and all(math.isfinite(x) for x in msg.position)):
                    self.update('joints', list(map(math.degrees, msg.position)))

            node.create_subscription(JointState, '/ball_ui/feedback', feedback, qos)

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

            node.create_subscription(PointStamped, '/ball_center',
                                     lambda _: self.update('camera', True), qos)
            node.create_subscription(PointStamped, '/ball_detection', detection, qos)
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
