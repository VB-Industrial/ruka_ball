"""Receive-only bridge. Pixel values never enter the millimetre controller."""
import logging
import math
import threading
import time


class Monitor:
    def __init__(self):
        self.samples = {}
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
        if seen:
            data['stream'] = 'twist' in fresh
            data['joint45'] = fresh.get('joint45')
            data['filtered'] = fresh.get('twist')
        return data

    def run(self):
        try:
            import rclpy
            from geometry_msgs.msg import PointStamped, TwistStamped
            from sensor_msgs.msg import JointState
            from rclpy.qos import qos_profile_sensor_data as qos
            rclpy.init()
            node = rclpy.create_node('ball_ui_monitor', start_parameter_services=False)

            def detection(msg):
                p = msg.point
                valid = msg.header.frame_id == 'camera' and p.z == 1 and all(
                    math.isfinite(x) for x in (p.x, p.y))
                self.update('detection', [p.x, p.y] if valid else None)

            def angles(msg):
                if list(msg.name) == ['x_4', 'y_5'] and len(msg.position) == 2:
                    if all(math.isfinite(x) for x in msg.position):
                        self.update('joint45', list(map(math.degrees, msg.position)))

            def twist(msg):
                p = msg.twist.angular
                if math.isfinite(p.x) and math.isfinite(p.y):
                    self.update('twist', [p.x, p.y])

            node.create_subscription(PointStamped, '/ball_center',
                                     lambda _: self.update('camera', True), qos)
            node.create_subscription(PointStamped, '/ball_detection', detection, qos)
            node.create_subscription(JointState, '/joint_state', angles, qos)
            node.create_subscription(TwistStamped, '/ball_twist', twist, qos)
            while rclpy.ok():
                self.update('graph', 'ruka_ball_controller' in node.get_node_names())
                until = time.monotonic() + .25
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=.1)
        except Exception:
            logging.exception('ROS monitor unavailable')
