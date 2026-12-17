"""Adapter for the installed Iron ruka_cv node. No controller calculations."""
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

SCALE = 250 / 100
# Detector ROI in camera pixels. This is only an additional visibility check.
MASK = [(70, 25), (570, 25), (610, 455), (35, 455)]
BINARY = '/opt/ball-ui/ruka_cv'


def visible(x, y):
    return all((b[0]-a[0])*(y-a[1]) >= (b[1]-a[1])*(x-a[0])
               for a, b in zip(MASK, MASK[1:]+MASK[:1]))


class Workspace:
    center = [0., 0.]

    def __init__(self, camera_center, radius_px):
        x, y = camera_center
        if not (visible(x, y) and math.isfinite(radius_px) and radius_px > 0):
            raise ValueError('Invalid center or workspace')
        self.origin = (y, x)  # cv_cb maps camera y -> regulator x
        self.radius = radius_px / SCALE
        self.frame = json.dumps([self.origin, SCALE, radius_px, 'raw-v1'])
        self.boundary = []
        for i in range(120):
            a = math.tau*i/120
            v = [math.cos(a), math.sin(a)]
            lo, hi = 0., self.radius
            for _ in range(24):
                r = (lo+hi)/2
                if self.safe([r*u for u in v]):
                    lo = r
                else:
                    hi = r
            self.boundary.append([lo*u for u in v])

    def from_regulator(self, xy):
        return [(p-o)/SCALE for p, o in zip(xy, self.origin)]

    def to_regulator(self, xy):
        return [v*SCALE+o for v, o in zip(xy, self.origin)]

    def safe(self, xy):
        y, x = self.to_regulator(xy)
        return math.hypot(*xy) <= self.radius and visible(x, y)


class Arm(Workspace):
    def __init__(self, monitor, **config):
        super().__init__(**config)
        self.monitor = monitor
        monitor.accept = lambda x, y: self.safe(self.from_regulator([y, x]))
        self.process = None
        self.target = None

    def blocked(self, data):
        if not data.get('ros'):
            return 'hardware'
        if data['observation'] == 'external' and self.process is None:
            return 'external'
        if not data.get('valid'):
            return 'lost'
        if not self.safe(self.from_regulator(data['pixels'][::-1])):
            return 'outside'
        if not os.access(BINARY, os.X_OK):
            return 'missing'
        return None

    def start(self):
        data = self.monitor.state()
        reason = self.blocked(data)
        if reason:
            return reason
        if self.process is not None or any(
                p.read_text().strip() in ('ruka_cv', 'ruka_traj')
                for p in Path('/proc').glob('[0-9]*/comm') if p.exists()):
            return 'external'
        # No controller input until the first target has been delivered.
        self.monitor.prepare()
        self.process = subprocess.Popen([BINARY, '--ros-args',
            '-r', '/goto_x_y:=/ball_ui/goto_x_y',
            '-r', '/ball_center:=/ball_ui/ball_center',
            '-r', '/calibration_enable:=/ball_ui/calibration_enable',
            '-r', '/PID:=/ball_ui/PID'], start_new_session=True)
        self.target = self.from_regulator(data['pixels'][::-1])
        self.sent = None

    def ready(self, d):
        if not d.get('joints'):
            return False
        if self.sent is None:
            if not self.monitor.connected():
                return False
            self.set_target(self.from_regulator(self.monitor.state()['pixels'][::-1]))
            self.sent = time.monotonic()
            return False
        if not self.monitor.feeding and self.monitor.acknowledged():
            self.monitor.feeding = True
        return self.monitor.feeding and d.get('stream')

    def set_target(self, point):
        if (self.blocked(self.monitor.state()) or self.monitor.loss
                or not self.safe(point) or not self.monitor.connected()):
            raise RuntimeError('No target receiver or outside workspace')
        self.monitor.publish(self.to_regulator(point))
        self.target = point

    def stop(self):
        self.monitor.feeding = False
        p = self.process
        if p is not None and p.poll() is None:
            p.send_signal(signal.SIGINT)
            try:
                p.wait(timeout=2)
            except subprocess.TimeoutExpired:
                p.terminate()
                p.wait(timeout=2)
        self.process = None
        self.target = None

    def read(self):
        d = self.monitor.state()
        reason = self.blocked(d)
        if reason:
            return dict(reason=reason)
        if self.process is None or self.process.poll() is not None or d.get('duplicate'):
            return dict(reason='hardware')
        if self.monitor.loss:
            return dict(reason='lost')
        if not self.ready(d):
            return dict(waiting=True)
        return dict(position=self.from_regulator(d['filtered']), target=self.target,
                    speed=d['speed']/SCALE, sample=d['sample'], valid=True, loop=True)
