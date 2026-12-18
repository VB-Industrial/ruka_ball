"""Adapter for the installed Iron ruka_cv node. No controller calculations."""
import json
import shutil
import signal
import subprocess
from pathlib import Path

SCALE = 250 / 100
# Detector ROI in camera pixels. This is only an additional visibility check.
MASK = [
    (76, 46), (101, 23), (145, 14), (215, 0), (501, 0),
    (536, 20), (551, 99), (561, 180), (565, 260), (563, 340),
    (553, 430), (528, 455), (485, 468), (390, 477), (310, 479),
    (144, 478), (118, 470), (94, 448), (82, 386), (71, 315),
    (65, 250), (64, 195), (68, 116),
]
LAUNCH = ['ros2', 'launch', 'ruka_ball', 'ruka_cv.launch.py']


def visible(x, y):
    return all((b[0]-a[0])*(y-a[1]) >= (b[1]-a[1])*(x-a[0])
               for a, b in zip(MASK, MASK[1:]+MASK[:1]))


class Workspace:
    center = [0., 0.]

    def __init__(self, camera_center, radius_px=None):
        x, y = camera_center
        if not visible(x, y):
            raise ValueError('Invalid center or workspace')
        self.origin = (y, x)  # cv_cb maps camera y -> regulator x
        self.frame = json.dumps([self.origin, SCALE, 'stock-v1'])
        self.boundary = [self.from_regulator([v, u]) for u, v in MASK]

    def from_regulator(self, xy):
        return [(p-o)/SCALE for p, o in zip(xy, self.origin)]

    def to_regulator(self, xy):
        return [v*SCALE+o for v, o in zip(xy, self.origin)]

    def safe(self, xy):
        y, x = self.to_regulator(xy)
        return visible(x, y)


class Arm(Workspace):
    def __init__(self, monitor, **config):
        super().__init__(**config)
        self.monitor = monitor
        self.process = None
        self.target = None
        self.frame = None  # Native offsets belong to one controller process.
        self.generation = 0
        self.offset = None

    def blocked(self, data):
        if not data.get('ros'):
            return 'hardware'
        if data['observation'] == 'external' and self.process is None:
            return 'external'
        if not shutil.which('ros2'):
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
        self.monitor.prepare()
        self.process = subprocess.Popen(LAUNCH, start_new_session=True)
        self.target = None  # START never publishes a target.
        self.generation = 0
        self.offset = None

    def set_target(self, point):
        if (self.process is None or self.process.poll() is not None
                or not self.safe(point) or not self.monitor.connected()):
            raise RuntimeError('No target receiver or outside workspace')
        with self.monitor.lock:
            generation, _, _, pending = self.monitor.calibration()
            if pending or generation != self.generation:
                raise RuntimeError('Controller frame changed')
            # point is in workspace mm. After stock calibration the controller
            # itself subtracts camera_offset from each measurement.
            xy = self.to_regulator(point) if self.offset is None else [
                (p-o)*SCALE for p, o in zip(point, self.offset)]
            self.monitor.publish(xy)
        self.target = point

    def stop(self):
        p = self.process
        if p is not None and p.poll() is None:
            # ros2 launch forwards SIGINT to its own children.
            p.send_signal(signal.SIGINT)
            p.wait(timeout=15)
        self.process = None
        self.target = None
        self.generation = 0
        self.offset = None
        self.monitor.prepare()

    def read(self):
        if self.process is None or self.process.poll() is not None:
            return dict(reason='hardware')
        with self.monitor.lock:
            generation, zero, collecting, pending = self.monitor.calibration()
            d = self.monitor.state()
        if generation != self.generation:
            self.generation = generation
            self.offset = self.from_regulator(zero)
            self.target = self.offset
        meta = dict(collecting=collecting, pending=pending, cameraZero=zero,
                    generation=generation, nativeOffset=self.offset)
        if d.get('duplicate'):
            return dict(reason='external')
        if not d.get('ros') or not d.get('stream') or not d.get('camera'):
            return dict(standby=True, **meta)
        if not self.monitor.connected():
            return dict(standby=True, **meta)
        if pending or (self.offset is not None and not self.safe(self.offset)):
            return dict(standby=True, **meta)
        position = self.from_regulator(d['filtered']) if self.offset is None else [
            v/SCALE+o for v, o in zip(d['filtered'], self.offset)]
        return dict(position=position, target=self.target, **meta,
                    speed=d['speed']/SCALE, sample=d['sample'], loop=True,
                    changing=d.get('changing', False))
