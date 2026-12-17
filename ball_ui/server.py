"""Standalone UI. No hardware commands without a verified adapter."""
import argparse
import json
import math
import random
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from statistics import mean

STATIC = Path(__file__).with_name("static")
DEFAULT = dict(radius=100, hold=2, tolerance=2, settle=1, spacing=10,
               timeout=20, precision=1, duration=2, limit=30, speed=2)


def add(p, q):
    return [x+y for x, y in zip(p, q)]


def relative(p, q):
    return [x-y for x, y in zip(p, q)] if p is not None else None


class Fixture:
    """Synthetic test coordinates only. No ROS access."""
    frame = 'fixture-v1'
    center = [0, 0]
    boundary = [[-110, -110], [110, -110], [110, 110], [-110, 110]]
    valid = True

    def safe(self, point):
        return all(abs(v) <= 110 for v in point)

    def start(self):
        self.position = [29, 36]
        self.target = [55, 56]

    def stop(self):
        self.target = None

    def set_target(self, point):
        self.target = point

    def read(self):
        delta = relative(self.target, self.position)
        step = min(1, 4/max(1, math.hypot(*delta)))
        self.position = add(self.position, [d*step for d in delta])
        return dict(position=self.position, target=self.target, valid=self.valid,
                    loop=True, camera=True)


class Controller:
    def __init__(self, path, device=None):
        self.device = device
        self.path = path
        self.mode = 'stopped'
        self.error = None
        self.data = {}
        self.config = DEFAULT.copy()
        self.offset = None
        self.last = None
        self.revision = random.getrandbits(42)
        if path.exists():
            saved = json.loads(path.read_text())
            self.config = saved['config']
            if device and device.frame and saved['frame'] == device.frame:
                self.offset = saved['offset']

    def save(self, config, offset):
        tmp = self.path.with_suffix('.tmp')
        tmp.write_text(json.dumps(dict(config=config, offset=offset,
                                       frame=self.device.frame if self.device else None)))
        tmp.replace(self.path)
        self.config, self.offset = config, offset

    def state(self):
        zero = self.offset or [0, 0]
        return dict(self.data, mode=self.mode, error=self.error, config=self.config,
                    mock=isinstance(self.device, Fixture), available=bool(self.device),
                    revision=self.revision, offset=self.offset,
                    boundary=[relative(p, zero) for p in self.device.boundary] if self.device else [],
                    **{k: relative(self.data.get(k), zero) for k in ('position', 'target')})

    def transition(self, mode, error=None):
        self.mode, self.error = mode, error
        self.revision += 1
        self.samples = []
        self.since = None
        self.begin = time.monotonic()

    def move(self, point, mode):
        if not self.device.safe(point):
            return 'outside'
        self.device.set_target(point)
        self.data['target'] = point
        self.transition(mode)

    def next_point(self):
        c = self.config
        for _ in range(500):
            r = c['radius']*math.sqrt(random.random())
            a = math.tau*random.random()
            p = add(self.offset, [r*math.cos(a), r*math.sin(a)])
            if self.device.safe(p) and math.dist(p, self.data['target']) >= c['spacing']:
                return self.move(p, 'demo')
        self.transition('stabilizing', 'noPoint')

    def command(self, msg):
        op = msg['op']
        if op == 'stop' and self.device:
            self.transition('stopping')
            return
        if msg['revision'] != self.revision:
            return 'stale'
        idle = self.mode in ('stopped', 'error')
        if op in ('reset', 'save') and (idle or self.mode == 'stabilizing'):
            c = msg['config'] if op == 'save' else self.config
            if (c.keys() != DEFAULT.keys() or
                    any(type(v) not in (int, float) or not 0 < v <= 86400 for v in c.values())
                    or c['radius'] > 100 or c['spacing'] >= 2*c['radius']
                    or c['duration'] >= c['limit'] or c['settle'] >= c['timeout']):
                return 'invalid'
            self.save(c, None if op == 'reset' else self.offset)
            self.revision += 1
            return
        if not self.device:
            return 'missing'
        if op == 'start' and idle:
            self.transition('starting')
            return
        if self.mode not in ('stabilizing', 'demo') or not self.data.get('valid'):
            return 'busy'
        if op == 'calibrate':
            return self.move(self.device.center, 'calibrating')
        if op == 'manual':
            p = msg['point']
            if len(p) != 2 or any(type(v) not in (int, float) or not math.isfinite(v) for v in p):
                return 'invalid'
            return self.move(add(p, self.offset or [0, 0]), 'stabilizing')
        if op == 'demo' and self.offset is not None:
            if self.mode == 'demo':
                self.transition('stabilizing')
            else:
                self.next_point()
            return
        return 'busy'

    def fail(self, reason):
        self.device.stop()
        self.data = {}
        self.last = None
        self.transition('error', reason)

    def tick(self):
        if self.mode in ('error', 'stopped'):
            return
        if self.mode == 'stopping':
            self.device.stop()
            self.last = None
            self.data = {}
            self.transition('stopped')
            return
        if self.mode == 'starting':
            self.device.start()
            self.transition('ready')
            return
        now = time.monotonic()
        self.data = d = self.device.read()
        if d.get('fault') or not d.get('loop') or d.get('ros') is False:
            return self.fail('hardware')
        if not d.get('valid') or not d.get('position'):
            return self.fail('lost')
        p = d['position']
        if not self.device.safe(p) or not self.device.safe(d['target']):
            return self.fail('outside')
        velocity = math.dist(p, self.last[1])/(now-self.last[0]) if self.last else math.inf
        self.last = now, p.copy()
        if self.mode == 'ready':
            self.transition('stabilizing')
        if self.mode not in ('calibrating', 'demo'):
            return
        cal = self.mode == 'calibrating'
        c = self.config
        stable = (math.dist(p, d['target']) <= c['precision' if cal else 'tolerance']
                  and velocity <= c['speed'])
        if not stable:
            self.samples = []
            self.since = None
        if stable and self.since is None:
            self.since = now
        elapsed = now - self.since if stable else 0
        if now-self.begin > c['limit' if cal else 'timeout'] and (cal or elapsed < c['settle']):
            return self.transition('stabilizing', 'calTimeout' if cal else 'demoTimeout')
        if cal and stable:
            self.samples.append(p.copy())
            if elapsed >= c['duration']:
                offset = list(map(mean, zip(*self.samples)))
                if not self.device.safe(offset):
                    return self.transition('stabilizing', 'outside')
                self.save(c, offset)
                self.transition('stabilizing')
        elif not cal and elapsed >= c['settle'] + c['hold']:
            self.next_point()


class Handler(BaseHTTPRequestHandler):
    def reply(self, body, mime='application/json'):
        self.send_response(200)
        self.send_header('Content-Type', mime+'; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Frame-Options', 'DENY')
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass  # Browser cancelled a poll.

    def do_GET(self):
        if self.path == '/state':
            with lock:
                snapshot = control.state()
            if monitor:
                snapshot.update(monitor.state())
            body = json.dumps(snapshot).encode()
            return self.reply(body)
        name = self.path[1:] or 'index.html'
        mime = {'index.html':'text/html', 'style.css':'text/css',
                'app.js':'text/javascript', 'locale.js':'text/javascript'}
        if name in mime:
            return self.reply((STATIC/name).read_bytes(), mime[name])
        self.send_error(404)

    def do_POST(self):
        if (self.path != '/command' or self.headers.get('Origin') != 'http://'+self.headers['Host']
                or self.headers.get('Content-Type') != 'application/json'):
            return self.send_error(403)
        try:
            n = int(self.headers['Content-Length'])
            if not 0 < n <= 4096:
                raise ValueError
            msg = json.loads(self.rfile.read(n))
            with lock:
                error = control.command(msg)
        except (ValueError, KeyError, TypeError, AttributeError, OverflowError):
            error = 'invalid'
        except OSError:
            error = 'storage'
        self.reply(json.dumps(error).encode())

    def log_message(self, *args):
        pass


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--mock', action='store_true')
    parser.add_argument('--port', type=int, default=8070)
    parser.add_argument('--directory', type=Path, default=Path.cwd())
    args = parser.parse_args()
    control = Controller(args.directory/('mock.json' if args.mock else 'settings.json'),
                         Fixture() if args.mock else None)
    from monitor import Monitor
    monitor = None if args.mock else Monitor()
    if monitor:
        threading.Thread(target=monitor.run, daemon=True).start()
    lock = threading.Lock()
    server = ThreadingHTTPServer(('', args.port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    while True:
        with lock:
            try:
                control.tick()
            except OSError:
                control.fail('storage')
            except Exception:
                control.fail('hardware')
        time.sleep(.05)
