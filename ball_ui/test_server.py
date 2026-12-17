import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from server import Controller, Fixture


class Tests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/'state.json'
        self.c = Controller(self.path, Fixture())
        clock = patch('server.time.monotonic', return_value=0)
        self.clock = clock.start()
        self.addCleanup(clock.stop)
        self.send('start')
        self.run_ticks(3)

    def send(self, op, **options):
        return self.c.command(dict(op=op, revision=self.c.revision, **options))

    def run_ticks(self, count):
        for _ in range(count):
            self.clock.return_value += .05
            self.c.tick()

    def test_disabled(self):
        c = Controller(self.path)
        self.assertEqual(c.command(dict(op='start', revision=c.revision)), 'missing')

    def test_center_and_frame(self):
        self.c.device.center = [8, -3]
        self.send('calibrate')
        self.assertEqual(self.send('manual', point=[1, 2]), 'busy')
        self.run_ticks(70)
        self.assertEqual(self.c.state()['position'], [0, 0])
        self.assertEqual(self.c.device.target, [8, -3])
        self.send('manual', point=[5, 6])
        self.assertEqual(self.c.device.target, [13, 3])
        self.assertEqual(Controller(self.path, Fixture()).offset, [8, -3])
        other = Fixture()
        other.frame = 'different'
        self.assertIsNone(Controller(self.path, other).offset)

    def test_demo(self):
        self.assertEqual(self.send('demo'), 'busy')
        self.send('calibrate')
        self.run_ticks(80)
        self.send('demo')
        first = self.c.device.target
        self.run_ticks(30)
        self.assertEqual(first, self.c.device.target)
        self.run_ticks(70)
        self.assertNotEqual(first, self.c.device.target)
        self.send('manual', point=[10, 0])
        self.assertEqual(self.c.mode, 'stabilizing')
        self.assertEqual(self.send('manual', point=[111, 0]), 'outside')
        self.assertEqual(self.c.device.target, [10, 0])

    def test_timeout_and_loss(self):
        self.c.save(self.c.config, [1, 2])
        self.c.config['limit'] = .1
        self.send('calibrate')
        self.run_ticks(4)
        self.assertEqual(self.c.error, 'calTimeout')
        self.assertEqual(self.c.offset, [1, 2])
        self.c.device.valid = False
        self.run_ticks(1)
        self.assertEqual(self.c.error, 'lost')
        self.assertIsNone(self.c.device.target)

    def test_concurrent_stop_and_save(self):
        self.send('save', config=dict(self.c.config, radius=75))
        self.assertEqual(Controller(self.path, Fixture()).config['radius'], 75)
        old = self.c.revision
        self.send('calibrate')
        self.assertEqual(self.c.command(dict(op='start', revision=old)), 'stale')
        self.c.command(dict(op='stop', revision=old))
        self.run_ticks(1)
        self.assertEqual(self.c.mode, 'stopped')


class TelemetryTests(unittest.TestCase):
    def test_expiry_and_rejection(self):
        from monitor import Monitor
        monitor = Monitor()
        with patch('monitor.time.monotonic', return_value=0) as clock:
            monitor.update('graph', False)
            monitor.update('detection', [5, 6])
            self.assertTrue(monitor.state()['valid'])
            self.assertNotIn('position', monitor.state())
            monitor.update('detection', None)
            self.assertFalse(monitor.state()['valid'])
            clock.return_value = 2
            monitor.update('graph', False)
            self.assertFalse(monitor.state()['camera'])
            self.assertNotIn('pixels', monitor.state())


class HardwareTests(unittest.TestCase):
    def test_workspace(self):
        from hardware import Workspace
        w = Workspace([320, 240], 250)
        self.assertEqual(w.to_regulator([0, 100]), [240, 570])
        self.assertEqual(w.from_regulator([265, 270]), [10, -20])
        self.assertFalse(w.safe([100, 0]))  # outside camera ROI
        self.assertFalse(w.safe([0, 101]))  # outside physical limit
        self.assertTrue(w.safe([0, 100]))
        self.assertTrue(all(w.safe(p) for p in w.boundary))

    @patch('hardware.os.access', return_value=True)
    @patch('hardware.subprocess.Popen')
    def test_lifecycle(self, spawn, access):
        from unittest.mock import Mock
        import signal
        from hardware import Arm
        m = Mock(feeding=False, loss=False)
        live = dict(ros=True, observation='stopped', joints=[0]*6, valid=True,
                    pixels=[320, 240], filtered=[240, 320], speed=0, sample=1, stream=True)
        m.state.return_value = live
        proc = spawn.return_value
        proc.poll.return_value = None
        arm = Arm(m, camera_center=[320, 240], radius_px=220)
        with tempfile.TemporaryDirectory() as tmp:
            c = Controller(Path(tmp)/'s', arm)
            c.command(dict(op='start', revision=c.revision))
            for _ in range(4):
                c.tick()
            self.assertEqual(c.mode, 'stabilizing')
            c.command(dict(op='manual', revision=c.revision, point=[4, -2]))
            m.publish.assert_called_with([250, 315])
            live['valid'] = False
            c.tick()
            proc.send_signal.assert_called_once_with(signal.SIGINT)
            self.assertEqual(c.error, 'lost')
