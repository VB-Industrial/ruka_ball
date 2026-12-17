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
