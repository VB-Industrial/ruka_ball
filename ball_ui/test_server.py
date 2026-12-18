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

    def test_pid(self):
        values = [0.00025, 0.00001, 0.00025, 0., 0., 0.]
        self.assertEqual(self.c.state()['pid'], values)
        for bad in ([], [0]*5, [None]*6, [float('nan')]*6, [True]*6):
            self.assertEqual(self.send('pid', values=bad), 'invalid')
        values[2] = .00026
        self.assertIsNone(self.send('pid', values=values))
        self.run_ticks(1)
        self.assertEqual(self.c.state()['actualPid'], values)
        self.assertEqual(Controller(self.path, Fixture()).pid, values)
        self.send('calibrate')
        self.assertEqual(self.send('pid', values=values), 'busy')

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
            monitor.camera([5, 6])
            monitor.camera([5, 6])
            self.assertFalse(monitor.state()['changing'])
            monitor.camera([6, 6])
            self.assertTrue(monitor.state()['changing'])
            self.assertNotIn('valid', monitor.state())
            clock.return_value = 2
            monitor.update('graph', False)
            self.assertFalse(monitor.state()['camera'])
            self.assertIsNone(monitor.state()['pixels'])


class HardwareTests(unittest.TestCase):
    def test_workspace(self):
        from hardware import Workspace
        w = Workspace([320, 240], 250)
        self.assertEqual(w.to_regulator([0, 100]), [240, 570])
        self.assertEqual(w.from_regulator([265, 270]), [10, -20])
        self.assertFalse(w.safe([100, 0]))  # outside camera ROI
        self.assertTrue(w.safe([75, 75]))  # outside demo, inside mask
        self.assertFalse(w.safe([0, 120]))
        self.assertTrue(w.safe(w.from_regulator([429, 540])))
        self.assertFalse(w.safe([0, 100]))
        for x, y in [(523, 27), (540, 429), (421, 451), (529, 65)]:
            self.assertTrue(w.safe(w.from_regulator([y, x])))
        for x, y in [(600, 450), (40, 452), (561, 30)]:
            self.assertFalse(w.safe(w.from_regulator([y, x])))
        self.assertTrue(all(w.safe(p) for p in w.boundary))

    @patch('hardware.shutil.which', return_value='/opt/ros/iron/bin/ros2')
    @patch('hardware.subprocess.Popen')
    def test_lifecycle(self, spawn, access):
        from unittest.mock import Mock
        import signal
        from hardware import Arm
        from monitor import Monitor
        m = Monitor()
        m.connected = Mock(return_value=True)
        m.publish = Mock()
        m.publish_pid = Mock()
        m.state = Mock()
        live = dict(ros=True, observation='stopped', camera=True, changing=True, pixels=[320, 240], filtered=[240, 320], speed=0, sample=1, stream=True)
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
            self.assertIsNone(c.state()['target'])
            m.publish.assert_not_called()
            m.publish_pid.assert_not_called()
            c.command(dict(op='manual', revision=c.revision, point=[4, -2]))
            m.publish.assert_called_with([250, 315])
            live.update(camera=False)
            c.tick()
            self.assertEqual(c.mode, 'waiting')
            with patch('server.time.monotonic', return_value=1e10):
                c.tick()
                self.assertEqual(c.mode, 'waiting')
            proc.send_signal.assert_not_called()
            live.update(camera=True, sample=2)
            c.tick()
            c.tick()
            self.assertEqual(c.mode, 'stabilizing')
            spawn.assert_called_once_with(['ros2', 'launch', 'ruka_ball', 'ruka_cv.launch.py'],
                                          start_new_session=True)
            m.publish.assert_called_once()
            m.publish_pid.assert_not_called()
            c.command(dict(op='stop'))
            c.tick()
            proc.send_signal.assert_called_once_with(signal.SIGINT)
            self.assertEqual(c.mode, 'stopped')

class StockCalibrationTests(unittest.TestCase):
    def setUp(self):
        from hardware import Arm
        from monitor import Monitor
        from unittest.mock import Mock
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.m = Monitor()
        self.m.connected = Mock(return_value=True)
        self.m.publish = Mock()
        arm = Arm(self.m, camera_center=[312, 237])
        arm.process = Mock()
        arm.process.poll.return_value = None
        self.c = Controller(Path(tmp.name)/'settings.json', arm)
        self.c.transition('ready')
        self.sample([200, 200])

    def sample(self, point):
        self.m.update('graph', 1)
        self.m.camera([200, 200])
        self.m.update('twist', (point, 0, self.c.revision + 1))
        self.c.tick()

    def manual(self, point):
        return self.c.command(dict(op='manual', revision=self.c.revision, point=point))

    def test_external_zero(self):
        self.manual([0, 0])
        self.m.publish.assert_called_once_with([237, 312])
        old = self.c.revision
        self.m.calibration_command(0)
        self.sample([200, 200])
        self.assertEqual(self.manual([0, 0]), 'busy')
        self.m.calibration_log('ruka_ball_controller',
            'Calibration finished. Angle offsets: x=0 rad, y=0 rad | Camera offsets: x=201.250 px, y=198.750 px')
        self.sample([0, 0])
        self.sample([5, -10])
        self.assertEqual(self.c.state()['position'], [2, -4])
        self.assertEqual(self.c.state()['target'], [0, 0])
        self.assertEqual(self.c.command(dict(op='manual',revision=old,point=[0,0])), 'stale')
        self.assertEqual(self.m.publish.call_count, 1)
        self.manual([0, 0])
        self.m.publish.assert_called_with([0, 0])
        self.manual([10, -5])
        self.m.publish.assert_called_with([25, -12.5])
        self.m.calibration_log('ruka_ball_controller','Calibration enabled')
        self.sample([0, 0])
        self.manual([10, -5])
        self.m.publish.assert_called_with([25, -12.5])
        self.c.command(dict(op='stop'))
        self.c.tick()
        self.assertIsNone(self.c.state()['offset'])
        self.assertIsNone(self.m.calibration()[1])

    def test_calibration_does_not_send_goal(self):
        from unittest.mock import Mock
        self.m.request_calibration = Mock(return_value=True)
        self.c.command(dict(op='calibrate',revision=self.c.revision))
        self.m.request_calibration.assert_called_once()
        self.m.publish.assert_not_called()
