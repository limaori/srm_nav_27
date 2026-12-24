import unittest
from unittest.mock import Mock, patch

import nav_debug_server as server
from basic_worker import Pulse, direction_matches


class BasicTests(unittest.TestCase):
    def test_direction_and_deadline(self):
        for name, xy in [('left', (0, .1)), ('right', (0, -.1)),
                         ('forward', (.1, 0)), ('back', (-.1, 0))]:
            pulse = Pulse()
            self.assertEqual(pulse.update(10, True, name, 10), xy)
            self.assertEqual(pulse.update(10.2, True, name, 10.2), xy)
            self.assertEqual(pulse.update(10.31, True, name, 10.31), (0, 0))

    def test_no_resume_after_stop_or_lost_connection(self):
        for ready, action in [(False, None), (True, 'stop')]:
            pulse = Pulse()
            pulse.update(10, True, 'forward', 10)
            self.assertEqual(pulse.update(10.1, ready, action), (0, 0))
            self.assertEqual(pulse.update(10.15, True), (0, 0))

    def test_reject_stale_or_unready(self):
        for ready, stamp in [(False, 10), (True, 9)]:
            self.assertEqual(Pulse().update(10, ready, 'left', stamp), (0, 0))

    def test_passage_direction_validation_uses_gimbal_frame_sign(self):
        self.assertTrue(direction_matches('forward', [0.08, 0.0, 0.0]))
        self.assertTrue(direction_matches('back', [-0.08, 0.0, 0.0]))
        self.assertTrue(direction_matches('left', [0.0, 0.08, 0.0]))
        self.assertTrue(direction_matches('right', [0.0, -0.08, 0.0]))
        self.assertFalse(direction_matches('forward', [0.0, 0.08, 0.0]))
        self.assertFalse(direction_matches('left', [0.0, -0.08, 0.0]))
        self.assertIsNone(direction_matches('stop', [0.0, 0.0, 0.0]))

    @patch.object(server.subprocess, 'Popen')
    def test_start_interlocks(self, popen):
        with self.assertRaisesRegex(ValueError, '架空'):
            server.basic_test({'action': 'drive'})
        with patch.object(server, '_running_locked', return_value=True):
            with self.assertRaisesRegex(ValueError, '导航'):
                server.basic_test({'action': 'lidar'})
        with patch.object(server, 'basic_proc', Mock(**{'poll.return_value': None})):
            with self.assertRaisesRegex(ValueError, '当前测试'):
                server.basic_test({'action': 'lidar'})
            with self.assertRaisesRegex(ValueError, '基础测试'):
                server.cleanup()
        popen.assert_not_called()

    @patch.object(server.subprocess, 'Popen')
    def test_passage_start_requires_safety_confirmation(self, popen):
        with self.assertRaisesRegex(ValueError, '过洞测试区域'):
            server.basic_test({'action': 'passage'})
        popen.assert_not_called()

    @patch.object(server.subprocess, 'Popen')
    def test_passage_start_selects_passage_worker_mode(self, popen):
        process = Mock()
        process.poll.return_value = None
        popen.return_value = process
        result = server.basic_test({'action': 'passage', 'confirmed': True})
        self.addCleanup(lambda: setattr(server, 'basic_proc', None))
        self.assertEqual(result, {'mode': 'passage'})
        command = popen.call_args.args[0]
        self.assertEqual(command[-2], 'passage')

    def test_feedback_port_is_read_only(self):
        import os
        import pty
        import select
        import basic_worker
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        reader = basic_worker.open_feedback(os.ttyname(slave), 115200)
        self.addCleanup(os.close, reader)
        os.write(master, b'feedback')
        self.assertEqual(os.read(reader, 32), b'feedback')
        with self.assertRaises(OSError):
            os.write(reader, b'command')
        self.assertFalse(select.select([master], [], [], .02)[0])
