"""Exercise the firmware conversations without energizing hardware."""
import io
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch

import servo_zero


class FirmwareReplies:
    def __init__(self, *replies):
        self.replies = list(replies)
        self.sent = []

    def send(self, line):
        self.sent.append(line)

    def event(self, button):
        self.sent.append(f'event {button}')

    def wait_for(self, prefix, timeout):
        while self.replies:
            line = self.replies.pop(0)
            if line.startswith(prefix):
                return line
        raise TimeoutError('no matching reply')


class ServoZeroTest(unittest.TestCase):
    def test_start_from_relaxed_then_trim_and_disconnect_in_place(self):
        link = FirmwareReplies('status state=RELAXED', 'state RUN, gait tripod',
                               'state HOLD at servo zero', 'status state=HOLD',
                               'trim joint=8 trim=+5 zero=1505')
        servo_zero.enter_zero(link)
        with patch('builtins.input', side_effect=['j 8', '+', 'q']), redirect_stdout(io.StringIO()):
            servo_zero.trim_session(link, 2)
        self.assertEqual(link.sent, ['S', 'event A', 'event 0', 'S', 'U,8,5'])

    def test_generic_hold_does_not_establish_servo_zero(self):
        link = FirmwareReplies('status state=HOLD', 'HOLD: IK failed on leg 3, code 2')
        with self.assertRaises(TimeoutError):
            servo_zero.enter_zero(link)
        self.assertEqual(link.sent, ['S', 'event 0'])

    def test_refused_while_moving(self):
        link = FirmwareReplies('status state=RUN', 'servo zero refused: stop walking / probing first')
        with self.assertRaisesRegex(RuntimeError, 'stop walking'):
            servo_zero.enter_zero(link)
        self.assertEqual(link.sent, ['S', 'event 0'])

    def test_lost_trim_reply_is_not_retried(self):
        link = FirmwareReplies('status state=HOLD', 'trim joint=1 trim=-5 zero=1495')
        with patch('builtins.input', return_value='-'), redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, 'may have applied'):
                servo_zero.trim_session(link, 2)
        self.assertEqual(link.sent, ['S', 'U,2,-5'])

    def test_explicit_home_waits_for_run(self):
        link = FirmwareReplies('status state=HOLD', 'state HOMING', 'state RUN, gait ripple')
        with patch('builtins.input', return_value='home'), redirect_stdout(io.StringIO()):
            servo_zero.trim_session(link, 2)
        self.assertEqual(link.sent, ['S', 'event A'])

    def test_reset_disables_further_trim(self):
        link = FirmwareReplies('status state=RELAXED')
        with patch('builtins.input', return_value='+'), redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, 'left HOLD'):
                servo_zero.trim_session(link, 2)
        self.assertEqual(link.sent, ['S'])
