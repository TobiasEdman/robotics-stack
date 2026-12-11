"""Tests for odom_check.py, the strict sim odometry gate. Run by the lint job."""
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import textwrap
import unittest
from unittest import mock

HERE = Path(__file__).resolve().parent
SCRIPT = HERE / 'odom_check.py'
sys.path.insert(0, str(HERE))

import odom_check  # noqa: E402

# A reader that prints the next scripted output on each call; the call
# count lands in a file so tests can assert how many readings were taken.
FAKE_READER = textwrap.dedent('''
    import json, pathlib, sys, time
    state = pathlib.Path(sys.argv[1])
    data = json.loads(state.read_text())
    out = data["outputs"][min(data["calls"], len(data["outputs"]) - 1)]
    data["calls"] += 1
    state.write_text(json.dumps(data))
    if out == "<hang>":
        time.sleep(30)
    sys.stdout.write(out)
''')


class ParseAndCheck(unittest.TestCase):
    def assert_code(self, text, code):
        got, message = odom_check.check(text, 0.01)
        self.assertEqual(got, code, f'{text!r}: {message}')
        return message

    def test_numeric_above_threshold_passes(self):
        # Real values from simulation smoke logs.
        for text in ('0.17399999985142134\n---\n', '1.6960400052\n', '+0.086'):
            self.assert_code(text, odom_check.MOVED)

    def test_numeric_at_or_below_threshold_fails(self):
        # 6.0e-15 is a logged value from the startup race.
        for text in ('6.0089162043791536e-15\n---\n', '0.01', '0.0', '-0.5\n---'):
            self.assert_code(text, odom_check.NOT_MOVED)

    def test_text_is_not_a_number(self):
        # The exact logged output that awk used to pass.
        message = self.assert_code('A message was lost!!!', odom_check.NO_NUMBER)
        self.assertIn('not a finite decimal number', message)
        self.assert_code('A message was lost!!!\n', odom_check.NO_NUMBER)

    def test_text_next_to_a_number_is_rejected_not_filtered(self):
        self.assert_code('A message was lost!!!\n0.174\n---\n', odom_check.NO_NUMBER)
        self.assert_code('0.2\n---\n0.3\n---\n', odom_check.NO_NUMBER)

    def test_nan_is_rejected(self):
        for text in ('nan', 'NaN', '-nan\n---'):
            self.assert_code(text, odom_check.NO_NUMBER)

    def test_inf_is_rejected(self):
        for text in ('inf', '-inf', 'Infinity', '1e999'):
            self.assert_code(text, odom_check.NO_NUMBER)

    def test_empty_is_rejected(self):
        for text in ('', '\n', '   \n', '---\n'):
            message = self.assert_code(text, odom_check.NO_NUMBER)
            self.assertIn('empty output', message)

    def test_other_float_spellings_are_rejected(self):
        # float() accepts these; ros2 never prints them for a float field.
        for text in ('1_000', '0x1p-3', '٣', '0.5 m'):
            self.assert_code(text, odom_check.NO_NUMBER)


class CommandLine(unittest.TestCase):
    def run_stdin(self, text, *args):
        return subprocess.run([sys.executable, str(SCRIPT), *args], input=text,
                              capture_output=True, text=True)

    def run_reader(self, outputs, *args):
        with tempfile.TemporaryDirectory() as tmp:
            state = Path(tmp) / 'state.json'
            state.write_text(json.dumps({'outputs': outputs, 'calls': 0}))
            done = subprocess.run(
                [sys.executable, str(SCRIPT), '--min', '0.01', '--pause', '0', *args,
                 '--', sys.executable, '-c', FAKE_READER, str(state)],
                capture_output=True, text=True, timeout=60)
            return done, json.loads(state.read_text())['calls']

    def test_stdin_exit_codes(self):
        self.assertEqual(self.run_stdin('0.086\n---\n').returncode, 0)
        self.assertEqual(self.run_stdin('0.0\n---\n').returncode, 1)
        self.assertEqual(self.run_stdin('A message was lost!!!\n').returncode, 3)
        self.assertEqual(self.run_stdin('').returncode, 3)

    def test_bad_arguments_are_usage_errors(self):
        self.assertEqual(self.run_stdin('0.5', '--min', 'nan').returncode, 2)
        self.assertEqual(self.run_stdin('0.5', '--reads', '0').returncode, 2)

    def test_lost_message_is_read_again(self):
        done, calls = self.run_reader(['A message was lost!!!\n', '0.174\n---\n'])
        self.assertEqual(done.returncode, 0, done.stdout)
        self.assertEqual(calls, 2)
        self.assertIn('rover moved', done.stdout)

    def test_never_passes_without_a_number(self):
        done, calls = self.run_reader(['A message was lost!!!\n'], '--annotate')
        self.assertEqual(done.returncode, 3, done.stdout)
        self.assertEqual(calls, 3)
        self.assertIn('::error::drive odometry check failed: no valid odometry reading',
                      done.stdout)

    def test_a_low_number_fails_without_rereading(self):
        done, calls = self.run_reader(['6.0089162043791536e-15\n---\n', '0.5\n'],
                                      '--annotate')
        self.assertEqual(done.returncode, 1, done.stdout)
        self.assertEqual(calls, 1)
        self.assertIn('::error::drive odometry check failed: rover did not move',
                      done.stdout)

    def test_a_hung_reader_counts_as_no_number(self):
        done, calls = self.run_reader(['<hang>'], '--reads', '1', '--read-timeout', '0.5')
        self.assertEqual(done.returncode, 3, done.stdout)
        self.assertIn('reader timed out', done.stdout)

    # -- --wait: the drive goes on while the check reads --------------------

    def test_a_low_number_is_read_again_while_waiting(self):
        # Logged values from a world running far below real time, then the
        # rover passes.
        done, calls = self.run_reader(
            ['0.009000016679863805\n---\n', '0.00559999998934731\n---\n', '0.02\n---\n'],
            '--wait', '30')
        self.assertEqual(done.returncode, 0, done.stdout)
        self.assertEqual(calls, 3)
        self.assertIn('rover moved', done.stdout)

    def test_waiting_never_passes_without_a_number(self):
        # Text stays capped by --reads however long the budget is.
        done, calls = self.run_reader(['A message was lost!!!\n'], '--wait', '30')
        self.assertEqual(done.returncode, 3, done.stdout)
        self.assertEqual(calls, 3)

    def test_a_low_number_before_the_cap_still_reads_as_not_moved(self):
        # The cap counts text across the run; once a valid low number was
        # seen, the failure is that the rover did not move.
        done, calls = self.run_reader(['0.0\n---\n', 'x\n', '0.0\n---\n', 'x\n', 'x\n'],
                                      '--wait', '30', '--annotate')
        self.assertEqual(done.returncode, 1, done.stdout)
        self.assertEqual(calls, 5)
        self.assertIn('::error::drive odometry check failed: rover did not move',
                      done.stdout)
        # The message also says the cap ended the run, and shows the last
        # rejected reading, which may hold a larger value.
        self.assertIn('then 3 readings without a valid number', done.stdout)
        self.assertIn("(last: no valid odometry reading (not a finite decimal number: 'x'))",
                      done.stdout)

    def test_wait_must_be_finite_and_not_negative(self):
        for value in ('-1', 'nan', 'inf'):
            done = self.run_stdin('0.5', '--wait', value)
            self.assertEqual(done.returncode, 2, value)
            self.assertIn('--wait must be finite', done.stderr)

    def test_wait_needs_a_reader_command(self):
        done = self.run_stdin('0.5', '--wait', '5')
        self.assertEqual(done.returncode, 2)
        self.assertIn('--wait needs a reader command', done.stderr)


class WaitBudget(unittest.TestCase):
    """The --wait deadline, on a fake clock: each clock read is 1 s later."""

    def run_main(self, readings, *args):
        clock = iter(range(1000))
        with mock.patch.object(odom_check, 'read_once', side_effect=readings) as reader, \
                mock.patch.object(odom_check.time, 'monotonic', side_effect=lambda: next(clock)), \
                mock.patch.object(odom_check.time, 'sleep'), \
                mock.patch('sys.stdout', new_callable=io.StringIO) as out:
            code = odom_check.main(['--min', '0.01', *args, '--', 'reader'])
        return code, reader.call_count, out.getvalue()

    def test_low_readings_stop_at_the_deadline(self):
        # Deadline at clock 3: reads checked at clocks 1, 2 and 3.
        code, calls, out = self.run_main(['0.0\n'] * 10, '--wait', '3', '--annotate')
        self.assertEqual(code, odom_check.NOT_MOVED, out)
        self.assertEqual(calls, 3)
        self.assertIn('rover did not move', out)

    def test_a_pass_inside_the_budget_ends_the_wait(self):
        code, calls, _ = self.run_main(['0.0\n', '0.0\n', '0.5\n'], '--wait', '30')
        self.assertEqual(code, odom_check.MOVED)
        self.assertEqual(calls, 3)

    def test_no_wait_fails_after_one_low_reading(self):
        code, calls, _ = self.run_main(['0.0\n', '0.5\n'])
        self.assertEqual(code, odom_check.NOT_MOVED)
        self.assertEqual(calls, 1)


if __name__ == '__main__':
    unittest.main()
