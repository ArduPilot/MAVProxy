#!/usr/bin/env python3
"""SIGTERM shuts down cleanly; terminal interrupts exit immediately.

The end-to-end tests run a real mavproxy.py on a pseudo-terminal, since
the input loop only blocks on readline when stdin is a tty.  The rest
drive the telemetry log writer directly with real multiprocessing
queues, whose feeder threads are what used to hang MAVProxy at exit.
"""

import ctypes
import errno
import multiprocessing
import os
import re
import select
import signal
import subprocess
import sys
import tempfile
import textwrap
import threading
import time
import unittest

from MAVProxy import mavproxy

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# the defaults less terrain, which can download the SRTM file list in a
# child process that exit then waits for
MODULES = ('log,signing,wp,rally,fence,ftp,param,relay,tuneopt,arm,mode,'
           'calibration,rc,auxopt,misc,cmdlong,battery,output,adsb,layout')

# a module whose tab-completion and unload are slow enough to signal
# during.  Each writes a marker file when it has started, so the test
# knows when to send the signal
SLOW_MODULE = textwrap.dedent('''
    import os
    import time

    from MAVProxy.modules.lib import mp_module


    def mark(name):
        open(os.path.join(os.environ['SLOW_MARKERS'], name), 'w').close()


    def stuck():
        # stands in for readline wedged with our input_loop() still on
        # the stack, whatever we raise.  An exception can land on the
        # loop itself, outside the inner try, so catch that too and
        # start again
        try:
            while True:
                try:
                    time.sleep(60)
                except BaseException:
                    pass
        except BaseException:
            stuck()


    class SlowModule(mp_module.MPModule):
        def __init__(self, mpstate):
            super().__init__(mpstate, 'slowmodule')
            self.add_command('slowcomplete', self.cmd_slow, 'slow to complete',
                             ['(SLOW)'])
            self.add_completion_function('(SLOW)', self.complete_slow)

        def cmd_slow(self, args):
            pass

        def complete_slow(self, text):
            mark('completing')
            if os.environ.get('STUCK_COMPLETE'):
                stuck()
            time.sleep(float(os.environ.get('SLOW_COMPLETE', '0')))
            mark('completed')
            return ['alpha', 'beta']

        def unload(self):
            mark('unloading')
            time.sleep(float(os.environ.get('SLOW_UNLOAD', '0')))
            print('slowmodule unloaded')


    def init(mpstate):
        return SlowModule(mpstate)
''')


@unittest.skipUnless(os.name == 'posix', 'needs a pty')
class ShutdownTest(unittest.TestCase):
    wchan_path = '/proc/%d/wchan'

    def start(self, slow_complete=0, slow_unload=0, stuck_complete=False,
              no_forwarder=False, custom_terminal=False, background_terminal=False):
        import pty
        import termios
        tmp = tempfile.TemporaryDirectory(prefix='mavproxy-shutdown-')
        self.addCleanup(tmp.cleanup)
        self.tmp = tmp.name
        self.markers = os.path.join(self.tmp, 'markers')
        os.mkdir(self.markers)
        with open(os.path.join(self.tmp, 'slowmodule.py'), 'w') as f:
            f.write(SLOW_MODULE)
        if no_forwarder:
            # as on Windows, which has no pthread_kill
            with open(os.path.join(self.tmp, 'sitecustomize.py'), 'w') as f:
                f.write('import signal\ndel signal.pthread_kill\n')
        env = dict(os.environ,
                   HOME=self.tmp,
                   PYTHONPATH=os.pathsep.join([REPO, self.tmp]),
                   SLOW_MARKERS=self.markers,
                   SLOW_COMPLETE=str(slow_complete),
                   SLOW_UNLOAD=str(slow_unload),
                   STUCK_COMPLETE='1' if stuck_complete else '')
        (self.pty, child) = pty.openpty()
        self.addCleanup(os.close, self.pty)
        self.terminal_attributes = termios.tcgetattr(child)
        if custom_terminal:
            self.terminal_attributes[0] ^= termios.IXON
            self.terminal_attributes[6][termios.VERASE] = b'\x08'
            termios.tcsetattr(child, termios.TCSANOW, self.terminal_attributes)
        command = [sys.executable, os.path.join(REPO, 'MAVProxy', 'mavproxy.py'),
             '--master=udpin:127.0.0.1:0',
             '--state-basedir=' + self.tmp,
             '--default-modules=' + MODULES,
             '--load-module=slowmodule']
        if background_terminal:
            # Keep a session leader alive so the child's background group is
            # not orphaned. SIGUSR1 moves it behind the terminal's foreground
            # group and interrupts it while readline owns the tty settings.
            launcher = os.path.join(self.tmp, 'terminal_launcher.py')
            with open(launcher, 'w') as f:
                f.write(textwrap.dedent('''
                    import fcntl, os, signal, subprocess, sys, termios
                    fcntl.ioctl(0, termios.TIOCSCTTY, 0)
                    signal.signal(signal.SIGTTOU, signal.SIG_IGN)
                    def reset_job_signals():
                        os.setpgid(0, 0)
                        signal.signal(signal.SIGTTOU, signal.SIG_DFL)
                    child = subprocess.Popen(sys.argv[1:], preexec_fn=reset_job_signals)
                    with open(os.path.join(os.environ['SLOW_MARKERS'], 'child-pid'), 'w') as marker:
                        marker.write(str(child.pid))
                    os.tcsetpgrp(0, child.pid)
                    child.send_signal(signal.SIGCONT)
                    def interrupt_background(signum, frame):
                        os.tcsetpgrp(0, os.getpgrp())
                        child.send_signal(signal.SIGINT)
                    signal.signal(signal.SIGUSR1, interrupt_background)
                    sys.exit(child.wait())
                '''))
            command = [sys.executable, launcher] + command
        self.process = subprocess.Popen(
            command,
            stdin=child, stdout=child, stderr=child,
            cwd=self.tmp, env=env, start_new_session=True)
        os.close(child)
        self.addCleanup(self.kill)
        self.output = b''
        self.wait_for(lambda: b'MAV>' in self.output, 30, 'the prompt')
        if background_terminal:
            with open(os.path.join(self.markers, 'child-pid')) as marker:
                child_pid = int(marker.read())
            def kill_child():
                try:
                    os.kill(child_pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            self.addCleanup(kill_child)

    def kill(self):
        if self.process.poll() is None:
            self.process.kill()
            self.process.wait()

    def read(self, timeout):
        (ready, _, _) = select.select([self.pty], [], [], timeout)
        if ready:
            try:
                self.output += os.read(self.pty, 65536)
            except OSError:
                # EIO once the child has closed its end
                time.sleep(timeout)

    def wait_for(self, condition, timeout, what):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                self.fail('timed out waiting for %s (exit code %s):\n%s' %
                          (what, self.process.poll(),
                           self.output.decode(errors='replace')))
            self.read(0.05)

    def marked(self, name):
        return os.path.exists(os.path.join(self.markers, name))

    def assert_clean_exit(self, timeout=10):
        '''the process exits by itself, having unloaded every module'''
        self.wait_for(lambda: self.process.poll() is not None, timeout,
                      'MAVProxy to exit')
        self.read(0.1)
        output = self.output.decode(errors='replace')
        self.assertEqual(self.process.returncode, 0, output)
        self.assertNotIn('forcing an exit', output)
        for module in ['link'] + MODULES.split(','):
            self.assertIn('Unloading module %s\r\n' % module, output)
        self.assertIn('slowmodule unloaded', output)
        return output

    def assert_immediate_exit(self, sig):
        import termios
        self.wait_for(lambda: self.process.poll() is not None, 2,
                      'MAVProxy to exit immediately')
        self.read(0.05)
        output = self.output.decode(errors='replace')
        self.assertEqual(self.process.returncode, 128 + sig, output)
        self.assertNotIn('Shutdown in progress', output)
        self.assertNotIn('slowmodule unloaded', output)
        self.assertEqual(termios.tcgetattr(self.pty), self.terminal_attributes,
                         'terminal settings were not restored before exit')
        return output

    def test_sigterm_at_the_prompt(self):
        self.start()
        self.process.send_signal(signal.SIGTERM)
        self.assert_clean_exit()

    def test_sigquit_at_the_prompt(self):
        self.start()
        self.process.send_signal(signal.SIGQUIT)
        self.assert_immediate_exit(signal.SIGQUIT)

    def test_sigint_at_the_prompt(self):
        self.start()
        self.process.send_signal(signal.SIGINT)
        self.assert_immediate_exit(signal.SIGINT)

    def test_sigint_restores_custom_terminal_settings(self):
        self.start(custom_terminal=True)
        self.process.send_signal(signal.SIGINT)
        self.assert_immediate_exit(signal.SIGINT)

    @unittest.skipUnless(sys.platform.startswith('linux'), 'needs terminal job control')
    def test_sigint_restores_background_terminal(self):
        self.start(background_terminal=True, custom_terminal=True)
        self.process.send_signal(signal.SIGUSR1)
        self.assert_immediate_exit(signal.SIGINT)

    def test_sigint_kills_unresponsive_console(self):
        self.start()
        with open(os.path.join(self.tmp, 'stuckconsole.py'), 'w') as f:
            f.write(textwrap.dedent('''
                import os
                import signal
                import time
                from MAVProxy.modules.lib import mp_module, wxconsole

                class StuckConsole(wxconsole.MessageConsole):
                    def child_task(self):
                        signal.signal(signal.SIGINT, signal.SIG_IGN)
                        signal.signal(signal.SIGTERM, signal.SIG_IGN)
                        ready = os.path.join(os.environ['SLOW_MARKERS'], 'console-ready')
                        with open(ready + '.tmp', 'w') as marker:
                            marker.write(str(os.getpid()))
                        # renamed once written, so the test never reads it empty
                        os.rename(ready + '.tmp', ready)
                        time.sleep(60)

                class ConsoleModule(mp_module.MPModule):
                    def __init__(self, mpstate):
                        super().__init__(mpstate, 'stuckconsole')
                        self.message_console = StuckConsole()

                    def unload(self):
                        self.message_console.close()

                def init(mpstate):
                    return ConsoleModule(mpstate)
            '''))
        os.write(self.pty, b'module load stuckconsole\n')
        self.wait_for(lambda: self.marked('console-ready'), 10, 'console child')
        with open(os.path.join(self.markers, 'console-ready')) as marker:
            child_pid = int(marker.read())
        def kill_child():
            try:
                os.kill(child_pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        self.addCleanup(kill_child)
        self.process.send_signal(signal.SIGINT)
        self.assert_immediate_exit(signal.SIGINT)
        if sys.platform.startswith('linux'):
            def child_stopped():
                try:
                    with open('/proc/%u/stat' % child_pid) as status:
                        return status.read().rsplit(')', 1)[1].split()[0] == 'Z'
                except FileNotFoundError:
                    return True
            self.wait_for(child_stopped, 2, 'console child to stop')

    def test_sigint_during_tab_completion(self):
        self.start(stuck_complete=True)
        os.write(self.pty, b'slowcomplete \t')
        self.wait_for(lambda: self.marked('completing'), 10, 'the completer')
        self.process.send_signal(signal.SIGINT)
        self.assert_immediate_exit(signal.SIGINT)

    def test_sigint_with_requireexit_still_exits_immediately(self):
        self.start()
        os.write(self.pty, b'set requireexit true\n')
        os.write(self.pty, b'set requireexit\n')
        self.wait_for(lambda: re.search(rb'requireexit +True', self.output), 10,
                      'the setting')
        self.process.send_signal(signal.SIGINT)
        self.assert_immediate_exit(signal.SIGINT)

    @unittest.skipUnless(sys.platform.startswith('linux'), 'needs tgkill')
    def test_sigterm_taken_by_another_thread(self):
        # a signal sent to the process can land on any thread, which
        # does not interrupt the main thread waiting in readline.  Send
        # it to each of the others in turn, as the kernel might
        libc = ctypes.CDLL(None, use_errno=True)
        if not hasattr(libc, 'tgkill'):
            self.skipTest('no tgkill in libc')
        for n in range(3):
            self.start()
            pid = self.process.pid
            for attempt in range(10):
                tasks = sorted(int(t) for t in os.listdir('/proc/%d/task' % pid))
                others = [t for t in tasks if t != pid]
                self.assertTrue(others)
                tid = others[n % len(others)]
                if libc.tgkill(pid, tid, signal.SIGTERM) == 0:
                    break
                # that thread has just exited; pick another
                self.assertEqual(ctypes.get_errno(), errno.ESRCH)
            else:
                self.fail('could not signal a thread')
            self.assert_clean_exit()
            self.doCleanups()

    def wait_until_blocked(self):
        '''wait for the main thread to be blocked in readline.  Without
        the forwarder nothing retries a signal that lands just before
        readline waits for input, so the fallback tests must not send
        one then'''
        wchan = self.wchan_path % self.process.pid
        deadline = time.monotonic() + 10
        blocked = 0
        while blocked < 3:
            try:
                with open(wchan) as f:
                    state = f.read()
            except OSError as ex:
                # hidepid, or a kernel which does not offer it at all
                self.skipTest('cannot read %s: %s' % (wchan, ex))
            if time.monotonic() > deadline:
                # readable, but it has never said what it is waiting
                # in.  Rather than lose what these tests cover - the
                # only run we get of the path Windows takes - give it
                # a moment and go ahead anyway
                time.sleep(1)
                return
            # '0' here is "running just now", so keep looking
            blocked = blocked + 1 if 'poll' in state or 'select' in state else 0
            self.read(0.05)

    def tgkill_main(self, sig):
        # the fallback without a forwarder relies on the main thread
        # taking the signal, so make sure it does
        self.wait_until_blocked()
        libc = ctypes.CDLL(None, use_errno=True)
        if not hasattr(libc, 'tgkill'):
            self.skipTest('no tgkill in libc')
        pid = self.process.pid
        self.assertEqual(libc.tgkill(pid, pid, sig), 0)

    @unittest.skipUnless(sys.platform.startswith('linux'), 'needs tgkill')
    def test_sigterm_without_forwarder(self):
        self.start(no_forwarder=True)
        self.tgkill_main(signal.SIGTERM)
        self.assert_clean_exit()

    @unittest.skipUnless(sys.platform.startswith('linux'), 'needs tgkill')
    def test_sigint_without_forwarder(self):
        self.start(no_forwarder=True)
        self.tgkill_main(signal.SIGINT)
        self.assert_immediate_exit(signal.SIGINT)

    @unittest.skipUnless(sys.platform.startswith('linux'), 'needs tgkill')
    def test_sigint_with_requireexit_without_forwarder(self):
        self.start(no_forwarder=True)
        os.write(self.pty, b'set requireexit true\n')
        os.write(self.pty, b'set requireexit\n')
        self.wait_for(lambda: re.search(rb'requireexit +True', self.output), 10,
                      'the setting')
        self.tgkill_main(signal.SIGINT)
        self.assert_immediate_exit(signal.SIGINT)

    def test_sigterm_during_tab_completion(self):
        # CPython discards an exception raised in the completer, so the
        # first attempt to leave the input loop is lost here
        self.start(slow_complete=1)
        os.write(self.pty, b'slowcomplete \t')
        self.wait_for(lambda: self.marked('completing'), 10, 'the completer')
        self.process.send_signal(signal.SIGTERM)
        self.assert_clean_exit()

    def test_impatient_signal_does_not_cut_cleanup_short(self):
        self.start(slow_unload=1)
        self.process.send_signal(signal.SIGTERM)
        self.wait_for(lambda: self.marked('unloading'), 10, 'unloading')
        self.process.send_signal(signal.SIGTERM)
        output = self.assert_clean_exit()
        self.assertIn('Shutdown in progress', output)

    def test_ctrl_c_immediately_aborts_stuck_cleanup(self):
        self.start(slow_unload=60)
        self.process.send_signal(signal.SIGTERM)
        self.wait_for(lambda: self.marked('unloading'), 10, 'unloading')
        self.process.send_signal(signal.SIGINT)
        self.assert_immediate_exit(signal.SIGINT)

    def test_ctrl_backslash_immediately_aborts_stuck_cleanup(self):
        self.start(slow_unload=60)
        self.process.send_signal(signal.SIGTERM)
        self.wait_for(lambda: self.marked('unloading'), 10, 'unloading')
        self.process.send_signal(signal.SIGQUIT)
        self.assert_immediate_exit(signal.SIGQUIT)

    def test_sigquit_during_stuck_tab_completion(self):
        self.start(stuck_complete=True)
        os.write(self.pty, b'slowcomplete \t')
        self.wait_for(lambda: self.marked('completing'), 10, 'the completer')
        self.process.send_signal(signal.SIGQUIT)
        self.assert_immediate_exit(signal.SIGQUIT)

    def test_signal_after_the_grace_forces_an_exit_from_input(self):
        # the escape hatch has to work however stuck we are.  Nothing
        # written in Python can swallow every raise - one can always
        # land on the loop rather than inside its try - and MAVProxy
        # then shuts down cleanly, which is right but not what is under
        # test here, so give the stand-in a few goes at staying stuck
        for attempt in range(3):
            self.start(stuck_complete=True)
            os.write(self.pty, b'slowcomplete \t')
            self.wait_for(lambda: self.marked('completing'), 10,
                          'the completer')
            self.process.send_signal(signal.SIGTERM)
            time.sleep(mavproxy.SHUTDOWN_GRACE + 0.5)
            if self.process.poll() is None:
                break
            # it has exited, so our raise got through the stand-in and
            # MAVProxy shut down cleanly - right, but not what is under
            # test.  Anything other than a clean exit is a failure, not
            # grounds for another go
            self.assert_clean_exit()
            self.doCleanups()
        else:
            self.skipTest('the completer stand-in never stayed stuck')
        self.process.send_signal(signal.SIGTERM)
        self.wait_for(lambda: self.process.poll() is not None, 10,
                      'MAVProxy to exit')
        self.read(0.1)
        self.assertIn(b'forcing an exit', self.output)
        self.assertEqual(self.process.returncode, 1, self.output)

    def test_signal_after_the_grace_forces_an_exit(self):
        self.start(slow_unload=60)
        self.process.send_signal(signal.SIGTERM)
        self.wait_for(lambda: self.marked('unloading'), 10, 'unloading')
        time.sleep(mavproxy.SHUTDOWN_GRACE + 0.5)
        self.process.send_signal(signal.SIGTERM)
        self.wait_for(lambda: self.process.poll() is not None, 10,
                      'MAVProxy to exit')
        self.read(0.1)
        self.assertIn(b'forcing an exit', self.output)
        self.assertEqual(self.process.returncode, 1, self.output)

    def test_log_file_error_exits_with_failure(self):
        # the log file path is a directory, so it cannot be opened
        with tempfile.TemporaryDirectory(prefix='mavproxy-shutdown-') as tmp:
            result = subprocess.run(
                [sys.executable, os.path.join(REPO, 'MAVProxy', 'mavproxy.py'),
                 '--master=udpin:127.0.0.1:0',
                 '--state-basedir=' + tmp,
                 '--logfile=' + tmp,
                 '--default-modules=',
                 '--non-interactive'],
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, cwd=tmp, timeout=60,
                env=dict(os.environ, HOME=tmp, PYTHONPATH=REPO))
        output = result.stdout.decode(errors='replace')
        self.assertIn('ERROR: opening log file for writing', output)
        self.assertEqual(result.returncode, 1, output)


# with the writer leaving a queue as soon as it is empty, only a couple
# of records go by before it turns to the other log; if it waited out
# its whole slice it would be ten times this at the rate we feed
BUSY_RECORDS_BEFORE_ROTATING = 10

# writes of the length the test below uses that fit in one 0.1s slice
SLICE_RECORDS = 20


class Log(object):
    '''a stand-in log file which can be slow or fail'''
    def __init__(self, name, delay=0, fail=False, fail_flush=False):
        self.name = name
        self.delay = delay
        self.fail = fail
        self.fail_flush = fail_flush
        self.records = 0
        self.flushes = 0
        self.times = []

    def write(self, data):
        if self.fail:
            raise IOError(28, 'No space left on device')
        time.sleep(self.delay)
        self.records += 1
        self.times.append(time.monotonic())
        if self.records == 1:
            self.first_write = self.times[0]

    def flush(self):
        if self.fail or self.fail_flush:
            raise IOError(28, 'No space left on device')
        self.flushes += 1


class Settings(object):
    flushlogs = False


class Status(object):
    def __init__(self):
        self.stop_event = threading.Event()
        self.thread = None


class State(object):
    pass


class LogWriterTest(unittest.TestCase):
    def setUp(self):
        self.saved = mavproxy.mpstate
        self.addCleanup(setattr, mavproxy, 'mpstate', self.saved)
        state = State()
        state.settings = Settings()
        state.status = Status()
        state.logqueue_raw = multiprocessing.Queue()
        state.logqueue = multiprocessing.Queue()
        state.logfile_raw = Log('raw')
        state.logfile = Log('cooked')
        mavproxy.mpstate = self.state = state
        self.raw = state.logqueue_raw
        self.cooked = state.logqueue
        self.addCleanup(self.close_queues)

    def close_queues(self):
        for queue in [self.raw, self.cooked]:
            queue.cancel_join_thread()
            queue.close()

    def fill(self, raw, cooked, size=32):
        for (queue, count) in [(self.raw, raw), (self.cooked, cooked)]:
            for i in range(count):
                queue.put(bytearray(size))
        # let the feeder threads push it all into the pipes
        time.sleep(0.2)

    def run_writer(self, timeout=10):
        errors = []

        def run():
            try:
                mavproxy.log_writer()
            except BaseException as ex:
                errors.append(ex)
        writer = threading.Thread(target=run)
        writer.start()
        writer.join(timeout)
        self.assertFalse(writer.is_alive(), 'log_writer did not return')
        return errors

    def assert_cancelled(self):
        self.assertTrue(self.raw._joincancelled)
        self.assertTrue(self.cooked._joincancelled)

    def test_shutdown_writes_everything(self):
        self.fill(300, 300)
        self.state.status.stop_event.set()
        self.assertEqual(self.run_writer(), [])
        self.assertEqual(self.state.logfile_raw.records, 300)
        self.assertEqual(self.state.logfile.records, 300)
        self.assertTrue(self.state.logfile_raw.flushes)
        self.assertTrue(self.state.logfile.flushes)
        self.assert_cancelled()

    def test_a_slow_log_does_not_starve_the_other(self):
        self.fill(100, 1)
        self.state.logfile_raw.delay = 0.1
        self.state.status.stop_event.set()
        start = time.monotonic()
        self.run_writer()
        self.assertLess(time.monotonic() - start, 5)
        self.assertEqual(self.state.logfile.records, 1)
        self.assert_cancelled()

    def feed(self, queue, rate):
        '''put to queue at rate records a second until the test ends'''
        stop = threading.Event()

        def run():
            while not stop.is_set():
                queue.put(bytearray(32))
                time.sleep(1.0 / rate)
        feeder = threading.Thread(target=run)
        feeder.start()

        def finish():
            stop.set()
            feeder.join()
        self.addCleanup(finish)

    def start_writer(self):
        writer = threading.Thread(target=mavproxy.log_writer)
        writer.start()

        def finish():
            self.state.status.stop_event.set()
            writer.join(10)
            self.assertFalse(writer.is_alive())
        self.addCleanup(finish)

    def put_once_busy(self, queue, busy):
        '''queue one record once busy is being written steadily, and
        return when that happened.  Waiting for the backlog to be
        written first leaves only the writer's own behaviour to
        measure'''
        deadline = time.monotonic() + 5
        while busy.records < 100 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertTrue(busy.records >= 100, '%s not busy' % busy.name)
        start = time.monotonic()
        queue.put(bytearray(32))
        return start

    def assert_written_promptly(self, log, busy, start, meanwhile_max=None):
        '''the writer must come to log without waiting out its slice on
        busy, which is being fed faster than the slice is long'''
        deadline = time.monotonic() + 3
        while log.records == 0 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertTrue(log.records, '%s never written' % log.name)
        # how much of busy went by meanwhile says the writer left that
        # queue as soon as it was empty, rather than only that its slice
        # is short - a wall clock bound holds either way
        meanwhile = len([t for t in busy.times if start < t < log.first_write])
        self.assertLess(meanwhile,
                        meanwhile_max or BUSY_RECORDS_BEFORE_ROTATING,
                        '%d records written to %s first' %
                        (meanwhile, busy.name))

    def test_a_busy_raw_log_does_not_starve_the_tlog(self):
        # a record at least every 10ms used to hold the writer on one
        # queue for good
        self.feed(self.raw, 300)
        self.start_writer()
        start = self.put_once_busy(self.cooked, self.state.logfile_raw)
        self.assert_written_promptly(self.state.logfile,
                                     self.state.logfile_raw, start)

    def test_a_busy_tlog_does_not_starve_the_raw_log(self):
        self.feed(self.cooked, 300)
        self.start_writer()
        start = self.put_once_busy(self.raw, self.state.logfile)
        self.assert_written_promptly(self.state.logfile_raw,
                                     self.state.logfile, start)

    def test_a_log_fed_faster_than_written_does_not_starve_the_other(self):
        # fed faster than it can be written, so its queue never empties
        # and only the slice can end the drain
        self.state.logfile_raw.delay = 0.005
        self.feed(self.raw, 300)
        self.start_writer()
        start = self.put_once_busy(self.cooked, self.state.logfile_raw)
        # here only the slice can end the drain, so a whole one may go
        # by - 0.1s of 5ms writes - where the tests above expect the
        # writer to leave as soon as the queue is empty
        self.assert_written_promptly(self.state.logfile,
                                     self.state.logfile_raw, start,
                                     meanwhile_max=SLICE_RECORDS * 2)

    def test_a_log_failing_in_the_drain_is_stopped(self):
        self.fill(10, 10)
        self.state.logfile_raw.fail = True
        self.state.status.stop_event.set()
        self.assertEqual(self.run_writer(), [])
        # main_loop may still be running, so it must stop filling it
        self.assertFalse(self.state.logqueue_raw)
        self.assertIs(self.state.logqueue, self.cooked)
        self.assertEqual(self.state.logfile.records, 10)
        self.assert_cancelled()

    def test_a_log_failing_only_to_flush_in_the_drain_is_stopped(self):
        self.fill(10, 10)
        self.state.logfile_raw.fail_flush = True
        self.state.status.stop_event.set()
        self.assertEqual(self.run_writer(), [])
        self.assertEqual(self.state.logfile_raw.records, 10)
        self.assertFalse(self.state.logqueue_raw)
        self.assertIs(self.state.logqueue, self.cooked)
        self.assertTrue(self.state.logfile.flushes)
        self.assert_cancelled()

    def test_a_write_failure_in_flight_stops_only_that_log(self):
        self.state.logfile_raw.fail = True
        self.fill(10, 10)
        errors = []
        writer = threading.Thread(
            target=lambda: errors.append(mavproxy.log_writer()))
        writer.start()
        deadline = time.monotonic() + 5
        while self.state.logqueue_raw and time.monotonic() < deadline:
            time.sleep(0.01)
        # the failed log's queue is swapped out so nothing grows it...
        self.assertFalse(self.state.logqueue_raw)
        self.state.logqueue_raw.put(bytearray(32))
        # ...while the healthy log carries on
        self.assertIs(self.state.logqueue, self.cooked)
        self.cooked.put(bytearray(32))
        while self.state.logfile.records < 11 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(self.state.logfile.records, 11)
        self.state.status.stop_event.set()
        writer.join(10)
        self.assertFalse(writer.is_alive())
        self.assert_cancelled()

    def test_every_log_failing_in_flight_still_cancels(self):
        self.state.logfile_raw.fail = True
        self.state.logfile.fail = True
        self.fill(10, 10)
        self.assertEqual(self.run_writer(), [])
        self.assertFalse(self.state.logqueue_raw)
        self.assertFalse(self.state.logqueue)
        self.assert_cancelled()

    def test_an_unexpected_error_still_cancels(self):
        # e.g. print() to a closed pipe while reporting a failure
        self.state.logfile_raw.fail = True
        self.fill(10, 10)
        saved = mavproxy.print if hasattr(mavproxy, 'print') else None

        def broken_print(*args, **kwargs):
            raise BrokenPipeError(32, 'Broken pipe')
        mavproxy.print = broken_print
        try:
            errors = self.run_writer()
        finally:
            if saved is None:
                del mavproxy.print
            else:
                mavproxy.print = saved
        self.assertEqual([type(e) for e in errors], [BrokenPipeError])
        self.assertFalse(self.state.logqueue_raw)
        self.assertFalse(self.state.logqueue)
        self.assert_cancelled()

    def test_an_unstarted_main_loop_is_not_joined(self):
        self.fill(5, 5)
        self.state.status.thread = threading.Thread(target=lambda: None)
        self.state.status.stop_event.set()
        self.assertEqual(self.run_writer(), [])
        self.assertEqual(self.state.logfile.records, 5)
        self.assert_cancelled()


if __name__ == '__main__':
    unittest.main()
