'''the shell command of the misc module'''

import os

import pytest

from MAVProxy.modules import mavproxy_misc

pytest.importorskip('fcntl')


def test_run_command_returns_output():
    assert mavproxy_misc.run_command(['echo', 'hello'], timeout=10) == 'hello\n'


def test_run_command_kills_process_on_timeout():
    out = mavproxy_misc.run_command(['sh', '-c', 'echo $$; exec sleep 30'], timeout=1)
    with pytest.raises(ProcessLookupError):
        os.kill(int(out), 0)
