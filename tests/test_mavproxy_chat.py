#!/usr/bin/env python3
"""Unit tests for the chat module's unload path."""

import sys
import time
import types
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import pytest

pytest.importorskip('wx')

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from MAVProxy.modules.lib import mp_util, wx_util  # noqa: E402

_fake_pyaudio = types.ModuleType('pyaudio')
_fake_openai = types.ModuleType('openai')


class _FakeOpenAI:
    pass


class _FakeAssistantEventHandler:
    def __init__(self, *args, **kwargs):
        pass


_fake_openai.OpenAI = _FakeOpenAI
_fake_openai.AssistantEventHandler = _FakeAssistantEventHandler

with mock.patch.object(wx_util, 'safe', True), \
        mock.patch.dict(sys.modules, {'pyaudio': _fake_pyaudio, 'openai': _fake_openai}):
    from MAVProxy.modules.mavproxy_chat import chat_openai  # noqa: E402
    from MAVProxy.modules.mavproxy_chat import chat_window as chat_window_module  # noqa: E402
    import MAVProxy.modules.mavproxy_chat as chat_module  # noqa: E402


def make_mpstate():
    return SimpleNamespace(
        command_map={},
        completions={},
        multi_instance={},
        instance_count={},
        public_modules={},
        modules=[],
        settings=SimpleNamespace(moddebug=0),
    )


class ChatUnloadTest(unittest.TestCase):
    def test_unload_closes_window(self):
        mpstate = make_mpstate()
        window = mock.Mock()
        with mock.patch.object(mp_util, 'has_wxpython', True), \
                mock.patch.object(chat_window_module, 'chat_window', return_value=window):
            module = chat_module.init(mpstate)
            for _ in range(500):
                if getattr(module, 'chat_window', None) is window:
                    break
                time.sleep(0.01)
            self.assertIs(module.chat_window, window)
            module.command_ack_waiting[42] = None
            module.unload()
            window.close.assert_called_once_with()
            self.assertEqual(module.command_ack_waiting, {})

    def test_unload_without_window(self):
        mpstate = make_mpstate()
        with mock.patch.object(mp_util, 'has_wxpython', False):
            module = chat_module.init(mpstate)
            module.thread.join(timeout=5)
            self.assertFalse(module.thread.is_alive())
            module.unload()

    def test_openai_timer_thread_stops(self):
        obj = chat_openai.chat_openai(make_mpstate())
        self.assertTrue(obj.thread.is_alive())
        obj.stop()
        obj.thread.join(timeout=5)
        self.assertFalse(obj.thread.is_alive())


if __name__ == '__main__':
    unittest.main()
