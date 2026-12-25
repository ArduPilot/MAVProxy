'''tests for the MML tune parser and the tuneplayer module's player'''

import sys
import threading
import time
import wave
import io

import pytest

from pymavlink.dialects.v20 import ardupilotmega as mavlink

from MAVProxy.modules.lib import mml_tune
from MAVProxy.modules import mavproxy_tuneplayer


def summary(tune_string):
    tune = mml_tune.parse(tune_string)
    return [(round(t.frequency, 2), round(t.duration, 4)) for t in tune.tones], tune.repeat


def test_note_and_gap():
    # a quarter note at 120bpm is 0.5s: 7/8 note then 1/8 gap ("MN")
    assert summary("MFT120L4O4A") == ([(1760.0, 0.4375), (0, 0.0625)], False)


def test_lower_case_and_whitespace():
    assert summary("mf t120 l4 o4 a") == summary("MFT120L4O4A")


def test_legato_staccato():
    assert summary("MLT120L4O4A") == ([(1760.0, 0.5)], False)
    assert summary("MST120L4O4A") == ([(1760.0, 0.375), (0, 0.125)], False)


def test_sharp_flat_and_octaves():
    tones, _ = summary("MLO4AA#A-<A>>A")
    freqs = [f for (f, d) in tones]
    assert freqs == [1760.0, 1864.66, 1661.22, 880.0, 3520.0]


def test_dots_and_rests():
    tones, _ = summary("MLT120L4A.P4R8.")
    assert tones == [(1760.0, 0.75), (0, 0.5), (0, 0.375)]


def test_repeat():
    assert summary("MBC")[1] is True
    assert summary("MBMFC")[1] is False


def test_errors_stop_playback():
    # playback stops at the first character not understood...
    tones, repeat = summary("MBMLCDXE")
    assert len(tones) == 2
    # ...and a stopped tune is not repeated
    assert repeat is False
    # tempos under 32 and note lengths of zero stop playback
    assert summary("T20C") == ([], False)
    assert summary("L0C") == ([], False)
    assert summary("N85") == ([], False)


def test_out_of_range_numbers():
    # numbers don't wrap.  As on the vehicle, tempos over 255 and notes
    # over 84 stop playback...
    assert summary("MLT300C") == ([], False)
    assert summary("N302") == ([], False)
    # ...octaves and volumes are limited...
    assert summary("O9C") == summary("O6C")
    assert mml_tune.parse("V256C").tones[0].volume == 1
    # ...and note lengths keep their full value
    assert summary("MLT120L256C")[0][0][1] == round(2 / 256.0, 4)


def test_n0_rests_for_current_note_length():
    assert summary("T120L8N0") == ([(0, 0.25)], False)
    assert summary("T120L4N0.") == ([(0, 0.75)], False)


def test_volume():
    tune = mml_tune.parse("V0CV255C")
    assert tune.tones[0].volume == 0
    assert tune.tones[2].volume == 1


def test_nul_terminates():
    assert summary("C\0D") == summary("C")


def test_synthesise_length():
    tune = mml_tune.parse("MLT120L4A")
    for waveform in ("square", "sine"):
        pcm = mml_tune.synthesise(tune, sample_rate=8000, waveform=waveform)
        assert len(pcm) == 2 * 4000
        assert any(pcm)
    w = wave.open(io.BytesIO(mml_tune.to_wav(pcm, 8000)))
    assert w.getnframes() == 4000
    assert w.getframerate() == 8000


class FakePlayback(mavproxy_tuneplayer._Playback):
    def __init__(self, backend, duration):
        self.backend = backend
        self.end = time.time() + duration
        self.stopped = False

    def is_playing(self):
        return not self.stopped and time.time() < self.end

    def stop(self):
        self.stopped = True
        self.backend.stops += 1


class FakeBackend(object):
    name = "fake"

    def __init__(self):
        self.starts = 0
        self.stops = 0

    def start(self, pcm, duration):
        self.starts += 1
        return FakePlayback(self, duration)


def make_request(tune_string):
    return mavproxy_tuneplayer._Request(mml_tune.parse(tune_string), 0.5, "square")


def wait_until(condition, timeout=5):
    tstart = time.time()
    while not condition():
        if time.time() - tstart > timeout:
            pytest.fail("timed out")
        time.sleep(0.01)


def test_player_repeats_until_stopped():
    backend = FakeBackend()
    player = mavproxy_tuneplayer._Player(backend)
    try:
        # about 0.1s long, repeating
        player.play(make_request("MBT255L32C"))
        wait_until(lambda: backend.starts >= 3)
        player.play(None)
        wait_until(lambda: backend.stops >= 1)
        starts = backend.starts
        time.sleep(0.3)
        assert backend.starts == starts
    finally:
        player.close()


def test_player_new_tune_replaces_old():
    backend = FakeBackend()
    player = mavproxy_tuneplayer._Player(backend)
    try:
        player.play(make_request("T32L1C"))
        wait_until(lambda: backend.starts == 1)
        player.play(make_request("T32L1D"))
        wait_until(lambda: backend.starts == 2)
        assert backend.stops == 1
    finally:
        player.close()


class SlowRequest(mavproxy_tuneplayer._Request):
    def __init__(self, tune, volume, waveform):
        super().__init__(tune, volume, waveform)
        self.synthesising = threading.Event()

    def get_pcm(self):
        self.synthesising.set()
        time.sleep(0.3)
        return super().get_pcm()


def test_player_skips_tune_superseded_while_synthesising():
    backend = FakeBackend()
    player = mavproxy_tuneplayer._Player(backend)
    try:
        request = SlowRequest(mml_tune.parse("T32L1C"), 0.5, "square")
        player.play(request)
        assert request.synthesising.wait(5)
        player.play(None)
        time.sleep(0.6)
        assert backend.starts == 0
    finally:
        player.close()


def test_player_does_not_synthesise_superseded_tune():
    synthesised = []

    class RecordingRequest(SlowRequest):
        def get_pcm(self):
            synthesised.append(self)
            return super().get_pcm()

    backend = FakeBackend()
    player = mavproxy_tuneplayer._Player(backend)
    try:
        requests = [RecordingRequest(mml_tune.parse("T32L1C"), 0.5, "square") for _ in range(4)]
        player.play(requests[0])
        wait_until(lambda: len(synthesised) == 1)
        # these all arrive while the first is being synthesised
        for request in requests[1:]:
            player.play(request)
        wait_until(lambda: backend.starts == 1)
        assert synthesised == [requests[0], requests[3]]
    finally:
        player.close()


def test_failed_wav_write_removes_file(monkeypatch, tmp_path):
    import tempfile
    monkeypatch.setattr(tempfile, "tempdir", str(tmp_path))

    def fail(pcm, sample_rate):
        raise OSError("No space left on device")
    monkeypatch.setattr(mml_tune, "to_wav", fail)
    with pytest.raises(OSError):
        mavproxy_tuneplayer._write_wav(b"")
    assert list(tmp_path.iterdir()) == []


def test_failed_player_command_removes_wav(monkeypatch, tmp_path):
    import tempfile
    monkeypatch.setattr(tempfile, "tempdir", str(tmp_path))
    backend = mavproxy_tuneplayer._CommandBackend([str(tmp_path / "no-such-player")])
    with pytest.raises(OSError):
        backend.start(mml_tune.synthesise(mml_tune.parse("C")), 0.5)
    assert list(tmp_path.iterdir()) == []


class FailingRequest(mavproxy_tuneplayer._Request):
    def get_pcm(self):
        raise ValueError("cannot convert float NaN to integer")


def test_player_survives_synthesis_error(capsys):
    backend = FakeBackend()
    player = mavproxy_tuneplayer._Player(backend)
    try:
        player.play(FailingRequest(mml_tune.parse("MBT32L1C"), 0.5, "square"))
        wait_until(lambda: "failed to synthesise" in capsys.readouterr().out)
        assert backend.starts == 0
        player.play(make_request("T255L32C"))
        wait_until(lambda: backend.starts == 1)
    finally:
        player.close()


def test_player_frequent_stops_do_not_hold_up_alarm():
    backend = FakeBackend()
    player = mavproxy_tuneplayer._Player(backend)
    try:
        # vehicle 1's repeating alarm, about 0.1s long
        player.play(make_request("MBT255L32C"), (1, 1))
        wait_until(lambda: backend.starts >= 1)
        starts = backend.starts
        # vehicle 2's stops arrive faster than the player polls
        for _ in range(60):
            player.play(None, (2, 1))
            time.sleep(0.01)
        assert backend.starts >= starts + 2
        assert backend.stops == 0
    finally:
        player.close()


def test_player_command_setting(tmp_path):
    program = tmp_path / "my player"
    program.write_text("#!/bin/sh\n")
    program.chmod(0o755)
    if sys.platform.startswith("win"):
        program = sys.executable
    # a path may contain spaces
    assert mavproxy_tuneplayer.find_backend(str(program)).command == [str(program)]
    # and a command may have arguments
    assert mavproxy_tuneplayer.find_backend("no-such-player -q").command == ["no-such-player", "-q"]


@pytest.mark.parametrize("typed, command", [
    (["aplay -q"], ["aplay", "-q"]),
    (["aplay", "-q"], ["aplay", "-q"]),
    (["/no such dir/play", "-q"], ["/no such dir/play", "-q"]),
    (["'/no such dir/play' -q"], ["/no such dir/play", "-q"]),
    ([r"C:\none\play.exe", "-q"], [r"C:\none\play.exe", "-q"]),
    ([r"C:\none\play.exe -q"], [r"C:\none\play.exe", "-q"]),
])
def test_player_command_with_arguments(typed, command):
    module = mavproxy_tuneplayer.TunePlayerModule(FakeMPState())
    module.cmd_tuneplayer(["set", "player"] + typed)
    assert mavproxy_tuneplayer.find_backend(module.tuneplayer_settings.player).command == command


@pytest.mark.parametrize("method", ["is_playing", "stop"])
def test_player_survives_playback_error(method, capsys):
    class BrokenPlayback(FakePlayback):
        pass

    def fail(self):
        raise OSError("device lost")
    setattr(BrokenPlayback, method, fail)

    class BrokenBackend(FakeBackend):
        def start(self, pcm, duration):
            self.starts += 1
            kind = BrokenPlayback if self.starts == 1 else FakePlayback
            return kind(self, duration)

    backend = BrokenBackend()
    player = mavproxy_tuneplayer._Player(backend)
    try:
        player.play(make_request("MBT32L1C"))
        wait_until(lambda: backend.starts == 1)
        if method == "is_playing":
            wait_until(lambda: "device lost" in capsys.readouterr().out)
            # it isn't tried again
            assert backend.starts == 1
        player.play(make_request("T32L1D"))
        wait_until(lambda: backend.starts == 2)
        assert player.thread.is_alive()
    finally:
        player.close()


def test_failed_wav_command_keeps_old_file(tmp_path):
    module = mavproxy_tuneplayer.TunePlayerModule(FakeMPState())
    path = tmp_path / "tune.wav"
    path.write_bytes(b"old")
    module.tuneplayer_settings.volume = float("nan")
    with pytest.raises(ValueError):
        module.cmd_tuneplayer(["wav", str(path), "C"])
    assert path.read_bytes() == b"old"


def test_player_other_vehicle_does_not_stop_alarm():
    backend = FakeBackend()
    player = mavproxy_tuneplayer._Player(backend)
    try:
        # vehicle 1's repeating alarm, about 0.1s long
        player.play(make_request("MBT255L32C"), (1, 1))
        wait_until(lambda: backend.starts >= 2)
        # vehicle 2's stop doesn't affect it
        player.play(None, (2, 1))
        starts = backend.starts
        wait_until(lambda: backend.starts >= starts + 2)
        # vehicle 2's tune interrupts it, then the alarm carries on
        player.play(make_request("T255L32D"), (2, 1))
        starts = backend.starts
        wait_until(lambda: backend.starts >= starts + 3)
        # vehicle 1's stop ends it
        player.play(None, (1, 1))
        time.sleep(0.2)
        starts = backend.starts
        time.sleep(0.3)
        assert backend.starts == starts
    finally:
        player.close()


class FakeMessage(object):
    def __init__(self, tune, src_system=1, tune2=""):
        self.target_system = 255
        self.target_component = 0
        self.tune = tune
        self.tune2 = tune2
        self.src_system = src_system

    def get_type(self):
        return 'PLAY_TUNE'

    def get_srcSystem(self):
        return self.src_system

    def get_srcComponent(self):
        return 1


class FakeSettings(object):
    source_system = 255
    source_component = 230


class FakeMPState(object):
    def __init__(self):
        self.settings = FakeSettings()
        self.public_modules = {}
        self.completions = {}
        self.completion_functions = {}
        self.command_map = {}


def test_disabling_module_stops_alarm():
    backend = FakeBackend()
    module = mavproxy_tuneplayer.TunePlayerModule(FakeMPState())
    module.player = mavproxy_tuneplayer._Player(backend)
    module.player_setting = module.tuneplayer_settings.player
    try:
        module.mavlink_packet(FakeMessage("MBT255L32C"))
        wait_until(lambda: backend.starts >= 2)
        module.tuneplayer_settings.set('enabled', False)
        time.sleep(0.2)
        starts = backend.starts
        time.sleep(0.3)
        assert backend.starts == starts
    finally:
        module.unload()


class FakeHeartbeat(FakeMessage):
    def __init__(self, src_system=1):
        super().__init__("", src_system)

    def get_type(self):
        return 'HEARTBEAT'


class FakeClock(object):
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


def make_module(backend):
    module = mavproxy_tuneplayer.TunePlayerModule(FakeMPState())
    module.player = mavproxy_tuneplayer._Player(backend)
    module.player_setting = module.tuneplayer_settings.player
    return module


def test_alarm_not_sent_again_ends(monkeypatch):
    clock = FakeClock()
    monkeypatch.setattr(mavproxy_tuneplayer, "_clock", clock)
    backend = FakeBackend()
    module = make_module(backend)
    try:
        # vehicle 1's alarm, 7.5 s long, and vehicle 2's, which interrupts it
        module.mavlink_packet(FakeMessage("MBT32L1C", src_system=1))
        wait_until(lambda: backend.starts == 1)
        module.mavlink_packet(FakeMessage("MBT32L1D", src_system=2))
        wait_until(lambda: backend.starts == 2)
        # vehicle 1 is still heard but its alarm isn't sent again, as
        # when its stop was lost; vehicle 2 sends its alarm again
        for _ in range(4):
            clock.now += 2
            module.mavlink_packet(FakeHeartbeat(src_system=1))
            module.mavlink_packet(FakeMessage("MBT32L1D", src_system=2))
            module.idle_task()
        assert list(module.senders) == [(2, 1)]
        # vehicle 1's alarm won't be resumed, and vehicle 2's plays on
        time.sleep(0.2)
        assert (backend.starts, backend.stops) == (2, 1)
        # vehicle 2 stops sending its alarm
        clock.now += 6
        module.idle_task()
        wait_until(lambda: backend.stops == 2)
        time.sleep(0.2)
        assert backend.starts == 2
        assert module.senders == {}
    finally:
        module.unload()


def test_copy_of_tune_carries_on(monkeypatch):
    clock = FakeClock()
    monkeypatch.setattr(mavproxy_tuneplayer, "_clock", clock)
    backend = FakeBackend()
    module = make_module(backend)
    try:
        # an alarm, then a copy of it from another link
        module.mavlink_packet(FakeMessage("MBT32L1C"))
        wait_until(lambda: backend.starts == 1)
        clock.now += 2
        module.mavlink_packet(FakeMessage("MBT32L1C"))
        # a short tune, then a copy of it
        clock.now += 1
        module.mavlink_packet(FakeMessage("T32L1D"))
        wait_until(lambda: backend.starts == 2)
        clock.now += 0.1
        module.mavlink_packet(FakeMessage("T32L1D"))
        time.sleep(0.2)
        assert backend.starts == 2
        # it is played again once it can't be a copy
        clock.now += 1
        module.mavlink_packet(FakeMessage("T32L1D"))
        wait_until(lambda: backend.starts == 3)
        assert module.tunes_received == 3
    finally:
        module.unload()


def test_unload_removes_command():
    mpstate = FakeMPState()
    module = mavproxy_tuneplayer.TunePlayerModule(mpstate)
    assert 'tuneplayer' in mpstate.command_map
    module.unload()
    assert mpstate.command_map == {}
    assert mpstate.completion_functions == {}


def test_waveform_setting():
    module = mavproxy_tuneplayer.TunePlayerModule(FakeMPState())
    settings = module.tuneplayer_settings
    settings.set('waveform', 'sine')
    assert settings.waveform == 'sine'
    settings.set('waveform', 'triangle')
    assert settings.waveform == 'sine'


def play_tune_message(tune, target_system=255, target_component=0):
    '''a PLAY_TUNE as received, having been packed and parsed'''
    encoder = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    msg = mavlink.MAVLink_play_tune_message(target_system, target_component,
                                            tune[:30].encode(), tune[30:].encode())
    return mavlink.MAVLink(None).parse_char(msg.pack(encoder))


def test_play_tune_message(monkeypatch):
    module = mavproxy_tuneplayer.TunePlayerModule(FakeMPState())
    played = []
    monkeypatch.setattr(module, "play_tune", lambda tune, source=None: played.append((tune, source)))

    # tunes over 30 characters continue in tune2
    long_tune = "MFT240L8O4aO5dcO4aO5dcO4aO5dcL16dcdcdcdc"
    for tune in ("MFT200L4<B#", long_tune[:30], long_tune, ""):
        module.mavlink_packet(play_tune_message(tune))
        assert played.pop() == (tune, (1, 1))

    # addressed to our component
    module.mavlink_packet(play_tune_message("A", target_component=230))
    assert len(played) == 1
    # broadcast, or addressed to something else; each a different tune,
    # so none is taken for a copy of the one above
    for tune, target in (("B", (0, 0)), ("C", (1, 0)), ("D", (255, 1))):
        module.mavlink_packet(play_tune_message(tune, *target))
    assert len(played) == 1


class CountingCommandBackend(mavproxy_tuneplayer._CommandBackend):
    def __init__(self, command):
        super().__init__(command)
        self.starts = 0

    def start(self, pcm, duration):
        self.starts += 1
        return super().start(pcm, duration)


def test_failing_player_command_does_not_respawn(capsys):
    import sys
    backend = CountingCommandBackend([sys.executable, "-c", "import sys; sys.exit(1)"])
    player = mavproxy_tuneplayer._Player(backend)
    try:
        # a repeating tune about 0.1s long
        player.play(make_request("MBT255L32C"))
        wait_until(lambda: backend.starts >= 1)
        time.sleep(1.5)
        assert backend.starts == 1
    finally:
        player.close()
    assert "exited with status 1" in capsys.readouterr().out


def test_copies_of_tune_do_not_extend_copy_window(monkeypatch):
    clock = FakeClock()
    monkeypatch.setattr(mavproxy_tuneplayer, "_clock", clock)
    backend = FakeBackend()
    module = make_module(backend)
    try:
        module.mavlink_packet(FakeMessage("T32L1D"))
        wait_until(lambda: backend.starts == 1)
        # a copy, then the tune again 0.8 s after the first
        clock.now += 0.4
        module.mavlink_packet(FakeMessage("T32L1D"))
        clock.now += 0.4
        module.mavlink_packet(FakeMessage("T32L1D"))
        wait_until(lambda: backend.starts == 2)
        assert module.tunes_received == 2
    finally:
        module.unload()


def test_alarm_plays_once_there_is_a_player(monkeypatch):
    backend = FakeBackend()
    found = [None]
    monkeypatch.setattr(mavproxy_tuneplayer, "find_backend", lambda setting: found[0])
    module = mavproxy_tuneplayer.TunePlayerModule(FakeMPState())
    try:
        # no player: the alarm can't be played, but is reported
        module.mavlink_packet(FakeMessage("MBT255L32C"))
        assert module.player is None
        assert module.tunes_received == 1
        # a player is chosen, and the vehicle sends its alarm again
        found[0] = backend
        module.tuneplayer_settings.set('player', 'other')
        module.mavlink_packet(FakeMessage("MBT255L32C"))
        wait_until(lambda: backend.starts >= 1)
    finally:
        module.unload()


def test_local_tune_with_no_notes_keeps_alarm(monkeypatch, capsys):
    clock = FakeClock()
    monkeypatch.setattr(mavproxy_tuneplayer, "_clock", clock)
    backend = FakeBackend()
    module = make_module(backend)
    try:
        module.mavlink_packet(FakeMessage("MBT32L1C"))
        wait_until(lambda: backend.starts == 1)
        module.cmd_tuneplayer(["play", "MFT120"])
        assert "no notes" in capsys.readouterr().out
        time.sleep(0.2)
        assert (backend.starts, backend.stops) == (1, 0)
    finally:
        module.unload()


class FailOnceBackend(FakeBackend):
    def start(self, pcm, duration):
        self.starts += 1
        if self.starts == 1:
            raise OSError("no sound device")
        return FakePlayback(self, duration)


def test_alarm_plays_again_after_failing(monkeypatch, capsys):
    clock = FakeClock()
    monkeypatch.setattr(mavproxy_tuneplayer, "_clock", clock)
    backend = FailOnceBackend()
    module = make_module(backend)
    try:
        module.mavlink_packet(FakeMessage("MBT32L1C"))
        wait_until(lambda: backend.starts == 1)
        time.sleep(0.2)
        assert "no sound device" in capsys.readouterr().out
        # the vehicle sends its alarm again, which now plays
        clock.now += 2
        module.mavlink_packet(FakeMessage("MBT32L1C"))
        wait_until(lambda: backend.starts == 2)
        # and goes on being a copy while it plays
        clock.now += 2
        module.mavlink_packet(FakeMessage("MBT32L1C"))
        time.sleep(0.2)
        assert backend.starts == 2
    finally:
        module.unload()


class SlowFailOnceBackend(FakeBackend):
    def start(self, pcm, duration):
        self.starts += 1
        if self.starts == 1:
            time.sleep(0.3)
            raise OSError("no sound device")
        return FakePlayback(self, duration)


def test_failure_of_replaced_tune_does_not_restart_new_one(monkeypatch):
    clock = FakeClock()
    monkeypatch.setattr(mavproxy_tuneplayer, "_clock", clock)
    backend = SlowFailOnceBackend()
    module = make_module(backend)
    try:
        # a vehicle's alarm fails to start after it has sent another
        module.mavlink_packet(FakeMessage("MBT32L1C"))
        wait_until(lambda: backend.starts == 1)
        module.mavlink_packet(FakeMessage("MBT32L1D"))
        wait_until(lambda: backend.starts == 2)
        # the new alarm plays on when it is sent again
        clock.now += 2
        module.mavlink_packet(FakeMessage("MBT32L1D"))
        time.sleep(0.2)
        assert backend.starts == 2
    finally:
        module.unload()


def test_player_switch_keeps_alarm_timeout(monkeypatch):
    clock = FakeClock()
    monkeypatch.setattr(mavproxy_tuneplayer, "_clock", clock)
    old = FakeBackend()
    new = FakeBackend()
    module = make_module(old)
    monkeypatch.setattr(mavproxy_tuneplayer, "find_backend", lambda setting: new)
    try:
        module.mavlink_packet(FakeMessage("MBT32L1C"))
        wait_until(lambda: old.starts == 1)
        module.tuneplayer_settings.set('player', 'other')
        wait_until(lambda: new.starts == 1)
        # the vehicle stops sending its alarm
        clock.now += 6
        module.idle_task()
        wait_until(lambda: new.stops == 1)
        assert module.senders == {}
    finally:
        module.unload()


def test_player_switch_keeps_alarm(monkeypatch):
    old = FakeBackend()
    new = FakeBackend()
    module = make_module(old)
    monkeypatch.setattr(mavproxy_tuneplayer, "find_backend", lambda setting: new)
    try:
        module.mavlink_packet(FakeMessage("MBT255L32C"))
        wait_until(lambda: old.starts >= 2)
        module.tuneplayer_settings.set('player', 'other')
        module.status()
        # the alarm carries on with the new player, and only there
        wait_until(lambda: new.starts >= 2)
        starts = old.starts
        time.sleep(0.3)
        assert old.starts == starts
        assert module.player.backend is new
    finally:
        module.unload()


class FakeWinsound(object):
    SND_FILENAME = 1
    SND_ASYNC = 2

    def __init__(self, fail_stop=False):
        self.fail_stop = fail_stop

    def PlaySound(self, sound, flags):
        if sound is None and self.fail_stop:
            raise RuntimeError("can't stop")


def test_winsound_ignores_wall_clock(monkeypatch, tmp_path):
    wav = tmp_path / "tune.wav"
    wav.write_bytes(b"")
    playback = mavproxy_tuneplayer._WinsoundPlayback(str(wav), 0.05, FakeWinsound())
    # the wall clock is set back a minute
    now = time.time()
    monkeypatch.setattr(time, "time", lambda: now - 60)
    time.sleep(0.1)
    assert not playback.is_playing()


def test_failed_stop_removes_wav(tmp_path):
    wav = tmp_path / "tune.wav"
    wav.write_bytes(b"")
    playback = mavproxy_tuneplayer._WinsoundPlayback(str(wav), 10, FakeWinsound(fail_stop=True))
    with pytest.raises(RuntimeError):
        playback.stop()
    assert not wav.exists()


def test_player_file_is_one_path(tmp_path):
    # a file which can't be run is still one path, so the error says so
    program = tmp_path / "audio player"
    program.write_text("")
    program.chmod(0o644)
    assert mavproxy_tuneplayer.find_backend(str(program)).command == [str(program)]
