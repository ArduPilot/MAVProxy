#!/usr/bin/env python3
'''
Tune player module

Plays the tunes addressed to this ground station in PLAY_TUNE messages,
so a vehicle can make itself heard however far away it is.  Tunes can
also be played locally ("tuneplayer play").

A vehicle sends a repeating tune again every few seconds while it
plays it, so a repeating tune ends if it is not sent again for
REPEAT_TIMEOUT seconds: the vehicle stopped it but the stop was lost,
or the vehicle went out of range or rebooted.  The same tune again from
the same vehicle, re-sent or as when it is on several links, carries on
with the one playing.

Sound is played with the simpleaudio Python package if it is installed,
with winsound on Windows, or else with the first of paplay, pw-play,
aplay or afplay found on the PATH.  "tuneplayer set player COMMAND"
chooses a different program, or a program with arguments; it is given
the name of a WAV file.  Put double quotes around a path containing
spaces.

Settings such as volume apply to tunes started after the change.

Commands:
  tuneplayer play TUNE        play a tune locally, e.g. to try one out
  tuneplayer stop             stop the tune that is playing; a vehicle's
                              alarm starts again when the vehicle next
                              sends it ("tuneplayer set enabled 0"
                              ignores vehicles' tunes)
  tuneplayer wav FILE TUNE    write a tune to a WAV file
  tuneplayer status           show what the module is doing
  tuneplayer set NAME VALUE   change a setting

AP_FLAKE8_CLEAN
'''

import os
import queue
import shlex
import shutil
import subprocess
import sys
import tempfile
import threading
import time

from MAVProxy.modules.lib import mml_tune
from MAVProxy.modules.lib import mp_module
from MAVProxy.modules.lib import mp_settings

SAMPLE_RATE = 22050


class _Playback(object):
    '''a sound which is playing'''

    # set to a description of the problem if playing failed
    error = None

    def is_playing(self):
        return False

    def stop(self):
        pass


class _SimpleAudioPlayback(_Playback):
    def __init__(self, play_object):
        self.play_object = play_object

    def is_playing(self):
        return self.play_object.is_playing()

    def stop(self):
        self.play_object.stop()


class _SimpleAudioBackend(object):
    name = "simpleaudio"

    def __init__(self):
        import simpleaudio
        self.simpleaudio = simpleaudio

    def start(self, pcm, duration):
        return _SimpleAudioPlayback(self.simpleaudio.play_buffer(pcm, 1, 2, SAMPLE_RATE))


class _FilePlayback(_Playback):
    '''a WAV file being played by something else; removes the file once done'''

    def __init__(self, path):
        self.path = path

    def remove_file(self):
        try:
            os.unlink(self.path)
        except OSError:
            pass


class _CommandPlayback(_FilePlayback):
    def __init__(self, path, command):
        super().__init__(path)
        try:
            self.process = subprocess.Popen(command + [path],
                                            stdin=subprocess.DEVNULL,
                                            stdout=subprocess.DEVNULL,
                                            stderr=subprocess.DEVNULL)
        except Exception:
            self.remove_file()
            raise

    def is_playing(self):
        if self.process.poll() is None:
            return True
        if self.process.returncode != 0:
            self.error = "exited with status %d" % self.process.returncode
        self.remove_file()
        return False

    def stop(self):
        try:
            if self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
        finally:
            self.remove_file()


def _write_wav(pcm):
    fd, path = tempfile.mkstemp(prefix="mavproxy-tune-", suffix=".wav")
    try:
        with os.fdopen(fd, "wb") as f:
            f.write(mml_tune.to_wav(pcm, SAMPLE_RATE))
    except Exception:
        # e.g. the disk is full
        os.unlink(path)
        raise
    return path


class _CommandBackend(object):
    def __init__(self, command):
        self.command = command
        self.name = " ".join(command)

    def start(self, pcm, duration):
        return _CommandPlayback(_write_wav(pcm), self.command)


class _WinsoundPlayback(_FilePlayback):
    def __init__(self, path, duration, winsound):
        super().__init__(path)
        self.winsound = winsound
        self.end_time = time.monotonic() + duration
        try:
            winsound.PlaySound(path, winsound.SND_FILENAME | winsound.SND_ASYNC)
        except Exception:
            self.remove_file()
            raise

    def is_playing(self):
        if time.monotonic() < self.end_time:
            return True
        self.remove_file()
        return False

    def stop(self):
        try:
            self.winsound.PlaySound(None, 0)
        finally:
            self.remove_file()


class _WinsoundBackend(object):
    name = "winsound"

    def __init__(self):
        import winsound
        self.winsound = winsound

    def start(self, pcm, duration):
        return _WinsoundPlayback(_write_wav(pcm), duration, self.winsound)


# commands tried, in order, when looking for something to play sound with
PLAYER_COMMANDS = [
    ["paplay"],
    ["pw-play"],
    ["aplay", "-q"],
    ["afplay"],
]


def _split_command(command):
    '''split a command into its arguments, as shlex.split() does but
    keeping any backslashes, as they are part of a path on Windows'''
    lex = shlex.shlex(command, posix=True, punctuation_chars=False)
    lex.whitespace_split = True
    lex.commenters = ""
    lex.escape = ""
    return list(lex)


def find_backend(player):
    '''return a backend for the "player" setting, or None if none is available'''
    if player != "auto":
        if player == "simpleaudio":
            return _SimpleAudioBackend()
        if player == "winsound":
            return _WinsoundBackend()
        if shutil.which(player) is not None or os.path.isfile(player):
            # just a program, whose path may contain spaces
            return _CommandBackend([player])
        return _CommandBackend(_split_command(player))
    try:
        return _SimpleAudioBackend()
    except ImportError:
        pass
    if sys.platform.startswith("win"):
        return _WinsoundBackend()
    for command in PLAYER_COMMANDS:
        if shutil.which(command[0]) is not None:
            return _CommandBackend(command)
    return None


class _Request(object):
    def __init__(self, tune, volume, waveform):
        self.tune = tune
        self.volume = volume
        self.waveform = waveform
        self.duration = tune.duration()
        self.repeat = tune.repeat
        self.pcm = None
        # set by the player's thread if this could not be played
        self.failed = False

    def get_pcm(self):
        # synthesised in the player's thread, as this can take a while
        if self.pcm is None:
            self.pcm = mml_tune.synthesise(self.tune,
                                           sample_rate=SAMPLE_RATE,
                                           volume=self.volume,
                                           waveform=self.waveform)
        return self.pcm


class _Player(object):
    '''plays one tune at a time in a thread of its own.

    Each tune comes from a source (a vehicle, or None for this GCS).  A
    new tune replaces the one playing, and an empty one (None) stops the
    tune playing if it came from the same source.  A repeating ("MB")
    tune is remembered until its source stops it or sends another, so a
    tune from one vehicle doesn't end another vehicle's alarm: it plays
    again once the other tune is done.  A stop from this GCS stops
    everything.'''

    _QUIT = object()
    _BACKEND = object()

    def __init__(self, backend):
        self.backend = backend
        self.queue = queue.Queue()
        self.thread = threading.Thread(target=self.run, name="tuneplayer")
        self.thread.daemon = True
        self.thread.start()

    def play(self, request, source=None):
        self.queue.put((source, request))

    def set_backend(self, backend):
        '''play with another backend from now on, carrying on with any
        repeating tunes'''
        self.queue.put((self._BACKEND, backend))

    def close(self):
        self.queue.put(self._QUIT)
        self.thread.join(2)

    def start(self, request):
        '''start playing a request.  Returns the playback, None if the
        tune could not be played, or the request if something newer is
        waiting in the queue'''
        if not self.queue.empty():
            # a newer tune, a stop or close() is already waiting; don't
            # hold it up by synthesising this tune
            return request
        try:
            pcm = request.get_pcm()
        except Exception as ex:
            print("tuneplayer: failed to synthesise tune: %s" % ex)
            return None
        if not self.queue.empty():
            # something arrived while this tune was being synthesised;
            # deal with that first
            return request
        try:
            return self.backend.start(pcm, request.duration)
        except Exception as ex:
            print("tuneplayer: failed to play tune with %s: %s" % (self.backend.name, ex))
            return None

    def stop_playback(self, playback):
        '''stop a playback, if there is one'''
        if playback is None:
            return
        try:
            playback.stop()
        except Exception as ex:
            print("tuneplayer: failed to stop tune with %s: %s" % (self.backend.name, ex))

    def is_playing(self, playback):
        '''return True if a playback is still going.  Sets its error if
        that can't be found out'''
        try:
            return playback.is_playing()
        except Exception as ex:
            playback.error = ex
            self.stop_playback(playback)
            return False

    def run(self):
        playback = None
        current = None    # (source, request) playing or to be started
        pending = False   # current is still to be started
        repeating = {}    # source -> its repeating request, oldest first
        while True:
            try:
                item = self.queue.get(timeout=0.05)
            except queue.Empty:
                item = None
            if item is self._QUIT:
                self.stop_playback(playback)
                return
            if item is not None and item[0] is self._BACKEND:
                self.stop_playback(playback)
                playback = None
                self.backend = item[1]
                if current is not None and repeating.get(current[0]) is not current[1]:
                    # a tune which doesn't repeat ends with its player
                    current = None
                pending = current is not None
                item = None
            if item is not None:
                source, request = item
                replace = True    # replace or stop what is playing
                if request is None:
                    if source is None:
                        repeating.clear()
                    else:
                        repeating.pop(source, None)
                    if current is None or (source is not None and current[0] != source):
                        # nothing of this source's is playing
                        replace = False
                    else:
                        current = None
                else:
                    repeating.pop(source, None)
                    if request.repeat:
                        repeating[source] = request
                    current = (source, request)
                if replace:
                    pending = current is not None
                    self.stop_playback(playback)
                    playback = None
            if playback is not None:
                if self.is_playing(playback):
                    continue
                error = playback.error
                playback = None
                if error is not None:
                    # the player failed; don't keep trying
                    print("tuneplayer: failed to play tune with %s: %s" % (self.backend.name, error))
                    if current is not None:
                        current[1].failed = True
                        if repeating.get(current[0]) is current[1]:
                            del repeating[current[0]]
                    current = None
                elif current is not None and repeating.get(current[0]) is current[1]:
                    # "MB" tunes play until stopped
                    pending = True
                else:
                    current = None
            if current is None and len(repeating) > 0:
                # carry on with the most recent alarm still repeating
                source = list(repeating.keys())[-1]
                current = (source, repeating[source])
                pending = True
            if not pending:
                continue
            result = self.start(current[1])
            if result is current[1]:
                # something newer is waiting; start this after the
                # queue has been dealt with if it is still wanted
                continue
            pending = False
            if result is None:
                # couldn't be played; don't keep trying
                current[1].failed = True
                if repeating.get(current[0]) is current[1]:
                    del repeating[current[0]]
                current = None
            playback = result


# seconds, for timing out vehicles' tunes
_clock = time.monotonic

# a vehicle's repeating tune ends if it is not sent again for this many
# seconds; ArduPilot sends it every 2 seconds
REPEAT_TIMEOUT = 5

# a copy of a tune within this many seconds of the first is the same one,
# sent on another link
DUPLICATE_SECONDS = 0.5


class _Sender(object):
    '''the tune a vehicle most recently sent'''

    def __init__(self, tune_string, repeat, now, request):
        self.tune_string = tune_string
        self.repeat = repeat
        self.received = now
        # what it was played with; None if it isn't playing, e.g. as
        # there was no player, so that it is played when next sent
        self.request = request


class TunePlayerModule(mp_module.MPModule):
    def __init__(self, mpstate):
        super().__init__(mpstate, "tuneplayer", "play tunes sent by vehicles", public=True, multi_vehicle=True)
        self.tuneplayer_settings = mp_settings.MPSettings([
            ('enabled', bool, True),
            ('volume', float, 0.5),
            mp_settings.MPSetting('waveform', str, 'square', choice=['square', 'sine']),
            ('player', str, 'auto'),
            ('verbose', bool, False),
        ])
        self.add_command('tuneplayer', self.cmd_tuneplayer, "play tunes sent by vehicles",
                         ['play', 'stop', 'status', 'wav (FILENAME)', 'set (TUNEPLAYERSETTING)'])
        self.add_completion_function('(TUNEPLAYERSETTING)', self.tuneplayer_settings.completion)
        self.tuneplayer_settings.set_callback(self.setting_changed)
        self.player = None
        self.player_setting = None
        self.tunes_received = 0
        self.last_tune = None
        self.senders = {}  # (system, component) -> _Sender

    def setting_changed(self, setting):
        if setting.name == 'enabled' and not setting.value and self.player is not None:
            # stop anything a vehicle asked for, e.g. a repeating alarm
            self.player.play(None)
            self.senders.clear()
        elif setting.name == 'player':
            if self.player is not None:
                # switch now, so an alarm doesn't carry on with the old
                # player
                self.get_player()

    def usage(self):
        return "Usage: tuneplayer <play TUNE|stop|wav FILENAME TUNE|status|set NAME VALUE>"

    def cmd_tuneplayer(self, args):
        if len(args) == 0:
            print(self.usage())
        elif args[0] == "play" and len(args) > 1:
            self.play_tune(" ".join(args[1:]))
        elif args[0] == "stop":
            self.play_tune("")
        elif args[0] == "wav" and len(args) > 2:
            self.cmd_wav(args[1], " ".join(args[2:]))
        elif args[0] == "status":
            print(self.status())
        elif args[0] == "set":
            if len(args) > 3 and args[1] == "player":
                # a command with arguments
                args = args[:2] + [shlex.join(args[2:])]
            self.tuneplayer_settings.command(args[1:])
        else:
            print(self.usage())

    def status(self):
        player = self.get_player()
        if player is None:
            backend = "none found"
        else:
            backend = player.backend.name
        return ("tuneplayer: enabled=%s player=%s tunes received=%u last tune=%s" %
                (self.tuneplayer_settings.enabled, backend, self.tunes_received, self.last_tune))

    def make_request(self, tune):
        return _Request(tune, self.tuneplayer_settings.volume, self.tuneplayer_settings.waveform)

    def cmd_wav(self, filename, tune_string):
        tune = mml_tune.parse(tune_string)
        wav = mml_tune.to_wav(self.make_request(tune).get_pcm(), SAMPLE_RATE)
        with open(filename, "wb") as f:
            f.write(wav)
        print("tuneplayer: wrote %.1f seconds of audio to %s" % (tune.duration(), filename))

    def get_player(self):
        '''return the player for the current "player" setting, creating it if needed'''
        setting = self.tuneplayer_settings.player
        if self.player_setting == setting:
            # already looked for this setting; self.player is None if
            # nothing was found
            return self.player
        self.player_setting = setting
        try:
            backend = find_backend(setting)
        except Exception as ex:
            print("tuneplayer: can't use player %s: %s" % (setting, ex))
            backend = None
        if backend is None:
            if self.player is not None:
                self.player.close()
                self.player = None
                self.forget_playing()
            if setting == "auto":
                print("tuneplayer: no way to play sound found; install simpleaudio or one of %s" %
                      ", ".join([c[0] for c in PLAYER_COMMANDS]))
            return None
        if self.player is not None:
            # keep the worker, so it carries on with any alarm
            self.player.set_backend(backend)
        else:
            self.player = _Player(backend)
        return self.player

    def forget_playing(self):
        '''there is no player, so vehicles' tunes are not playing; play
        them when they are next sent'''
        for sender in self.senders.values():
            sender.request = None

    def play_tune(self, tune_string, source=None):
        '''play a tune from source (None for this GCS); an empty tune
        stops the one playing.  Returns the request played, if any'''
        player = self.get_player()
        if player is None:
            return None
        if tune_string == "":
            if source is None:
                # this stops everything
                self.senders.clear()
            player.play(None, source)
            return None
        tune = mml_tune.parse(tune_string)
        if tune.duration() <= 0:
            if source is None:
                # stopping here would also stop vehicles' alarms
                print("tuneplayer: %r has no notes to play" % tune_string)
                return None
            player.play(None, source)
            return None
        request = self.make_request(tune)
        player.play(request, source)
        return request

    def tune_is_for_us(self, m):
        # a tune with target_system 0 is for every system, i.e. for
        # vehicles to play; only play tunes addressed to us
        if m.target_system != self.settings.source_system:
            return False
        return m.target_component in (0, self.settings.source_component)

    def mavlink_packet(self, m):
        if m.get_type() != 'PLAY_TUNE':
            return
        if not self.tune_is_for_us(m):
            return
        if not self.tuneplayer_settings.enabled:
            return
        # tune2 is an extension of tune
        tune = m.tune + m.tune2
        now = _clock()
        source = (m.get_srcSystem(), m.get_srcComponent())
        sender = self.senders.get(source)
        copy = (sender is not None and sender.tune_string == tune and
                (sender.repeat or now - sender.received < DUPLICATE_SECONDS) and
                # not playing, or it failed to play; try again
                sender.request is not None and not sender.request.failed)
        if copy:
            # the same tune again; carry on with the one playing
            if sender.repeat:
                sender.received = now
            return
        self.tunes_received += 1
        self.last_tune = tune
        if self.tuneplayer_settings.verbose:
            print("tuneplayer: %u/%u: tune %r" % (source[0], source[1], tune))
        request = self.play_tune(tune, source)
        if tune == "":
            self.senders.pop(source, None)
        else:
            self.senders[source] = _Sender(tune, mml_tune.parse(tune).repeat, now, request)

    def idle_task(self):
        now = _clock()
        for source, sender in list(self.senders.items()):
            if sender.repeat and now - sender.received > REPEAT_TIMEOUT:
                # its stop was lost, or the vehicle can no longer send one
                if self.tuneplayer_settings.verbose:
                    print("tuneplayer: %u/%u stopped sending its tune; stopping it" % source)
                del self.senders[source]
                self.play_tune("", source)
            elif not sender.repeat and now - sender.received > DUPLICATE_SECONDS:
                del self.senders[source]

    def unload(self):
        # a tune started after this could never be stopped
        self.remove_command('tuneplayer')
        self.mpstate.completion_functions.pop('(TUNEPLAYERSETTING)', None)
        if self.player is not None:
            self.player.close()
            self.player = None


def init(mpstate):
    '''initialise module'''
    return TunePlayerModule(mpstate)
