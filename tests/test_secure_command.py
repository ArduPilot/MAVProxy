"""Regression tests for SecureCommandModule sequence, key index, and size bugs."""
import base64
import contextlib
import io
import os
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

from pymavlink.dialects.v20 import all as mavlink2

from MAVProxy.modules import mavproxy_SecureCommand


def _write_key_file(path, prefix, key_bytes):
    with open(path, "w") as f:
        f.write(prefix + base64.b64encode(key_bytes).decode("utf-8") + "\n")


class SecureCommandTests(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmpdir.cleanup)

        orig_cwd = os.getcwd()
        os.chdir(self.tmpdir.name)
        self.addCleanup(os.chdir, orig_cwd)

        self.priv_path = os.path.join(self.tmpdir.name, "private.dat")
        _write_key_file(self.priv_path, "PRIVATE_KEYV1:", bytes([0x11]) * 32)

        self.mod = mavproxy_SecureCommand.SecureCommandModule.__new__(
            mavproxy_SecureCommand.SecureCommandModule
        )
        self.mod.SecureCommand_settings = SimpleNamespace(private_keyfile=self.priv_path)
        self.fake_master = SimpleNamespace(
            mav=SimpleNamespace(secure_command_send=mock.Mock())
        )
        self.mod.mpstate = SimpleNamespace(
            settings=SimpleNamespace(target_system=1, target_component=1),
            master=lambda: self.fake_master,
        )
        self.mod.session_key = bytes([0x22]) * 8
        self.mod.public_keys = [None] * 10
        self.mod.sequence = 100
        self.mod.sent_sequence = None
        self.mod.sent_operation = None

    def _make_reply(self, seq, operation, payload, result=mavlink2.MAV_RESULT_ACCEPTED):
        padded = list(payload) + [0] * (220 - len(payload))
        return mavlink2.MAVLink_secure_command_reply_message(
            seq, operation, result, len(payload), padded
        )

    def _make_public_key_files(self, count):
        paths = []
        for i in range(count):
            path = os.path.join(self.tmpdir.name, "key%u.dat" % i)
            _write_key_file(path, "PUBLIC_KEYV1:", bytes([i + 1]) * 32)
            paths.append(path)
        return paths

    def test_reply_clears_sent_sequence_and_rejects_replay(self):
        self.mod.sent_sequence = 42
        self.mod.sent_operation = mavlink2.SECURE_COMMAND_GET_SESSION_KEY
        first_key = bytes(range(1, 9))
        replayed_key = bytes(range(9, 17))

        self.mod.mavlink_packet(
            self._make_reply(42, mavlink2.SECURE_COMMAND_GET_SESSION_KEY, first_key)
        )
        self.assertEqual(self.mod.session_key, bytearray(first_key))
        self.assertIsNone(self.mod.sent_sequence)
        self.assertIsNone(self.mod.sent_operation)

        self.mod.mavlink_packet(
            self._make_reply(42, mavlink2.SECURE_COMMAND_GET_SESSION_KEY, replayed_key)
        )
        self.assertEqual(self.mod.session_key, bytearray(first_key))

    def test_reply_with_wrong_operation_ignored_without_consuming_sequence(self):
        self.mod.sent_sequence = 42
        self.mod.sent_operation = mavlink2.SECURE_COMMAND_GET_SESSION_KEY
        fake_pub = bytes([0x99]) * 32
        real_session = bytes(range(1, 9))

        self.mod.mavlink_packet(
            self._make_reply(42, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS, bytes([0]) + fake_pub)
        )
        self.assertIsNone(self.mod.public_keys[0])
        self.assertFalse(os.path.exists(os.path.join(self.tmpdir.name, "public_key0.dat")))
        self.assertEqual(self.mod.sent_sequence, 42)
        self.assertEqual(self.mod.sent_operation, mavlink2.SECURE_COMMAND_GET_SESSION_KEY)

        self.mod.mavlink_packet(
            self._make_reply(42, mavlink2.SECURE_COMMAND_GET_SESSION_KEY, real_session)
        )
        self.assertEqual(self.mod.session_key, bytearray(real_session))
        self.assertIsNone(self.mod.sent_sequence)
        self.assertIsNone(self.mod.sent_operation)

    def test_get_public_keys_empty_data_length_returns_safely(self):
        reply = mavlink2.MAVLink_secure_command_reply_message(
            5, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS,
            mavlink2.MAV_RESULT_ACCEPTED, 0, []
        )
        self.mod.sent_sequence = 5
        self.mod.sent_operation = mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS

        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.mod.mavlink_packet(reply)

        self.assertIn("No public keys returned", out.getvalue())
        self.assertIsNone(self.mod.public_keys[0])
        self.assertEqual(self.mod.sent_sequence, 5)
        self.assertEqual(self.mod.sent_operation, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS)

    def test_get_public_keys_nonzero_index_maps_keys_from_start_of_payload(self):
        keys = [bytes([0x30 + i]) * 32 for i in range(4)]
        payload = bytes([2]) + b"".join(keys)
        self.mod.sent_sequence = 7
        self.mod.sent_operation = mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS

        self.mod.mavlink_packet(
            self._make_reply(7, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS, payload)
        )

        self.assertIsNone(self.mod.public_keys[0])
        self.assertIsNone(self.mod.public_keys[1])
        for offset, expected in enumerate(keys):
            key_idx = 2 + offset
            self.assertEqual(self.mod.public_keys[key_idx], bytearray(expected))
            keyfile = os.path.join(self.tmpdir.name, "public_key%u.dat" % key_idx)
            self.assertTrue(os.path.exists(keyfile))
            self.assertEqual(self.mod.read_public_key(keyfile), expected)

    def test_get_public_keys_when_index_equals_count(self):
        keys = [bytes([0x40 + i]) * 32 for i in range(2)]
        payload = bytes([2]) + b"".join(keys)
        self.mod.sent_sequence = 9
        self.mod.sent_operation = mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS

        self.mod.mavlink_packet(
            self._make_reply(9, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS, payload)
        )

        for offset, expected in enumerate(keys):
            key_idx = 2 + offset
            self.assertEqual(self.mod.public_keys[key_idx], bytearray(expected))
            keyfile = os.path.join(self.tmpdir.name, "public_key%u.dat" % key_idx)
            self.assertTrue(os.path.exists(keyfile))
            self.assertEqual(self.mod.read_public_key(keyfile), expected)

    def test_get_public_keys_clamps_to_public_keys_capacity(self):
        keys = [bytes([0x50 + i]) * 32 for i in range(4)]
        payload = bytes([8]) + b"".join(keys)
        self.mod.sent_sequence = 11
        self.mod.sent_operation = mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS

        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.mod.mavlink_packet(
                self._make_reply(11, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS, payload)
            )

        self.assertEqual(self.mod.public_keys[8], bytearray(keys[0]))
        self.assertEqual(self.mod.public_keys[9], bytearray(keys[1]))
        self.assertTrue(os.path.exists(os.path.join(self.tmpdir.name, "public_key8.dat")))
        self.assertTrue(os.path.exists(os.path.join(self.tmpdir.name, "public_key9.dat")))
        self.assertFalse(os.path.exists(os.path.join(self.tmpdir.name, "public_key10.dat")))
        self.assertIn("Truncating 4 returned public keys to 2", out.getvalue())
        self.assertIn("Got public keys 8 to 9", out.getvalue())

    def test_set_public_keys_rejects_five_keys_before_overflowing_payload(self):
        key_files = self._make_public_key_files(5)
        fake_monocypher = SimpleNamespace(signature_sign=mock.Mock(return_value=b"\xaa" * 64))

        with mock.patch.object(mavproxy_SecureCommand, "monocypher", fake_monocypher, create=True):
            self.mod.cmd_setpublickeys(["0"] + key_files)

        self.mod.master.mav.secure_command_send.assert_not_called()
        fake_monocypher.signature_sign.assert_not_called()
        self.assertIsNone(self.mod.sent_sequence)
        self.assertIsNone(self.mod.sent_operation)
        self.assertEqual(self.mod.sequence, 100)

    def test_set_public_keys_rejects_wrong_length_key(self):
        bad_key_path = os.path.join(self.tmpdir.name, "bad_key.dat")
        _write_key_file(bad_key_path, "PUBLIC_KEYV1:", bytes([0x77]) * 64)
        fake_monocypher = SimpleNamespace(signature_sign=mock.Mock(return_value=b"\xaa" * 64))

        with mock.patch.object(mavproxy_SecureCommand, "monocypher", fake_monocypher, create=True):
            self.mod.cmd_setpublickeys(["0", bad_key_path])

        self.assertIsNone(self.mod.read_public_key(bad_key_path))
        self.mod.master.mav.secure_command_send.assert_not_called()
        fake_monocypher.signature_sign.assert_not_called()
        self.assertIsNone(self.mod.sent_sequence)
        self.assertIsNone(self.mod.sent_operation)
        self.assertEqual(self.mod.sequence, 100)

    def test_set_public_keys_sends_four_keys_within_220_bytes(self):
        key_files = self._make_public_key_files(4)
        expected_keys = b"".join(bytes([i + 1]) * 32 for i in range(4))
        fake_sig = b"\xaa" * 64
        fake_monocypher = SimpleNamespace(signature_sign=mock.Mock(return_value=fake_sig))

        with mock.patch.object(mavproxy_SecureCommand, "monocypher", fake_monocypher, create=True):
            self.mod.cmd_setpublickeys(["0"] + key_files)

        self.mod.master.mav.secure_command_send.assert_called_once()
        args = self.mod.master.mav.secure_command_send.call_args.args
        data_len, sig_len, data = args[4], args[5], args[6]
        self.assertEqual(data_len, 1 + 4 * 32)
        self.assertEqual(sig_len, 64)
        self.assertLessEqual(data_len + sig_len, 220)
        self.assertEqual(len(data), 220)
        self.assertEqual(data[0], 0)
        self.assertEqual(data[1:data_len], expected_keys)
        self.assertEqual(data[data_len:data_len + sig_len], fake_sig)
        self.assertEqual(self.mod.sent_sequence, 100)
        self.assertEqual(self.mod.sent_operation, mavlink2.SECURE_COMMAND_SET_PUBLIC_KEYS)
        self.assertEqual(self.mod.sequence, 101)

    def test_set_config_rejects_payload_overflowing_220_bytes(self):
        fake_monocypher = SimpleNamespace(signature_sign=mock.Mock(return_value=b"\xaa" * 64))
        out = io.StringIO()

        with mock.patch.object(mavproxy_SecureCommand, "monocypher", fake_monocypher, create=True):
            with contextlib.redirect_stdout(out):
                self.mod.cmd_setconfig(["A=" + ("x" * 155)])

        self.assertIn("Config too long 157 bytes - max is 156", out.getvalue())
        self.mod.master.mav.secure_command_send.assert_not_called()
        fake_monocypher.signature_sign.assert_not_called()
        self.assertIsNone(self.mod.sent_sequence)
        self.assertIsNone(self.mod.sent_operation)
        self.assertEqual(self.mod.sequence, 100)

    def test_set_config_rejects_arg_without_equals(self):
        fake_monocypher = SimpleNamespace(signature_sign=mock.Mock(return_value=b"\xaa" * 64))
        for args in (["NAME", "1"], ["A=1", "NAME", "1"]):
            with self.subTest(args=args):
                out = io.StringIO()
                with mock.patch.object(mavproxy_SecureCommand, "monocypher", fake_monocypher, create=True):
                    with contextlib.redirect_stdout(out):
                        self.mod.cmd_setconfig(args)

                self.assertIn("Usage: setconfig PARAM=VALUE...", out.getvalue())
                self.mod.master.mav.secure_command_send.assert_not_called()
                fake_monocypher.signature_sign.assert_not_called()
                self.assertIsNone(self.mod.sent_sequence)
                self.assertIsNone(self.mod.sent_operation)
                self.assertEqual(self.mod.sequence, 100)

    def test_set_config_sends_156_byte_payload_and_reports_reply(self):
        fake_sig = b"\xaa" * 64
        fake_monocypher = SimpleNamespace(signature_sign=mock.Mock(return_value=fake_sig))
        # Two entries joined by a single NUL separator total 156 bytes.
        args = ["A=" + ("x" * 76), "B=" + ("y" * 75)]
        expected_req = b"A=" + (b"x" * 76) + b"\x00B=" + (b"y" * 75)
        self.assertEqual(len(expected_req), 156)

        with mock.patch.object(mavproxy_SecureCommand, "monocypher", fake_monocypher, create=True):
            self.mod.cmd_setconfig(args)

        self.mod.master.mav.secure_command_send.assert_called_once()
        call_args = self.mod.master.mav.secure_command_send.call_args.args
        data_len, sig_len, data = call_args[4], call_args[5], call_args[6]
        self.assertEqual(data_len, 156)
        self.assertEqual(sig_len, 64)
        self.assertEqual(len(data), 220)
        self.assertEqual(data[:156], expected_req)
        self.assertEqual(data[156:], fake_sig)

        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.mod.mavlink_packet(
                self._make_reply(100, mavlink2.SECURE_COMMAND_SET_REMOTEID_CONFIG, b"")
            )
        self.assertIn("Set config OK", out.getvalue())

        self.mod.sent_sequence = 101
        self.mod.sent_operation = mavlink2.SECURE_COMMAND_SET_REMOTEID_CONFIG
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.mod.mavlink_packet(
                self._make_reply(
                    101, mavlink2.SECURE_COMMAND_SET_REMOTEID_CONFIG, b"",
                    result=mavlink2.MAV_RESULT_DENIED,
                )
            )
        self.assertIn("Set config failed: %u" % mavlink2.MAV_RESULT_DENIED, out.getvalue())

    def test_signature_sign_failure_leaves_pending_state_unset(self):
        fake_monocypher = SimpleNamespace(
            signature_sign=mock.Mock(side_effect=RuntimeError("signing failed"))
        )

        with mock.patch.object(mavproxy_SecureCommand, "monocypher", fake_monocypher, create=True):
            with self.assertRaises(RuntimeError):
                self.mod.cmd_getsessionkey()

        self.mod.master.mav.secure_command_send.assert_not_called()
        self.assertIsNone(self.mod.sent_sequence)
        self.assertIsNone(self.mod.sent_operation)
        self.assertEqual(self.mod.sequence, 100)

    def test_malformed_session_key_reply_does_not_consume_sequence(self):
        orig_key = bytes([0x22]) * 8
        valid_key = bytes(range(1, 9))
        self.mod.sent_sequence = 50
        self.mod.sent_operation = mavlink2.SECURE_COMMAND_GET_SESSION_KEY

        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.mod.mavlink_packet(
                self._make_reply(50, mavlink2.SECURE_COMMAND_GET_SESSION_KEY, bytes(range(7)))
            )
        self.assertIn("Invalid session key length 7", out.getvalue())
        self.assertEqual(self.mod.session_key, orig_key)
        self.assertEqual(self.mod.sent_sequence, 50)
        self.assertEqual(self.mod.sent_operation, mavlink2.SECURE_COMMAND_GET_SESSION_KEY)

        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.mod.mavlink_packet(
                mavlink2.MAVLink_secure_command_reply_message(
                    50, mavlink2.SECURE_COMMAND_GET_SESSION_KEY,
                    mavlink2.MAV_RESULT_ACCEPTED, 8, []
                )
            )
        self.assertIn("Invalid session key length 8", out.getvalue())
        self.assertEqual(self.mod.session_key, orig_key)
        self.assertEqual(self.mod.sent_sequence, 50)
        self.assertEqual(self.mod.sent_operation, mavlink2.SECURE_COMMAND_GET_SESSION_KEY)

        self.mod.mavlink_packet(
            self._make_reply(50, mavlink2.SECURE_COMMAND_GET_SESSION_KEY, valid_key)
        )
        self.assertEqual(self.mod.session_key, bytearray(valid_key))
        self.assertIsNone(self.mod.sent_sequence)
        self.assertIsNone(self.mod.sent_operation)

    def test_malformed_public_key_reply_does_not_consume_sequence(self):
        self.mod.sent_sequence = 51
        self.mod.sent_operation = mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS

        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.mod.mavlink_packet(
                self._make_reply(51, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS, bytes([0, 1, 2]))
            )
        self.assertIn("Invalid public keys payload length 3", out.getvalue())
        self.assertIsNone(self.mod.public_keys[0])
        self.assertEqual(self.mod.sent_sequence, 51)
        self.assertEqual(self.mod.sent_operation, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS)

        # data_length=225 satisfies (225 - 1) % 32 == 0, but exceeds the 220-byte data field.
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.mod.mavlink_packet(
                mavlink2.MAVLink_secure_command_reply_message(
                    51, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS,
                    mavlink2.MAV_RESULT_ACCEPTED, 225, [0] + [0x66] * 219
                )
            )
        self.assertIn("Invalid public keys payload length 225", out.getvalue())
        self.assertIsNone(self.mod.public_keys[0])
        self.assertEqual(self.mod.sent_sequence, 51)
        self.assertEqual(self.mod.sent_operation, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS)

        # data_length=1 with empty data must not raise IndexError before checking bounds.
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.mod.mavlink_packet(
                mavlink2.MAVLink_secure_command_reply_message(
                    51, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS,
                    mavlink2.MAV_RESULT_ACCEPTED, 1, []
                )
            )
        self.assertIn("Invalid public keys payload length 1", out.getvalue())
        self.assertIsNone(self.mod.public_keys[0])
        self.assertEqual(self.mod.sent_sequence, 51)
        self.assertEqual(self.mod.sent_operation, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS)

        # Out-of-range key index (10 >= len(self.public_keys)) must be rejected.
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.mod.mavlink_packet(
                self._make_reply(51, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS, bytes([10]) + bytes([0x66]) * 32)
            )
        self.assertIn("Invalid key index 10", out.getvalue())
        self.assertIsNone(self.mod.public_keys[0])
        self.assertEqual(self.mod.sent_sequence, 51)
        self.assertEqual(self.mod.sent_operation, mavlink2.SECURE_COMMAND_GET_PUBLIC_KEYS)

    def test_truncated_and_short_key_files_return_none(self):
        bad_pub = os.path.join(self.tmpdir.name, "bad_pub.dat")
        with open(bad_pub, "w") as f:
            f.write("PUBLIC_KEYV1:abc\n")
        self.assertIsNone(self.mod.read_public_key(bad_pub))

        bad_priv = os.path.join(self.tmpdir.name, "bad_priv.dat")
        with open(bad_priv, "w") as f:
            f.write("PRIVATE_KEYV1:abc\n")
        self.mod.SecureCommand_settings.private_keyfile = bad_priv
        self.assertIsNone(self.mod.get_private_key())

        short_priv = os.path.join(self.tmpdir.name, "short_priv.dat")
        _write_key_file(short_priv, "PRIVATE_KEYV1:", bytes([0x11]) * 16)
        self.mod.SecureCommand_settings.private_keyfile = short_priv
        self.assertIsNone(self.mod.get_private_key())
        self.assertFalse(self.mod.have_private_key())


if __name__ == "__main__":
    unittest.main()
