'''
Support for MAVLink SECURE_COMMAND
'''

from MAVProxy.modules.lib import mp_module
from MAVProxy.modules.lib import mp_settings
from pymavlink import mavutil
import time
import base64
import struct
import random
import glob
try:
    import monocypher
except ImportError:
    print("Please install monocypher with: python3 -m pip install pymonocypher")

class SecureCommandModule(mp_module.MPModule):

    def __init__(self, mpstate):
        super().__init__(mpstate, "SecureCommand", "SecureCommand Support", public = True)
        self.add_command('securecommand', self.cmd_securecommand, "SecureCommand control",
                         ["<getsessionkey|getpublickeys|setpublickeys|removepublickeys|setconfig>", "set (SECURECOMMANDSETTING)"])

        from MAVProxy.modules.lib.mp_settings import MPSetting
        self.SecureCommand_settings = mp_settings.MPSettings([
            MPSetting("private_keyfile", str, None),
            ])
        self.add_completion_function('(SECURECOMMANDSETTING)',
                                     self.SecureCommand_settings.completion)
        self.session_key = None
        self.public_keys = [None]*10
        self.sequence = random.randint(0, 0xFFFFFFFF)
        self.sent_sequence = None
        self.sent_operation = None

    def cmd_securecommand(self, args):
        '''securecommand command parser'''
        usage = "usage: securecommand <set|getsessionkey|getpublickeys|setpublickeys|removepublickeys|setconfig>"
        if len(args) == 0:
            print(usage)
            return
        if args[0] == "set":
            self.SecureCommand_settings.command(args[1:])
        elif args[0] == "getsessionkey":
            self.cmd_getsessionkey()
        elif args[0] == "getpublickeys":
            self.cmd_getpublickeys(args[1:])
        elif args[0] == "setpublickeys":
            self.cmd_setpublickeys(args[1:])
        elif args[0] == "removepublickeys":
            self.cmd_removepublickeys(args[1:])
        elif args[0] == "setconfig":
            self.cmd_setconfig(args[1:])
        else:
            print(usage)

    def advance_sequence(self):
        '''add one to sequence'''
        self.sequence = (self.sequence+1) & 0xFFFFFFFF

    def get_private_key(self):
        '''get private key, return 32 byte key or None'''
        if self.SecureCommand_settings.private_keyfile is None:
            return None
        try:
            d = open(self.SecureCommand_settings.private_keyfile,'r').read()
        except Exception as ex:
            return None
        ktype = "PRIVATE_KEYV1:"
        if not d.startswith(ktype):
            return None
        try:
            key = base64.b64decode(d[len(ktype):])
        except ValueError:
            return None
        if len(key) != 32:
            return None
        return key

    def read_public_key(self, keyfile):
        '''read a public key, return 32 byte key or None'''
        try:
            d = open(keyfile,'r').read()
        except Exception as ex:
            return None
        ktype = "PUBLIC_KEYV1:"
        if not d.startswith(ktype):
            return None
        try:
            key = base64.b64decode(d[len(ktype):])
        except ValueError:
            return None
        if len(key) != 32:
            return None
        return key
    
    def have_private_key(self):
        '''return true if we have a valid private key'''
        return self.get_private_key() is not None

    def make_signature(self, seq, command, data):
        '''make a signature'''
        private_key = self.get_private_key()
        d = struct.pack("<II", seq, command)
        d += data
        if command != mavutil.mavlink.SECURE_COMMAND_GET_SESSION_KEY:
            if self.session_key is None:
                print("No session key")
                raise Exception("No session key")
            d += self.session_key
        sig = monocypher.signature_sign(private_key, d)
        self.sent_sequence = seq
        self.sent_operation = command
        return sig

    def pad_data(self, data, dlen=220):
        '''pad data with 0x00 to given length'''
        clen = len(data)
        plen = dlen-clen
        return data + bytearray([0]*plen)

    def cmd_getsessionkey(self):
        '''request session key'''
        if not self.have_private_key():
            print("No private key set")
            return
        sig = self.make_signature(self.sequence, mavutil.mavlink.SECURE_COMMAND_GET_SESSION_KEY, bytes())
        self.master.mav.secure_command_send(self.target_system, self.target_component,
                                            self.sequence, mavutil.mavlink.SECURE_COMMAND_GET_SESSION_KEY,
                                            0, len(sig), self.pad_data(sig))
        self.advance_sequence()

    def cmd_getpublickeys(self, args):
        '''get public keys'''
        if not self.have_private_key():
            print("No private key set")
            return
        if not self.session_key:
            print("No session key")
            return
        idx = 0
        nkeys = 6
        if len(args) > 0:
            idx = int(args[0])
        if len(args) > 1:
            nkeys = int(args[1])
        req = struct.pack("<BB", idx, nkeys)
        sig = self.make_signature(self.sequence, mavutil.mavlink.SECURE_COMMAND_GET_PUBLIC_KEYS, req)
        self.master.mav.secure_command_send(self.target_system, self.target_component,
                                            self.sequence, mavutil.mavlink.SECURE_COMMAND_GET_PUBLIC_KEYS,
                                            len(req), len(sig), self.pad_data(req+sig))
        self.advance_sequence()

    def cmd_removepublickeys(self, args):
        '''remove public keys'''
        if not self.have_private_key():
            print("No private key set")
            return
        if not self.session_key:
            print("No session key")
            return
        if len(args) != 2:
            print("Usage: removepublickeys INDEX COUNT")
            return
        idx = int(args[0])
        nkeys = int(args[1])
        req = struct.pack("<BB", idx, nkeys)
        sig = self.make_signature(self.sequence, mavutil.mavlink.SECURE_COMMAND_REMOVE_PUBLIC_KEYS, req)
        self.master.mav.secure_command_send(self.target_system, self.target_component,
                                            self.sequence, mavutil.mavlink.SECURE_COMMAND_REMOVE_PUBLIC_KEYS,
                                            len(req), len(sig), self.pad_data(req+sig))
        self.advance_sequence()
        
    def cmd_setpublickeys(self, args):
        '''set public keys'''
        if not self.have_private_key():
            print("No private key set")
            return
        if not self.session_key:
            print("No session key")
            return
        if len(args) < 2:
            print("Usage: setpublickeys keyindex KEYFILES...")
            return
        idx = int(args[0])
        keys = []
        for kfile in args[1:]:
            for fname in sorted(glob.glob(kfile)):
                k = self.read_public_key(fname)
                if k is None:
                    print("Unable to load keyfile %s" % fname)
                    return
                print("Loaded key %s" % fname)
                keys.append(k)
        # SECURE_COMMAND.data is 220 bytes for payload + 64-byte signature,
        # leaving room for a 1-byte index and at most four 32-byte keys (193 <= 220).
        if len(keys) > 4:
            print("Too many keys %u - max is 4" % len(keys))
            return
        if len(keys) == 0:
            print("No keys found")
            return
        req = struct.pack("<B", idx)
        for k in keys:
            req += k
        sig = self.make_signature(self.sequence, mavutil.mavlink.SECURE_COMMAND_SET_PUBLIC_KEYS, req)
        self.master.mav.secure_command_send(self.target_system, self.target_component,
                                            self.sequence, mavutil.mavlink.SECURE_COMMAND_SET_PUBLIC_KEYS,
                                            len(req), len(sig), self.pad_data(req+sig))
        print("Sent %u public keys starting at index %u" % (len(keys), idx))
        self.advance_sequence()

    def cmd_setconfig(self, args):
        '''set configuration parameters'''
        if not self.have_private_key():
            print("No private key set")
            return
        if not self.session_key:
            print("No session key")
            return
        if len(args) < 1:
            print("Usage: setconfig PARAM=VALUE...")
            return
        for p in args:
            if "=" not in p:
                print("Usage: setconfig PARAM=VALUE...")
                return
        req = bytearray()
        for i in range(len(args)):
            p = args[i]
            req += p.encode('utf-8')
            if i < len(args)-1:
                req += bytearray([0])
        # SECURE_COMMAND.data is 220 bytes for payload + 64-byte signature,
        # leaving at most 156 bytes for UTF-8 config data.
        if len(req) + 64 > 220:
            print("Config too long %u bytes - max is 156" % len(req))
            return
        sig = self.make_signature(self.sequence, mavutil.mavlink.SECURE_COMMAND_SET_REMOTEID_CONFIG, req)
        self.master.mav.secure_command_send(self.target_system, self.target_component,
                                            self.sequence, mavutil.mavlink.SECURE_COMMAND_SET_REMOTEID_CONFIG,
                                            len(req), len(sig), self.pad_data(req+sig))
        print("Sent %u config commands" % len(args))
        self.advance_sequence()
        
    def mavlink_packet(self, m):
        '''handle an incoming mavlink packet'''
        if m.get_type() == "SECURE_COMMAND_REPLY":
            if self.sent_sequence is None or m.sequence != self.sent_sequence:
                print("Invalid reply sequence")
                return
            if m.operation != self.sent_operation:
                print("Invalid reply operation")
                return

            if m.operation == mavutil.mavlink.SECURE_COMMAND_GET_SESSION_KEY:
                if m.result == mavutil.mavlink.MAV_RESULT_ACCEPTED and (m.data_length != 8 or m.data_length > len(m.data)):
                    print("Invalid session key length %u" % m.data_length)
                    return

            if m.operation == mavutil.mavlink.SECURE_COMMAND_GET_PUBLIC_KEYS:
                if m.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    if m.data_length < 1:
                        print("No public keys returned")
                        return
                    if m.data_length > len(m.data) or (m.data_length - 1) % 32 != 0:
                        print("Invalid public keys payload length %u" % m.data_length)
                        return
                    if m.data[0] >= len(self.public_keys):
                        print("Invalid key index %u" % m.data[0])
                        return

            self.sent_sequence = None
            self.sent_operation = None

            if m.operation == mavutil.mavlink.SECURE_COMMAND_GET_SESSION_KEY:
                if m.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    self.session_key = bytearray(m.data[:m.data_length])
                    print("Got session key length=%u" % len(self.session_key))
                else:
                    print("Get session key failed: %u" % m.result)

            if m.operation == mavutil.mavlink.SECURE_COMMAND_GET_PUBLIC_KEYS:
                if m.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    idx = m.data[0]
                    keys = bytearray(m.data[1:m.data_length])
                    numkeys = len(keys) // 32
                    if numkeys == 0:
                        print("No public keys returned")
                        return
                    max_keys = len(self.public_keys) - idx
                    if numkeys > max_keys:
                        print("Truncating %u returned public keys to %u" % (numkeys, max_keys))
                        numkeys = max_keys
                    for i in range(numkeys):
                        key_idx = idx + i
                        self.public_keys[key_idx] = keys[32*i:32*(i+1)]
                        keyfile = "public_key%u.dat" % key_idx
                        with open(keyfile, "w") as f:
                            f.write("PUBLIC_KEYV1:" + base64.b64encode(self.public_keys[key_idx]).decode('utf-8') + "\n")
                        print("Wrote %s" % keyfile)
                    print("Got public keys %u to %u" % (idx, numkeys+idx-1))
                else:
                    print("Get public keys failed: %u" % m.result)

            if m.operation == mavutil.mavlink.SECURE_COMMAND_SET_PUBLIC_KEYS:
                if m.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    print("Set public keys OK")
                else:
                    print("Set public keys failed: %u" % m.result)

            if m.operation == mavutil.mavlink.SECURE_COMMAND_REMOVE_PUBLIC_KEYS:
                if m.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    print("Remove public keys OK")
                else:
                    print("Remove public keys failed: %u" % m.result)

            if m.operation == mavutil.mavlink.SECURE_COMMAND_SET_REMOTEID_CONFIG:
                if m.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    print("Set config OK")
                else:
                    print("Set config failed: %u" % m.result)
                    
def init(mpstate):
    '''initialise module'''
    return SecureCommandModule(mpstate)
