#!/usr/bin/env python3
'''
command long

AP_FLAKE8_CLEAN
'''

import math
import random
import time

from pymavlink import mavutil

from MAVProxy.modules.lib import mp_module


class CmdlongModule(mp_module.MPModule):
    def __init__(self, mpstate):
        super().__init__(mpstate, "cmdlong", public=True)
        self.add_command('setspeed', self.cmd_do_change_speed, "do_change_speed")
        self.add_command('setyaw', self.cmd_condition_yaw, "condition_yaw")
        self.add_command('takeoff', self.cmd_takeoff, "takeoff")
        self.add_command('velocity', self.cmd_velocity, "velocity")
        self.add_command('position', self.cmd_position, "position")
        self.add_command('attitude', self.cmd_attitude, "attitude")
        self.add_command('cammsg', self.cmd_cammsg, "cammsg")
        self.add_command('cammsg_old', self.cmd_cammsg_old, "cammsg_old")
        self.add_command('camctrlmsg', self.cmd_camctrlmsg, "camctrlmsg")
        self.add_command('posvel', self.cmd_posvel, "posvel")
        self.add_command('parachute', self.cmd_parachute, "parachute",
                         ['<enable|disable|release>'])
        self.add_command('long', self.cmd_long, "execute mavlink long command",
                         self.cmd_long_commands())
        self.add_command('command_int', self.cmd_command_int, "execute mavlink command_int",
                         self.cmd_long_commands())
        self.add_command('engine', self.cmd_engine, "engine")
        self.add_command('pause', self.cmd_pause, "pause AUTO/GUIDED modes")
        self.add_command('resume', self.cmd_resume, "resume AUTO/GUIDED modes")

        self.last_command_retry_time = 0
        # start from a random id so that ids sent before a restart are
        # unlikely to be re-used while the vehicle may remember them
        self.command_opaque_id_seq = random.randint(1, 0xFFFFFFFF)
        self.command_queue = {}  # PendingCommand by command_opaque_id
        # a command is only retried if its target system has sent a
        # COMMAND_ACK with a non-zero command_opaque_id, i.e. it
        # supports the field and may recognise a retry as a repeat
        # rather than running it again:
        self.command_retry_permitted_sysids = set()

    def cmd_long_commands(self):
        atts = dir(mavutil.mavlink)
        atts = filter(lambda x : x.lower().startswith("mav_cmd"), atts)
        ret = []
        for att in atts:
            ret.append(att)
            ret.append(str(att[8:]))
        return ret

    def cmd_takeoff(self, args):
        '''take off ALTITUDE_IN_METERS'''
        if len(args) != 1:
            print("Usage: takeoff ALTITUDE_IN_METERS")
            return

        try:
            altitude = float(args[0])
        except ValueError:
            print("Error: Invalid altitude value")
            print("Usage: takeoff ALTITUDE_IN_METERS")
            return

        # Warn if disarmed
        if not self.master.motors_armed():
            print("Warning: Vehicle is DISARMED - use 'arm throttle' first")

        print("Taking off to %s meters" % altitude)
        self.master.mav.command_long_send(
            self.settings.target_system,  # target_system
            self.settings.target_component,  # target_component
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,  # command
            0,  # confirmation
            0,  # param1
            0,  # param2
            0,  # param3
            0,  # param4
            0,  # param5
            0,  # param6
            altitude)  # param7

    def cmd_parachute(self, args):
        '''parachute control'''
        usage = "Usage: parachute <enable|disable|release>"
        if len(args) != 1:
            print(usage)
            return

        cmds = {
            'enable'  : mavutil.mavlink.PARACHUTE_ENABLE,
            'disable' : mavutil.mavlink.PARACHUTE_DISABLE,
            'release' : mavutil.mavlink.PARACHUTE_RELEASE
        }
        if not args[0] in cmds:
            print(usage)
            return
        cmd = cmds[args[0]]
        self.master.mav.command_long_send(
            self.settings.target_system,  # target_system
            self.settings.target_component, # target_component
            mavutil.mavlink.MAV_CMD_DO_PARACHUTE,
            0,
            cmd,
            0, 0, 0, 0, 0, 0)

    def cmd_camctrlmsg(self, args):
        '''camctrlmsg'''

        print("Sent DIGICAM_CONFIGURE CMD_LONG")
        self.master.mav.command_long_send(
            self.settings.target_system,  # target_system
            self.settings.target_component, # target_component
            mavutil.mavlink.MAV_CMD_DO_DIGICAM_CONFIGURE, # command
            0, # confirmation
            10, # param1
            20, # param2
            30, # param3
            40, # param4
            50, # param5
            60, # param6
            70) # param7

    def cmd_cammsg(self, args):
        '''cammsg'''

        params = [0, 0, 0, 0, 1, 0, 0]

        # fill in any args passed by user
        for i in range(min(len(args), len(params))):
            params[i] = float(args[i])

        print("Sent DIGICAM_CONTROL CMD_LONG")
        self.master.mav.command_long_send(
            self.settings.target_system,  # target_system
            self.settings.target_component, # target_component
            mavutil.mavlink.MAV_CMD_DO_DIGICAM_CONTROL, # command
            0, # confirmation
            params[0], # param1
            params[1], # param2
            params[2], # param3
            params[3], # param4
            params[4], # param5
            params[5], # param6
            params[6]) # param7

    def cmd_engine(self, args):
        '''engine control'''
        if len(args) < 1:
            print("usage: engine <1|0>")
            return
        params = [0, 0, 0, 0, 0, 0, 0]

        if args[0] == 'start':
            args[0] = '1'
        if args[0] == 'stop':
            args[0] = '0'

        # fill in any args passed by user
        for i in range(min(len(args), len(params))):
            params[i] = float(args[i])

        self.master.mav.command_long_send(
            self.settings.target_system,  # target_system
            self.settings.target_component, # target_component
            mavutil.mavlink.MAV_CMD_DO_ENGINE_CONTROL, # command
            0, # confirmation
            params[0], # param1
            params[1], # param2
            params[2], # param3
            params[3], # param4
            params[4], # param5
            params[5], # param6
            params[6]) # param7

    def cmd_cammsg_old(self, args):
        '''cammsg_old'''

        print("Sent old DIGICAM_CONTROL")
        self.master.mav.digicam_control_send(
            self.settings.target_system,  # target_system
            self.settings.target_component, # target_component
            0, 0, 0, 0, 1, 0, 0, 0)

    def cmd_do_change_speed(self, args):
        '''speed value'''
        if (len(args) != 1):
            print("Usage: setspeed SPEED_VALUE")
            return

        if (len(args) == 1):
            speed = float(args[0])
            print("SPEED %s" % (str(speed)))
            self.master.mav.command_long_send(
                self.settings.target_system,  # target_system
                self.settings.target_component, # target_component
                mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, # command
                0, # confirmation
                0, # param1
                speed, # param2 (Speed value)
                0, # param3
                0, # param4
                0, # param5
                0, # param6
                0) # param7

    def cmd_condition_yaw(self, args):
        '''yaw angle angular_speed angle_mode'''
        if (len(args) != 3):
            print("Usage: yaw ANGLE ANGULAR_SPEED MODE:[0 absolute / 1 relative]")
            return

        if (len(args) == 3):
            angle = float(args[0])
            angular_speed = float(args[1])
            angle_mode = float(args[2])
            print("ANGLE %s" % (str(angle)))
            self.master.mav.command_long_send(
                self.settings.target_system,  # target_system
                self.settings.target_component, # target_component
                mavutil.mavlink.MAV_CMD_CONDITION_YAW, # command
                0, # confirmation
                angle, # param1 (angle value)
                angular_speed, # param2 (angular speed value)
                0, # param3
                angle_mode, # param4 (mode: 0->absolute / 1->relative)
                0, # param5
                0, # param6
                0) # param7

    def cmd_velocity(self, args):
        '''velocity x-ms y-ms z-ms'''
        if (len(args) != 3):
            print("Usage: velocity x y z (m/s)")
            return

        if (len(args) == 3):
            x_mps = float(args[0])
            y_mps = float(args[1])
            z_mps = float(args[2])
            print("x:%f, y:%f, z:%f" % (x_mps, y_mps, z_mps))
            self.master.mav.set_position_target_local_ned_send(
                0,  # system time in milliseconds
                self.settings.target_system,  # target system
                self.settings.target_component,  # target component
                8,  # coordinate frame MAV_FRAME_BODY_NED
                4039,     # type mask (vel only)
                0, 0, 0,  # position x,y,z
                x_mps, y_mps, z_mps,  # velocity x,y,z
                0, 0, 0,  # accel x,y,z
                0, 0)     # yaw, yaw rate

    def cmd_position(self, args):
        '''position x-m y-m z-m'''
        if (len(args) != 3):
            print("Usage: position x y z (meters)")
            return

        if (len(args) == 3):
            x_m = float(args[0])
            y_m = float(args[1])
            z_m = float(args[2])
            print("x:%f, y:%f, z:%f" % (x_m, y_m, z_m))
            self.master.mav.set_position_target_local_ned_send(
                0,  # system time in milliseconds
                self.settings.target_system,  # target system
                self.settings.target_component,  # target component
                8,  # coordinate frame MAV_FRAME_BODY_NED
                3576,     # type mask (pos only)
                x_m, y_m, z_m,  # position x,y,z
                0, 0, 0,  # velocity x,y,z
                0, 0, 0,  # accel x,y,z
                0, 0)     # yaw, yaw rate

    def cmd_attitude(self, args):
        '''attitude mask q0 q1 q2 q3 roll_rate pitch_rate yaw_rate thrust'''
        if len(args) < 5:
            print("Usage: attitude q0 q1 q2 q3 thrust")
            print("q0 q1 q2 q3: [w, x, y, z] order, zero-rotation is [1, 0, 0, 0], unit-length")
            print("thrust: (0~1)")
            return
        elif len(args) not in [5, 9]:
            print("Usage: attitude mask q0 q1 q2 q3 roll_rate pitch_rate yaw_rate thrust")
            print("mask : Example 7 (0b00000111): Ignore roll rate, pitch rate, yaw rate")
            print("mask : Example 128 (0b10000000): Ignore attitude")
            print("mask : Example 132 (0b10000100): Ignore yaw rate, Ignore attitude")
            print("     : See https://mavlink.io/en/messages/common.html#ATTITUDE_TARGET_TYPEMASK")
            print("q0 q1 q2 q3: [w, x, y, z] order, zero-rotation is [1, 0, 0, 0], unit-length")
            print("roll_rate pitch_rate yaw_rate: in degrees per second")
            print("thrust: (0~1)")
            return

        if len(args) == 5:
            mask = 7                    # ignore angular rates
            q0 = float(args[0])
            q1 = float(args[1])
            q2 = float(args[2])
            q3 = float(args[3])
            thrust = float(args[4])
            roll_rate = 0.0
            pitch_rate = 0.0
            yaw_rate = 0.0
            print("q0:%.3f, q1:%.3f, q2:%.3f q3:%.3f, thrust:%.3f" % (q0, q1, q2, q3, thrust))

        elif len(args) == 9:
            mask = int(args[0])
            q0 = float(args[1])
            q1 = float(args[2])
            q2 = float(args[3])
            q3 = float(args[4])
            roll_rate = float(args[5])
            pitch_rate = float(args[6])
            yaw_rate = float(args[7])
            thrust = float(args[8])
            print("mask:%i, q0:%.3f, q1:%.3f, q2:%.3f q3:%.3f, roll_rate:%.3f, pitch_rate:%.3f, yaw_rate:%.3f, thrust:%.3f" %
                  (mask, q0, q1, q2, q3, roll_rate, pitch_rate, yaw_rate, thrust))

        att_target = [q0, q1, q2, q3]
        self.master.mav.set_attitude_target_send(
            0,  # system time in milliseconds
            self.settings.target_system,  # target system
            self.settings.target_component,  # target component
            mask,         # type mask
            att_target,   # quaternion attitude
            math.radians(roll_rate),    # body roll rate
            math.radians(pitch_rate),   # body pitch rate
            math.radians(yaw_rate),     # body yaw rate
            thrust)       # thrust

    def cmd_posvel(self, args):
        '''posvel mapclick vN vE vD'''
        ignoremask = 511
        latlon = None
        latlon = self.mpstate.click_location
        if latlon is None:
            print("set latlon to zeros")
            latlon = [0, 0]
        else:
            ignoremask = ignoremask & 504
            print("found latlon", ignoremask)
        vN = 0
        vE = 0
        vD = 0
        if (len(args) == 3):
            vN = float(args[0])
            vE = float(args[1])
            vD = float(args[2])
            ignoremask = ignoremask & 455

        print("ignoremask", ignoremask)
        print(latlon)
        self.master.mav.set_position_target_global_int_send(
            0,  # system time in ms
            self.settings.target_system,  # target system
            self.settings.target_component,  # target component
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            ignoremask, # ignore
            int(latlon[0] * 1e7),
            int(latlon[1] * 1e7),
            10,
            vN, vE, vD, # velocity
            0, 0, 0, # accel x,y,z
            0, 0) # yaw, yaw rate

    def cmd_pause(self, args):
        '''pause AUTO/GUIDED modes'''
        c = self.master.mav.command_long_encode(
            self.settings.target_system,  # target_system
            self.settings.target_component,  # target_component
            mavutil.mavlink.MAV_CMD_DO_PAUSE_CONTINUE,  # command
            0,  # confirmation
            0,  # 0: pause, 1: continue
            0,  # param2
            0,  # param3
            0,  # param4
            0,  # param5
            0,  # param6
            0)  # param7
        self.run_COMMAND_INT_OR_LONG(c, retries=2)

    def cmd_resume(self, args):
        '''resume AUTO/GUIDED modes'''
        c = self.master.mav.command_long_encode(
            self.settings.target_system,  # target_system
            self.settings.target_component,  # target_component
            mavutil.mavlink.MAV_CMD_DO_PAUSE_CONTINUE,  # command
            0,  # confirmation
            1,  # 0: pause, 1: continue
            0,  # param2
            0,  # param3
            0,  # param4
            0,  # param5
            0,  # param6
            0)  # param7
        self.run_COMMAND_INT_OR_LONG(c, retries=2)

    def cmd_long(self, args):
        '''execute supplied command long'''
        if len(args) < 1:
            print("Usage: long <command> [arg1] [arg2]...")
            return
        command = None
        if args[0].isdigit():
            command = int(args[0])
        else:
            try:
                command = getattr(mavutil.mavlink, args[0])
            except AttributeError:
                try:
                    command = getattr(mavutil.mavlink, "MAV_CMD_" + args[0])
                except AttributeError:
                    pass

        if command is None:
            print("Unknown command long ({0})".format(args[0]))
            return

        if command == mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE:
            if not args[1].isdigit():
                try:
                    args[1] = getattr(mavutil.mavlink, "MAVLINK_MSG_ID_" + args[1])
                except AttributeError:
                    pass

        floating_args = [float(x) for x in args[1:]]
        while len(floating_args) < 7:
            floating_args.append(float(0))
        self.cancel_pending_commands(command)
        self.master.mav.command_long_send(self.settings.target_system,
                                          self.settings.target_component,
                                          command,
                                          0,
                                          *floating_args)

    def cmd_command_int(self, args):
        '''execute supplied command_int'''
        want_args = 11
        if len(args) != want_args:
            print("Argument count issue: want={0} got={1}".format(want_args, len(args)))
            print("Usage: command_int frame command current autocontinue param1 param2 param3 param4 x y z")
            print("e.g. command_int GLOBAL_RELATIVE_ALT DO_SET_HOME 0 0 0 0 0 0 -353632120 1491659330 0")
            print("e.g. command_int GLOBAL MAV_CMD_DO_SET_ROI 0 0 0 0 0 0 5000000 5000000 500")
            return

        frame = None
        if args[0].isdigit():
            frame = int(args[0])
        else:
            try:
                # attempt to allow MAV_FRAME_GLOBAL for frame
                frame = getattr(mavutil.mavlink, args[0])
            except AttributeError:
                try:
                    # attempt to allow GLOBAL for frame
                    frame = getattr(mavutil.mavlink, "MAV_FRAME_" + args[0])
                except AttributeError:
                    pass

        if frame is None:
            print("Unknown frame ({0})".format(args[0]))
            return

        command = None
        if args[1].isdigit():
            command = int(args[1])
        else:
            # let "command_int ... MAV_CMD_DO_SET_HOME ..." work
            try:
                command = getattr(mavutil.mavlink, args[1])
            except AttributeError:
                try:
                    # let "command_int ... DO_SET_HOME" work
                    command = getattr(mavutil.mavlink, "MAV_CMD_" + args[1])
                except AttributeError:
                    pass

        # current = int(args[2])
        # autocontinue = int(args[3])
        param1 = float(args[4])
        param2 = float(args[5])
        param3 = float(args[6])
        param4 = float(args[7])
        x = int(args[8])
        y = int(args[9])
        z = float(args[10])
        self.cancel_pending_commands(command)
        self.master.mav.command_int_send(self.settings.target_system,
                                         self.settings.target_component,
                                         frame,
                                         command,
                                         0,
                                         0,
                                         param1,
                                         param2,
                                         param3,
                                         param4,
                                         x,
                                         y,
                                         z)

    class PendingCommand():
        # a vehicle may forget an id 60 seconds after its final
        # result; stop retrying well before then
        max_age = 30

        def __init__(self, command, mav, retries=None, retry_interval=5):
            self.command = command
            self.mav = mav  # retries go to the link the command was sent on
            self.retries = retries
            self.send_count = 0
            self.first_send_time = None
            self.last_send_time = 0
            self.retry_interval = retry_interval

        def timeout_expired(self):
            now = time.time()
            return now - self.last_send_time > self.retry_interval

        def send(self):
            now = time.time()
            if self.first_send_time is None:
                self.first_send_time = now
            # count the attempt before sending so that a send which
            # raises is not attempted again on every idle pass
            self.send_count += 1
            self.last_send_time = now
            self.mav.send(self.command)

        def retries_exhausted(self):
            if self.retries is None:
                return True
            if time.time() - self.first_send_time > self.max_age:
                return True
            return self.send_count > self.retries

    def cancel_pending_commands(self, command):
        '''stop retrying earlier instances of command (e.g. a resume
        when the operator now pauses), whatever their target'''
        for opaque_id, pending_command in list(self.command_queue.items()):
            if pending_command.command.command == command:
                del self.command_queue[opaque_id]

    def run_COMMAND_INT_OR_LONG(self, command, retries=None):
        '''fills command.command_opaque_id in, sends it to
        self.master.mav, adds it to the pending command list'''
        self.cancel_pending_commands(command.command)
        if 'command_opaque_id' not in command.fieldnames:
            # this pymavlink cannot send the field, so the command can
            # be neither matched to its ACK nor safely retried
            self.master.mav.send(command)
            return
        command.command_opaque_id = self.command_opaque_id_seq
        self.command_opaque_id_seq = (self.command_opaque_id_seq + 1) & 0xFFFFFFFF
        if self.command_opaque_id_seq == 0:
            self.command_opaque_id_seq = 1
        p = CmdlongModule.PendingCommand(command, self.master.mav, retries)
        p.send()
        self.command_queue[command.command_opaque_id] = p

    def handle_COMMAND_ACK(self, m):
        '''remove an acked command from the pending list'''
        command_opaque_id = getattr(m, 'command_opaque_id', 0)
        if command_opaque_id == 0:
            # not supplied
            return
        # an ACK addressed to another GCS:
        if m.target_system not in (0, self.settings.source_system):
            return
        if m.target_component not in (0, self.settings.source_component):
            return
        self.command_retry_permitted_sysids.add(m.get_srcSystem())

        pending_command = self.command_queue.get(command_opaque_id)
        if pending_command is None:
            return
        if pending_command.command.command != m.command:
            return
        if pending_command.command.target_system not in (0, m.get_srcSystem()):
            return
        if pending_command.command.target_component not in (0, m.get_srcComponent()):
            return

        # any ACK, including MAV_RESULT_IN_PROGRESS, shows the vehicle
        # has the command; a retry would only be answered from its cache
        del self.command_queue[command_opaque_id]

    def retry_commands(self):
        for opaque_id, pending_command in list(self.command_queue.items()):
            if not pending_command.timeout_expired():
                continue
            target_system = pending_command.command.target_system
            if (pending_command.retries_exhausted() or
                    target_system not in self.command_retry_permitted_sysids):
                del self.command_queue[opaque_id]
                continue
            pending_command.send()

    def idle_task(self):
        if self.master is None:
            return
        now = time.time()
        if now - self.last_command_retry_time > 1:
            self.retry_commands()
            self.last_command_retry_time = now

    def mavlink_packet(self, m):
        '''handle an incoming mavlink packet'''
        mtype = m.get_type()

        if mtype in ["COMMAND_ACK"]:
            return self.handle_COMMAND_ACK(m)


def init(mpstate):
    '''initialise module'''
    return CmdlongModule(mpstate)
