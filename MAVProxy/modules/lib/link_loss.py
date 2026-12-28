"""Estimate flight controller packet loss on one MAVProxy master."""

from pymavlink import mavutil


class FlightControllerSequence:
    """One autopilot transmit sequence, including ArduPilot mount reports."""

    def __init__(self):
        self.received = 0
        self.lost = 0
        self.restart()

    def restart(self):
        self.last = None
        self.missing = set()
        self.mount = set()

    def update(self, seq, is_mount):
        # MAVLink sequence numbers wrap at 256. Only credit a late packet
        # once, while the hole is still within half a sequence space.
        if seq in self.missing:
            self.missing.remove(seq)
            self.lost -= 1
            self.received += 1
            return

        if is_mount:
            # A standalone gimbal can also broadcast status. Only count a
            # report if its sequence fills a hole between two FC packets.
            self.mount.add(seq)
            return

        if self.last is not None:
            step = (seq - self.last) % 256
            # A duplicate or older packet outside an open hole must
            # not move the sequence forward or manufacture a 255 loss.
            if step == 0 or step >= 128:
                return
            if step > 1:
                holes = {(self.last + i) % 256 for i in range(1, step)}
                holes.difference_update(self.mount)
                self.received += step - 1 - len(holes)
                self.lost += len(holes)
                self.missing.update(holes)
            if self.missing:
                self.missing = {n for n in self.missing if (seq - n) % 256 < 128}

        self.received += 1
        self.last = seq
        self.mount.clear()


class LinkLoss:
    """Count each vehicle separately. Forwarded peripherals and GCS traffic
    may come from multiple routes with unrelated or filtered sequences.
    """

    def __init__(self):
        self.vehicles = {}

    def restart(self):
        """Reacquire sequence numbers after a link outage. Keep totals."""
        for vehicle in self.vehicles.values():
            vehicle.restart()

    def update(self, msg):
        if msg.get_msgId() < 0:
            return
        is_mount = msg.get_srcComponent() != mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
        if is_mount:
            # AP_Mount_MAVLink re-encodes broadcast status with the gimbal's
            # component ID but consumes the FC channel's next sequence number.
            if (msg.get_type() != 'GIMBAL_DEVICE_ATTITUDE_STATUS' or
                    msg.target_system != 0 or msg.target_component != 0):
                return
        sysid = msg.get_srcSystem()
        if sysid not in self.vehicles:
            if is_mount:
                return
            self.vehicles[sysid] = FlightControllerSequence()
        self.vehicles[sysid].update(msg.get_seq(), is_mount)

    @property
    def received(self):
        return sum(v.received for v in self.vehicles.values())

    @property
    def lost(self):
        return sum(v.lost for v in self.vehicles.values())

    def percent(self):
        lost = self.lost
        total = self.received + lost
        return 100.0 * lost / total if total else float('nan')
