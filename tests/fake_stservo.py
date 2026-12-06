"""Stand-in for Feetech's scservo_sdk (FTServo_Python) with the same call shapes, for tests.

Mirrors the subset STS3215Bus uses: PortHandler, sms_sts (with groupSyncWrite),
ping, ReadPos, SyncWritePosEx, WheelMode, WriteSpec, read/write1ByteTxRx,
read2ByteTxRx, getTxRxResult, getRxPacketError, COMM_SUCCESS.
Return tuples match the real SDK: (comm, err) for writes, (value, comm, err) for reads.
"""

COMM_SUCCESS = 0
COMM_RX_TIMEOUT = -6


class PortHandler:
    def __init__(self, port_name):
        self.port_name = port_name
        self.is_open = False
        self.baudrate = None

    def openPort(self):
        self.is_open = True
        return True

    def closePort(self):
        self.is_open = False

    def setBaudRate(self, baudrate):
        self.baudrate = baudrate
        return True

    def getPortName(self):
        return self.port_name


class Servo:
    def __init__(self, pos=2048):
        self.mem = {33: 0, 40: 0, 55: 1, 56: pos, 60: 0, 62: 81, 63: 31, 69: 0}
        self.speed = 0      # wheel-mode speed, steps/s (signed)


BUS: dict[int, Servo] = {}          # tests fill this with the servos "on the wire"
PORT_BUSES: dict[str, dict[int, Servo]] = {}   # optional: a separate bus per port name


def bus_for(port_handler) -> dict[int, Servo]:
    return PORT_BUSES.get(port_handler.port_name, BUS)


class _GroupSyncWrite:
    def __init__(self, ph):
        self.ph, self.data = ph, {}
        self.packets = []

    def addParam(self, sid, data):
        if sid in self.data:
            return False
        self.data[sid] = data
        return True

    def txPacket(self):
        self.packets.append(dict(self.data))
        bus = bus_for(self.ph.portHandler)
        for sid, (acc, lo, hi, _, _, slo, shi) in self.data.items():
            if sid not in bus:
                continue
            if bus[sid].mem[33] == 1:                # wheel mode: the speed field sets rotation
                word = slo | (shi << 8)
                bus[sid].speed = -(word & 0x7FFF) if word & 0x8000 else word
            else:
                bus[sid].mem[56] = lo | (hi << 8)    # servo "arrives" instantly
        return COMM_SUCCESS

    def clearParam(self):
        self.data = {}


class sms_sts:
    def __init__(self, port_handler):
        self.portHandler = port_handler
        self.groupSyncWrite = _GroupSyncWrite(self)
        self.calls = []

    def _servo(self, sid):
        return bus_for(self.portHandler).get(sid)

    def ping(self, sid):
        return (777, COMM_SUCCESS, 0) if self._servo(sid) else (0, COMM_RX_TIMEOUT, 0)

    def ReadPos(self, sid):
        s = self._servo(sid)
        return (s.mem[56], COMM_SUCCESS, 0) if s else (0, COMM_RX_TIMEOUT, 0)

    def SyncWritePosEx(self, sid, position, speed, acc):
        return self.groupSyncWrite.addParam(sid, [acc, position & 0xFF, position >> 8, 0, 0, speed & 0xFF, speed >> 8])

    def WritePosEx(self, sid, position, speed, acc):
        self.calls.append(("WritePosEx", sid, position, speed, acc))
        s = self._servo(sid)
        if not s:
            return COMM_RX_TIMEOUT, 0
        if s.mem[33] == 0 and s.mem[40] == 1:     # position mode with torque: arrives instantly
            s.mem[56] = position
        s.mem[42] = position
        return COMM_SUCCESS, 0

    def WheelMode(self, sid):
        return self.write1ByteTxRx(sid, 33, 1)

    def WriteSpec(self, sid, speed, acc):
        self.calls.append(("WriteSpec", sid, speed, acc))
        s = self._servo(sid)
        if s and s.mem[33] == 1:
            s.speed = speed
        return (COMM_SUCCESS, 0) if s else (COMM_RX_TIMEOUT, 0)

    def write1ByteTxRx(self, sid, addr, value):
        s = self._servo(sid)
        if not s:
            return COMM_RX_TIMEOUT, 0
        if addr == 5:                     # ID register: the servo answers at its new ID from now on
            if s.mem.get(55, 1) != 0:
                return COMM_SUCCESS, 1        # EEPROM locked: real servos reject the write
            bus = bus_for(self.portHandler)
            bus[value] = bus.pop(sid)
            return COMM_SUCCESS, 0
        s.mem[addr] = value
        return COMM_SUCCESS, 0

    def read1ByteTxRx(self, sid, addr):
        s = self._servo(sid)
        return (s.mem.get(addr, 0), COMM_SUCCESS, 0) if s else (0, COMM_RX_TIMEOUT, 0)

    def read2ByteTxRx(self, sid, addr):
        return self.read1ByteTxRx(sid, addr)

    def getTxRxResult(self, comm):
        return {COMM_RX_TIMEOUT: "[TxRxResult] There is no status packet!"}.get(comm, "ok")

    def getRxPacketError(self, err):
        return f"error {err}"


packet = sms_sts   # what load_sdk() adds to the real module
