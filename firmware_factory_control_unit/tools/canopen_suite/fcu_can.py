"""Bus access for the FCU's CANopen test suite: the bus (slcan adapter or the FCU's slave on the PC),
a frame recorder, raw SDO requests and the constants of CiA 301 the tests use."""
from __future__ import annotations

import collections
import os
import pathlib
import struct
import subprocess
import threading
import time
from typing import Callable, Optional

import can

# ---- CiA 301 ------------------------------------------------------------------------------------------
NMT_START, NMT_STOP, NMT_PRE_OP, NMT_RESET_NODE, NMT_RESET_COMM = 0x01, 0x02, 0x80, 0x81, 0x82
STATE_BOOTUP, STATE_STOPPED, STATE_OPERATIONAL, STATE_PRE_OP = 0x00, 0x04, 0x05, 0x7F


class Abort:
    """SDO abort codes (CiA 301 7.2.4.3.17)."""
    TOGGLE = 0x05030000
    TIMEOUT = 0x05040000
    COMMAND = 0x05040001
    BLOCK_SIZE = 0x05040002
    SEQUENCE = 0x05040003
    CRC = 0x05040004
    UNSUPPORTED_ACCESS = 0x06010000
    WRITE_ONLY = 0x06010001
    READ_ONLY = 0x06010002
    NO_OBJECT = 0x06020000
    NOT_MAPPABLE = 0x06040041
    PDO_TOO_LONG = 0x06040042
    INCOMPATIBLE = 0x06040043
    TOO_LONG = 0x06070012
    TOO_SHORT = 0x06070013
    NO_SUBINDEX = 0x06090011
    VALUE_RANGE = 0x06090030
    NOT_STORED = 0x08000020
    DEVICE_STATE = 0x08000022


SAVE = struct.unpack("<I", b"save")[0]
LOAD = struct.unpack("<I", b"load")[0]


def crc16(data: bytes) -> int:
    """CRC of the SDO block transfer: polynomial 1021h, initial value 0."""
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else crc << 1
            crc &= 0xFFFF
    return crc


# ---- the FCU's slave on the PC as a python-can bus ---------------------------------------------------
class IutBus(can.BusABC):
    """tests/host/canopen_fcu_iut.cpp as a CAN bus. Frames sent go to the slave at once; the slave's
    virtual time follows the real time (a millisecond per millisecond) while anyone waits for frames."""

    def __init__(self, exe: str, **kwargs):
        exe_path = pathlib.Path(exe).resolve()
        env = dict(os.environ)
        dll_dir = os.environ.get("FCU_IUT_DLL_DIR", "C:/opt/msys64/ucrt64/bin")  # GCC's runtime DLLs
        env["PATH"] = os.pathsep.join([str(exe_path.parent), dll_dir, env.get("PATH", "")])
        self.proc = subprocess.Popen([str(exe_path)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     text=True, bufsize=1, env=env)
        self.lock = threading.Lock()
        self.queue: collections.deque[can.Message] = collections.deque()
        self.channel_info = "FCU CANopen slave on the PC"
        self.virtual_ms = 0
        self.command("run 0")  # the boot-up message; learn the slave's time
        self.start_virtual, self.start_real = self.virtual_ms, time.monotonic()
        super().__init__(channel="iut", **kwargs)

    def command(self, line: str) -> list[str]:
        with self.lock:
            self.proc.stdin.write(line + "\n")
            self.proc.stdin.flush()
            out = []
            while True:
                answer = self.proc.stdout.readline()
                if not answer:
                    raise RuntimeError("the IUT ended")
                answer = answer.strip()
                if answer.startswith("ok"):
                    self.virtual_ms = int(answer.split()[1])
                    return out
                if answer.startswith("tx "):
                    _, cid, data = (answer.split(" ") + [""])[:3]
                    self.queue.append(can.Message(arbitration_id=int(cid, 16), data=bytes.fromhex(data),
                                                  is_extended_id=False, timestamp=time.time()))
                else:
                    out.append(answer)

    def _catch_up(self) -> None:
        target = self.start_virtual + int((time.monotonic() - self.start_real) * 1000)
        if target > self.virtual_ms:
            self.command(f"run {target - self.virtual_ms}")

    def send(self, msg: can.Message, timeout=None) -> None:
        self._catch_up()
        self.command(f"rx {msg.arbitration_id:x} {bytes(msg.data).hex()}")

    def _recv_internal(self, timeout):
        end = time.monotonic() + (timeout if timeout is not None else 3600)
        while True:
            if self.queue:
                return self.queue.popleft(), False
            self._catch_up()
            if self.queue:
                continue
            if time.monotonic() >= end:
                return None, False
            time.sleep(0.0005)

    def register(self, table: str, address: int) -> int:
        return int(self.command(f"get {table} {address}")[0].split()[1])

    def set_register(self, table: str, address: int, value: int) -> None:
        self.command(f"set {table} {address} {value}")

    def shutdown(self) -> None:
        super().shutdown()
        try:
            self.proc.stdin.close()
            self.proc.wait(5)
        except (OSError, subprocess.TimeoutExpired):
            self.proc.kill()


# ---- recording frames --------------------------------------------------------------------------------
class Recorder(can.Listener):
    """Every received frame, for the tests to wait for or to count."""

    def __init__(self):
        self.cond = threading.Condition()
        self.frames: list[can.Message] = []

    def on_message_received(self, msg: can.Message) -> None:
        msg.timestamp = time.monotonic()  # one clock for all frames (adapters stamp differently)
        with self.cond:
            self.frames.append(msg)
            self.cond.notify_all()

    def clear(self) -> None:
        with self.cond:
            self.frames.clear()

    def mark(self) -> int:
        with self.cond:
            return len(self.frames)

    def since(self, mark: int, cob_id: Optional[int] = None) -> list[can.Message]:
        with self.cond:
            return [m for m in self.frames[mark:] if cob_id is None or m.arbitration_id == cob_id]

    def wait(self, cob_id: int, timeout: float, mark: Optional[int] = None,
             pred: Callable[[can.Message], bool] = lambda m: True) -> Optional[can.Message]:
        """The first frame with `cob_id` (from `mark` on, default: from now on) that `pred` accepts."""
        end = time.monotonic() + timeout
        with self.cond:
            i = len(self.frames) if mark is None else mark
            while True:
                while i < len(self.frames):
                    m = self.frames[i]
                    i += 1
                    if m.arbitration_id == cob_id and pred(m):
                        return m
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self.cond.wait(left)

    def collect(self, cob_id: int, duration: float) -> list[can.Message]:
        mark = self.mark()
        time.sleep(duration)
        return self.since(mark, cob_id)


# ---- raw SDO ---------------------------------------------------------------------------------------------
class RawSdo:
    """SDO frames by hand, for what a correct client never sends (python-canopen does the good cases)."""

    def __init__(self, network, recorder: Recorder, node_id: int, timeout: float):
        self.network, self.rec, self.node_id, self.timeout = network, recorder, node_id, timeout

    @property
    def rx_id(self) -> int:
        return 0x600 + self.node_id

    @property
    def tx_id(self) -> int:
        return 0x580 + self.node_id

    def send(self, data: bytes) -> None:
        self.network.send_message(self.rx_id, bytes(data))

    def request(self, data: bytes, timeout: Optional[float] = None) -> Optional[bytes]:
        """One request; the answer (8 bytes) or None."""
        mark = self.rec.mark()
        self.send(data)
        m = self.rec.wait(self.tx_id, self.timeout if timeout is None else timeout, mark)
        return None if m is None else bytes(m.data)

    def responses(self, mark: int, count: int, timeout: Optional[float] = None) -> list[bytes]:
        """Up to `count` answers since `mark`."""
        end = time.monotonic() + (self.timeout if timeout is None else timeout)
        while time.monotonic() < end:
            got = self.rec.since(mark, self.tx_id)
            if len(got) >= count:
                return [bytes(m.data) for m in got[:count]]
            time.sleep(0.002)
        return [bytes(m.data) for m in self.rec.since(mark, self.tx_id)]

    @staticmethod
    def frame(cmd: int, index: int = 0, sub: int = 0, data: bytes = b"") -> bytes:
        return bytes([cmd, index & 0xFF, index >> 8, sub]) + data.ljust(4, b"\0")[:4]

    @staticmethod
    def abort_code(answer: Optional[bytes]) -> Optional[int]:
        if answer is None or answer[0] != 0x80:
            return None
        return struct.unpack_from("<I", answer, 4)[0]

    def upload(self, index: int, sub: int) -> bytes | int:
        """Expedited or segmented upload by hand: the value, or the abort code."""
        a = self.request(self.frame(0x40, index, sub))
        assert a is not None, f"no answer to upload {index:04X}h:{sub}"
        if a[0] == 0x80:
            return self.abort_code(a)
        if a[0] & 0x02:  # expedited
            n = 4 - ((a[0] >> 2) & 3) if a[0] & 0x01 else 4
            return a[4:4 + n]
        value, toggle = b"", 0
        while True:
            s = self.request(bytes([0x60 | (toggle << 4)]) + bytes(7))
            assert s is not None, "no upload segment"
            if s[0] == 0x80:
                return self.abort_code(s)
            n = 7 - ((s[0] >> 1) & 7)
            value += s[1:1 + n]
            toggle ^= 1
            if s[0] & 0x01:
                return value

    def download_expedited(self, index: int, sub: int, data: bytes) -> int:
        """0 or the abort code."""
        cmd = 0x23 | ((4 - len(data)) << 2)
        a = self.request(self.frame(cmd, index, sub, data))
        assert a is not None, f"no answer to download {index:04X}h:{sub}"
        return 0 if a[0] == 0x60 else self.abort_code(a)
