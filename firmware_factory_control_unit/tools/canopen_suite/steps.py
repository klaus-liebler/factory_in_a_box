"""Steps the test areas share: NMT, PDO configuration, SYNC, EMCY, a node to monitor."""
from __future__ import annotations

import contextlib
import struct
import threading
import time

from canopen import objectdictionary as odm
from canopen.objectdictionary import datatypes as dt

from fcu_can import NMT_START, STATE_OPERATIONAL

CYCLE = 0x1006            # communication cycle period: stored only, the target of the download tests
INVALID = 0x8000_0000     # COB-ID bit 31
FREE_TPDO = 4             # TPDO 5 (1804h/1A04h): not valid after power-on, free for the tests
CAN_TX_COUNT = 0x6032_0120
ERROR_REGISTER = 0x1001_0008
MONITORED = 0x05          # a node the tests play for the heartbeat consumer
HB_MS = 100

FIXED = {dt.BOOLEAN: 1, dt.INTEGER8: 1, dt.INTEGER16: 2, dt.INTEGER32: 4, dt.UNSIGNED8: 1, dt.UNSIGNED16: 2,
         dt.UNSIGNED32: 4, dt.REAL32: 4, dt.INTEGER64: 8, dt.UNSIGNED64: 8, dt.REAL64: 8}


def u32(b: bytes) -> int:
    return struct.unpack("<I", b)[0]


def entries(od):
    """Every variable of a dictionary, sub-indexes included."""
    for obj in od.values():
        if isinstance(obj, odm.ODVariable):
            yield obj
        else:
            yield from obj.values()


def is_mapping(index: int) -> bool:
    return 0x1600 <= index < 0x1800 or 0x1A00 <= index < 0x1C00


def still_serves(node) -> None:
    assert u32(node.node.sdo.upload(0x1018, 2)) == node.od.device_information.product_number


# ---- NMT and heartbeat --------------------------------------------------------------------------------
def set_heartbeat(node, ms: int) -> None:
    node.node.sdo[0x1017].raw = ms


def state_after(node, command: int, target: int | None = None, timeout: float = 0.3) -> int | None:
    """The NMT command; the state of the first heartbeat after it (the slave sends one at once)."""
    mark = node.rec.mark()
    node.nmt(command, target)
    m = node.rec.wait(node.heartbeat_id, timeout, mark)
    return None if m is None else m.data[0]


def state_now(node) -> int:
    m = node.rec.wait(node.heartbeat_id, 0.3)
    assert m is not None
    return m.data[0]


def operational(node) -> int:
    mark = node.rec.mark()
    node.nmt(NMT_START)
    assert node.rec.wait(node.heartbeat_id, 0.3, mark) is not None
    return mark


def watch(node, ms: int = 100, behaviour: int = 0) -> None:
    """Monitor node 5 (1016h:01), error behaviour 1029h:01, own heartbeat every 50 ms."""
    node.node.sdo[0x1016][1].raw = MONITORED << 16 | ms
    node.node.sdo[0x1029][1].raw = behaviour
    node.node.sdo[0x1017].raw = 50


@contextlib.contextmanager
def alive(node, period: float = 0.03):
    """Node 5's heartbeat, every `period` seconds while the block runs."""
    stop = threading.Event()

    def beat():
        while not stop.is_set():
            node.network.send_message(0x700 + MONITORED, bytes([STATE_OPERATIONAL]))
            stop.wait(period)

    t = threading.Thread(target=beat, daemon=True)
    t.start()
    try:
        yield
    finally:
        stop.set()
        t.join()


# ---- PDO, SYNC, EMCY ----------------------------------------------------------------------------------
def tpdo_ids(node) -> dict[int, int]:
    """The valid TPDOs: COB-ID -> length in bytes (read over SDO)."""
    out = {}
    for n in range(0x200):
        if 0x1800 + n not in node.od:
            break
        cob = node.node.sdo[0x1800 + n][1].raw
        if cob & INVALID:
            continue
        count = node.node.sdo[0x1A00 + n][0].raw
        bits = sum(node.node.sdo[0x1A00 + n][i].raw & 0xFF for i in range(1, count + 1))
        out[cob & 0x7FF] = bits // 8
    return out


def pdo_frames(node, mark: int) -> list:
    return [m for m in node.rec.since(mark) if 0x180 <= m.arbitration_id < 0x580]


def map_tpdo(node, n: int, mapped: list[int], transmission: int = 254, event_ms: int = 0, inhibit: int = 0) -> int:
    """TPDO n+1 over SDO, as a master does it: not valid, mapping, parameters, valid. Its COB-ID."""
    sdo, cob = node.node.sdo, 0x1C0 + n
    sdo[0x1800 + n][1].raw = INVALID | cob
    sdo[0x1A00 + n][0].raw = 0
    for i, e in enumerate(mapped, 1):
        sdo[0x1A00 + n][i].raw = e
    sdo[0x1A00 + n][0].raw = len(mapped)
    sdo[0x1800 + n][2].raw = transmission
    sdo[0x1800 + n][3].raw = inhibit
    sdo[0x1800 + n][5].raw = event_ms
    sdo[0x1800 + n][1].raw = cob
    return cob


def syncs(node, count: int, cob: int = 0x80, gap: float = 0.03) -> int:
    mark = node.rec.mark()
    for _ in range(count):
        node.network.send_message(cob, b"")
        time.sleep(gap)
    time.sleep(0.05)
    return mark


def emcy(node, mark: int, code: int, timeout: float = 0.5):
    return node.rec.wait(node.emcy_id, timeout, mark, lambda m: struct.unpack_from("<H", m.data)[0] == code)


def short_rpdo(node) -> None:
    node.network.send_message(0x200 + node.node_id, b"\x00")
