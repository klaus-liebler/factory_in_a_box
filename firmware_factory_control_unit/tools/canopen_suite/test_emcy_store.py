"""EMCY (CiA 301 7.2.7), error register and history, the heartbeat consumer with its error behaviour
(1016h, 1029h), and store/restore of the communication parameters (1010h, 1011h)."""
from __future__ import annotations

import contextlib
import struct
import threading
import time

import pytest

from fcu_can import Abort, LOAD, NMT_PRE_OP, NMT_START, SAVE, STATE_OPERATIONAL, STATE_PRE_OP, STATE_STOPPED

MONITORED = 0x05  # a node the test plays


def operational(node) -> None:
    mark = node.rec.mark()
    node.nmt(NMT_START)
    assert node.rec.wait(node.heartbeat_id, 0.3, mark) is not None


def emcy(node, mark: int, code: int, timeout: float = 0.5):
    return node.rec.wait(node.emcy_id, timeout, mark, lambda m: struct.unpack_from("<H", m.data)[0] == code)


def short_rpdo(node) -> None:
    node.network.send_message(0x200 + node.node_id, b"\x00")


def test_short_rpdo_is_emcy_8210(node):
    """An RPDO shorter than its mapping: EMCY 8210h, 1001h bit 0, 1003h, and nothing written."""
    operational(node)
    mark = node.rec.mark()
    short_rpdo(node)
    m = emcy(node, mark, 0x8210)
    assert m is not None and len(m.data) == 8 and m.data[2] & 0x01, m
    assert node.node.sdo[0x1001].raw & 0x01
    assert node.node.sdo[0x1003][0].raw >= 1
    assert node.node.sdo[0x1003][1].raw & 0xFFFF == 0x8210


def test_error_history_newest_first_and_cleared_by_zero(node):
    operational(node)
    node.node.sdo[0x1003][0].raw = 0
    for _ in range(10):
        short_rpdo(node)
        time.sleep(0.02)
    assert node.node.sdo[0x1003][0].raw == 8  # the FCU keeps 8
    node.node.sdo[0x1003][0].raw = 0
    assert node.node.sdo[0x1003][0].raw == 0
    assert node.node.sdo[0x1003][1].raw == 0


def test_emcy_off_with_bit_31(node):
    node.node.sdo[0x1014].raw = 0x8000_0000 | node.emcy_id
    operational(node)
    mark = node.rec.mark()
    short_rpdo(node)
    assert emcy(node, mark, 0x8210, 0.3) is None


def test_no_emcy_in_stopped(node):
    """STOPPED: the RPDO is not even taken, no EMCY."""
    node.nmt(0x02)
    time.sleep(0.05)
    mark = node.rec.mark()
    short_rpdo(node)
    assert emcy(node, mark, 0x8210, 0.3) is None


def test_reset_node_clears_error_register_and_history(node):
    operational(node)
    short_rpdo(node)
    time.sleep(0.05)
    mark = node.rec.mark()
    node.nmt(0x81)
    assert node.rec.wait(node.heartbeat_id, 1.0, mark) is not None
    time.sleep(0.02)
    assert node.node.sdo[0x1001].raw == 0
    assert node.node.sdo[0x1003][0].raw == 0


# ---- heartbeat consumer -------------------------------------------------------------------------------
def watch(node, ms: int = 100, behaviour: int = 0) -> None:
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


def state_now(node) -> int:
    m = node.rec.wait(node.heartbeat_id, 0.3)
    assert m is not None
    return m.data[0]


def test_consumer_waits_for_the_first_heartbeat(node):
    watch(node)
    operational(node)
    mark = node.rec.mark()
    time.sleep(0.4)
    assert emcy(node, mark, 0x8130, 0.01) is None


@pytest.mark.parametrize("behaviour,after", [(0, STATE_PRE_OP), (1, STATE_OPERATIONAL), (2, STATE_STOPPED)],
                         ids=["pre_op", "stay", "stopped"])
def test_consumer_timeout(node, behaviour, after):
    """Node 5 sends one heartbeat and falls silent: EMCY 8130h with its node in byte 3, 1001h bit 4,
    then 1029h:01. Its next heartbeat: EMCY 0000h."""
    watch(node, 100, behaviour)
    operational(node)
    mark = node.rec.mark()
    sent = time.monotonic()
    node.network.send_message(0x700 + MONITORED, bytes([STATE_OPERATIONAL]))
    m = emcy(node, mark, 0x8130, 0.5)
    assert m is not None and m.data[3] == MONITORED and m.data[2] & 0x11 == 0x11, m
    assert 0.09 <= m.timestamp - sent < 0.2, m.timestamp - sent
    assert state_now(node) == after
    mark = node.rec.mark()
    with alive(node):  # node 5 is back, and stays
        reset = emcy(node, mark, 0x0000, 0.3)
        if after == STATE_STOPPED:  # no EMCY and no SDO in STOPPED
            assert reset is None
            node.nmt(NMT_PRE_OP)
            time.sleep(0.05)
        else:
            assert reset is not None
        assert node.node.sdo[0x1001].raw == 0


def test_heartbeats_in_time_keep_it_quiet(node):
    watch(node, 100)
    operational(node)
    mark = node.rec.mark()
    with alive(node, 0.05):
        time.sleep(1.0)
        assert state_now(node) == STATE_OPERATIONAL
    assert emcy(node, mark, 0x8130, 0.01) is None


def test_one_node_twice_is_refused(node):
    node.node.sdo[0x1016][1].raw = MONITORED << 16 | 100
    code = node.raw.download_expedited(0x1016, 2, struct.pack("<I", MONITORED << 16 | 200))
    assert code == Abort.INCOMPATIBLE


@pytest.mark.outputs
def test_consumer_timeout_resets_the_outputs(node):
    watch(node, 100, 1)  # stays OPERATIONAL: the outputs go to 0 anyway
    operational(node)
    node.network.send_message(0x200 + node.node_id, struct.pack("<4H", 1, 0, 0, 0))
    time.sleep(0.05)
    assert node.node.sdo[0x7014][1].raw == 1
    node.network.send_message(0x700 + MONITORED, bytes([STATE_OPERATIONAL]))
    time.sleep(0.3)
    assert node.node.sdo[0x7014][1].raw == 0


# ---- store / restore --------------------------------------------------------------------------------
def test_store_and_restore_communication_parameters(node):
    sdo = node.node.sdo
    default = sdo[0x1017].raw
    try:
        sdo[0x1017].raw = 300
        sdo[0x1010][1].raw = SAVE
        sdo[0x1017].raw = 700
        node.reset_communication()
        assert sdo[0x1017].raw == 300  # the stored value
        node.nmt(0x81)
        time.sleep(0.1)
        assert sdo[0x1017].raw == 300  # reset node too
        sdo[0x1011][1].raw = LOAD
        assert sdo[0x1017].raw == 300  # until the next reset
        node.reset_communication()
        assert sdo[0x1017].raw == default
    finally:
        sdo[0x1011][1].raw = LOAD


def test_store_keeps_a_remapped_pdo(node):
    sdo = node.node.sdo
    try:
        sdo[0x1804][1].raw = 0x8000_01C4
        sdo[0x1A04][0].raw = 0
        sdo[0x1A04][1].raw = 0x1001_0008
        sdo[0x1A04][0].raw = 1
        sdo[0x1804][1].raw = 0x1C4
        sdo[0x1010][1].raw = SAVE
        node.reset_communication()
        assert (sdo[0x1804][1].raw, sdo[0x1A04][0].raw, sdo[0x1A04][1].raw) == (0x1C4, 1, 0x1001_0008)
    finally:
        sdo[0x1011][1].raw = LOAD
        node.reset_communication()
    assert sdo[0x1804][1].raw & 0x8000_0000


def test_store_and_restore_read_one(node):
    """1010h:01/1011h:01 read 1: saves on command (CiA 301 table 72)."""
    assert node.node.sdo[0x1010][1].raw == 1
    assert node.node.sdo[0x1011][1].raw == 1
