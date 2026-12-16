"""A4 Fehlerueberwachung (error control, CiA 301 7.2.8.3.2): heartbeat producer (1017h) and consumer
(1016h) with the error behaviour 1029h."""





from __future__ import annotations

import statistics
import struct
import time

import pytest

from fcu_can import (LOAD, NMT_PRE_OP, NMT_RESET_COMM, NMT_RESET_NODE, NMT_START, NMT_STOP, SAVE, STATE_BOOTUP,
                     STATE_OPERATIONAL, STATE_PRE_OP, STATE_STOPPED, Abort, crc16)
from steps import (CAN_TX_COUNT, CYCLE, ERROR_REGISTER, FIXED, FREE_TPDO, HB_MS, INVALID, MONITORED, alive, emcy,
                   entries, is_mapping, map_tpdo, operational, pdo_frames, set_heartbeat, short_rpdo, state_after,
                   state_now, still_serves, syncs, tpdo_ids, u32, watch)


pytestmark = pytest.mark.area("A4")


def test_heartbeat_period(node):
    """1017h = 100 ms: the heartbeats 100 ms apart on average, none later than 1.5 periods."""
    set_heartbeat(node, HB_MS)
    frames = node.rec.collect(node.heartbeat_id, 3.0)
    t = [m.timestamp for m in frames]
    gaps = [(b - a) * 1000 for a, b in zip(t, t[1:])]
    assert len(gaps) >= 25, len(gaps)
    assert abs(statistics.mean(gaps) - HB_MS) < 5, statistics.mean(gaps)
    assert max(gaps) < 1.5 * HB_MS, max(gaps)


def test_heartbeat_off_and_on_again(node):
    set_heartbeat(node, 0)
    assert not node.rec.collect(node.heartbeat_id, 1.5), "heartbeat with 1017h = 0"
    mark = node.rec.mark()
    set_heartbeat(node, 200)
    first = node.rec.wait(node.heartbeat_id, 0.5, mark)
    assert first is not None and first.data[0] == STATE_PRE_OP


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
