"""A8 EMCY (CiA 301 7.2.7): emergency on a short RPDO, error register 1001h, history 1003h, 1014h bit 31,
none in STOPPED, reset node clears them."""





from __future__ import annotations

import struct
import time

import pytest

from fcu_can import (LOAD, NMT_PRE_OP, NMT_RESET_COMM, NMT_RESET_NODE, NMT_START, NMT_STOP, SAVE, STATE_BOOTUP,
                     STATE_OPERATIONAL, STATE_PRE_OP, STATE_STOPPED, Abort, crc16)
from steps import (CAN_TX_COUNT, CYCLE, ERROR_REGISTER, FIXED, FREE_TPDO, HB_MS, INVALID, MONITORED, alive, emcy,
                   entries, is_mapping, map_tpdo, operational, pdo_frames, set_heartbeat, short_rpdo, state_after,
                   state_now, still_serves, syncs, tpdo_ids, u32, watch)


pytestmark = pytest.mark.area("A8")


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
