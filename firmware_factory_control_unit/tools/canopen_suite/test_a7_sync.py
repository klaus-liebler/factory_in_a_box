"""A7 SYNC (CiA 301 7.2.5): synchronous TPDOs of type 0, 1 and 3, none outside OPERATIONAL, the SYNC
COB-ID 1005h."""





from __future__ import annotations

import struct
import time

import pytest

from fcu_can import (LOAD, NMT_PRE_OP, NMT_RESET_COMM, NMT_RESET_NODE, NMT_START, NMT_STOP, SAVE, STATE_BOOTUP,
                     STATE_OPERATIONAL, STATE_PRE_OP, STATE_STOPPED, Abort, crc16)
from steps import (CAN_TX_COUNT, CYCLE, ERROR_REGISTER, FIXED, FREE_TPDO, HB_MS, INVALID, MONITORED, alive, emcy,
                   entries, is_mapping, map_tpdo, operational, pdo_frames, set_heartbeat, short_rpdo, state_after,
                   state_now, still_serves, syncs, tpdo_ids, u32, watch)


pytestmark = pytest.mark.area("A7")


@pytest.mark.parametrize("transmission,expected", [(1, 10), (3, 3), (0, 1)])
def test_synchronous_tpdo(node, transmission, expected):
    """10 SYNCs: type 1 every one, type 3 every third, type 0 only when changed (1001h stays 0)."""
    cob = map_tpdo(node, FREE_TPDO, [ERROR_REGISTER], transmission=transmission)
    operational(node)
    time.sleep(0.05)
    mark = syncs(node, 10)
    got = [m for m in node.rec.since(mark) if m.arbitration_id == cob]
    assert len(got) == expected, len(got)


def test_no_synchronous_tpdo_in_pre_operational(node):
    cob = map_tpdo(node, FREE_TPDO, [ERROR_REGISTER], transmission=1)
    mark = syncs(node, 5)
    assert not [m for m in node.rec.since(mark) if m.arbitration_id == cob]


def test_sync_cob_id_changes(node):
    cob = map_tpdo(node, FREE_TPDO, [ERROR_REGISTER], transmission=1)
    node.node.sdo[0x1005].raw = 0xF0
    operational(node)
    mark = syncs(node, 3, 0x80)
    assert not [m for m in node.rec.since(mark) if m.arbitration_id == cob]
    mark = syncs(node, 3, 0xF0)
    assert len([m for m in node.rec.since(mark) if m.arbitration_id == cob]) == 3
