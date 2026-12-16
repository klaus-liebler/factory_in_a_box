"""A9 Speichern und Laden (CiA 301 7.5.2.13/14): 1010h "save" keeps the communication parameters over
the resets, 1011h "load" drops them."""





from __future__ import annotations

import struct
import time

import pytest

from fcu_can import (LOAD, NMT_PRE_OP, NMT_RESET_COMM, NMT_RESET_NODE, NMT_START, NMT_STOP, SAVE, STATE_BOOTUP,
                     STATE_OPERATIONAL, STATE_PRE_OP, STATE_STOPPED, Abort, crc16)
from steps import (CAN_TX_COUNT, CYCLE, ERROR_REGISTER, FIXED, FREE_TPDO, HB_MS, INVALID, MONITORED, alive, emcy,
                   entries, is_mapping, map_tpdo, operational, pdo_frames, set_heartbeat, short_rpdo, state_after,
                   state_now, still_serves, syncs, tpdo_ids, u32, watch)


pytestmark = pytest.mark.area("A9")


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
