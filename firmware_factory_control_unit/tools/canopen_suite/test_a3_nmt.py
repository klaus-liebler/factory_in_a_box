"""A3 NMT-Zustandsmaschine (CiA 301 7.2.8.2.1, 7.3.2): boot-up after both resets, every transition with its
immediate heartbeat, commands to all, to others and broken ones, STOPPED serves no SDO."""





from __future__ import annotations

import struct
import time

import pytest

from fcu_can import (LOAD, NMT_PRE_OP, NMT_RESET_COMM, NMT_RESET_NODE, NMT_START, NMT_STOP, SAVE, STATE_BOOTUP,
                     STATE_OPERATIONAL, STATE_PRE_OP, STATE_STOPPED, Abort, crc16)
from steps import (CAN_TX_COUNT, CYCLE, ERROR_REGISTER, FIXED, FREE_TPDO, HB_MS, INVALID, MONITORED, alive, emcy,
                   entries, is_mapping, map_tpdo, operational, pdo_frames, set_heartbeat, short_rpdo, state_after,
                   state_now, still_serves, syncs, tpdo_ids, u32, watch)


pytestmark = pytest.mark.area("A3")


@pytest.mark.parametrize("command", [NMT_RESET_COMM, NMT_RESET_NODE], ids=["reset_comm", "reset_node"])
def test_boot_up_after_reset(node, command):
    """Boot-up 00h, then PRE-OPERATIONAL with the default heartbeat (EDS 1017h)."""
    mark = node.rec.mark()
    node.nmt(command)
    boot = node.rec.wait(node.heartbeat_id, 1.0, mark)
    assert boot is not None and bytes(boot.data) == bytes([STATE_BOOTUP]), boot
    default_ms = node.od[0x1017].default
    hb = node.rec.wait(node.heartbeat_id, default_ms / 1000 * 1.5 + 0.1, node.rec.mark())
    assert hb is not None and hb.data[0] == STATE_PRE_OP, hb


def test_state_machine_and_immediate_heartbeat(node):
    set_heartbeat(node, 1000)  # long: the answers below come from the state change itself
    assert state_after(node, NMT_START) == STATE_OPERATIONAL
    assert state_after(node, NMT_STOP) == STATE_STOPPED
    assert state_after(node, NMT_START) == STATE_OPERATIONAL
    assert state_after(node, NMT_PRE_OP) == STATE_PRE_OP
    assert state_after(node, NMT_STOP) == STATE_STOPPED
    assert state_after(node, NMT_PRE_OP) == STATE_PRE_OP


def test_command_to_all_nodes(node):
    set_heartbeat(node, 1000)
    assert state_after(node, NMT_START, 0) == STATE_OPERATIONAL
    assert state_after(node, NMT_PRE_OP, 0) == STATE_PRE_OP


def test_commands_for_other_nodes_and_broken_commands_are_ignored(node):
    set_heartbeat(node, HB_MS)
    other = node.node_id % 127 + 1
    mark = node.rec.mark()
    node.nmt(NMT_START, other)
    node.network.send_message(0, bytes([NMT_START]))  # too short
    node.network.send_message(0, bytes([0x03, node.node_id]))  # no such command
    node.network.send_message(0, bytes([0x55, 0]))
    time.sleep(0.5)
    states = node.heartbeats(mark)
    assert states and set(states) == {STATE_PRE_OP}, states


def test_stopped_serves_no_sdo(node):
    set_heartbeat(node, HB_MS)
    assert state_after(node, NMT_STOP) == STATE_STOPPED
    assert node.raw.request(node.raw.frame(0x40, 0x1000, 0), timeout=0.3) is None, "an SDO answer in STOPPED"
    mark = node.rec.mark()
    time.sleep(3.5 * HB_MS / 1000)
    assert set(node.heartbeats(mark)) == {STATE_STOPPED}  # the heartbeat goes on
    assert state_after(node, NMT_PRE_OP) == STATE_PRE_OP
    assert node.node.sdo.upload(0x1000, 0) is not None
