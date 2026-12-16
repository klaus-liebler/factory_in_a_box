"""NMT slave and heartbeat producer (CiA 301 7.2.8): boot-up, the state machine, commands to this node,
to all and to others, STOPPED serves no SDO, the heartbeat period."""
from __future__ import annotations

import statistics
import time

import pytest

from fcu_can import (NMT_PRE_OP, NMT_RESET_COMM, NMT_RESET_NODE, NMT_START, NMT_STOP, STATE_BOOTUP,
                     STATE_OPERATIONAL, STATE_PRE_OP, STATE_STOPPED)

HB_MS = 100


def set_heartbeat(node, ms: int) -> None:
    node.node.sdo[0x1017].raw = ms


def state_after(node, command: int, target: int | None = None, timeout: float = 0.3) -> int | None:
    """The NMT command; the state of the first heartbeat after it (the slave sends one at once)."""
    mark = node.rec.mark()
    node.nmt(command, target)
    m = node.rec.wait(node.heartbeat_id, timeout, mark)
    return None if m is None else m.data[0]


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
