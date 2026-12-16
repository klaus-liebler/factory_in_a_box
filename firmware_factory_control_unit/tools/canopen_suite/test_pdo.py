"""PDOs and SYNC (CiA 301 7.2.2, 7.2.5): the pre-defined connection set, TPDOs on entering OPERATIONAL,
by the event timer, on change with the inhibit time and on SYNC; a master maps its own TPDO; the rules
for COB-IDs and mappings; RPDOs (outputs only with --allow-outputs)."""
from __future__ import annotations

import statistics
import struct
import time

import pytest

from fcu_can import Abort, NMT_PRE_OP, NMT_START, NMT_STOP

INVALID = 0x8000_0000
FREE_TPDO = 4  # TPDO 5 (1804h/1A04h): not valid after power-on, free for the tests
CAN_TX_COUNT = 0x6032_0120
ERROR_REGISTER = 0x1001_0008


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


def operational(node) -> int:
    mark = node.rec.mark()
    node.nmt(NMT_START)
    assert node.rec.wait(node.heartbeat_id, 0.3, mark) is not None
    return mark


def pdo_frames(node, mark: int) -> list:
    return [m for m in node.rec.since(mark) if 0x180 <= m.arbitration_id < 0x580]


def map_tpdo(node, n: int, entries: list[int], transmission: int = 254, event_ms: int = 0, inhibit: int = 0) -> int:
    """TPDO n+1 over SDO, as a master does it: not valid, mapping, parameters, valid. Its COB-ID."""
    sdo, cob = node.node.sdo, 0x1C0 + n
    sdo[0x1800 + n][1].raw = INVALID | cob
    sdo[0x1A00 + n][0].raw = 0
    for i, e in enumerate(entries, 1):
        sdo[0x1A00 + n][i].raw = e
    sdo[0x1A00 + n][0].raw = len(entries)
    sdo[0x1800 + n][2].raw = transmission
    sdo[0x1800 + n][3].raw = inhibit
    sdo[0x1800 + n][5].raw = event_ms
    sdo[0x1800 + n][1].raw = cob
    return cob


def test_pre_defined_connection_set(node):
    """4 TPDOs and 4 RPDOs valid after power-on, with the COB-IDs of CiA 301 table 63."""
    tpdos = tpdo_ids(node)
    assert sorted(tpdos) == [0x180 + node.node_id, 0x280 + node.node_id, 0x380 + node.node_id, 0x480 + node.node_id]
    rpdos = []
    for n in range(0x200):
        if 0x1400 + n not in node.od:
            break
        cob = node.node.sdo[0x1400 + n][1].raw
        if not cob & INVALID:
            rpdos.append(cob)
    assert sorted(rpdos) == [0x200 + node.node_id, 0x300 + node.node_id, 0x400 + node.node_id, 0x500 + node.node_id]


def test_no_pdos_outside_operational(node):
    mark = node.rec.mark()
    time.sleep(0.5)
    node.nmt(NMT_STOP)
    time.sleep(0.5)
    assert not pdo_frames(node, mark)


def test_every_tpdo_once_on_entering_operational(node):
    tpdos = tpdo_ids(node)
    mark = operational(node)
    time.sleep(0.05)
    got = {m.arbitration_id: len(m.data) for m in pdo_frames(node, mark)}
    assert got == tpdos, (got, tpdos)


def test_event_timer(node):
    """The valid TPDOs (event timer 100 ms by default): at least every 100 ms, never more than 150 ms apart."""
    tpdos = tpdo_ids(node)
    mark = operational(node)
    time.sleep(2.0)
    node.nmt(NMT_PRE_OP)
    frames = pdo_frames(node, mark)
    for cob in tpdos:
        t = [m.timestamp for m in frames if m.arbitration_id == cob]
        gaps = [(b - a) * 1000 for a, b in zip(t, t[1:])]
        assert len(gaps) >= 15, (hex(cob), len(gaps))
        assert statistics.mean(gaps) < 105 and max(gaps) < 150, (hex(cob), statistics.mean(gaps), max(gaps))


def test_master_maps_its_own_tpdo(node):
    """TPDO 5 with 6032h:01 (CAN_TX_COUNT) and 1001h, event timer 50 ms; after reset communication the
    defaults again."""
    count0 = node.node.sdo[0x1A00 + FREE_TPDO][0].raw
    cob = map_tpdo(node, FREE_TPDO, [CAN_TX_COUNT, ERROR_REGISTER], event_ms=50)
    assert node.node.sdo[0x1A00 + FREE_TPDO][1].raw == CAN_TX_COUNT
    mark = operational(node)
    time.sleep(1.0)
    node.nmt(NMT_PRE_OP)
    frames = [m for m in node.rec.since(mark) if m.arbitration_id == cob]
    assert all(len(m.data) == 5 for m in frames)
    t = [m.timestamp for m in frames]
    gaps = [(b - a) * 1000 for a, b in zip(t, t[1:])]
    assert len(gaps) >= 15 and max(gaps) < 75, gaps
    node.reset_communication()
    assert node.node.sdo[0x1800 + FREE_TPDO][1].raw & INVALID
    assert node.node.sdo[0x1A00 + FREE_TPDO][0].raw == count0


def test_python_canopen_configures_a_tpdo(node):
    """The same through python-canopen's PDO classes (tpdo.save()), with the EDS's names."""
    node.node.tpdo.read(from_od=False)
    t = node.node.tpdo[FREE_TPDO + 1]
    t.clear()
    t.add_variable(0x6032, 1)
    t.cob_id = 0x1C0 + FREE_TPDO
    t.trans_type = 254
    t.event_timer = 40
    t.enabled = True
    t.save()
    operational(node)
    t0 = t.wait_for_reception(1.0)
    t1 = t.wait_for_reception(1.0)
    node.nmt(NMT_PRE_OP)
    assert t0 and t1 and 0.02 < t1 - t0 < 0.08, (t0, t1)


@pytest.mark.parametrize("entry,code", [
    (0x1008_0000 | 0xA0, Abort.NOT_MAPPABLE),      # a string
    (0x1018_0120, Abort.NOT_MAPPABLE),           # identity: not mappable
    (0x6032_0110, Abort.NOT_MAPPABLE),            # u32 with 16 bits
    (0x7014_0110, Abort.NOT_MAPPABLE),            # an RPDO entry (valve) in a TPDO
    (0x5FFF_0008, Abort.NOT_MAPPABLE),            # no such object
], ids=["string", "identity", "wrong_length", "rpdo_entry", "no_object"])
def test_mapping_refused(node, entry, code):
    sdo = node.node.sdo
    sdo[0x1800 + FREE_TPDO][1].raw = INVALID | (0x1C0 + FREE_TPDO)
    assert node.raw.download_expedited(0x1A00 + FREE_TPDO, 1, struct.pack("<I", entry)) == code


def test_mapping_longer_than_8_bytes(node):
    sdo = node.node.sdo
    sdo[0x1800 + FREE_TPDO][1].raw = INVALID | (0x1C0 + FREE_TPDO)
    sdo[0x1A00 + FREE_TPDO][0].raw = 0
    for i in (1, 2, 3):
        sdo[0x1A00 + FREE_TPDO][i].raw = CAN_TX_COUNT
    assert node.raw.download_expedited(0x1A00 + FREE_TPDO, 0, b"\x03") == Abort.PDO_TOO_LONG
    assert node.raw.download_expedited(0x1A00 + FREE_TPDO, 0, b"\x09") == Abort.PDO_TOO_LONG
    assert node.raw.download_expedited(0x1A00 + FREE_TPDO, 0, b"\x02") == 0


def test_mapping_slots_run_out_and_come_back(node):
    """8 PDOs may be remapped until the next reset (the FCU's slots); the 9th: 06040042."""
    sdo = node.node.sdo
    results = []
    for k in range(9):
        n = FREE_TPDO + k
        sdo[0x1800 + n][1].raw = INVALID | (0x1C0 + n)
        sdo[0x1A00 + n][0].raw = 0
        results.append(node.raw.download_expedited(0x1A00 + n, 1, struct.pack("<I", ERROR_REGISTER)))
    assert results == [0] * 8 + [Abort.PDO_TOO_LONG], results
    node.reset_communication()
    n = FREE_TPDO + 8
    sdo[0x1800 + n][1].raw = INVALID | (0x1C0 + n)
    sdo[0x1A00 + n][0].raw = 0
    assert node.raw.download_expedited(0x1A00 + n, 1, struct.pack("<I", ERROR_REGISTER)) == 0


def test_cob_id_rules(node):
    sdo, raw = node.node.sdo, node.raw
    cob = sdo[0x1800][1].raw
    assert raw.download_expedited(0x1800, 1, struct.pack("<I", cob + 1)) == Abort.VALUE_RANGE  # while valid
    assert raw.download_expedited(0x1800, 1, struct.pack("<I", INVALID | cob)) == 0
    for restricted in (0x000, 0x07F, 0x101, 0x581, 0x601, 0x6E0, 0x701, 0x7FF):
        assert raw.download_expedited(0x1800, 1, struct.pack("<I", restricted)) == Abort.VALUE_RANGE, hex(restricted)
    assert raw.download_expedited(0x1800, 1, struct.pack("<I", 0x2000_0000 | 0x1C0)) == Abort.VALUE_RANGE  # 29 bit
    assert raw.download_expedited(0x1800, 1, struct.pack("<I", 0x1C1)) == 0
    mark = operational(node)
    time.sleep(0.15)
    ids = {m.arbitration_id for m in pdo_frames(node, mark)}
    assert 0x1C1 in ids and cob not in ids, ids


# ---- SYNC --------------------------------------------------------------------------------------------
def syncs(node, count: int, cob: int = 0x80, gap: float = 0.03) -> int:
    mark = node.rec.mark()
    for _ in range(count):
        node.network.send_message(cob, b"")
        time.sleep(gap)
    time.sleep(0.05)
    return mark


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


# ---- with the FCU's slave on the PC: inputs on demand ----------------------------------------------------
@pytest.mark.iut
def test_tpdo_on_change_with_inhibit_time(node):
    """TPDO 5 maps HEALTH_STATE (input register 0): sent when it changes, at most every 50 ms."""
    cob = map_tpdo(node, FREE_TPDO, [0x6000_0110], inhibit=500)
    mark = operational(node)
    for v in range(1, 60):
        node.iut.set_register("i", 0, v)
        time.sleep(0.01)
    time.sleep(0.1)
    node.nmt(NMT_PRE_OP)
    frames = [m for m in node.rec.since(mark) if m.arbitration_id == cob]
    t = [m.timestamp for m in frames]
    gaps = [(b - a) * 1000 for a, b in zip(t, t[1:])]
    assert 8 <= len(frames) <= 15 and min(gaps) >= 45, (len(frames), gaps)
    assert struct.unpack("<H", frames[-1].data)[0] == 59  # the last value goes out after the inhibit time
    node.iut.set_register("i", 0, 0)


# ---- RPDOs: they switch outputs ----------------------------------------------------------------------------
VALVE1 = (0x7014, 1)


@pytest.mark.outputs
def test_rpdo_sets_valve_and_leaving_operational_resets_it(node):
    sdo = node.node.sdo
    rpdo1 = 0x200 + node.node_id
    node.network.send_message(rpdo1, struct.pack("<4H", 1, 0, 0, 0))  # PRE-OPERATIONAL: ignored
    time.sleep(0.05)
    assert sdo[VALVE1[0]][VALVE1[1]].raw == 0
    operational(node)
    node.network.send_message(rpdo1, struct.pack("<4H", 1, 0, 0, 0))
    time.sleep(0.05)
    on = sdo[VALVE1[0]][VALVE1[1]].raw
    node.nmt(NMT_PRE_OP)
    time.sleep(0.05)
    off = sdo[VALVE1[0]][VALVE1[1]].raw
    assert (on, off) == (1, 0)
