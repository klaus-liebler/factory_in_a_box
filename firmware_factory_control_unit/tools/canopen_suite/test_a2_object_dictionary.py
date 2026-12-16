"""A2 Objektverzeichnis gegen EDS (in Anlehnung an CiA 310-1): identity, every entry of the EDS readable
with its length, the defaults of the communication area, nothing the EDS does not list, read-only stays
read-only."""





from __future__ import annotations

import struct
import time

import pytest
from canopen import objectdictionary as odm
from canopen.objectdictionary import datatypes as dt

from fcu_can import (LOAD, NMT_PRE_OP, NMT_RESET_COMM, NMT_RESET_NODE, NMT_START, NMT_STOP, SAVE, STATE_BOOTUP,
                     STATE_OPERATIONAL, STATE_PRE_OP, STATE_STOPPED, Abort, crc16)
from steps import (CAN_TX_COUNT, CYCLE, ERROR_REGISTER, FIXED, FREE_TPDO, HB_MS, INVALID, MONITORED, alive, emcy,
                   entries, is_mapping, map_tpdo, operational, pdo_frames, set_heartbeat, short_rpdo, state_after,
                   state_now, still_serves, syncs, tpdo_ids, u32, watch)


pytestmark = pytest.mark.area("A2")


def test_identity(node):
    """1000h, 1018h and the strings 1008h-100Ah as the EDS says; 1200h the default SDO channel."""
    sdo, od = node.node.sdo, node.od
    assert sdo.upload(0x1000, 0) == struct.pack("<I", od[0x1000].default or 0)
    assert sdo[0x1018][1].raw == od.device_information.vendor_number
    assert sdo[0x1018][2].raw == od.device_information.product_number
    assert sdo[0x1008].raw == od[0x1008].default
    for index in (0x1009, 0x100A):
        text = sdo.upload(index, 0)
        assert text and text.isascii() and text.decode().isprintable(), (hex(index), text)
    assert sdo.upload(0x1200, 1) == struct.pack("<I", 0x600 + node.node_id)
    assert sdo.upload(0x1200, 2) == struct.pack("<I", 0x580 + node.node_id)


def test_every_eds_entry_is_readable_with_its_length(node):
    """Each of the EDS's 1200-odd entries, read over SDO in PRE-OPERATIONAL."""
    failures = []
    for v in entries(node.od):
        try:
            value = node.node.sdo.upload(v.index, v.subindex)
        except Exception as e:  # noqa: BLE001 - collect them all
            failures.append(f"{v.index:04X}h:{v.subindex} {v.name}: {type(e).__name__} {e}")
            continue
        want = FIXED.get(v.data_type)
        if want is not None and len(value) != want:
            failures.append(f"{v.index:04X}h:{v.subindex} {v.name}: {len(value)} bytes, the EDS says {want}")
    assert not failures, "\n".join(failures)


def test_communication_area_defaults_match_the_eds(node):
    """After reset communication every value of 1000h-1FFFh is the EDS's DefaultValue (sub-index 0: the
    number of entries; PDO COB-IDs, transmission types, timers and mappings) - except what changes at
    run time (1001h, 1003h) or belongs to the device (1018h:03/04, the strings)."""
    failures = []
    for v in entries(node.od):
        if not 0x1000 <= v.index < 0x2000 or v.index in (0x1001, 0x1003) or v.default is None:
            continue
        if (v.index == 0x1018 and v.subindex in (3, 4)) or v.data_type == dt.VISIBLE_STRING:
            continue
        got = node.node.sdo[v.index].raw if isinstance(node.od[v.index], odm.ODVariable) \
            else node.node.sdo[v.index][v.subindex].raw
        if got != v.default:
            failures.append(f"{v.index:04X}h:{v.subindex} {v.name}: {got:#x}, the EDS says {v.default:#x}")
    assert not failures, "\n".join(failures)


def test_sub_index_zero_of_records_and_arrays_matches_the_eds(node):
    """Sub-index 0 of every record and array of the application area: the number of entries."""
    failures = []
    for obj in node.od.values():
        if isinstance(obj, odm.ODVariable) or obj.index < 0x2000 or 0 not in obj.subindices:
            continue
        got = node.node.sdo.upload(obj.index, 0)
        want = obj[0].default
        if int.from_bytes(got, "little") != want:
            failures.append(f"{obj.index:04X}h:0 {obj.name}: {got.hex()}, the EDS says {want}")
    assert not failures, "\n".join(failures)


def test_a_sub_index_past_the_last_is_no_sub_index(node):
    """Past the EDS's last sub-index: abort 06090011. PDO mappings always have 8 entries (sub-index 9)."""
    failures = []
    for obj in node.od.values():
        last = 0 if isinstance(obj, odm.ODVariable) else 8 if is_mapping(obj.index) else max(obj.subindices)
        got = node.raw.upload(obj.index, last + 1)
        if got != Abort.NO_SUBINDEX:
            failures.append(f"{obj.index:04X}h:{last + 1}: {got!r}")
    assert not failures, "\n".join(failures)


def test_objects_the_eds_does_not_list_do_not_exist(node):
    """Every index of the communication area that the EDS does not list, and every 16th of the rest
    (2000h-FFFFh): abort 06020000."""
    listed = set(node.od.keys())
    probe = [i for i in range(0x1000, 0x2000) if i not in listed]
    probe += [i for i in range(0x2000, 0x10000, 0x10) if i not in listed]
    failures = []
    for index in probe:
        got = node.raw.upload(index, 0)
        if got != Abort.NO_OBJECT:
            failures.append(f"{index:04X}h: {got!r}")
    assert not failures, f"{len(failures)} of {len(probe)}:\n" + "\n".join(failures[:50])


def test_read_only_entries_refuse_writes(node):
    """Every ro/const entry: a write of the right length is aborted (06010002), and the value stays."""
    failures = []
    for v in entries(node.od):
        if v.access_type not in ("ro", "const"):
            continue
        size = FIXED.get(v.data_type, 4)
        before = node.node.sdo.upload(v.index, v.subindex)
        if size <= 4:
            got = node.raw.download_expedited(v.index, v.subindex, bytes(size))
        else:
            try:
                node.node.sdo.download(v.index, v.subindex, bytes(size))
                got = 0
            except Exception as e:  # noqa: BLE001
                got = getattr(e, "code", e)
        if got != Abort.READ_ONLY:
            failures.append(f"{v.index:04X}h:{v.subindex} {v.name}: {got!r}")
        if v.index >= 0x2000 or v.index in (0x1000, 0x1008, 0x1018):
            after = node.node.sdo.upload(v.index, v.subindex)
            if after != before and v.index < 0x6000:  # inputs (6000h-) may move on their own
                failures.append(f"{v.index:04X}h:{v.subindex} {v.name}: changed {before.hex()} -> {after.hex()}")
    assert not failures, "\n".join(failures)
