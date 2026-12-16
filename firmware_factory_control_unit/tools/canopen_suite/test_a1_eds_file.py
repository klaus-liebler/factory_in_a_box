"""A1 EDS-Pruefung (CiA 306, in Anlehnung an die EDS-Pruefung des CiA-Testwerkzeugs): the file alone,
without the bus - sections and keys, the object lists, each object's description, default values in the
range of their data types, the PDO counts and default mappings, the CiA 301 rules for COB-IDs."""
from __future__ import annotations

import configparser
import re

import pytest

from steps import is_mapping

pytestmark = pytest.mark.area("A1")

ACCESS = {"ro", "wo", "rw", "rwr", "rww", "const"}
BITS = {0x0001: 1, 0x0002: 8, 0x0003: 16, 0x0004: 32, 0x0005: 8, 0x0006: 16, 0x0007: 32, 0x0008: 32,
        0x000F: 0, 0x0010: 24, 0x0011: 64, 0x0012: 40, 0x0013: 48, 0x0014: 56, 0x0015: 64, 0x0016: 24,
        0x0018: 40, 0x0019: 48, 0x001A: 56, 0x001B: 64}
SIGNED = {0x0002, 0x0003, 0x0004, 0x0010, 0x0012, 0x0013, 0x0014, 0x0015}
STRINGS = {0x0009, 0x000A, 0x000B}


@pytest.fixture(scope="module")
def eds(pytestconfig) -> configparser.ConfigParser:
    p = configparser.ConfigParser(interpolation=None, strict=True)
    p.optionxform = str.lower  # keys are case-insensitive (CiA 306)
    p.read(pytestconfig.getoption("--eds"), encoding="utf-8")
    return p


def number(text: str, node_id: int = 0x20) -> int:
    t = text.strip().upper().replace("$NODEID", str(node_id))
    return sum(int(part, 0) for part in t.split("+"))


def objects(eds) -> dict[int, str]:
    return {int(s, 16): s for s in eds.sections() if re.fullmatch(r"[0-9A-Fa-f]{4}", s)}


def subs(eds, index: int) -> dict[int, str]:
    out = {}
    for s in eds.sections():
        m = re.fullmatch(r"([0-9A-Fa-f]{4})sub([0-9A-Fa-f]+)", s, re.IGNORECASE)
        if m and int(m.group(1), 16) == index:
            out[int(m.group(2), 16)] = s
    return out


def variables(eds):
    """(index, sub, section) of every VAR: the plain ones and the members of arrays and records."""
    for index, sec in objects(eds).items():
        if int(eds[sec]["objecttype"], 0) == 7:
            yield index, 0, sec
        else:
            for sub, s in sorted(subs(eds, index).items()):
                yield index, sub, s


def test_file_and_device_info(eds):
    """The sections of CiA 306, the keys of [DeviceInfo], 500 kbit/s as the only bit rate, EDS version 4.0."""
    for section in ("FileInfo", "DeviceInfo", "MandatoryObjects", "OptionalObjects", "ManufacturerObjects"):
        assert eds.has_section(section), section
    info = eds["DeviceInfo"]
    for key in ("VendorName", "VendorNumber", "ProductName", "ProductNumber", "RevisionNumber", "SimpleBootUpSlave",
                "Granularity", "DynamicChannelsSupported", "GroupMessaging", "NrOfRXPDO", "NrOfTXPDO", "LSS_Supported"):
        assert key.lower() in info, key
    rates = [r for r in (10, 20, 50, 125, 250, 500, 800, 1000) if info.get(f"baudrate_{r}", "0").strip() == "1"]
    assert rates == [500], rates  # the FCU: 500 kbit/s only
    assert eds["FileInfo"]["edsversion"].strip() == "4.0"


def test_object_lists(eds):
    """Every object listed exactly once, in the right list, counted right; every listed one described."""
    listed: dict[int, str] = {}
    for lst in ("MandatoryObjects", "OptionalObjects", "ManufacturerObjects"):
        sec = eds[lst]
        n = int(sec["supportedobjects"], 0)
        keys = sorted(int(k) for k in sec if k != "supportedobjects")
        assert keys == list(range(1, n + 1)), (lst, n, keys[:5])
        for k in keys:
            index = int(sec[str(k)], 0)
            assert index not in listed, f"{index:04X}h in {listed.get(index)} and {lst}"
            listed[index] = lst
    assert {i for i, l in listed.items() if l == "MandatoryObjects"} >= {0x1000, 0x1001, 0x1018}
    for index, lst in listed.items():
        want = "ManufacturerObjects" if 0x2000 <= index < 0x6000 else (
            "MandatoryObjects" if index in (0x1000, 0x1001, 0x1018) else "OptionalObjects")
        assert lst == want, f"{index:04X}h in {lst}"
    assert set(listed) == set(objects(eds)), set(listed) ^ set(objects(eds))
    assert 0x1017 in listed, "neither heartbeat nor node guarding (CiA 301: one of them)"


def test_object_descriptions(eds):
    """ObjectType, SubNumber matches the sub-sections, sub-index 0 the highest sub-index, names present."""
    failures = []
    for index, sec in objects(eds).items():
        o = eds[sec]
        kind = int(o["objecttype"], 0)
        if not o.get("parametername", "").strip():
            failures.append(f"{index:04X}h: no ParameterName")
        if kind == 7:
            continue
        if kind not in (8, 9):
            failures.append(f"{index:04X}h: ObjectType {kind:#x}")
            continue
        s = subs(eds, index)
        if int(o["subnumber"], 0) != len(s):
            failures.append(f"{index:04X}h: SubNumber {o['subnumber']}, {len(s)} sub-sections")
        if 0 not in s:
            failures.append(f"{index:04X}h: no sub-index 0")
            continue
        sub0 = eds[s[0]]
        if int(sub0["datatype"], 0) != 0x0005:
            failures.append(f"{index:04X}h:0 not UNSIGNED8")
        # 1003h:00 is the number of errors (CiA 301 7.5.2.3), not the highest sub-index
        if index != 0x1003 and number(sub0.get("defaultvalue", "0")) != max(s):
            failures.append(f"{index:04X}h:0 = {sub0.get('defaultvalue')}, highest sub-index {max(s)}")
    assert not failures, "\n".join(failures)


def test_variables(eds):
    """Each VAR: a known data type and access, PDOMapping 0/1 and only where the access allows it, a default
    value in the range of its type."""
    failures = []
    for index, sub, sec in variables(eds):
        v = eds[sec]
        where = f"{index:04X}h:{sub}"
        try:
            dtype = int(v["datatype"], 0)
            access = v["accesstype"].strip().lower()
            pdo = v.get("pdomapping", "0").strip()
        except KeyError as e:
            failures.append(f"{where}: no {e}")
            continue
        if dtype not in BITS and dtype not in STRINGS:
            failures.append(f"{where}: DataType {dtype:#06x}")
        if access not in ACCESS:
            failures.append(f"{where}: AccessType {access}")
        if pdo not in ("0", "1"):
            failures.append(f"{where}: PDOMapping {pdo}")
        if pdo == "1" and access == "const":
            failures.append(f"{where}: a constant is mappable")
        default = v.get("defaultvalue", "").strip()
        if dtype in BITS and default and dtype not in (0x0008, 0x0011):
            try:
                value, bits = number(default), BITS[dtype]
            except ValueError:
                failures.append(f"{where}: DefaultValue {default!r}")
                continue
            lo, hi = (-(1 << (bits - 1)), (1 << (bits - 1)) - 1) if dtype in SIGNED else (0, (1 << bits) - 1)
            if not lo <= value <= hi:
                failures.append(f"{where}: DefaultValue {default} outside {lo}..{hi}")
    assert not failures, "\n".join(failures[:40])


def pdo_objects(eds, base: int) -> list[int]:
    return sorted(i for i in objects(eds) if base <= i < base + 0x200)


def test_pdo_counts_and_pairs(eds):
    """NrOfRXPDO/NrOfTXPDO count the communication objects; each has its mapping object and vice versa."""
    info = eds["DeviceInfo"]
    rx, tx = pdo_objects(eds, 0x1400), pdo_objects(eds, 0x1800)
    assert len(rx) == int(info["nrofrxpdo"], 0) and len(tx) == int(info["nroftxpdo"], 0)
    assert [i + 0x200 for i in rx] == pdo_objects(eds, 0x1600)
    assert [i + 0x200 for i in tx] == pdo_objects(eds, 0x1A00)


def test_default_pdo_mappings(eds):
    """Each default mapping names a mappable entry of the EDS in the right direction with its length, at
    most 64 bits in all."""
    failures = []
    for base, need in ((0x1600, ("rw", "wo", "rww")), (0x1A00, ("ro", "rw", "rwr", "const"))):
        for index in pdo_objects(eds, base):
            s = subs(eds, index)
            count = number(eds[s[0]].get("defaultvalue", "0"))
            total = 0
            for sub in range(1, count + 1):
                if sub not in s:
                    failures.append(f"{index:04X}h: {count} mapped, no sub-index {sub}")
                    continue
                m = number(eds[s[sub]].get("defaultvalue", "0"))
                target, tsub, bits = m >> 16, (m >> 8) & 0xFF, m & 0xFF
                total += bits
                sec = (objects(eds).get(target) if tsub == 0 and target in objects(eds)
                       and int(eds[objects(eds)[target]]["objecttype"], 0) == 7 else subs(eds, target).get(tsub))
                if sec is None:
                    failures.append(f"{index:04X}h:{sub} -> {target:04X}h:{tsub}: no such entry")
                    continue
                e = eds[sec]
                if e.get("pdomapping", "0").strip() != "1" or e["accesstype"].strip().lower() not in need:
                    failures.append(f"{index:04X}h:{sub} -> {target:04X}h:{tsub}: not mappable this way")
                if BITS.get(int(e["datatype"], 0)) != bits:
                    failures.append(f"{index:04X}h:{sub} -> {target:04X}h:{tsub}: {bits} bits")
            if total > 64:
                failures.append(f"{index:04X}h: {total} bits")
    assert not failures, "\n".join(failures[:40])


def test_default_cob_ids(eds):
    """Valid PDO COB-IDs: 11 bit, none of the restricted ones (CiA 301 table 61), no two the same."""
    seen: dict[int, int] = {}
    for base in (0x1400, 0x1800):
        for index in pdo_objects(eds, base):
            cob = number(eds[subs(eds, index)[1]]["defaultvalue"])
            if cob & 0x8000_0000:
                continue
            cid = cob & 0x7FF
            assert not cob & 0x2000_0000, f"{index:04X}h: 29 bit"
            assert not (cid <= 0x7F or 0x101 <= cid <= 0x180 or 0x581 <= cid <= 0x5FF or 0x601 <= cid <= 0x67F
                        or 0x6E0 <= cid <= 0x6FF or cid >= 0x701), f"{index:04X}h: restricted COB-ID {cid:#x}"
            assert cid not in seen, f"{index:04X}h and {seen[cid]:04X}h: {cid:#x}"
            seen[cid] = index


@pytest.mark.xfail(strict=True, reason="finding 16.12.2026: the generated EDS lists only the default entries "
                   "of a PDO mapping, the slave serves 8 (dynamic mapping)")
def test_the_eds_lists_all_eight_entries_of_a_pdo_mapping(eds):
    """A master that configures PDOs from the EDS sees how many objects it may map."""
    short = [f"{i:04X}h: {max(subs(eds, i))}" for i in objects(eds) if is_mapping(i) and max(subs(eds, i)) < 8]
    assert not short, f"{len(short)} mappings with fewer than 8 entries, e.g. " + ", ".join(short[:5])
