"""A5 SDO, Gutfaelle (CiA 301 7.2.4): every transfer type up and down. Downloads go to 1006h (communication
cycle period), which only stores the value; the application has no SDO-writable entry longer than 4
bytes, so segmented and block downloads carry 4."""





from __future__ import annotations

import struct
import time

import pytest

from fcu_can import (LOAD, NMT_PRE_OP, NMT_RESET_COMM, NMT_RESET_NODE, NMT_START, NMT_STOP, SAVE, STATE_BOOTUP,
                     STATE_OPERATIONAL, STATE_PRE_OP, STATE_STOPPED, Abort, crc16)
from steps import (CAN_TX_COUNT, CYCLE, ERROR_REGISTER, FIXED, FREE_TPDO, HB_MS, INVALID, MONITORED, alive, emcy,
                   entries, is_mapping, map_tpdo, operational, pdo_frames, set_heartbeat, short_rpdo, state_after,
                   state_now, still_serves, syncs, tpdo_ids, u32, watch)


pytestmark = pytest.mark.area("A5")


def test_expedited_uploads(node):
    sdo = node.node.sdo
    assert len(sdo.upload(0x1001, 0)) == 1
    assert len(sdo.upload(0x1017, 0)) == 2
    assert u32(sdo.upload(0x1018, 2)) == node.od.device_information.product_number


def test_segmented_upload(node):
    assert node.node.sdo.upload(0x1008, 0).decode() == node.od[0x1008].default


def test_segmented_upload_by_hand(node):
    """The frames themselves: size indicated in the initiate answer, toggle 0, 1, 0, ..., the last
    segment with c = 1 and its unused bytes in n."""
    raw = node.raw
    a = raw.request(raw.frame(0x40, 0x1008, 0))
    text = node.od[0x1008].default.encode()
    assert a is not None and a[0] == 0x41 and u32(a[4:]) == len(text), a
    got, toggle = b"", 0
    for i in range((len(text) + 6) // 7):
        s = raw.request(bytes([0x60 | toggle << 4]) + bytes(7))
        assert s is not None and (s[0] >> 4) & 1 == toggle and s[0] >> 5 == 0, s
        n = 7 - ((s[0] >> 1) & 7)
        got += s[1:1 + n]
        assert bool(s[0] & 1) == (i == (len(text) + 6) // 7 - 1)
        toggle ^= 1
    assert got == text


def test_block_upload(node):
    # Without CRC see test_block_upload_by_hand: python-canopen 2.4.1 checks the CRC whenever the
    # server supports it (sc), also when it asked for none itself (cc = 0) - CiA 301 makes the CRC
    # valid only with both; the slave then sends 0.
    with node.node.sdo.open(0x1008, 0, "rb", block_transfer=True) as f:
        assert f.read().decode() == node.od[0x1008].default


def test_block_upload_switches_to_expedited_below_the_threshold(node):
    """Initiate block upload of 1000h (4 bytes) with protocol switch threshold 5: an expedited answer."""
    a = node.raw.request(node.raw.frame(0xA4, 0x1000, 0, bytes([0x10, 5])))
    assert a is not None and a[0] & 0xE3 == 0x43 and a[1:4] == bytes([0x00, 0x10, 0x00]), a


@pytest.mark.parametrize("crc", [True, False], ids=["crc", "no_crc"])
def test_block_upload_by_hand(node, crc):
    """Sub-blocks of 2 segments; with cc = 1 the CRC checked."""
    raw, text = node.raw, node.od[0x1008].default.encode()
    a = raw.request(raw.frame(0xA4 if crc else 0xA0, 0x1008, 0, bytes([2, 0])))
    assert a is not None and a[0] & 0xE0 == 0xC0 and u32(a[4:]) == len(text), a
    got = b""
    mark = node.rec.mark()
    raw.send(bytes([0xA3]) + bytes(7))
    while True:
        segs = raw.responses(mark, 2 if len(got) + 14 < len(text) else 1)
        seq = 0
        for s in segs:
            seq = s[0] & 0x7F
            got += s[1:8]
            if s[0] & 0x80:
                break
        mark = node.rec.mark()
        raw.send(bytes([0xA2, seq, 2]) + bytes(5))
        if segs[-1][0] & 0x80:
            break
    end = raw.responses(mark, 1)[0]
    assert end[0] & 0xE3 == 0xC1, end
    unused = (end[0] >> 2) & 7
    got = got[:len(got) - unused]
    assert got == text
    if crc:
        assert struct.unpack_from("<H", end, 1)[0] == crc16(text)
    mark = node.rec.mark()
    raw.send(bytes([0xA1]) + bytes(7))
    assert not raw.responses(mark, 1, timeout=0.2), "an answer to the end response"


def test_expedited_download_with_and_without_size(node):
    sdo, raw = node.node.sdo, node.raw
    sdo.download(CYCLE, 0, struct.pack("<I", 12345))
    assert u32(sdo.upload(CYCLE, 0)) == 12345
    a = raw.request(raw.frame(0x22, CYCLE, 0, struct.pack("<I", 777)))  # e = 1, s = 0
    assert a is not None and a[0] == 0x60, a
    assert u32(sdo.upload(CYCLE, 0)) == 777
    assert node.raw.download_expedited(0x1017, 0, struct.pack("<H", 250)) == 0
    assert node.node.sdo[0x1017].raw == 250


def test_segmented_download(node):
    node.node.sdo.download(CYCLE, 0, struct.pack("<I", 0xA5A55A5A), force_segment=True)
    assert u32(node.node.sdo.upload(CYCLE, 0)) == 0xA5A55A5A


def test_segmented_download_by_hand(node):
    raw = node.raw
    a = raw.request(raw.frame(0x21, CYCLE, 0, struct.pack("<I", 4)))
    assert a is not None and a[0] == 0x60, a
    s = raw.request(bytes([0x00 | (3 << 1) | 1]) + bytes([1, 2, 3, 4, 0, 0, 0]))
    assert s is not None and s[0] == 0x20, s
    assert u32(node.node.sdo.upload(CYCLE, 0)) == 0x04030201


@pytest.mark.parametrize("crc", [True, False], ids=["crc", "no_crc"])
def test_block_download(node, crc):
    with node.node.sdo.open(CYCLE, 0, "wb", size=4, block_transfer=True, request_crc_support=crc) as f:
        f.write(struct.pack("<I", 0x11223344))
    assert u32(node.node.sdo.upload(CYCLE, 0)) == 0x11223344


def test_sdo_in_operational(node):
    node.nmt(NMT_START)
    node.rec.wait(node.heartbeat_id, 0.3, node.rec.mark())
    assert node.node.sdo.upload(0x1008, 0).decode() == node.od[0x1008].default
    node.node.sdo.download(CYCLE, 0, struct.pack("<I", 99))
    assert u32(node.node.sdo.upload(CYCLE, 0)) == 99


def test_many_requests_in_a_row(node):
    """500 requests back to back, each answered correctly."""
    for i in range(500):
        node.node.sdo.download(CYCLE, 0, struct.pack("<I", i))
        assert u32(node.node.sdo.upload(CYCLE, 0)) == i
