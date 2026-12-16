"""SDO server, error cases with raw frames: abort codes, wrong toggle bits, wrong lengths, lost and
repeated block segments, wrong CRC, timeouts, client aborts. After each, the server serves again."""
from __future__ import annotations

import struct
import time

import pytest

from fcu_can import Abort, NMT_PRE_OP, NMT_START, crc16

CYCLE = 0x1006


def u32(b: bytes) -> int:
    return struct.unpack("<I", b)[0]


def still_serves(node) -> None:
    assert u32(node.node.sdo.upload(0x1018, 2)) == node.od.device_information.product_number


@pytest.mark.parametrize("index,sub,data,code", [
    (0x5FFF, 0, b"\0\0\0\0", Abort.NO_OBJECT),
    (0x1018, 9, b"\0\0\0\0", Abort.NO_SUBINDEX),
    (0x1000, 0, b"\0\0\0\0", Abort.READ_ONLY),
    (0x1018, 1, b"\0\0\0\0", Abort.READ_ONLY),
    (0x1017, 0, b"\0\0\0\0", Abort.TOO_LONG),       # u16 with 4 bytes
    (0x1017, 0, b"\0", Abort.TOO_SHORT),
    (CYCLE, 0, b"\0\0", Abort.TOO_SHORT),
    (0x1010, 1, b"evas", Abort.NOT_STORED),          # not "save"
    (0x1011, 1, b"daol", Abort.NOT_STORED),          # not "load"
    (0x1029, 1, b"\x03", Abort.VALUE_RANGE),
    (0x1005, 0, struct.pack("<I", 0x40000080), Abort.VALUE_RANGE),  # SYNC producer: not supported
    (0x1003, 0, b"\x01", Abort.VALUE_RANGE),         # only 0 clears the history
    (0x1800, 1, struct.pack("<I", 0x0000_0601), Abort.VALUE_RANGE),  # restricted COB-ID / changed while valid
    (0x1800, 2, b"\xF5", Abort.VALUE_RANGE),         # RTR-only transmission type
    (0x1A00, 1, struct.pack("<I", 0x60000110), Abort.UNSUPPORTED_ACCESS),  # mapping of a valid PDO
], ids=lambda v: f"{v:x}" if isinstance(v, int) else None)
def test_download_aborts(node, index, sub, data, code):
    assert node.raw.download_expedited(index, sub, data) == code
    still_serves(node)


def test_upload_aborts(node):
    assert node.raw.upload(0x5FFF, 0) == Abort.NO_OBJECT
    assert node.raw.upload(0x1018, 0x55) == Abort.NO_SUBINDEX
    still_serves(node)


def test_abort_frame_names_index_and_sub_index(node):
    a = node.raw.request(node.raw.frame(0x40, 0x5ABC, 0x12))
    assert a is not None and a[:4] == bytes([0x80, 0xBC, 0x5A, 0x12]), a


def test_unknown_command_specifier(node):
    a = node.raw.request(node.raw.frame(0xE0, 0x1000, 0))  # ccs 7
    assert node.raw.abort_code(a) == Abort.COMMAND
    still_serves(node)


@pytest.mark.parametrize("cmd", [0x60, 0x70, 0x00, 0x10], ids=["upload_seg", "upload_seg_t1", "download_seg", "download_seg_t1"])
def test_segment_without_transfer(node, cmd):
    a = node.raw.request(bytes([cmd]) + bytes(7))
    assert node.raw.abort_code(a) == Abort.COMMAND
    still_serves(node)


def test_upload_wrong_toggle(node):
    raw = node.raw
    assert raw.request(raw.frame(0x40, 0x1008, 0))[0] == 0x41
    assert raw.request(bytes([0x60]) + bytes(7))[0] >> 5 == 0
    a = raw.request(bytes([0x60]) + bytes(7))  # toggle 0 again
    assert raw.abort_code(a) == Abort.TOGGLE
    still_serves(node)


def test_download_wrong_toggle(node):
    raw = node.raw
    assert raw.request(raw.frame(0x21, CYCLE, 0, struct.pack("<I", 4)))[0] == 0x60
    a = raw.request(bytes([0x10 | (3 << 1) | 1, 1, 2, 3, 4, 0, 0, 0]))  # toggle 1 first
    assert raw.abort_code(a) == Abort.TOGGLE
    still_serves(node)


@pytest.mark.parametrize("bytes_sent,code", [(2, Abort.TOO_SHORT), (6, Abort.TOO_LONG)])
def test_download_length_differs_from_the_initiate(node, bytes_sent, code):
    raw = node.raw
    node.node.sdo.download(CYCLE, 0, struct.pack("<I", 4711))
    assert raw.request(raw.frame(0x21, CYCLE, 0, struct.pack("<I", 4)))[0] == 0x60
    a = raw.request(bytes([((7 - bytes_sent) << 1) | 1]) + bytes(range(1, 8)))
    assert raw.abort_code(a) == code
    assert u32(node.node.sdo.upload(CYCLE, 0)) == 4711  # nothing written


def test_initiate_with_wrong_size(node):
    a = node.raw.request(node.raw.frame(0x21, CYCLE, 0, struct.pack("<I", 9)))
    assert node.raw.abort_code(a) == Abort.TOO_LONG


def test_server_aborts_a_stalled_transfer(node):
    """A segmented upload that the client leaves: the server aborts with 05040000 after its timeout
    (1 s), on its own."""
    raw = node.raw
    mark = node.rec.mark()
    assert raw.request(raw.frame(0x40, 0x1008, 0))[0] == 0x41
    late = node.rec.wait(raw.tx_id, 2.0, mark + 1, lambda m: m.data[0] == 0x80)
    assert late is not None and raw.abort_code(bytes(late.data)) == Abort.TIMEOUT, late
    a = raw.request(bytes([0x60]) + bytes(7))  # too late: no transfer any more
    assert raw.abort_code(a) == Abort.COMMAND
    still_serves(node)


def test_client_abort_ends_the_transfer_silently(node):
    raw = node.raw
    assert raw.request(raw.frame(0x40, 0x1008, 0))[0] == 0x41
    assert raw.request(raw.frame(0x80, 0x1008, 0, struct.pack("<I", Abort.TIMEOUT)), timeout=0.2) is None
    a = raw.request(bytes([0x60]) + bytes(7))
    assert raw.abort_code(a) == Abort.COMMAND
    still_serves(node)


def test_new_initiate_replaces_a_running_transfer(node):
    raw = node.raw
    assert raw.request(raw.frame(0x40, 0x1008, 0))[0] == 0x41
    assert raw.upload(0x1000, 0) == bytes(4)  # expedited, while the segmented one was open


def test_short_sdo_frames_are_ignored(node):
    for n in range(8):
        node.network.send_message(node.raw.rx_id, bytes([0x40, 0x00, 0x10, 0x00, 0, 0, 0, 0])[:n])
    assert not node.rec.collect(node.raw.tx_id, 0.3), "an answer to an SDO frame shorter than 8 bytes"
    still_serves(node)


# ---- block transfers -----------------------------------------------------------------------------
def block_download_initiate(node, size: int = 4, crc: bool = True) -> int:
    a = node.raw.request(node.raw.frame(0xC6 if crc else 0xC2, CYCLE, 0, struct.pack("<I", size)))
    assert a is not None and a[0] & 0xE3 == 0xA0, a
    return a[4]  # the server's sub-block size


def test_block_download_wrong_crc(node):
    node.node.sdo.download(CYCLE, 0, struct.pack("<I", 4711))
    block_download_initiate(node)
    a = node.raw.request(bytes([0x81, 1, 2, 3, 4, 0, 0, 0]))
    assert a is not None and a[0] == 0xA2 and a[1] == 1, a
    a = node.raw.request(bytes([0xC1 | (3 << 2)]) + struct.pack("<H", crc16(bytes([1, 2, 3, 4])) ^ 1) + bytes(5))
    assert node.raw.abort_code(a) == Abort.CRC
    assert u32(node.node.sdo.upload(CYCLE, 0)) == 4711


def test_block_download_lost_segment_is_repeated(node):
    """The first segment lost: the server acknowledges 0 segments, the client repeats."""
    block_download_initiate(node)
    a = node.raw.request(bytes([0x82, 9, 9, 9, 9, 9, 9, 9]))  # seq 2 (last) without seq 1
    assert a is not None and a[0] == 0xA2 and a[1] == 0, a
    a = node.raw.request(bytes([0x81, 5, 6, 7, 8, 0, 0, 0]))
    assert a is not None and a[0] == 0xA2 and a[1] == 1, a
    a = node.raw.request(bytes([0xC1 | (3 << 2)]) + struct.pack("<H", crc16(bytes([5, 6, 7, 8]))) + bytes(5))
    assert a is not None and a[0] == 0xA1, a
    assert node.node.sdo.upload(CYCLE, 0) == bytes([5, 6, 7, 8])


def test_block_download_too_much(node):
    block_download_initiate(node)
    node.raw.request(bytes([0x81, 1, 2, 3, 4, 5, 6, 7]))  # 7 bytes, the end says 0 unused
    a = node.raw.request(bytes([0xC1]) + struct.pack("<H", 0) + bytes(5))
    assert node.raw.abort_code(a) == Abort.TOO_LONG
    still_serves(node)


def test_block_download_end_without_transfer(node):
    a = node.raw.request(bytes([0xC1]) + bytes(7))
    assert node.raw.abort_code(a) == Abort.COMMAND


@pytest.mark.parametrize("blksize", [0, 128])
def test_block_upload_invalid_block_size(node, blksize):
    a = node.raw.request(node.raw.frame(0xA4, 0x1008, 0, bytes([blksize, 0])))
    assert node.raw.abort_code(a) == Abort.BLOCK_SIZE
    still_serves(node)


def start_block_upload(node, blksize: int = 127) -> int:
    a = node.raw.request(node.raw.frame(0xA4, 0x1008, 0, bytes([blksize, 0])))
    assert a is not None and a[0] & 0xE0 == 0xC0, a
    return u32(a[4:])


def test_block_upload_acknowledge_fewer_repeats(node):
    """1008h in one sub-block; the client acknowledges only the first segment: the server sends the
    rest again, numbered from 1."""
    text = node.od[0x1008].default.encode()
    size = start_block_upload(node)
    segs = (size + 6) // 7
    assert segs >= 3, "1008h is long enough for three segments"
    mark = node.rec.mark()
    node.raw.send(bytes([0xA3]) + bytes(7))
    first = node.raw.responses(mark, segs)
    assert [s[0] & 0x7F for s in first] == list(range(1, segs + 1)) and first[-1][0] & 0x80, first
    mark = node.rec.mark()
    node.raw.send(bytes([0xA2, 1, 127]) + bytes(5))
    again = node.raw.responses(mark, segs - 1)
    assert [s[0] & 0x7F for s in again] == list(range(1, segs)), again
    data = first[0][1:8] + b"".join(s[1:8] for s in again)
    mark = node.rec.mark()
    node.raw.send(bytes([0xA2, segs - 1, 127]) + bytes(5))
    end = node.raw.responses(mark, 1)[0]
    unused = (end[0] >> 2) & 7
    assert data[:len(data) - unused] == text
    node.raw.send(bytes([0xA1]) + bytes(7))
    still_serves(node)


def test_block_upload_acknowledge_too_many(node):
    size = start_block_upload(node)
    mark = node.rec.mark()
    node.raw.send(bytes([0xA3]) + bytes(7))
    node.raw.responses(mark, (size + 6) // 7)
    a = node.raw.request(bytes([0xA2, 99, 127]) + bytes(5))
    assert node.raw.abort_code(a) == Abort.SEQUENCE
    still_serves(node)


def test_block_upload_start_twice(node):
    start_block_upload(node, 1)
    mark = node.rec.mark()
    node.raw.send(bytes([0xA3]) + bytes(7))
    node.raw.responses(mark, 1)
    a = node.raw.request(bytes([0xA3]) + bytes(7))
    assert node.raw.abort_code(a) == Abort.COMMAND
    still_serves(node)


# ---- access by NMT state -------------------------------------------------------------------------
def test_pdo_parameters_in_operational(node):
    """The inhibit time of a valid TPDO cannot change; in OPERATIONAL, as in PRE-OPERATIONAL."""
    node.nmt(NMT_START)
    time.sleep(0.05)
    assert node.raw.download_expedited(0x1800, 3, struct.pack("<H", 10)) == Abort.UNSUPPORTED_ACCESS
    node.nmt(NMT_PRE_OP)
    time.sleep(0.05)
    still_serves(node)
