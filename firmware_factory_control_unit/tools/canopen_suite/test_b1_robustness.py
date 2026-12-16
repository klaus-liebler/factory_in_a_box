"""B1 Robustheit (ueber CiA 310-1 hinaus): random frames on every identifier the node listens to, SDO bursts, foreign traffic at full
load, and a soak test over minutes or hours. Afterwards the node must answer correctly, keep its
heartbeat and must not have rebooted (a boot-up nobody asked for).

Without --allow-outputs the random frames never reach an output: no RPDOs, no NMT start, and SDO
downloads only into the communication area (1000h-1FFFh, restored by reset communication)."""
from __future__ import annotations

import random
import statistics
import struct
import threading
import time

import pytest

from fcu_can import NMT_RESET_COMM, NMT_RESET_NODE, NMT_START, STATE_BOOTUP
from steps import HB_MS

pytestmark = pytest.mark.area("B1")


class Fuzzer:
    def __init__(self, node, seed: int, outputs: bool):
        self.node, self.rnd, self.outputs = node, random.Random(seed), outputs
        n = node.node_id
        self.rpdo_ids = {0x200 + n, 0x300 + n, 0x400 + n, 0x500 + n}
        self.ids = [0x000, 0x080, 0x600 + n, 0x600 + n, 0x600 + n, 0x700 + (n % 127 + 1), *self.rpdo_ids,
                    0x080 + n, 0x180 + n, 0x580 + n, 0x7E5, 0x7E4]
        self.resets = 0  # NMT resets sent: each one is a boot-up we caused

    def frame(self) -> tuple[int, bytes]:
        r = self.rnd
        cob = r.choice(self.ids)
        data = bytes(r.randrange(256) for _ in range(r.choice([0, 1, 2, 7, 8, 8, 8, 8])))
        if cob == 0 and len(data) >= 2 and r.random() < 0.5:
            data = bytes([r.choice([0x01, 0x02, 0x80, 0x81, 0x82]), r.choice([0, self.node.node_id])])
        if cob == 0x600 + self.node.node_id and len(data) == 8 and r.random() < 0.7:
            # mostly plausible requests: a known command specifier, an index the node has
            cmd = r.choice([0x40, 0x23, 0x2B, 0x2F, 0x21, 0x60, 0x70, 0x00, 0x10, 0xA4, 0xA0, 0xA3, 0xA2, 0xC6, 0xC1, 0x80])
            index = r.choice(list(self.node.od.keys()))
            data = bytes([cmd, index & 0xFF, index >> 8, r.randrange(10)]) + data[4:]
        return cob, data

    def allowed(self, cob: int, data: bytes) -> bool:
        if self.outputs:
            return True
        if cob in self.rpdo_ids:
            return False
        if cob == 0 and data[:1] == bytes([NMT_START]):
            return False
        if cob == 0x600 + self.node.node_id and len(data) == 8 and (data[0] >> 5) in (1, 6):
            index = data[1] | data[2] << 8
            return 0x1000 <= index < 0x2000 and index not in (0x1010, 0x1011)
        return True

    def run(self, count: int, gap: float = 0.0) -> None:
        sent = 0
        while sent < count:
            cob, data = self.frame()
            if not self.allowed(cob, data):
                continue
            if cob == 0 and len(data) >= 2 and data[0] in (NMT_RESET_NODE, NMT_RESET_COMM) and data[1] in (0, self.node.node_id):
                self.resets += 1
            self.node.network.send_message(cob, data)
            sent += 1
            if gap:
                time.sleep(gap)


def boot_ups(node, mark: int) -> int:
    return sum(1 for m in node.rec.since(mark, node.heartbeat_id) if bytes(m.data) == bytes([STATE_BOOTUP]))


def healthy(node, mark: int, resets: int) -> None:
    """Back to defaults; the node answers, its heartbeat runs, and it booted only when told to."""
    node.reset_communication()
    resets += 1
    assert struct.unpack("<I", node.node.sdo.upload(0x1018, 2))[0] == node.od.device_information.product_number
    assert node.node.sdo.upload(0x1008, 0).decode() == node.od[0x1008].default
    node.node.sdo[0x1017].raw = HB_MS
    assert len(node.rec.collect(node.heartbeat_id, 0.35)) >= 3
    assert boot_ups(node, mark) <= resets, f"{boot_ups(node, mark)} boot-ups, {resets} resets sent: the node restarted"


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_random_frames(node, seed, pytestconfig):
    mark = node.rec.mark()
    f = Fuzzer(node, seed, pytestconfig.getoption("--allow-outputs"))
    f.run(3000)
    time.sleep(1.2)  # a transfer left open times out
    healthy(node, mark, f.resets)


def test_sdo_burst(node):
    """64 upload requests without waiting: whatever the node answers is a correct answer, and it serves
    on afterwards."""
    mark = node.rec.mark()
    for _ in range(64):
        node.raw.send(node.raw.frame(0x40, 0x1018, 2))
    time.sleep(0.5)
    answers = node.rec.since(mark, node.raw.tx_id)
    assert answers, "no answer at all"
    for a in answers:
        assert bytes(a.data[:4]) == bytes([0x43, 0x18, 0x10, 0x02]), a
    healthy(node, mark, 0)


def test_foreign_traffic_at_full_load(node):
    """Frames for others back to back for 5 s while a master reads: every SDO answered, the heartbeat on
    time."""
    node.node.sdo[0x1017].raw = HB_MS
    stop = threading.Event()
    sent = [0]

    def flood():
        i = 0
        while not stop.is_set():
            node.network.send_message(0x7E0 + (i & 3), struct.pack("<Q", i))
            node.network.send_message(0x123, b"\x55" * 8)
            sent[0] += 2
            i += 1

    t = threading.Thread(target=flood, daemon=True)
    mark = node.rec.mark()
    t.start()
    reads, end = 0, time.monotonic() + 5
    try:
        while time.monotonic() < end:
            assert node.node.sdo[0x1018][2].raw == node.od.device_information.product_number
            reads += 1
    finally:
        stop.set()
        t.join()
    hb = [m.timestamp for m in node.rec.since(mark, node.heartbeat_id)]
    gaps = [(b - a) * 1000 for a, b in zip(hb, hb[1:])]
    assert reads > 50 and gaps and max(gaps) < 1.5 * HB_MS, (reads, sent[0], max(gaps, default=None))


@pytest.mark.hardware
def test_can_counters_count(node):
    """6032h (the region "CAN-Bus"): the FCU counts what it receives; the bus is error-free."""
    sdo = node.node.sdo
    rx0 = sdo[0x6032][2].raw
    for _ in range(20):
        sdo.upload(0x1000, 0)
    time.sleep(1.2)  # the firmware takes the counters once a second
    rx1, state = sdo[0x6032][2].raw, sdo[0x6032][5].raw
    assert rx1 - rx0 >= 20, (rx0, rx1)
    assert state == 0, f"bus state {state} (1 error passive, 2 bus-off)"


@pytest.mark.hardware
def test_bus_stays_error_free(node):
    """After all that: the FCU's CAN controller is error active (6032h:05 = 0)."""
    time.sleep(1.2)
    assert node.node.sdo[0x6032][5].raw == 0


@pytest.mark.soak
def test_soak(node, pytestconfig):
    """Rounds of random frames, SDO checks and PDO traffic in OPERATIONAL for --soak-minutes."""
    minutes = pytestconfig.getoption("--soak-minutes")
    outputs = pytestconfig.getoption("--allow-outputs")
    end = time.monotonic() + 60 * minutes
    mark = node.rec.mark()
    rounds, resets, latencies = 0, 0, []
    while time.monotonic() < end:
        f = Fuzzer(node, 1000 + rounds, outputs)
        f.run(500)
        resets += f.resets
        node.reset_communication()
        resets += 1
        node.nmt(NMT_START)
        for _ in range(50):
            t0 = time.monotonic()
            assert node.node.sdo[0x1018][2].raw == node.od.device_information.product_number
            latencies.append(time.monotonic() - t0)
        pdos = [m for m in node.rec.collect(0x180 + node.node_id, 0.5)]
        assert len(pdos) >= 3, f"round {rounds}: TPDO 1 silent in OPERATIONAL"
        rounds += 1
    healthy(node, mark, resets)
    print(f"\nsoak: {rounds} rounds, SDO latency median {statistics.median(latencies) * 1000:.1f} ms, "
          f"max {max(latencies) * 1000:.1f} ms")
