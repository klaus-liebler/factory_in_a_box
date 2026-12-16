"""Fixtures and options of the FCU's CANopen test suite (README.md)."""
from __future__ import annotations

import pathlib
import time

import can
import canopen
import pytest

from fcu_can import (NMT_RESET_COMM, STATE_BOOTUP, IutBus, LOAD, RawSdo, Recorder)

HERE = pathlib.Path(__file__).resolve().parent
FCU_DIR = HERE.parent.parent


def pytest_addoption(parser):
    g = parser.getgroup("canopen", "FCU CANopen")
    g.addoption("--interface", default="slcan", help="python-can interface (default slcan)")
    g.addoption("--channel", default="COM15", help="adapter channel (default COM15, the WeAct USB2CANFD)")
    g.addoption("--bitrate", type=int, default=500_000, help="bit rate (default 500000)")
    g.addoption("--node", type=lambda s: int(s, 0), default=0x20, help="node ID of the FCU (default 0x20)")
    g.addoption("--eds", default=str(FCU_DIR / "generated" / "FactoryControlUnit.eds"), help="the FCU's EDS")
    g.addoption("--iut-exe", default=None,
                help="instead of the bus: the FCU's slave on the PC (build/host-tests/canopen_fcu_iut.exe)")
    g.addoption("--sdo-timeout", type=float, default=0.5, help="seconds to wait for an SDO answer (default 0.5)")
    g.addoption("--allow-outputs", action="store_true",
                help="tests that switch valves and motors through RPDOs and SDO (off by default)")
    g.addoption("--soak-minutes", type=float, default=0.0, help="run the soak test that long (0: skip it)")


def pytest_configure(config):
    for m in ("hardware: needs the real board (skipped with --iut-exe)",
              "outputs: switches outputs of the FCU (needs --allow-outputs)",
              "soak: long-running load test (needs --soak-minutes)",
              "iut: needs the FCU's slave on the PC (--iut-exe)"):
        config.addinivalue_line("markers", m)


def pytest_collection_modifyitems(config, items):
    iut = config.getoption("--iut-exe") is not None
    for item in items:
        if "hardware" in item.keywords and iut:
            item.add_marker(pytest.mark.skip(reason="needs the real board"))
        if "iut" in item.keywords and not iut:
            item.add_marker(pytest.mark.skip(reason="needs --iut-exe"))
        if "outputs" in item.keywords and not config.getoption("--allow-outputs"):
            item.add_marker(pytest.mark.skip(reason="switches outputs: --allow-outputs"))
        if "soak" in item.keywords and config.getoption("--soak-minutes") <= 0:
            item.add_marker(pytest.mark.skip(reason="soak test: --soak-minutes N"))


class Fcu:
    """Everything a test needs: the network, the node with the EDS, the recorder, raw SDO."""

    def __init__(self, config, bus: can.BusABC):
        self.config = config
        self.bus = bus
        self.node_id: int = config.getoption("--node")
        self.sdo_timeout: float = config.getoption("--sdo-timeout")
        self.iut = bus if isinstance(bus, IutBus) else None
        self.network = canopen.Network(bus)
        self.rec = Recorder()
        self.network.connect()
        self.network.notifier.add_listener(self.rec)
        self.od = canopen.import_od(config.getoption("--eds"), self.node_id)
        self.node = canopen.RemoteNode(self.node_id, self.od)
        self.network.add_node(self.node)
        self.node.sdo.RESPONSE_TIMEOUT = self.sdo_timeout
        self.node.sdo.MAX_RETRIES = 0  # a lost answer is a finding, not something to hide
        self.raw = RawSdo(self.network, self.rec, self.node_id, self.sdo_timeout)

    # CiA 301 identifiers of this node
    @property
    def heartbeat_id(self) -> int:
        return 0x700 + self.node_id

    @property
    def emcy_id(self) -> int:
        return 0x80 + self.node_id

    def nmt(self, command: int, node: int | None = None) -> None:
        self.network.send_message(0, bytes([command, self.node_id if node is None else node]))

    def reset_communication(self) -> None:
        """Reset communication and wait for the boot-up: the communication parameters as after power-on
        (or as stored with 1010h), PRE-OPERATIONAL."""
        mark = self.rec.mark()
        self.nmt(NMT_RESET_COMM)
        boot = self.rec.wait(self.heartbeat_id, 2.0, mark, lambda m: bytes(m.data) == bytes([STATE_BOOTUP]))
        assert boot is not None, f"no boot-up of node {self.node_id:#x} after reset communication"
        time.sleep(0.02)

    def heartbeats(self, mark: int) -> list[int]:
        return [m.data[0] for m in self.rec.since(mark, self.heartbeat_id)]


@pytest.fixture(scope="session")
def fcu(pytestconfig):
    exe = pytestconfig.getoption("--iut-exe")
    if exe:
        bus = IutBus(exe)
    else:
        try:
            bus = can.Bus(interface=pytestconfig.getoption("--interface"), channel=pytestconfig.getoption("--channel"),
                          bitrate=pytestconfig.getoption("--bitrate"))
        except (can.CanError, OSError) as e:
            pytest.exit(f"no CAN adapter at {pytestconfig.getoption('--channel')} ({e}); without hardware: "
                        "--iut-exe build/host-tests/canopen_fcu_iut.exe", returncode=2)
    f = Fcu(pytestconfig, bus)
    try:
        f.node.sdo.upload(0x1000, 0)
    except Exception as e:  # noqa: BLE001 - every failure means: nobody answers
        f.network.disconnect()
        pytest.exit(f"node {f.node_id:#x} does not answer SDO 1000h ({type(e).__name__}: {e}): adapter, "
                    "bit rate, termination (SW3) and the FCU's power?", returncode=2)
    # a run that stopped in the middle may have left stored parameters behind
    f.node.sdo.download(0x1011, 1, LOAD.to_bytes(4, "little"))
    yield f
    try:
        f.node.sdo.download(0x1011, 1, LOAD.to_bytes(4, "little"))
        f.reset_communication()
    finally:
        f.network.disconnect()


@pytest.fixture
def node(fcu):
    """Every test starts and ends with the communication parameters of power-on, in PRE-OPERATIONAL."""
    fcu.reset_communication()
    yield fcu
    fcu.reset_communication()
