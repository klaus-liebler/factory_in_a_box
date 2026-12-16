"""Fixtures and options of the FCU's CANopen test suite (README.md); the test areas in the manner of the
CANopen conformance test plan CiA 310-1, test IDs and the test protocol (--report)."""
from __future__ import annotations

import datetime
import hashlib
import pathlib
import struct
import time

import can
import canopen
import pytest

from fcu_can import (NMT_RESET_COMM, STATE_BOOTUP, IutBus, LOAD, RawSdo, Recorder)

HERE = pathlib.Path(__file__).resolve().parent
FCU_DIR = HERE.parent.parent

# The test areas. A1-A9 follow what CiA names as the scope of its conformance test tool for CiA 301
# (CiA 310-1 "lower test" of an NMT slave: EDS, object dictionary against the EDS, the services, NMT,
# error control, store/restore); the test plan itself is for CiA members, so the areas, not its test
# cases, are taken over. B1 goes beyond it.
AREAS = {
    "A1": "EDS-Pruefung (CiA 306)",
    "A2": "Objektverzeichnis gegen EDS",
    "A3": "NMT-Zustandsmaschine",
    "A4": "Fehlerueberwachung (Heartbeat)",
    "A5": "SDO",
    "A6": "PDO",
    "A7": "SYNC",
    "A8": "EMCY",
    "A9": "Speichern und Laden",
    "B1": "Robustheit und Dauerlast (ueber CiA 310-1 hinaus)",
}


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
    g.addoption("--report", default=None, help="write the test protocol (Markdown) to this file")


def pytest_configure(config):
    for m in ("hardware: needs the real board (skipped with --iut-exe)",
              "outputs: switches outputs of the FCU (needs --allow-outputs)",
              "soak: long-running load test (needs --soak-minutes)",
              "iut: needs the FCU's slave on the PC (--iut-exe)",
              "area(id): the test area (A1-A9 after CiA 310-1, B1 beyond)"):
        config.addinivalue_line("markers", m)
    config.stash[RESULTS] = {}
    config.stash[DEVICE] = {}


RESULTS = pytest.StashKey[dict]()
DEVICE = pytest.StashKey[dict]()


def area_of(item) -> str:
    m = item.get_closest_marker("area")
    return m.args[0] if m else "B1"


def pytest_collection_modifyitems(config, items):
    iut = config.getoption("--iut-exe") is not None
    items.sort(key=lambda i: area_of(i))  # stable: within an area the order of the files
    counters: dict[str, int] = {}
    for item in items:
        a = area_of(item)
        assert a in AREAS, f"{item.nodeid}: unknown area {a}"
        counters[a] = counters.get(a, 0) + 1
        item.user_properties.append(("test_id", f"{a}.{counters[a]:02d}"))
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
    dev = pytestconfig.stash[DEVICE]
    dev["Geraetename (1008h)"] = f.node.sdo.upload(0x1008, 0).decode(errors="replace")
    dev["Hardware-Version (1009h)"] = f.node.sdo.upload(0x1009, 0).decode(errors="replace")
    dev["Software-Version (100Ah)"] = f.node.sdo.upload(0x100A, 0).decode(errors="replace")
    ident = [struct.unpack("<I", f.node.sdo.upload(0x1018, s))[0] for s in (1, 2, 3, 4)]
    dev["Identitaet (1018h)"] = "Hersteller {:#010x}, Produkt {:#010x}, Revision {:#010x}, Seriennummer {:#010x}".format(*ident)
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


# ---- the test protocol ----------------------------------------------------------------------------------
def test_id(item_or_report) -> str:
    return dict(item_or_report.user_properties).get("test_id", "?")


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    rep = outcome.get_result()
    doc = " ".join((item.function.__doc__ or "").strip().split("\n\n")[0].split()) if hasattr(item, "function") else ""
    results = item.config.stash[RESULTS]
    entry = results.setdefault(item.nodeid, {"id": test_id(item), "area": area_of(item), "name": item.name,
                                             "doc": doc, "result": "passed", "detail": ""})
    if rep.when == "call" or rep.outcome != "passed":
        if hasattr(rep, "wasxfail"):
            entry["result"], entry["detail"] = ("xfailed" if rep.skipped else "xpassed"), rep.wasxfail
        elif rep.skipped:
            entry["result"] = "skipped"
            entry["detail"] = rep.longrepr[2] if isinstance(rep.longrepr, tuple) else ""
        elif rep.failed:
            entry["result"] = "failed" if rep.when == "call" else "error"
            entry["detail"] = str(rep.longrepr.reprcrash.message if hasattr(rep.longrepr, "reprcrash") else "")[:200]


VERDICT = {"passed": "bestanden", "failed": "NICHT bestanden", "error": "Fehler", "skipped": "nicht ausgefuehrt",
           "xfailed": "bekannter Befund", "xpassed": "Befund behoben?"}


def pytest_terminal_summary(terminalreporter, config):
    results = list(config.stash[RESULTS].values())
    if not results:
        return
    tr = terminalreporter
    tr.section("CANopen test areas (in the manner of CiA 310-1)")
    for a, title in AREAS.items():
        rs = [r for r in results if r["area"] == a]
        if rs:
            count = {k: sum(1 for r in rs if r["result"] == k) for k in VERDICT}
            tr.write_line(f"{a} {title:<52} " + ", ".join(f"{v} {k}" for k, v in count.items() if v))
    path = config.getoption("--report")
    if path:
        write_report(pathlib.Path(path), config, results)
        tr.write_line(f"test protocol: {path}")


def write_report(path: pathlib.Path, config, results: list[dict]) -> None:
    eds = pathlib.Path(config.getoption("--eds"))
    dev = config.stash[DEVICE]
    target = (f"FCU-Slave am PC ({config.getoption('--iut-exe')})" if config.getoption("--iut-exe") else
              f"{config.getoption('--interface')} {config.getoption('--channel')}, {config.getoption('--bitrate')} bit/s")
    lines = [
        "# Pruefprotokoll CANopen (in Anlehnung an CiA 310-1)", "",
        f"- Datum: {datetime.datetime.now():%d.%m.%Y %H:%M}",
        f"- Pruefling: Knoten {config.getoption('--node'):#04x}, {target}",
        f"- EDS: {eds.name}, SHA-256 {hashlib.sha256(eds.read_bytes()).hexdigest()[:16]}",
    ]
    for k, v in dev.items():
        lines.append(f"- {k}: {v}")
    lines += ["- Optionen: " + ", ".join(f"{o} {config.getoption(o)}" for o in ("--allow-outputs", "--soak-minutes")), ""]
    lines += ["| Bereich | bestanden | nicht bestanden | nicht ausgefuehrt | bekannte Befunde |", "|---|---|---|---|---|"]
    for a, title in AREAS.items():
        rs = [r for r in results if r["area"] == a]
        if rs:
            c = lambda *ks: sum(1 for r in rs if r["result"] in ks)  # noqa: E731
            lines.append(f"| {a} {title} | {c('passed')} | {c('failed', 'error', 'xpassed')} | {c('skipped')} | {c('xfailed')} |")
    for a, title in AREAS.items():
        rs = sorted((r for r in results if r["area"] == a), key=lambda r: r["id"])
        if not rs:
            continue
        lines += ["", f"## {a} {title}", "", "| ID | Pruefung | Ergebnis | Bemerkung |", "|---|---|---|---|"]
        for r in rs:
            what = (r["doc"] or r["name"]).replace("|", "/")
            lines.append(f"| {r['id']} | {r['name']}: {what} | {VERDICT[r['result']]} | {r['detail'].replace('|', '/')} |")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
