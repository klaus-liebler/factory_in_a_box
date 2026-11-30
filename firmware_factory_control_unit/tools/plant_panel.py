"""The plant panel of the emulated FCU revision 3 (tools/run-renode-fcu.py --plant): a page in the
browser that shows the actuators as the emulated hardware sees them and sets the sensors. No physics:
the sensors are what the user sets, the actuators what the firmware drives.

  actuators  valves and vacuum pump (GPIO outputs), conveyor and compressor (TIM4 PWM duty), the two
             stepper axes (position from the TMC2209 model: STEP/DIR and VACTUAL, end stop, enable),
             the WS2812 strip and single LED (decoded from the firmware's DMA buffers), LED_INFO
  sensors    light barriers 1/2, GPIO 1/2, pressure (ADC1 INP18), CPU temperature (ADC3), load cell
             (HX711), ToF 1-3 (VL53L0X), colour sensor (TCS34725), supply voltage and current (INA226),
             power good

Everything goes through the Renode monitor (one socket, one command at a time). The models are rto5s'
(emulation/renode, fcu_rev3.repl); the firmware is unchanged.
"""
from __future__ import annotations

import json
import re
import socket
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PAGE = Path(__file__).resolve().parent / "plant" / "index.html"
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")

# GPIO ports of the STM32H743 (RM0433): base + 0x14 = ODR
GPIO_BASE = {p: 0x58020000 + 0x400 * i for i, p in enumerate("ABCDEFGHIJK")}
TIM4 = 0x40000800  # CR1 0x00, CCER 0x20, ARR 0x2C, CCR3 0x3C, CCR4 0x40

# actuators on GPIO outputs (revision 3: src/hal/rev3/pins.hpp): key -> (port, pin, active high)
OUTPUTS = {
    "valve1": ("D", 10, True), "valve2": ("E", 11, True), "valve3": ("A", 3, True),
    "vacuum_valve": ("C", 10, True), "vacuum_pump": ("B", 7, True), "led_info": ("E", 1, False),
}

# sensor settings: key -> (default, monitor commands for a value)
TS_CAL1, TS_CAL2 = 12000, 15600  # fcu_rev3.resc writes them into the system memory (30 / 110 degrees)


# CH224Q status register 0x09 for the charger choices of the panel (datasheet CH224DS1 5.2.3)
PD_PROTOCOLS = {"pd": 0x08, "pd_epr": 0x18 | 0x20, "qc3": 0x04, "qc2": 0x02, "bc": 0x01, "none": 0x00}


def _temperature_raw(celsius: float) -> int:
    return int(round(TS_CAL1 + (celsius - 30) * (TS_CAL2 - TS_CAL1) / 80))


SENSORS = {
    "barrier1": (False, lambda v: [f"sysbus.gpioPortB OnGPIO 10 {'false' if v else 'true'}"]),  # NPN: low = interrupted
    "barrier2": (False, lambda v: [f"sysbus.gpioPortD OnGPIO 11 {'false' if v else 'true'}"]),
    "gpio1": (False, lambda v: [f"sysbus.gpioPortE OnGPIO 2 {'true' if v else 'false'}"]),
    "gpio2": (False, lambda v: [f"sysbus.gpioPortE OnGPIO 3 {'true' if v else 'false'}"]),
    "power_good": (True, lambda v: [f"sysbus.gpioPortA OnGPIO 10 {'true' if v else 'false'}"]),
    "pressure": (1024, lambda v: [f"sysbus.adc12 SetInput 0 18 {int(v) << 4}"]),          # 12-bit raw as the register shows it
    "cpu_temp": (35.0, lambda v: [f"sysbus.adc3 SetInput 0 18 {_temperature_raw(float(v))}"]),
    "scale": (0, lambda v: [f"sysbus.gpioPortC.hx711 ChannelA {int(v)}"]),
    "tof1": (100, lambda v: [f"sysbus.i2c1.tof1 DistanceMillimeters {int(v)}"]),
    "tof2": (200, lambda v: [f"sysbus.i2c4.tof2 DistanceMillimeters {int(v)}"]),
    "tof3": (300, lambda v: [f"sysbus.i2c3.tof3 DistanceMillimeters {int(v)}"]),
    "color": ("#ff8040", lambda v: _color_commands(str(v))),
    "supply_mv": (24000, lambda v: [f"sysbus.i2c3.ina226 BusMillivolts {int(v)}"]),
    "current_ma": (500, lambda v: [f"sysbus.i2c3.ina226 ShuntMicrovolts {int(v) * 2}"]),  # 2 mOhm shunt
    # the USB charger at the CH224Q (its status register 0x09 and the PD contract's current)
    "pd_protocol": ("pd", lambda v: [f"sysbus.i2c3.usbpd Status {PD_PROTOCOLS.get(str(v), 0)}"]),
    "pd_current_ma": (3000, lambda v: [f"sysbus.i2c3.usbpd CurrentMilliamps {int(v)}"]),
}


def _color_commands(hex_rgb: str) -> list[str]:
    """The colour sensor's counts for a colour (#rrggbb): channel = 8 x value, clear = their sum."""
    r, g, b = (int(hex_rgb[i:i + 2], 16) * 8 for i in (1, 3, 5))
    return [f"sysbus.i2c1.color Red {r}", f"sysbus.i2c1.color Green {g}", f"sysbus.i2c1.color Blue {b}",
            f"sysbus.i2c1.color Clear {r + g + b}"]


class Monitor:
    """The Renode monitor over its telnet port: one command at a time, its answer as text."""

    def __init__(self, port: int, prompt: str = "fcu_rev3"):
        self.port, self.prompt = port, prompt
        self.lock = threading.Lock()
        self.sock: socket.socket | None = None

    def connect(self, timeout: float = 300) -> None:
        end = time.monotonic() + timeout
        while True:
            try:
                self.sock = socket.create_connection(("127.0.0.1", self.port), timeout=2)
                self.sock.settimeout(0.2)
                break
            except OSError:
                if time.monotonic() > end:
                    raise
                time.sleep(0.5)
        self.command(f"mach set \"{self.prompt}\"")

    def command(self, c: str) -> str:
        with self.lock:
            assert self.sock
            self.sock.sendall(c.encode() + b"\n")
            buf = ""
            end = time.monotonic() + 5
            while time.monotonic() < end:
                try:
                    buf += self.sock.recv(65536).decode(errors="replace")
                except socket.timeout:
                    pass
                clean = ANSI.sub("", buf)
                at = clean.rfind(c)
                if at >= 0 and re.search(rf"\({self.prompt}\)\s*$", clean[at + len(c):]):
                    return clean[at + len(c):].replace(f"({self.prompt})", "").strip()
            return ""

    def number(self, c: str) -> int | None:
        m = re.search(r"0x([0-9A-Fa-f]+)", self.command(c))
        return int(m.group(1), 16) if m else None

    def flag(self, c: str) -> bool:
        return self.command(c).strip().lower() == "true"

    def read_bytes(self, address: int, count: int) -> bytes:
        return bytes(int(x, 16) for x in re.findall(r"0x([0-9A-Fa-f]{2})", self.command(f"sysbus ReadBytes {address:#x} {count}")))


def _symbol(elf: Path, name: str) -> int | None:
    """Address of a data symbol (demangled name contains `name`) of the firmware."""
    out = subprocess.run(["C:/opt/msys64/ucrt64/bin/arm-none-eabi-nm.exe", "-C", str(elf)], capture_output=True, text=True).stdout
    for line in out.splitlines():
        if line.endswith(name):
            return int(line.split()[0], 16)
    return None


def _decode_ws2812(raw: bytes, leds: int) -> list[str]:
    """Colours (#rrggbb) from the DMA buffer of compare values: per bit 'zero' (35 %) or 'one' (70 %) of
    the 250-tick period (TIM15 at 200 MHz, 800 kbit/s), GRB, MSB first (rto5s ws2812_encode)."""
    slots = [raw[i] | raw[i + 1] << 8 for i in range(0, len(raw) - 1, 2)]
    colours = []
    for led in range(leds):
        bits = slots[led * 24:(led + 1) * 24]
        if len(bits) < 24:
            break
        value = 0
        for s in bits:
            value = value << 1 | (1 if s > 131 else 0)
        g, r, b = value >> 16 & 0xFF, value >> 8 & 0xFF, value & 0xFF
        colours.append(f"#{r:02x}{g:02x}{b:02x}")
    return colours


class Plant:
    """Polls the actuators, keeps the sensor settings, and the firmware's console lines."""

    def __init__(self, monitor: Monitor, elf: Path):
        self.mon = monitor
        self.elf = elf
        self.sensors = {k: d for k, (d, _) in SENSORS.items()}
        self.state: dict = {"ready": False}
        self.console: deque[str] = deque(maxlen=200)
        self.strip_at = _symbol(elf, "strip_slots")
        self.single_at = _symbol(elf, "single_slots")
        self.positions: dict[int, list[tuple[float, int]]] = {0: [], 1: []}

    def apply_defaults(self) -> None:
        for key, value in self.sensors.items():
            self.set(key, value)

    def set(self, key: str, value) -> bool:
        if key not in SENSORS:
            return False
        for c in SENSORS[key][1](value):
            self.mon.command(c)
        self.sensors[key] = value
        return True

    def poll(self) -> None:
        m = self.mon
        odr = {p: m.number(f"sysbus ReadDoubleWord {GPIO_BASE[p] + 0x14:#x}") or 0 for p in "ABCDE"}
        outputs = {k: bool(odr[p] >> pin & 1) == high for k, (p, pin, high) in OUTPUTS.items()}
        cr1, ccer, arr = (m.number(f"sysbus ReadDoubleWord {TIM4 + o:#x}") or 0 for o in (0x00, 0x20, 0x2C))
        ccr3, ccr4 = (m.number(f"sysbus ReadDoubleWord {TIM4 + o:#x}") or 0 for o in (0x3C, 0x40))

        def duty(ccr: int, enable_bit: int) -> float:
            return min(1.0, ccr / (arr + 1)) if cr1 & 1 and ccer & enable_bit and arr else 0.0

        axes = []
        now = time.monotonic()
        enabled = m.flag("sysbus.gpioPortD.tmc Enabled")
        for i in (0, 1):
            pos = m.number(f"sysbus.gpioPortD.tmc Position {i}") or 0
            if pos >= 1 << 31:
                pos -= 1 << 32
            hist = self.positions[i]
            hist.append((now, pos))
            while hist and now - hist[0][0] > 1.0:
                hist.pop(0)
            moving = len(hist) > 1 and hist[0][1] != hist[-1][1]
            axes.append({"position": pos, "end_stop": m.flag(f"sysbus.gpioPortD.tmc AtEndStop {i}"),
                         "microsteps": m.number(f"sysbus.gpioPortD.tmc Microsteps {i}") or 16, "moving": moving})
        strip = _decode_ws2812(m.read_bytes(self.strip_at, 8 * 48), 8) if self.strip_at else []
        single = _decode_ws2812(m.read_bytes(self.single_at, 48), 1) if self.single_at else []
        self.state = {"ready": True, "outputs": outputs, "conveyor": duty(ccr3, 1 << 8), "compressor": duty(ccr4, 1 << 12),
                      "axes": axes, "drivers_enabled": enabled, "strip": strip, "single": single,
                      "sensors": self.sensors, "console": list(self.console)[-60:], "time": time.time()}

    def run(self, stop: threading.Event) -> None:
        while not stop.is_set():
            try:
                self.poll()
            except (OSError, ValueError) as e:
                self.state = {"ready": False, "error": str(e), "console": list(self.console)[-60:]}
            stop.wait(0.3)


def serve(plant: Plant, port: int, stop: threading.Event) -> ThreadingHTTPServer:
    """The panel's HTTP server on 127.0.0.1:port: / the page, GET /api/state, POST /api/set {key, value}."""

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):  # quiet
            pass

        def _send(self, code: int, body: bytes, kind: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
            elif self.path == "/api/state":
                self._send(200, json.dumps(plant.state).encode(), "application/json")
            else:
                self._send(404, b"not found", "text/plain")

        def do_POST(self):
            if self.path != "/api/set":
                self._send(404, b"not found", "text/plain")
                return
            try:
                q = json.loads(self.rfile.read(int(self.headers.get("Content-Length", "0"))) or b"{}")
                ok = plant.set(str(q.get("key")), q.get("value"))
            except (ValueError, OSError) as e:
                self._send(400, json.dumps({"ok": False, "error": str(e)}).encode(), "application/json")
                return
            self._send(200 if ok else 400, json.dumps({"ok": ok}).encode(), "application/json")

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    threading.Thread(target=lambda: (stop.wait(), server.shutdown()), daemon=True).start()
    return server
