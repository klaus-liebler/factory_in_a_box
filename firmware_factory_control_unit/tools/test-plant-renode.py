#!/usr/bin/env python3
"""The plant panel of the emulated FCU revision 3 end to end (tools/run-renode-fcu.py --plant, no browser):
sensors set on the panel reach the firmware's registers (read over Modbus TCP), actuators written over Modbus
show on the panel, the axes are homed at the start. Needs the TAP adapter and the firmware of the virtual
Renode board (build/rev3-renode: python tools/renode-demo.py).

  python tools/test-plant-renode.py [--port 8097] [--elf build/rev3/firmware_factory_control_unit.elf]

Exit code 0 = pass."""
import json
import re
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

fcu = Path(__file__).resolve().parent.parent
port = int(sys.argv[sys.argv.index("--port") + 1]) if "--port" in sys.argv else 8097
sys.path.insert(0, str(fcu / "rto5s/emulation"))
import net_test  # noqa: E402

# the firmware of the virtual Renode board (tools/renode-demo.py, the builder's PipelineRenode)
elf = (Path(sys.argv[sys.argv.index("--elf") + 1]).resolve() if "--elf" in sys.argv
       else fcu / "build/rev3-renode/firmware_factory_control_unit.elf")
if not elf.exists():
    sys.exit(f"{elf} missing: python tools/renode-demo.py --seconds 1 (or the builder's PipelineRenode) first")
# the plant is the one of revision 3; whether that board has the ToF bus says its HAL
HAS_TOF_BUS = re.search(r"has_tof_bus = (true|false);", (fcu / "src/hal/rev3/peripherals.hpp").read_text(encoding="utf-8"))[1] == "true"
STATUS, POSITION = (242, 245), (240, 243)  # input registers of stepper 1 and 2 (schema/register_map/StepperStatus.cs)
STROKE = 2000 * 16  # micro steps between the end stops (fcu_rev3.repl: travelSteps)
proc = subprocess.Popen([sys.executable, "tools/run-renode-fcu.py", "--elf", str(elf), "--plant", str(port), "--no-browser", "--quiet",
                         "--seconds", "300", "--stop-on-eof"], cwd=fcu, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL)


def state():
    return json.load(urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state", timeout=5))


def set_(key, value):
    req = urllib.request.Request(f"http://127.0.0.1:{port}/api/set", data=json.dumps({"key": key, "value": value}).encode(),
                                 headers={"Content-Type": "application/json"}, method="POST")
    return json.load(urllib.request.urlopen(req, timeout=10))["ok"]


def until(probe, seconds=40):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        try:
            v = probe()
            if v:
                return v
        except OSError:
            pass
        time.sleep(1)
    return None


results = []


def check(name, ok, detail=""):
    results.append(ok)
    print(f"  [{'ok' if ok else 'FAIL'}] {name}: {detail}", flush=True)


try:
    up = until(lambda: any("dhcp: bound" in line for line in state().get("console", [])), 120)
    check("panel up, firmware on the network", bool(up))
    mb = net_test.ModbusClient()
    for key, value in (("barrier1", True), ("pressure", 2000), ("tof1", 555), ("cpu_temp", 50), ("pd_current_ma", 1500)):
        check(f"panel sets {key}", set_(key, value))
    time.sleep(3)
    regs = {"Lightbarrier1 (180)": mb.read(0x04, 180, 1)[0], "Tof1DistanceMm (140)": mb.read(0x04, 140, 1)[0],
            "PressureRaw (200)": mb.read(0x04, 200, 1)[0], "CpuTemperatureC (12)": mb.read(0x04, 12, 1)[0],
            "PwrPdCurrentMa (115)": mb.read(0x04, 115, 1)[0]}
    print("   registers:", regs)
    check("light barrier 1 interrupted -> register 1", regs["Lightbarrier1 (180)"] == 1)
    tof = mb.read(0x04, 140, 9)  # distance/status of ToF 1..3, then their signal strengths
    print("   ToF 140..148:", tof)
    if HAS_TOF_BUS:
        check("ToF 1 555 mm", tof[0] == 555)
        check("ToF 1..3 (TOFSense at 0x09..0x0B on I2C4) valid", tof[1] == 0 and tof[3] == 0 and tof[5] == 0)
        check("ToF 2 and 3 at the platform's 200 and 300 mm", tof[2] == 200 and tof[4] == 300)
        check("ToF signal strengths from the model (1000)", tof[6:9] == [1000, 1000, 1000])
    else:  # I2C4's pins serve the display: the models are there, the firmware must not report a distance
        check("no ToF bus on this revision: ToF 1..3 not found (status 1), no distance, no signal", tof == [0, 1, 0, 1, 0, 1, 0, 0, 0], str(tof))
    block = mb.read(0x04, 160, 3)  # BlockSlot, BlockCount, BlockSource
    print("   block detection 160..162:", block)
    check("block detection: random slot 1..3, counted, source random", 1 <= block[0] <= 3 and block[1] >= 1 and block[2] == 1)
    check("pressure 2000", abs(regs["PressureRaw (200)"] - 2000) <= 1)
    check("CPU temperature 50 C", abs(regs["CpuTemperatureC (12)"] - 50) <= 1)
    check("PD current 1500 mA (CH224Q)", regs["PwrPdCurrentMa (115)"] == 1500)
    mb.write(20, 1)    # Valve1
    mb.write(40, 500)  # ConveyorPwm 500 per mille
    s = until(lambda: (lambda st: st if st["outputs"]["valve1"] and abs(st["conveyor"] - 0.5) < 0.02 else None)(state()), 20)
    check("Modbus Valve1 on -> panel valve1", bool(s and s["outputs"]["valve1"]))
    check("Modbus ConveyorPwm 500 -> panel conveyor 50 %", bool(s and abs(s["conveyor"] - 0.5) < 0.02), str(s and s["conveyor"]))
    # Homed one after the other at the start, stepper 2 first (axis_config.hpp, boot_homing_first), each at the
    # end stop its homing speed's sign says: stepper 1 (+200) at the positive end, stepper 2 (-400) at the
    # negative one. The firmware's position is 0 at both, bit 5 of the status says homed.
    homed = until(lambda: all(mb.read(0x04, a, 1)[0] & 0x20 for a in STATUS), 60)
    at_ends = lambda st: [a["position"] for a in st["axes"]] == [STROKE, 0] and all(a["end_stop"] for a in st["axes"])
    until(lambda: at_ends(state()), 15)  # a poll of the panel takes up to 2 s: its positions come later
    st = state()
    check("axes homed at the start: stepper 1 at the positive end stop, stepper 2 at the negative one",
          bool(homed) and at_ends(st), str(st["axes"]))
    positions = [mb.read(0x04, a, 2) for a in POSITION]
    check("their position registers are 0", positions == [[0, 0], [0, 0]], str(positions))
finally:
    proc.stdin.close()  # --stop-on-eof: the runner stops Renode itself (terminate() would leave it on the TAP adapter)
    try:
        proc.wait(timeout=30)
    except subprocess.TimeoutExpired:
        proc.kill()
passed = bool(results) and all(results)
print("RESULT:", "PASS" if passed else f"FAIL ({results.count(False)})")
sys.exit(0 if passed else 1)
