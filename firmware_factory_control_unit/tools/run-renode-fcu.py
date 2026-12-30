#!/usr/bin/env python3
"""Runs the FCU firmware in Renode on the TAP network, for trying it without hardware: the web UI is
at https://192.168.77.2/ (the PLC page: https://192.168.77.2/plc), Modbus TCP and OPC UA on the same
address. DHCP, DNS and SNTP for the device come from this script (rto5s/emulation/net_test.py), the
TAP adapter "rto5s-tap" from rto5s/emulation/renode/setup-tap.ps1. Stop with Ctrl+C.

  cmake --build --preset rev3        (the firmware embeds web/dist: npm run build first)
  python tools/run-renode-fcu.py [--revision 1] [--seconds N] [--quiet] [--new-card] [--plant [PORT]]

The emulated FCU has an SD card: build/renode-sd/rev<N>.img. The first run creates it with the example
projects of tools/demo-sd (Sortieranlage, Blinki, Destillation, Building: "Öffnen" on the PLC page); the firmware writes
to the image itself, so saved projects and RoArm missions stay for the next run. --new-card makes a fresh
one with the examples again. The flash of the emulated FCU (the PLC program, the web password) lives only
as long as this script runs: every start begins with the label's one-time password.

--plant (revision 3) opens the plant panel in the browser (http://127.0.0.1:8090/, tools/plant_panel.py):
the actuators as the emulated hardware drives them (valves, conveyor and compressor PWM, the stepper
axes with their homing at the start, the WS2812 LEDs) and the sensors to set (light barriers, pressure,
temperature, load cell, distances, supply).
"""
import argparse
import re
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--revision", type=int, choices=[1, 3], default=3)  # revision 2 was never built as hardware
ap.add_argument("--elf", type=Path)
ap.add_argument("--renode", default="C:/opt/renode/renode.exe")
ap.add_argument("--seconds", type=float, default=0, help="stop after this time (0: until Ctrl+C)")
ap.add_argument("--quiet", action="store_true", help="do not echo the firmware's console")
ap.add_argument("--card", type=Path, help="SD card image (default: build/renode-sd/rev<N>.img)")
ap.add_argument("--new-card", action="store_true", help="create the card anew with the example projects")
ap.add_argument("--plant", nargs="?", type=int, const=8090, default=None, metavar="PORT",
                help="the plant panel in the browser on this local port (default 8090; revision 3 only)")
ap.add_argument("--no-browser", action="store_true", help="--plant without opening the browser")
ap.add_argument("--stop-on-eof", action="store_true", help="stop (and stop Renode) when stdin closes - for scripts")
ap.add_argument("--chip-uid", help="the chip UID W0-W1-W2 in hex (default: the identity of the .elf's build)")
args = ap.parse_args()
if args.plant is not None and args.revision != 3:
    sys.exit("--plant: the plant models are on the revision 3 platform (fcu_rev3.repl) only")
rto5s = ROOT / "rto5s"
sys.path.insert(0, str(rto5s / "emulation"))
import net_test  # noqa: E402
from sd_image import make_card  # noqa: E402  (tools/sd_image.py)

card = args.card or ROOT / f"build/renode-sd/rev{args.revision}.img"
if args.new_card or not card.exists():
    card.parent.mkdir(parents=True, exist_ok=True)
    demo = sorted((ROOT / "tools/demo-sd").glob("*.fcuplc.json"))
    make_card(card, {f"PLC/PROJECTS/{p.name}": p.read_bytes() for p in demo})
    print(f"SD card {card}: new, with {', '.join(p.name.split('.')[0] for p in demo)}", flush=True)

elf = args.elf or ROOT / f"build/rev{args.revision}/firmware_factory_control_unit.elf"
resc = "fcu_rev3-net.resc" if args.revision == 3 else "fcu-net.resc"
uid_at = 0x1FF1E800 if args.revision == 3 else 0x08FFF800
import fcu_identity  # noqa: E402  (tools/fcu_identity.py: the identity of the .elf's build)
ids, ids_path = fcu_identity.device_ids(elf)
if args.chip_uid:  # W0-W1-W2 as the boot banner shows them (the Renode board: 00000001-00000000-00000000)
    uid = [int(w, 16) for w in args.chip_uid.split("-")]
else:
    uid = fcu_identity.chip_words(ids)


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


port = free_port()
monitor_port = free_port() if args.plant is not None else -1
cmds = "; ".join([
    f"$bin=@{elf.as_posix()}",
    f"include @{(rto5s / 'emulation/renode' / resc).as_posix()}",
    *[f"sysbus WriteDoubleWord {uid_at + 4 * i:#x} {uid[i]:#x}" for i in range(3)],
    f"sysbus.sdmmc1 InsertCard @{card.resolve().as_posix()} false",
    f'emulation CreateServerSocketTerminal {port} "console" false',
    "connector Connect sysbus.usart3 console",
    "start",
])
stop = threading.Event()
net_test.start_servers(stop, [], [])
proc = subprocess.Popen([args.renode, "--disable-gui", "--plain", "--port", str(monitor_port), "-e", cmds],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL)
deadline = time.monotonic() + 120  # compiling the platform's models takes a while
while True:
    try:
        con = socket.create_connection(("127.0.0.1", port), timeout=1)
        break
    except OSError:
        if time.monotonic() > deadline or proc.poll() is not None:
            proc.kill()
            sys.exit("Renode did not start")
        time.sleep(0.2)
ready = threading.Event()
plant = None
if args.plant is not None:
    import webbrowser  # noqa: E402
    import plant_panel  # noqa: E402  (tools/plant_panel.py)
    mon = plant_panel.Monitor(monitor_port)
    mon.connect()
    plant = plant_panel.Plant(mon, elf)
    plant.apply_defaults()
    threading.Thread(target=plant.run, args=(stop,), daemon=True).start()
    plant_panel.serve(plant, args.plant, stop)
    url = f"http://127.0.0.1:{args.plant}/"
    print(f"plant panel: {url}", flush=True)
    if not args.no_browser:
        webbrowser.open(url)


def pump():
    buf = b""
    while True:
        try:
            d = con.recv(4096)
        except TimeoutError:
            continue  # the connect timeout stays on the socket: a quiet console is no end
        except OSError:
            return
        if not d:
            return
        buf += d
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            text = line.decode(errors="replace").rstrip("\r")
            if "dhcp: bound" in text:
                ready.set()
            if plant is not None:
                plant.console.append(text)
            if not args.quiet:
                print(text, flush=True)


threading.Thread(target=pump, daemon=True).start()
print(f"FCU revision {args.revision} in Renode ({elf.name}); waiting for the network ...", flush=True)
if ready.wait(120):
    print(f"ready: https://{net_test.DEVICE_IP}/plc", flush=True)
    try:
        import fcu_auth  # noqa: E402  (tools/fcu_auth.py: the board archive)
        fcu_auth.use_device_ids(ids_path)
        print(f"login: admin / {fcu_auth.label_password()} (the label's one-time password; the device asks for a new one)", flush=True)
    except (OSError, KeyError, SystemExit) as e:
        print(f"login: admin / the label's one-time password (not found in the board archive: {e})", flush=True)
else:
    print("no DHCP lease within 120 s (is the TAP adapter up?)", flush=True)
if args.stop_on_eof:
    # a caller that cannot send Ctrl+C (a test on Windows: terminate() skips the cleanup below and
    # leaves Renode on the TAP adapter) closes stdin instead
    threading.Thread(target=lambda: (sys.stdin.read(), stop.set()), daemon=True).start()
try:
    end = time.monotonic() + args.seconds if args.seconds > 0 else None
    while proc.poll() is None and not stop.is_set() and (end is None or time.monotonic() < end):
        time.sleep(0.5)
except KeyboardInterrupt:
    pass
finally:
    stop.set()
    proc.kill()
    proc.wait()
