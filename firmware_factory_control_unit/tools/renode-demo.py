#!/usr/bin/env python3
"""The FCU in Renode in one step: builds the complete firmware (generated files, web app, firmware) for
the virtual revision 3 board - chip UID 00000000-00000000-00000001, factory-box-000001, the builder's
PipelineRenode into build/rev3-renode - and starts it in Renode with the plant panel in the browser.

  python tools/renode-demo.py                 build, then start (plant panel at http://127.0.0.1:8090/)
  python tools/renode-demo.py --no-build      start the last build
  python tools/renode-demo.py --new-card      the SD card anew with the example projects
  python tools/renode-demo.py --port 8091 --no-browser

Needs the TAP adapter "rtoos-tap" (rto5s/emulation/renode/setup-tap.ps1). Stop with Ctrl+C.
"""
import argparse
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BOARD = "000001_000000000000000000000001"
CHIP_UID = "00000000-00000000-00000001"
HOSTNAME = "factory-box-000001"
PRESET = "rev3-renode"
DEVICE_IP = "192.168.77.2"  # rto5s/emulation/net_test.py

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--port", type=int, default=8090, help="local port of the plant panel")
ap.add_argument("--no-build", action="store_true", help="start the last build (build/rev3-renode)")
ap.add_argument("--new-card", action="store_true", help="the SD card anew with the example projects")
ap.add_argument("--no-browser", action="store_true", help="do not open the browser")
ap.add_argument("--quiet", action="store_true", help="do not echo the firmware's console")
ap.add_argument("--seconds", type=float, default=0, help="stop after this time (0: until Ctrl+C)")
args = ap.parse_args()

print(f"""
  FCU Revision 3 in Renode - virtuelles Board {HOSTNAME} (Chip-UID {CHIP_UID})

    Anlagen-UI   http://127.0.0.1:{args.port}/
    FCU-Web-UI   https://{DEVICE_IP}/          SPS-Entwicklung: https://{DEVICE_IP}/plc

  Beide Seiten antworten, sobald die Firmware im Netz ist (Meldung "ready" unten). Beenden mit Strg+C.
""", flush=True)

elf = ROOT / "build" / PRESET / "firmware_factory_control_unit.elf"
if not args.no_build:
    print("Baue die Firmware (Generatoren, Web-App, Firmware; etwa eine Minute) ...", flush=True)
    # --presence-via-ethernet: Renode has no USB to the PC, so Ethernet stands in for the cable at the
    # device (PLC download, forcing; WebAuth:PresenceViaEthernet for this build only, docs/security.md)
    build = subprocess.run(["dotnet", "run", "--project", "builder", "--", "PipelineRenode", "--", "--board", BOARD, "--preset", PRESET,
                            "--presence-via-ethernet"],
                           cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if build.returncode != 0:
        print(build.stdout[-4000:], build.stderr[-2000:], sep="\n")
        sys.exit("Build fehlgeschlagen (Ausgabe oben)")
    print("Build fertig.", flush=True)
elif not elf.exists():
    sys.exit(f"{elf} fehlt: einmal ohne --no-build starten")

run = [sys.executable, str(ROOT / "tools" / "run-renode-fcu.py"), "--revision", "3", "--elf", str(elf), "--chip-uid", CHIP_UID,
       "--plant", str(args.port)]
run += ["--new-card"] if args.new_card else []
run += ["--no-browser"] if args.no_browser else []
run += ["--quiet"] if args.quiet else []
run += ["--seconds", str(args.seconds)] if args.seconds > 0 else []
proc = subprocess.Popen(run, cwd=ROOT)
try:
    sys.exit(proc.wait())
except KeyboardInterrupt:  # Ctrl+C reaches the runner too: it stops Renode itself
    sys.exit(proc.wait())
