"""The board identity a firmware build is made for: <build dir>/device-ids.json, which CMake copies from
generated/ (CMakeLists.txt). generated/ itself belongs to the board the builder ran for last - a real
board or the virtual Renode board (factory-box-000001) - so the Renode tools take the identity of the
.elf they start: the chip UID they write into the emulated chip, the board whose one-time password logs in.
"""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def device_ids(elf: Path) -> tuple[dict, Path]:
    """The device-ids.json of the build of `elf` (else generated/'s) and its path."""
    path = elf.parent / "device-ids.json"
    if not path.exists():
        path = ROOT / "generated" / "device-ids.json"
    return json.loads(path.read_text(encoding="utf-8")), path


def chip_words(ids: dict) -> list[int]:
    """The chip UID as the words W0, W1, W2 (24 hex digits, W0 first, as the boot banner shows it)."""
    uid = ids["chipUid"]
    return [int(uid[i:i + 8], 16) for i in (0, 8, 16)]
