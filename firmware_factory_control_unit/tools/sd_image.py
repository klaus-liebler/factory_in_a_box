"""FAT16 SD card images for the Renode runs of the FCU firmware (sysbus.sdmmc1 InsertCard <image> false):
an empty card, or one with files in directories under long file names (VFAT entries, as
rtos::fs::Fat reads them).

  from sd_image import make_card
  make_card(Path("card.img"), {"PLC/PROJECTS/Blinki.fcuplc.json": data})

64 MB, 2 KB clusters, 512 root entries - small enough for SDSC (byte addressing) in the Renode model.
"""
import struct
from pathlib import Path

SECTOR = 512
SECTORS, SPC, RESERVED, FATS, ROOT_ENTRIES, FAT_SECTORS = 131072, 4, 4, 2, 512, 128
CLUSTER = SPC * SECTOR
ROOT_SECTORS = ROOT_ENTRIES * 32 // SECTOR
DATA_START = RESERVED + FATS * FAT_SECTORS + ROOT_SECTORS  # first sector of cluster 2
# 2026-01-01 00:00 in FAT date/time
FAT_DATE = ((2026 - 1980) << 9) | (1 << 5) | 1
FAT_TIME = 0
ATTR_DIR, ATTR_ARCHIVE, ATTR_LFN = 0x10, 0x20, 0x0F
SHORT_CHARS = set("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789$%'-_@~`!(){}^#&")


def _is_short(name: str) -> bool:
    """`name` is a valid 8.3 name as it is (upper case): no long-name entries needed."""
    base, _, ext = name.partition(".")
    return (0 < len(base) <= 8 and len(ext) <= 3 and "." not in ext
            and all(c in SHORT_CHARS for c in base + ext))


def _short_name(name: str, taken: set) -> bytes:
    """The 8.3 alias of a long name, unique in its directory ("BLINKI~1JSO")."""
    if _is_short(name):
        base, _, ext = name.partition(".")
        s = base.ljust(8) + ext.ljust(3)
    else:
        stem, dot, ext = name.rpartition(".")
        if not dot:
            stem, ext = name, ""
        clean = lambda t: "".join(c for c in t.upper() if c in SHORT_CHARS)  # noqa: E731
        stem, ext = clean(stem) or "FILE", clean(ext)[:3]
        n = 1
        while True:
            tail = f"~{n}"
            s = (stem[:8 - len(tail)] + tail).ljust(8) + ext.ljust(3)
            if s not in taken:
                break
            n += 1
    taken.add(s)
    return s.encode("ascii")


def _checksum(short: bytes) -> int:
    s = 0
    for b in short:
        s = (((s & 1) << 7) + (s >> 1) + b) & 0xFF
    return s


def _entries(name: str, short: bytes, attr: int, cluster: int, size: int) -> bytes:
    """The directory entries of one file or directory: long-name entries (if needed), then the 8.3 entry.
    "." and ".." never get long-name entries."""
    out = b""
    if name not in (".", "..") and not _is_short(name):
        units = name.encode("utf-16-le")
        chars = [units[i:i + 2] for i in range(0, len(units), 2)]
        chars.append(b"\x00\x00")
        while len(chars) % 13:
            chars.append(b"\xFF\xFF")
        parts = [chars[i:i + 13] for i in range(0, len(chars), 13)]
        csum = _checksum(short)
        for seq in range(len(parts), 0, -1):  # the last part first
            p = parts[seq - 1]
            e = bytearray(32)
            e[0] = seq | (0x40 if seq == len(parts) else 0)
            e[1:11] = b"".join(p[0:5])
            e[11] = ATTR_LFN
            e[13] = csum
            e[14:26] = b"".join(p[5:11])
            e[28:32] = b"".join(p[11:13])
            out += bytes(e)
    e = bytearray(32)
    e[0:11] = short
    e[11] = attr
    struct.pack_into("<HHHHHHHI", e, 14, FAT_TIME, FAT_DATE, FAT_DATE, 0, FAT_TIME, FAT_DATE, cluster, size)
    return out + bytes(e)


class _Card:
    def __init__(self):
        self.fat = [0xFFF8, 0xFFFF]
        self.data = {}  # cluster -> bytes

    def alloc(self, payload: bytes) -> int:
        """Stores `payload` in a new cluster chain; its first cluster (0: empty)."""
        if not payload:
            return 0
        n = (len(payload) + CLUSTER - 1) // CLUSTER
        first = len(self.fat)
        for i in range(n):
            c = first + i
            self.fat.append(c + 1 if i < n - 1 else 0xFFFF)
            self.data[c] = payload[i * CLUSTER:(i + 1) * CLUSTER]
        return first


class _Dir:
    def __init__(self):
        self.files = {}  # name -> bytes
        self.dirs = {}   # name -> _Dir


def _store(card: _Card, d: _Dir, cluster_of_parent: int) -> bytes:
    """Writes the contents of `d` (children first) and returns its entries (without "." and "..")."""
    taken = set()
    out = b""
    for name, sub in d.dirs.items():
        short = _short_name(name, taken)
        # the subdirectory's cluster is needed in its own "." entry: reserve it before the children
        first = len(card.fat)
        card.fat.append(0xFFFF)
        children = _store(card, sub, first)
        dot = _entries(".", b".          ", ATTR_DIR, first, 0)
        dotdot = _entries("..", b"..         ", ATTR_DIR, cluster_of_parent, 0)
        body = dot + dotdot + children
        body += bytes(-len(body) % CLUSTER)  # the rest of the last cluster: free entries
        chunks = [body[i:i + CLUSTER] for i in range(0, len(body), CLUSTER)]
        card.data[first] = chunks[0]
        prev = first
        for chunk in chunks[1:]:
            c = len(card.fat)
            card.fat[prev] = c
            card.fat.append(0xFFFF)
            card.data[c] = chunk
            prev = c
        out += _entries(name, short, ATTR_DIR, first, 0)
    for name, payload in d.files.items():
        short = _short_name(name, taken)
        out += _entries(name, short, ATTR_ARCHIVE, card.alloc(payload), len(payload))
    return out


def make_card(image: Path, files: dict | None = None) -> None:
    """Writes a FAT16 card image with `files` ({"DIR/SUB/name": bytes}, "/"-separated)."""
    tree = _Dir()
    for path, payload in (files or {}).items():
        *dirs, name = path.strip("/").split("/")
        d = tree
        for part in dirs:
            d = d.dirs.setdefault(part, _Dir())
        d.files[name] = payload
    card = _Card()
    root = _store(card, tree, 0)
    if len(root) > ROOT_ENTRIES * 32:
        raise ValueError("too many entries in the root directory")
    if len(card.fat) > FAT_SECTORS * SECTOR // 2:
        raise ValueError("the files do not fit on the card")

    boot = bytearray(SECTOR)
    boot[0:3] = b"\xEB\x3C\x90"
    boot[3:11] = b"MSDOS5.0"
    struct.pack_into("<HBHBHHBHHHII", boot, 11, SECTOR, SPC, RESERVED, FATS, ROOT_ENTRIES, 0, 0xF8, FAT_SECTORS, 63, 255, 0,
                     SECTORS)
    struct.pack_into("<BBBI11s8s", boot, 36, 0x80, 0, 0x29, 0x12345678, b"FCU DEMO   ", b"FAT16   ")
    boot[510:512] = b"\x55\xAA"
    fat = struct.pack(f"<{len(card.fat)}H", *card.fat)
    with open(image, "wb") as f:
        f.truncate(SECTORS * SECTOR)
        f.write(boot)
        for i in range(FATS):
            f.seek((RESERVED + i * FAT_SECTORS) * SECTOR)
            f.write(fat)
        f.seek((RESERVED + FATS * FAT_SECTORS) * SECTOR)
        f.write(root)
        for c, payload in card.data.items():
            f.seek((DATA_START + (c - 2) * SPC) * SECTOR)
            f.write(payload)
