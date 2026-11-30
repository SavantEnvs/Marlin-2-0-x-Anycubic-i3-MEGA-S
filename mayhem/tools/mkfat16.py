#!/usr/bin/env python3
"""Write the fuzz_sdcard seed images: small FAT16 "superfloppy" card images (no MBR).

The boot sector declares a 4200-sector card (FAT16 needs >= 4085 clusters); only the sectors in
use are written, the rest read as zero in the harness's RAM disk. Usage: mkfat16.py <outdir>
"""
import struct, sys, os

SECT, TOTAL, RESERVED, NFATS, ROOT_ENTRIES, FAT_SECTS = 512, 4200, 1, 2, 512, 17
ROOT_START = RESERVED + NFATS * FAT_SECTS
DATA_START = ROOT_START + ROOT_ENTRIES * 32 // SECT


def boot_sector():
    b = bytearray(SECT)
    b[0:3] = b"\xEB\x3C\x90"
    b[3:11] = b"MAYHEM  "
    struct.pack_into("<HBHBHHBHHHII", b, 11, SECT, 1, RESERVED, NFATS, ROOT_ENTRIES, TOTAL,
                     0xF8, FAT_SECTS, 32, 64, 0, 0)
    b[36] = 0x80; b[38] = 0x29
    struct.pack_into("<I", b, 39, 0x1234ABCD)
    b[43:54] = b"MARLIN     "; b[54:62] = b"FAT16   "
    b[510:512] = b"\x55\xAA"
    return b


def lfn_checksum(short):
    s = 0
    for c in short:
        s = (((s & 1) << 7) + (s >> 1) + c) & 0xFF
    return s


def entries(name, short, attr, cluster, size):
    out = []
    if name is not None:
        u = [ord(c) for c in name] + [0]
        u += [0xFFFF] * (-len(u) % 13)
        parts = [u[i:i + 13] for i in range(0, len(u), 13)]
        ck = lfn_checksum(short)
        for seq in range(len(parts), 0, -1):
            p = parts[seq - 1]
            e = bytearray(32)
            e[0] = seq | (0x40 if seq == len(parts) else 0)
            struct.pack_into("<5H", e, 1, *p[0:5]); e[11] = 0x0F; e[13] = ck
            struct.pack_into("<6H", e, 14, *p[5:11]); struct.pack_into("<2H", e, 28, *p[11:13])
            out.append(bytes(e))
    e = bytearray(32)
    e[0:11] = short; e[11] = attr
    struct.pack_into("<HI", e, 26, cluster, size)
    out.append(bytes(e))
    return out


class Image:
    def __init__(self):
        self.sectors = {0: boot_sector()}
        self.fat = [0xFFF8, 0xFFFF]
        self.root = []

    def alloc(self, data):
        n = max(1, -(-len(data) // SECT))
        first = len(self.fat)
        for i in range(n):
            self.fat.append(first + i + 1 if i < n - 1 else 0xFFFF)
            chunk = data[i * SECT:(i + 1) * SECT]
            self.sectors[DATA_START + first + i - 2] = chunk + b"\0" * (SECT - len(chunk))
        return first

    def write(self, path):
        fat = b"".join(struct.pack("<H", v) for v in self.fat)
        for f in range(NFATS):
            for i in range(0, len(fat), SECT):
                self.sectors[RESERVED + f * FAT_SECTS + i // SECT] = fat[i:i + SECT].ljust(SECT, b"\0")
        root = b"".join(self.root)
        for i in range(0, len(root), SECT):
            self.sectors[ROOT_START + i // SECT] = root[i:i + SECT].ljust(SECT, b"\0")
        last = max(max(self.sectors), ROOT_START)
        with open(path, "wb") as fh:
            for s in range(last + 1):
                fh.write(self.sectors.get(s, b"\0" * SECT))


def main(out):
    os.makedirs(out, exist_ok=True)
    # 1) an empty card (volume label only)
    img = Image()
    img.root += entries(None, b"MARLIN     ", 0x08, 0, 0)
    img.write(os.path.join(out, "empty_card.img"))
    # 2) G-code files (one long-named), and a subdirectory with a file
    img = Image()
    img.root += entries(None, b"MARLIN     ", 0x08, 0, 0)
    g1 = b"; Benchy\nG28\nG1 Z5 F3000\nG1 X10 Y10 E1.5 F1500\nM104 S200\nM117 printing\n"
    img.root += entries("Benchy Long Filename Test.gcode", b"BENCHY~1GCO", 0x20, img.alloc(g1), len(g1))
    g2 = b"N0 M110*35\nG1 X1\nM105\n"
    img.root += entries(None, b"CUBE    GCO", 0x20, img.alloc(g2), len(g2))
    sub = img.alloc(b"")
    g3 = b"G90\nG1 X5 Y5\n"
    c3 = img.alloc(g3)
    d = b"".join(entries(None, b".          ", 0x10, sub, 0) + entries(None, b"..         ", 0x10, 0, 0)
                 + entries(None, b"PART    GCO", 0x20, c3, len(g3)))
    img.sectors[DATA_START + sub - 2] = d.ljust(SECT, b"\0")
    img.root += entries("Models", b"MODELS     ", 0x10, sub, 0)
    img.write(os.path.join(out, "gcode_files.img"))


if __name__ == "__main__":
    main(sys.argv[1])
