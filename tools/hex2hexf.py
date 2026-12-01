"""
Convert a plain Intel HEX image (from fromelf --i32combined) into the
Phyplus ".hexf" production image used by PhyWrite / PhyFactoryTool.

The .hexf layout is:
    0x11002000 : 16 byte boot header  { part_num, 0xFFFFFFFF, entry, 0xFFFFFFFF }
    0x11002100 : part_num * 16 byte partition entries
                 { flash_offset, size, run_addr, 0xFFFFFFFF }
    ...        : the payload, XIP partitions in place, SRAM partitions packed
                 sequentially from 0x11005000 (8 byte gap between them).

Usage:
    python hex2hexf.py <in.hex> [out.hexf]
"""

import sys

FLASH_LO = 0x11000000
FLASH_HI = 0x11100000
SRAM_LO = 0x1FFF0000
SRAM_HI = 0x20000000

BOOTINFO_ADDR = 0x11002000
BOOTINFO_ENTRIES = 0x11002100
SRAM_CODE_BASE = 0x11005000
PART_GAP = 8


def parse_hex(path):
    """Return [(start_addr, bytearray), ...] contiguous segments in file order."""
    segs = []
    upper = 0
    cur = None
    with open(path, "r") as f:
        for line in f:
            line = line.strip()
            if not line.startswith(":"):
                continue
            raw = bytes.fromhex(line[1:])
            ln = raw[0]
            addr = (raw[1] << 8) | raw[2]
            rt = raw[3]
            data = raw[4:4 + ln]
            if rt == 4:
                upper = (data[0] << 8) | data[1]
                cur = None
            elif rt == 0:
                a = (upper << 16) | addr
                if cur is not None and a == cur[0] + len(cur[1]):
                    cur[1].extend(data)
                else:
                    cur = [a, bytearray(data)]
                    segs.append(cur)
            elif rt == 1:
                break
    return [(a, d) for a, d in segs if len(d)]


def is_flash(addr):
    return FLASH_LO <= addr < FLASH_HI


def is_sram(addr):
    return SRAM_LO <= addr < SRAM_HI


def find_entry(parts):
    """The entry point is the run address of the SRAM partition that starts
    with a valid initial stack pointer (i.e. the vector table)."""
    for _fa, ra, d in parts:
        if is_flash(ra) or len(d) < 8:
            continue
        sp = int.from_bytes(d[0:4], "little")
        if is_sram(sp):
            return ra
    return 0xFFFFFFFF


def build_image(segs):
    parts = []          # (flash_addr_abs, run_addr, data)
    sram_off = SRAM_CODE_BASE
    for a, d in segs:
        if is_flash(a):
            parts.append((a, a, bytes(d)))
        else:
            parts.append((sram_off, a, bytes(d)))
            sram_off = sram_off + len(d) + PART_GAP

    img = {}

    def put(addr, data):
        for i, b in enumerate(data):
            img[addr + i] = b

    # boot header
    hdr = bytearray()
    hdr += len(parts).to_bytes(4, "little")
    hdr += (0xFFFFFFFF).to_bytes(4, "little")
    hdr += find_entry(parts).to_bytes(4, "little")
    hdr += (0xFFFFFFFF).to_bytes(4, "little")
    put(BOOTINFO_ADDR, hdr)
    for a in range(BOOTINFO_ADDR + 16, BOOTINFO_ENTRIES):
        img[a] = 0xFF

    for i, (fa, ra, d) in enumerate(parts):
        e = bytearray()
        e += (fa - FLASH_LO).to_bytes(4, "little")
        e += len(d).to_bytes(4, "little")
        e += ra.to_bytes(4, "little")
        e += (0xFFFFFFFF).to_bytes(4, "little")
        put(BOOTINFO_ENTRIES + i * 0x10, e)

    for fa, _ra, d in parts:
        put(fa, d)

    # the small inter-partition gaps are padded with 0x00 in the vendor image
    ordered = sorted(parts, key=lambda p: p[0])
    for i in range(1, len(ordered)):
        gap_start = ordered[i - 1][0] + len(ordered[i - 1][2])
        gap_end = ordered[i][0]
        if 0 < gap_end - gap_start <= 16:
            for a in range(gap_start, gap_end):
                img[a] = 0x00

    return img


def chk(rec):
    return "%02X" % ((0x100 - (sum(rec) & 0xFF)) & 0xFF)


def write_hexf(img, path):
    addrs = sorted(img.keys())
    lines = []
    cur_upper = None
    prev_end = None
    i = 0
    n = len(addrs)
    while i < n:
        a = addrs[i]
        upper = a >> 16
        if upper != cur_upper or prev_end != a:
            cur_upper = upper
            rec = bytes([2, 0, 0, 4, (upper >> 8) & 0xFF, upper & 0xFF])
            lines.append(":" + rec.hex().upper() + chk(rec))
        start = a
        chunk = bytearray()
        limit = (a & ~0xF) + 16          # never cross a 16 byte boundary
        while (i < n and len(chunk) < 16 and addrs[i] == start + len(chunk)
               and addrs[i] < limit and (addrs[i] >> 16) == upper):
            chunk.append(img[addrs[i]])
            i += 1
        rec = bytes([len(chunk), (start >> 8) & 0xFF, start & 0xFF, 0]) + bytes(chunk)
        lines.append(":" + rec.hex().upper() + chk(rec))
        prev_end = start + len(chunk)
    lines.append(":00000001FF")
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(lines) + "\n")


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    src = sys.argv[1]
    dst = sys.argv[2] if len(sys.argv) > 2 else src + "f"
    segs = parse_hex(src)
    for a, d in segs:
        print("seg 0x%08X size 0x%X" % (a, len(d)))
    img = build_image(segs)
    write_hexf(img, dst)
    print("wrote", dst)
    return 0


if __name__ == "__main__":
    sys.exit(main())
