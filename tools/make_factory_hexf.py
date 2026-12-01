"""
Build a single ".hexf" that contains BOTH the OTA receiver (boot image) and the
application (already staged in the OTA flash bank), so one UART flash gives a
device that boots the application and can be updated over the air afterwards.

Layout produced:
    0x11002000 : 1st boot info  -> OTA receiver partitions (copied to SRAM)
    0x11003000 : 2nd boot info  -> application partitions (read by the receiver)
    0x11005000 : OTA receiver SRAM image (packed)
    0x1100B000 : OTA receiver XIP image
    0x11011000 : application SRAM image (OTA bank 0)
    0x11020000 : application XIP image

Usage:
    python make_factory_hexf.py <receiver.hexf> <app.hex> [factory.hexf]
"""

import sys

FLASH_LO = 0x11000000
FLASH_HI = 0x11100000
SRAM_LO = 0x1FFF0000
SRAM_HI = 0x20000000

BOOTINFO1 = 0x11002000
BOOTINFO2 = 0x11003000
BANK0 = 0x11011000
OTAF_SINGLE_BANK = 0
MAX_PART = 0x4000
PAGE = 0x10000


def is_flash(a):
    return FLASH_LO <= a < FLASH_HI


def is_sram(a):
    return SRAM_LO <= a < SRAM_HI


def parse_hex(path):
    segs = []
    upper = 0
    cur = None
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line.startswith(":"):
                continue
            raw = bytes.fromhex(line[1:])
            ln, addr, rt = raw[0], (raw[1] << 8) | raw[2], raw[3]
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


def crc16(data):
    a = 0
    for b in data:
        a ^= b
        for _ in range(8):
            if a & 1:
                a = (a >> 1) ^ 0xA001
            else:
                a >>= 1
    return a & 0xFFFF


def build_pages(segs):
    pages = {}
    for a, d in segs:
        buf = pages.setdefault(a & ~(PAGE - 1), [a, bytearray()])
        start, out = buf
        if a < start:
            buf[0] = a
            buf[1] = bytearray(b"\xff" * (start - a)) + out
        end = buf[0] + len(buf[1])
        if a > end:
            buf[1].extend(b"\xff" * (a - end))
        off = a - buf[0]
        buf[1][off:off + len(d)] = d
    return [(b[0], bytes(b[1])) for b in pages.values()]


def split_parts(pages):
    parts = []
    for run_addr, data in sorted(pages):
        off = 0
        while off < len(data):
            n = min(MAX_PART, len(data) - off)
            n = (n + 3) & ~3
            chunk = data[off:off + n]
            if len(chunk) < n:
                chunk = chunk + b"\xff" * (n - len(chunk))
            parts.append((run_addr + off, chunk))
            off += n
    return parts


def read_bootinfo1(img):
    """Return [(flash_addr_abs, size, run_addr)] from an existing 1st boot info."""
    def rd(a):
        return (img[a] | (img[a + 1] << 8) | (img[a + 2] << 16) | (img[a + 3] << 24))
    n = rd(BOOTINFO1)
    out = []
    for i in range(n):
        b = BOOTINFO1 + 0x100 + i * 16
        out.append((FLASH_LO + rd(b), rd(b + 4), rd(b + 8)))
    return out


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    recv_path, app_path = sys.argv[1], sys.argv[2]
    out_path = sys.argv[3] if len(sys.argv) > 3 else app_path.rsplit(".", 1)[0] + "_factory.hexf"

    img = {}

    def put(addr, data):
        for i, b in enumerate(data):
            img[addr + i] = b

    # ---- OTA receiver: keep its boot info and payload untouched -------------
    recv = {}
    for a, d in parse_hex(recv_path):
        put(a, d)
        for i, b in enumerate(d):
            recv[a + i] = b
    recv_parts = read_bootinfo1(recv)

    # ---- application: stage it in the OTA bank + write the 2nd boot info ----
    app_parts = split_parts(build_pages(parse_hex(app_path)))

    sram_off = 0
    table = []
    for run_addr, chunk in app_parts:
        if is_flash(run_addr):
            flash_addr = run_addr
        else:
            flash_addr = sram_off
            sram_off += (len(chunk) + 3) & ~3
        table.append((flash_addr, run_addr, chunk))

    hdr = bytearray()
    hdr += len(table).to_bytes(4, "little")
    hdr += OTAF_SINGLE_BANK.to_bytes(4, "little")
    hdr += (0).to_bytes(4, "little")
    hdr += (0xFFFFFFFF).to_bytes(4, "little")
    put(BOOTINFO2, hdr)
    for i, (flash_addr, run_addr, chunk) in enumerate(table):
        e = bytearray()
        e += flash_addr.to_bytes(4, "little")
        e += run_addr.to_bytes(4, "little")
        e += len(chunk).to_bytes(4, "little")
        e += crc16(chunk).to_bytes(4, "little")
        put(BOOTINFO2 + 16 * (i + 1), e)

    for flash_addr, run_addr, chunk in table:
        target = flash_addr if is_flash(run_addr) else BANK0 + flash_addr
        put(target, chunk)

    # ---- sanity: nothing may overlap ---------------------------------------
    ranges = [(fa, fa + sz) for fa, sz, _ra in recv_parts]
    ranges += [(fa if is_flash(ra) else BANK0 + fa, (fa if is_flash(ra) else BANK0 + fa) + len(c))
               for fa, ra, c in table]
    ranges.append((BOOTINFO1, BOOTINFO1 + 0x100 + 16 * len(recv_parts)))
    ranges.append((BOOTINFO2, BOOTINFO2 + 16 * (len(table) + 1)))
    ranges.sort()
    for i in range(1, len(ranges)):
        if ranges[i][0] < ranges[i - 1][1]:
            print("OVERLAP 0x%08X..0x%08X and 0x%08X" %
                  (ranges[i - 1][0], ranges[i - 1][1], ranges[i][0]))
            return 1

    # ---- emit ---------------------------------------------------------------
    addrs = sorted(img)
    lines = []
    cur_upper, prev_end = None, None
    i, n = 0, len(addrs)
    while i < n:
        a = addrs[i]
        upper = a >> 16
        if upper != cur_upper or prev_end != a:
            cur_upper = upper
            rec = bytes([2, 0, 0, 4, (upper >> 8) & 0xFF, upper & 0xFF])
            lines.append(":" + rec.hex().upper() + chk(rec))
        start = a
        chunk = bytearray()
        limit = (a & ~0xF) + 16
        while (i < n and len(chunk) < 16 and addrs[i] == start + len(chunk)
               and addrs[i] < limit and (addrs[i] >> 16) == upper):
            chunk.append(img[addrs[i]])
            i += 1
        rec = bytes([len(chunk), (start >> 8) & 0xFF, start & 0xFF, 0]) + bytes(chunk)
        lines.append(":" + rec.hex().upper() + chk(rec))
        prev_end = start + len(chunk)
    lines.append(":00000001FF")
    with open(out_path, "w", newline="\n") as f:
        f.write("\n".join(lines) + "\n")

    print("receiver partitions: %d, app partitions: %d" % (len(recv_parts), len(table)))
    for flash_addr, run_addr, chunk in table:
        target = flash_addr if is_flash(run_addr) else BANK0 + flash_addr
        print("  app run 0x%08X -> flash 0x%08X size 0x%05X" % (run_addr, target, len(chunk)))
    print("wrote", out_path)
    return 0


def chk(rec):
    return "%02X" % ((0x100 - (sum(rec) & 0xFF)) & 0xFF)


if __name__ == "__main__":
    sys.exit(main())
