"""
Pack an Intel HEX application image into the Phyplus OTA image ("OTAF")
that the phyOTA / otadongle master sends to the running OTA receiver.

File format (little endian):
    'O' 'T' 'A' 'F'
    uint32 part_num
    part_num * { uint32 run_addr, uint32 size }
    payload (partitions concatenated in table order)

Partitions follow the *real* segment boundaries of the image (exactly like the
vendor's own *_phy6222.hex16): each contiguous segment becomes one or more
partitions, the first one starting at the segment's true run address, and
every partition is capped at the receiver staging buffer size
(OTA_PBUF_SIZE = 16 KB + 16 B).  Segments are never merged across address
gaps and never padded up to a page boundary - the Phyplus OTA tools detect a
valid application image by the presence of the 0x1FFF1838 (SRAM code) segment.

Usage:
    python make_ota_bin.py <app.hex> [app_ota.bin]

If the output name ends with ".hex" an Intel HEX file is produced instead,
where every partition is preceded by its own extended-address record.  That is
the layout the phyOTA phone application expects (one partition per type-04
record), and it also yields the same partitions for a normal Intel HEX parser
that splits segments larger than 16 KB.
"""

import sys

MAX_PART = 0x4000          # <= OTA_PBUF_SIZE (16*1024+16)


def parse_hex(path):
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


def split_parts(segs):
    """Split every contiguous segment into <= MAX_PART partitions, keeping the
    real start address of each segment (no page merging / padding)."""
    parts = []
    for run_addr, data in sorted(segs):
        off = 0
        while off < len(data):
            n = min(MAX_PART, len(data) - off)
            n = (n + 3) & ~3
            if n > len(data) - off:
                chunk = data[off:] + b"\xff" * (n - (len(data) - off))
            else:
                chunk = data[off:off + n]
            parts.append((run_addr + off, chunk))
            off += n
    return parts


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    src = sys.argv[1]
    dst = sys.argv[2] if len(sys.argv) > 2 else src.rsplit(".", 1)[0] + "_ota.bin"

    parts = split_parts(parse_hex(src))
    if len(parts) > 32:
        print("too many partitions: %d (max 32)" % len(parts))
        return 1

    if dst.lower().endswith(".hex"):
        write_intel_hex(parts, dst)
        print("partitions: %d, payload: %d bytes" %
              (len(parts), sum(len(c) for _, c in parts)))
        for run_addr, chunk in parts:
            print("  0x%08X  size 0x%05X (%d)" % (run_addr, len(chunk), len(chunk)))
        print("wrote", dst)
        return 0

    out = bytearray(b"OTAF")
    out += len(parts).to_bytes(4, "little")
    for run_addr, chunk in parts:
        out += run_addr.to_bytes(4, "little")
        out += len(chunk).to_bytes(4, "little")
    for _run_addr, chunk in parts:
        out += chunk

    with open(dst, "wb") as f:
        f.write(out)

    print("partitions: %d, payload: %d bytes, file: %d bytes"
          % (len(parts), sum(len(c) for _, c in parts), len(out)))
    for run_addr, chunk in parts:
        print("  0x%08X  size 0x%05X (%d)" % (run_addr, len(chunk), len(chunk)))
    print("wrote", dst)
    return 0


def _rec(payload):
    s = sum(payload) & 0xFF
    return ":" + payload.hex().upper() + "%02X" % ((0x100 - s) & 0xFF)


def write_intel_hex(parts, path):
    lines = []
    for run_addr, chunk in parts:
        upper = run_addr >> 16
        lines.append(_rec(bytes([2, 0, 0, 4, (upper >> 8) & 0xFF, upper & 0xFF])))
        off = 0
        while off < len(chunk):
            addr = (run_addr + off) & 0xFFFF
            n = min(16, len(chunk) - off, 0x10000 - addr)
            payload = bytes([n, (addr >> 8) & 0xFF, addr & 0xFF, 0]) + chunk[off:off + n]
            lines.append(_rec(payload))
            off += n
    lines.append(":00000001FF")
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    sys.exit(main())
