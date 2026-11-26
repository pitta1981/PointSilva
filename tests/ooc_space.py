#!/usr/bin/env python3
"""Where the bytes of an OOC1 v3 file go — and how many go nowhere.

    python3 tests/ooc_space.py cloud.ooc [--max-waste BYTES]

Every byte of the file is accounted to one piece: the header, the node
table, the attribute table, each node's points and attribute block, each blob
and the blob directory. What no piece covers is waste: unused table slots,
padding, gaps left by an update. Reports the breakdown and the waste, and —
with --max-waste — fails (exit 1) when the waste exceeds that many bytes.

The minimum the format allows is the sum of the pieces: header and tables
packed, payloads back to back. Alignment the readers need (8 bytes: points
are read in place as floats, attribute records may start with doubles, the
tables hold u64) is reported as padding, not waste: at most 7 bytes after a
piece whose length is not a multiple of 8.
"""

import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from compare_ooc import Ooc  # noqa: E402

HEADER = 256
NODE = 80
ATTR = 16
BLOB_ENTRY = 32


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    path = argv[1]
    max_waste = None
    if "--max-waste" in argv:
        max_waste = int(argv[argv.index("--max-waste") + 1])
    o = Ooc(path)
    size = os.path.getsize(path)
    multi = bool(o.flags & 2)
    pieces = [(0, HEADER, "header"), (HEADER, o.node_count * NODE, "node table")]
    if o.attr_table:
        pieces.append((o.attr_table, o.node_count * ATTR, "attribute table"))
    pts = attrs = 0
    for i, n in enumerate(o.nodes):
        off, cnt = n[0], n[1]
        if cnt:
            pieces.append((off, cnt * 16, "points"))
            pts += cnt * 16
        if o.attrs:
            a_off, a_cnt, b8 = o.attrs[i]
            ln = b8 * 8 if multi else a_cnt * o.stride
            if ln:
                pieces.append((a_off, ln, "attributes"))
                attrs += ln
    blob_bytes = {}
    if o.blob_dir:
        pieces.append((o.blob_dir, o.blob_count * BLOB_ENTRY, "blob directory"))
        o.f.seek(o.blob_dir)
        raw = o.f.read(BLOB_ENTRY * o.blob_count)
        for k in range(o.blob_count):
            tag, flags, off, sz, _ = struct.unpack_from("<IIQQQ", raw, k * BLOB_ENTRY)
            if sz:
                name = struct.pack("<I", tag).decode("latin1")
                pieces.append((off, sz, "blob " + name))
                blob_bytes[name] = blob_bytes.get(name, 0) + sz
    pieces.sort()
    used = 0
    pad = waste = 0
    gaps = []
    end = 0
    for off, ln, what in pieces:
        if off < end:
            print(f"OVERLAP: {what} at {off} starts before {end}")
            return 1
        g = off - end
        if g:
            if g <= 7 and off % 8 == 0 and end % 8 != 0:
                pad += g
            else:
                waste += g
                gaps.append((g, end, what))
        end = off + ln
        used += ln
    if end > size:
        print(f"CORRUPT: data runs past the end of the file ({end} > {size})")
        return 1
    tail = size - end
    if tail:
        waste += tail
        gaps.append((tail, end, "end of file"))

    mb = lambda b: f"{b / 2**20:10.3f} MB"
    print(f"{path}: {size} bytes, {o.node_count} nodes, {o.total} points")
    print(f"  header + node table    {mb(HEADER + o.node_count * NODE)}")
    if o.attr_table:
        print(f"  attribute table        {mb(o.node_count * ATTR)}")
    print(f"  points                 {mb(pts)}")
    print(f"  attribute blocks       {mb(attrs)}")
    for k, v in sorted(blob_bytes.items()):
        print(f"  blob {k:17s} {mb(v)}")
    if o.blob_dir:
        print(f"  blob directory         {mb(o.blob_count * BLOB_ENTRY)}")
    print(f"  alignment padding      {mb(pad)}  ({pad} B)")
    print(f"  WASTE                  {mb(waste)}  ({waste} B in {len(gaps)} gap(s))")
    for g, at, what in sorted(gaps, reverse=True)[:5]:
        print(f"      {g:>12} B at {at} (before {what})")
    if max_waste is not None and waste > max_waste:
        print(f"FAIL: {waste} B of waste > {max_waste}")
        return 1
    print("OK")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
