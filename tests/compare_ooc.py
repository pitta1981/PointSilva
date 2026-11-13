#!/usr/bin/env python3
"""Canonical comparison of two OOC1 v3 files.

    python3 tests/compare_ooc.py a.ooc b.ooc

Two builders that make the same tree can still lay it out differently: node
slots are claimed by whichever thread gets there first and payloads are
appended in completion order, so neither node indices nor byte offsets are
comparable between runs, let alone between implementations. This walks both
trees from the root, child by child in octant order, and compares what the
tree actually says:

  * header: point count, bounding box, build parameters, origin, attribute
    schema/stride/flags, source format, node count;
  * every node: level, box, child mask, point payload and attribute payload,
    byte for byte;
  * blobs: same set of (tag, index); JSON blobs compared as parsed values
    (the manifest's importedAt/importedBy are expected to differ), all other
    blobs byte for byte.

Exit status 0 when the files describe the same tree, 1 otherwise.
"""

import json
import struct
import sys

HDR = struct.Struct("<IIQ3f3fIIII8x3dQQQIIIIIIII")
NODE = struct.Struct("<QIB3x8i3f3fii")
ATTR = struct.Struct("<QII")
BLOB = struct.Struct("<IIQQQ")
JSON_TAGS = {b"SRCM", b"ATSC", b"E57S", b"E57I"}


class Ooc:
    def __init__(self, path):
        self.path = path
        self.f = open(path, "rb")
        h = HDR.unpack(self.f.read(HDR.size))
        (self.magic, self.version, self.total, *rest) = h
        self.bmin, self.bmax = rest[0:3], rest[3:6]
        (self.node_count, self.internal_max, self.leaf_max, self.max_level) = rest[6:10]
        self.origin = rest[10:13]
        (self.attr_table, self.attr_bytes, self.blob_dir, self.blob_count,
         self.schema, self.stride, self.flags, self.canon_mask, self.src_format,
         self.rec_len, self.point_format) = rest[13:24]
        assert self.magic == 0x434F4F31, f"{path}: not an OOC1 file"
        assert self.version == 3, f"{path}: version {self.version}, expected 3"
        self.f.seek(256)
        raw = self.f.read(NODE.size * self.node_count)
        self.nodes = [NODE.unpack_from(raw, i * NODE.size) for i in range(self.node_count)]
        self.attrs = []
        if self.attr_table:
            self.f.seek(self.attr_table)
            raw = self.f.read(ATTR.size * self.node_count)
            self.attrs = [ATTR.unpack_from(raw, i * ATTR.size) for i in range(self.node_count)]
        self.blobs = {}
        if self.blob_dir:
            self.f.seek(self.blob_dir)
            raw = self.f.read(BLOB.size * self.blob_count)
            for i in range(self.blob_count):
                tag, flags, off, size, _ = BLOB.unpack_from(raw, i * BLOB.size)
                self.f.seek(off)
                key = (struct.pack("<I", tag), flags)
                self.blobs.setdefault(key, []).append(self.f.read(size))

    def points(self, idx):
        off, count = self.nodes[idx][0], self.nodes[idx][1]
        self.f.seek(off)
        return self.f.read(count * 16)

    def attr(self, idx):
        """The node's attribute block: count × stride bytes, or — for a
        multi-source file (attrFlags bit 1, source runs) — the run table plus
        the runs, whose size the attribute table records in units of 8 B."""
        if not self.attrs:
            return b""
        off, count, block8 = self.attrs[idx]
        if count != self.nodes[idx][1]:
            raise AssertionError(f"{self.path}: node {idx} attrCount {count} != pointCount {self.nodes[idx][1]}")
        self.f.seek(off)
        return self.f.read(block8 * 8 if self.flags & 2 else count * self.stride)


def normalise_json(tag, data):
    v = json.loads(data.decode("utf-8"))
    if tag == b"SRCM":
        v.pop("importedAt", None)
        v.pop("importedBy", None)
    return v


def compare(a, b, max_report=10):
    problems = []

    def bad(msg):
        problems.append(msg)
        return len(problems) < max_report

    for field in ("total", "bmin", "bmax", "node_count", "internal_max", "leaf_max",
                  "max_level", "origin", "attr_bytes", "schema", "stride", "flags",
                  "canon_mask", "src_format", "rec_len", "point_format"):
        va, vb = getattr(a, field), getattr(b, field)
        if va != vb:
            bad(f"header.{field}: {va} != {vb}")

    if a.node_count and b.node_count:
        stack = [(0, 0, "root")]
        visited = 0
        while stack:
            ia, ib, where = stack.pop()
            visited += 1
            na, nb = a.nodes[ia], b.nodes[ib]
            # (dataOffset, pointCount, childMask, child*8, bmin*3, bmax*3, level, selfIdx)
            if na[1] != nb[1] and not bad(f"{where}: pointCount {na[1]} != {nb[1]}"):
                break
            if na[2] != nb[2] and not bad(f"{where}: childMask {na[2]:08b} != {nb[2]:08b}"):
                break
            if na[11:17] != nb[11:17] and not bad(f"{where}: box {na[11:17]} != {nb[11:17]}"):
                break
            if na[17] != nb[17] and not bad(f"{where}: level {na[17]} != {nb[17]}"):
                break
            if a.points(ia) != b.points(ib) and not bad(f"{where}: point payload differs ({na[1]} pts)"):
                break
            if a.attr(ia) != b.attr(ib) and not bad(f"{where}: attribute payload differs"):
                break
            for o in range(7, -1, -1):
                if na[2] & nb[2] & (1 << o):
                    stack.append((na[3 + o], nb[3 + o], f"{where}/{o}"))
        if not problems and visited != a.node_count:
            bad(f"tree walk visited {visited} nodes, file declares {a.node_count}")

    keys = set(a.blobs) | set(b.blobs)
    for key in sorted(keys):
        tag, flags = key
        la, lb = a.blobs.get(key, []), b.blobs.get(key, [])
        if len(la) != len(lb):
            bad(f"blob {tag.decode()}[{flags}]: {len(la)} vs {len(lb)} entries")
            continue
        for da, db in zip(la, lb):
            if tag in JSON_TAGS:
                ja, jb = normalise_json(tag, da), normalise_json(tag, db)
                if ja != jb:
                    diff = [k for k in set(ja) | set(jb) if ja.get(k) != jb.get(k)] if isinstance(ja, dict) else []
                    bad(f"blob {tag.decode()}[{flags}]: JSON differs (keys: {sorted(diff)[:8]})")
            elif da != db:
                bad(f"blob {tag.decode()}[{flags}]: {len(da)} vs {len(db)} bytes, contents differ")
    return problems


def main():
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    a, b = Ooc(sys.argv[1]), Ooc(sys.argv[2])
    problems = compare(a, b)
    if problems:
        print(f"DIFFERENT: {a.path} vs {b.path}")
        for p in problems:
            print("  " + p)
        sys.exit(1)
    blobs = sum(len(v) for v in a.blobs.values())
    print(f"IDENTICAL TREE: {a.total} points, {a.node_count} nodes, "
          f"stride {a.stride}, {blobs} blobs — {a.path} == {b.path}")


if __name__ == "__main__":
    main()
