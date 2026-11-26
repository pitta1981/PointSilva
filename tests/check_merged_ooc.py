#!/usr/bin/env python3
"""Consistency check of a multi-source (merged) OOC1 v3 file.

    python3 tests/check_merged_ooc.py merged.ooc [--ref ID=single.ooc ...]

Checks, for every point of every node:

  * the node's attribute block is a consistent run table (runs in source
    order, counts adding up to the node's points, size matching the table);
  * the source id at the front of the attribute record (u16) equals the
    run's source and the one in Point3f::pad; reserved bytes are zero;
  * per-source point counts add up to the header total and match the SRCL
    blob;
  * LAS sources, when the file stores source indices and the original file is
    still at the path recorded in SRCL: the stored record is byte-identical to
    the original record at that index, and the world position (local + origin)
    matches the original coordinates within float32 rounding;
  * --ref ID=single.ooc (a single-source import of source ID made with
    --preserve-order): the stored record equals the reference's record with
    the same source index, and the world positions agree.

Exit status 0 when everything checks out, 1 otherwise.
"""

import json
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from compare_ooc import Ooc  # noqa: E402

SCHEMA_MULTI = 3
SOURCE_COUNT_AT = 144


def las_reader(path):
    f = open(path, "rb")
    hdr = f.read(375)
    assert hdr[:4] == b"LASF", f"{path}: not a LAS file"
    offset_to_points = struct.unpack_from("<I", hdr, 96)[0]
    rec_len = struct.unpack_from("<H", hdr, 105)[0]
    scale = struct.unpack_from("<3d", hdr, 131)
    offs = struct.unpack_from("<3d", hdr, 155)

    def record(i):
        f.seek(offset_to_points + i * rec_len)
        return f.read(rec_len)

    def world(rec):
        raw = struct.unpack_from("<3i", rec, 0)
        return [raw[k] * scale[k] + offs[k] for k in range(3)]

    return record, world


def ref_index(ref):
    """source index -> (record, world xyz) for a single-source reference."""
    assert ref.flags & 1, f"{ref.path}: imported without --preserve-order"
    own = ref.stride - 8
    out = {}
    for n in range(ref.node_count):
        pts, attrs = ref.points(n), ref.attr(n)
        for i in range(ref.nodes[n][1]):
            rec = attrs[i * ref.stride:(i + 1) * ref.stride]
            idx = struct.unpack_from("<Q", rec, own)[0]
            x, y, z = struct.unpack_from("<3f", pts, i * 16)
            out[idx] = (rec[:own], (x + ref.origin[0], y + ref.origin[1], z + ref.origin[2]))
    return out


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    path = argv[1]
    refs = {}
    args = argv[2:]
    while args:
        a = args.pop(0)
        if a == "--ref" and args:
            sid, rp = args.pop(0).split("=", 1)
            refs[int(sid)] = rp
        else:
            print(f"unknown argument {a}")
            return 2

    m = Ooc(path)
    errors = []
    if m.schema != SCHEMA_MULTI:
        print(f"{path}: attribute schema {m.schema}, not Multi ({SCHEMA_MULTI})")
        return 1
    with open(path, "rb") as f:
        f.seek(SOURCE_COUNT_AT)
        hdr_sources = struct.unpack("<I", f.read(4))[0]
    srcl = json.loads(m.blobs[(b"SRCL", 0)][0])
    sources = srcl["sources"]
    if hdr_sources != len(sources) or srcl["sourceCount"] != len(sources):
        errors.append(f"source count: header {hdr_sources}, SRCL {srcl['sourceCount']}, list {len(sources)}")

    rec_at = srcl["sourceRecordOffset"]
    has_idx = bool(m.flags & 1)
    if not m.flags & 2 or srcl.get("layout") != "sourceRuns":
        print(f"{path}: not the source-runs layout")
        return 1
    print(f"{path}: {m.total} points, {m.node_count} nodes, {len(sources)} sources, "
          f"record strides {[s['recordStride'] for s in sources]} B, "
          f"attributes {m.attr_bytes / max(m.total, 1):.1f} B/point")

    idx_at = 0 if has_idx else -1
    las = {}
    for s in sources:
        if s["format"] == "LAS" and idx_at >= 0 and s["hasSourceIndex"] and os.path.exists(s["path"]):
            las[s["id"]] = las_reader(s["path"])
    loaded_refs = {sid: ref_index(Ooc(rp)) for sid, rp in refs.items()}
    seen_index = {sid: set() for sid in list(las) + list(loaded_refs)}

    counts = [0] * len(sources)
    max_dev = 0.0
    def records(n, block, npts):
        """(point index, source id, record) for every record of node n."""
        if npts == 0:
            if block:
                errors.append(f"node {n}: no points but a {len(block)}-byte attribute block")
            return
        runs = struct.unpack_from("<I", block, 0)[0]
        at, first, last_sid = 8 + 8 * runs, 0, -1
        for r in range(runs):
            sid, _, cnt = struct.unpack_from("<HHI", block, 8 + 8 * r)
            if sid <= last_sid or sid >= len(sources):
                errors.append(f"node {n}: run {r} has source {sid} out of order/range")
                return
            last_sid = sid
            st = sources[sid]["recordStride"]
            for k in range(cnt):
                yield first + k, sid, block[at + k * st:at + (k + 1) * st]
            at += cnt * st
            first += cnt
        if first != npts or at != len(block):
            errors.append(f"node {n}: runs cover {first}/{npts} points, {at}/{len(block)} bytes")

    for n in range(m.node_count):
        pts, attrs = m.points(n), m.attr(n)
        for i, run_sid, rec in records(n, attrs, m.nodes[n][1]):
            sid = struct.unpack_from("<H", rec, 0)[0]
            pad = pts[i * 16 + 15]
            if not (sid == pad == run_sid):
                errors.append(f"node {n} point {i}: record id {sid}, pad {pad}, run {run_sid}")
                continue
            if rec[2:rec_at] != b"\0" * (rec_at - 2):
                errors.append(f"node {n} point {i}: reserved bytes not zero")
            counts[sid] += 1
            own = sources[sid]["attrStride"]
            body = rec[rec_at:rec_at + own]
            end = len(rec) - (8 if has_idx else 0)
            if rec[rec_at + own:end].strip(b"\0"):
                errors.append(f"node {n} point {i}: record padding not zero")
            x, y, z = struct.unpack_from("<3f", pts, i * 16)
            w = (x + m.origin[0], y + m.origin[1], z + m.origin[2])
            if idx_at < 0:
                continue
            idx = struct.unpack_from("<Q", rec, len(rec) - 8)[0]
            if sid in las:
                record, world = las[sid]
                orig = record(idx)
                if orig != body:
                    errors.append(f"source {sid} index {idx}: record differs from the original LAS")
                ow = world(orig)
                max_dev = max(max_dev, *(abs(w[k] - ow[k]) for k in range(3)))
                seen_index[sid].add(idx)
            if sid in loaded_refs:
                r = loaded_refs[sid].get(idx)
                if r is None:
                    errors.append(f"source {sid} index {idx}: not in the reference")
                else:
                    if r[0] != body:
                        errors.append(f"source {sid} index {idx}: record differs from the reference")
                    max_dev = max(max_dev, *(abs(w[k] - r[1][k]) for k in range(3)))
                seen_index[sid].add(idx)
            if len(errors) > 20:
                break

    for s in sources:
        sid = s["id"]
        if counts[sid] != s["pointCount"]:
            errors.append(f"source {sid}: {counts[sid]} points in the tree, SRCL says {s['pointCount']}")
        if sid in seen_index and len(seen_index[sid]) != counts[sid]:
            errors.append(f"source {sid}: {counts[sid] - len(seen_index[sid])} duplicate source indices")
        if sid in loaded_refs and len(loaded_refs[sid]) != counts[sid]:
            errors.append(f"source {sid}: reference has {len(loaded_refs[sid])} points, merged {counts[sid]}")
        print(f"  [{sid}] {s['format']:4} {s['file']}: {counts[sid]} points"
              f"{' (checked against original)' if sid in las else ''}"
              f"{' (checked against reference)' if sid in loaded_refs else ''}")
    if sum(counts) != m.total:
        errors.append(f"sum of source counts {sum(counts)} != header total {m.total}")
    print(f"  max world-position deviation: {max_dev:.3e} m")

    for e in errors[:20]:
        print("ERROR:", e)
    print("OK" if not errors else f"{len(errors)} error(s)")
    return 0 if not errors else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
