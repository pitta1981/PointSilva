#!/usr/bin/env python3
"""Structural check of an OOC1 v3 octree — what an incremental update
(ooc-import --append) must preserve.

    python3 tests/check_ooc_tree.py cloud.ooc [--mask]

Checks:

  * every node is reached exactly once from the root, levels increase by one
    per step, a child's box lies inside its parent's;
  * every point lies inside its node's box, and on the side of each split
    plane its octant says (split planes read from the children's boxes);
  * node sizes: leaves hold at most leafMax points unless at the depth cap;
    internal nodes report their size against internalMax (an update may let
    them grow to 1.5 × internalMax);
  * the point payloads, attribute blocks, attribute table, blobs and blob
    directory of the file never overlap each other or the header + node table;
  * sampling: for multi-source files, the share of each source in every
    internal node's sample against its share in that node's subtree (a
    z-score; |z| stays small when the samples are uniform);
  * --mask: the .ooc1mask sidecar, if present, matches the node table.

Exit status 0 when everything checks out, 1 otherwise.
"""

import math
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from compare_ooc import Ooc  # noqa: E402


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    path = argv[1]
    check_mask = "--mask" in argv[2:]
    m = Ooc(path)
    errors, notes = [], []
    n = m.node_count
    nodes = m.nodes  # (off, count, mask, c0..c7, bmin3, bmax3, level, self)

    def box(i):
        nd = nodes[i]
        return np.array(nd[11:14], dtype=np.float32), np.array(nd[14:17], dtype=np.float32)

    # ── reachability, levels, boxes ─────────────────────────────────────────
    seen = [0] * n
    parent = [-1] * n
    order = [0]
    seen[0] = 1
    for i in order:
        nd = nodes[i]
        pmin, pmax = box(i)
        for o in range(8):
            c = nd[3 + o]
            if c < 0:
                if nd[2] >> o & 1:
                    errors.append(f"node {i}: child mask bit {o} set without a child")
                continue
            if not nd[2] >> o & 1:
                errors.append(f"node {i}: child {o} not in the child mask")
            if c >= n or seen[c]:
                errors.append(f"node {i}: child {c} out of range or reached twice")
                continue
            seen[c] = 1
            parent[c] = i
            order.append(c)
            if nodes[c][17] != nd[17] + 1:
                errors.append(f"node {c}: level {nodes[c][17]} under level {nd[17]}")
            cmin, cmax = box(c)
            if (cmin < pmin).any() or (cmax > pmax).any():
                errors.append(f"node {c}: box outside its parent {i}")
    if sum(seen) != n:
        errors.append(f"{n - sum(seen)} node(s) unreachable from the root")

    # ── points inside boxes and on the right side of the split planes ───────
    total = 0
    max_internal = 0
    big_internal = 0
    leaf_over = 0
    for i in range(n):
        nd = nodes[i]
        cnt = nd[1]
        total += cnt
        is_leaf = nd[2] == 0
        if is_leaf:
            if cnt > m.leaf_max and nd[17] < m.max_level:
                leaf_over += 1
        else:
            max_internal = max(max_internal, cnt)
            if cnt > m.internal_max * 1.5:
                big_internal += 1
        if cnt == 0:
            continue
        pts = np.frombuffer(m.points(i), dtype=np.float32).reshape(cnt, 4)[:, :3]
        bmin, bmax = box(i)
        if ((pts < bmin) | (pts > bmax)).any():
            bad = int(((pts < bmin) | (pts > bmax)).any(axis=1).sum())
            errors.append(f"node {i}: {bad} point(s) outside its box")
        p = parent[i]
        if p >= 0:
            o = [k for k in range(8) if nodes[p][3 + k] == i][0]
            cmin, cmax = box(i)
            for a in range(3):
                plane = cmin[a] if o >> a & 1 else cmax[a]
                wrong = (pts[:, a] < plane) if o >> a & 1 else (pts[:, a] >= plane)
                if wrong.any():
                    errors.append(f"node {i}: {int(wrong.sum())} point(s) on the wrong side of axis {a}")
    if total != m.total:
        errors.append(f"node table holds {total} points, header says {m.total}")
    if leaf_over:
        errors.append(f"{leaf_over} leaf node(s) above leafMax {m.leaf_max} before the depth cap")
    if big_internal:
        errors.append(f"{big_internal} internal node(s) above 1.5 × internalMax")
    notes.append(f"largest internal node: {max_internal} points (internalMax {m.internal_max})")

    # ── file regions never overlap ──────────────────────────────────────────
    ranges = [(0, 256 + 80 * n, "header+node table")]
    for i in range(n):
        if nodes[i][1]:
            ranges.append((nodes[i][0], nodes[i][1] * 16, f"points {i}"))
        if m.attrs and m.attrs[i][1]:
            sz = m.attrs[i][2] * 8 if m.flags & 2 else m.attrs[i][1] * m.stride
            ranges.append((m.attrs[i][0], sz, f"attrs {i}"))
    if m.attr_table:
        ranges.append((m.attr_table, 16 * n, "attr table"))
    if m.blob_dir:
        ranges.append((m.blob_dir, 32 * m.blob_count, "blob dir"))
        m.f.seek(m.blob_dir)
        raw = m.f.read(32 * m.blob_count)
        for k in range(m.blob_count):
            tag, fl, off, size, _ = struct.unpack_from("<IIQQQ", raw, 32 * k)
            if size:
                ranges.append((off, size, f"blob {struct.pack('<I', tag)!r}/{fl:#x}"))
    ranges.sort()
    size = os.path.getsize(path)
    for (a, la, na), (b, lb, nb) in zip(ranges, ranges[1:]):
        if a + la > b:
            errors.append(f"overlap: {na} [{a}, {a + la}) and {nb} [{b}, {b + lb})")
            if len(errors) > 30:
                break
    if ranges[-1][0] + ranges[-1][1] > size:
        errors.append(f"{ranges[-1][2]} runs past the end of the file")
    live = sum(r[1] for r in ranges)
    notes.append(f"file {size / 2**20:.1f} MB, referenced {live / 2**20:.1f} MB, "
                 f"unreferenced {(size - live) / 2**20:.1f} MB")

    # ── sampling uniformity (multi-source) ──────────────────────────────────
    if m.schema == 3 and m.flags & 2:
        nsrc = max(1, struct.unpack_from("<I", open(path, "rb").read(256), 144)[0])
        per = np.zeros((n, nsrc), dtype=np.int64)
        for i in range(n):
            if nodes[i][1]:
                pad = np.frombuffer(m.points(i), dtype=np.uint8).reshape(-1, 16)[:, 15]
                per[i] = np.bincount(pad, minlength=nsrc)[:nsrc]
        sub = per.copy()
        for i in reversed(order):
            if parent[i] >= 0:
                sub[parent[i]] += sub[i]
        zmax, zat = 0.0, -1
        for i in range(n):
            k = per[i].sum()
            if nodes[i][2] == 0 or k < 100:
                continue
            tot = sub[i].sum()
            for s in range(nsrc):
                pi = sub[i, s] / tot
                if 0.0 < pi < 1.0:
                    z = (per[i, s] - k * pi) / math.sqrt(k * pi * (1 - pi) * max(1e-9, 1 - k / tot) + 1e-12)
                    if abs(z) > abs(zmax):
                        zmax, zat = z, i
        notes.append(f"sampling: largest |z| of a source's share in a node sample = {abs(zmax):.2f}"
                     + (f" (node {zat}, level {nodes[zat][17]})" if zat >= 0 else ""))
        if abs(zmax) > 6:
            errors.append(f"node {zat}: source shares in its sample deviate from its subtree (z = {zmax:.1f})")

    # ── spatial uniformity: a node's sample spread over its octants like its
    #    subtree is (any file; compare against a fresh import as baseline) ──
    subtot = [nodes[i][1] for i in range(n)]
    for i in reversed(order):
        if parent[i] >= 0:
            subtot[parent[i]] += subtot[i]
    zs = []
    for i in range(n):
        nd = nodes[i]
        k = nd[1]
        if nd[2] == 0 or k < 1000:
            continue
        pts = np.frombuffer(m.points(i), dtype=np.float32).reshape(k, 4)[:, :3]
        c = (box(i)[0] + box(i)[1]) * np.float32(0.5)
        for o in range(8):
            ch = nd[3 + o]
            if ch >= 0:
                cmin, cmax = box(ch)
                for a in range(3):
                    c[a] = cmin[a] if o >> a & 1 else cmax[a]
                break
        octs = ((pts[:, 0] >= c[0]).astype(int) | ((pts[:, 1] >= c[1]).astype(int) << 1)
                | ((pts[:, 2] >= c[2]).astype(int) << 2))
        own = np.bincount(octs, minlength=8)
        tot = subtot[i]
        for o in range(8):
            ch = nd[3 + o]
            region = own[o] + (subtot[ch] if ch >= 0 else 0)
            pi = region / tot
            if 0.0 < pi < 1.0 and tot > k:
                var = k * pi * (1 - pi) * (1 - k / tot)
                zs.append(((own[o] - k * pi) / math.sqrt(var), i))
    if zs:
        zabs = np.array([abs(z) for z, _ in zs])
        worst = max(zs, key=lambda t: abs(t[0]))
        notes.append(f"spatial sampling: |z| of octant shares — mean {zabs.mean():.2f}, "
                     f"95th pct {np.percentile(zabs, 95):.2f}, max {abs(worst[0]):.2f} (node {worst[1]})")

    # ── mask sidecar ────────────────────────────────────────────────────────
    if check_mask and os.path.exists(path + ".ooc1mask"):
        b = open(path + ".ooc1mask", "rb").read()
        magic, ver, nc, ne = struct.unpack_from("<IIII", b, 0)
        at = 16 + 64 * 36
        flagged = 0
        if nc != n:
            errors.append(f"mask: {nc} nodes, cloud has {n}")
        for _ in range(ne):
            ni, c = struct.unpack_from("<iI", b, at)
            at += 8
            if ni >= n or nodes[ni][1] != c:
                errors.append(f"mask: node {ni} with {c} flags does not match")
            flagged += sum(1 for v in b[at:at + c] if v)
            at += c
        notes.append(f"mask: {ne} node(s), {flagged} flagged point(s)")

    print(f"{path}: {m.total} points, {n} nodes, depth cap {m.max_level}")
    for s in notes:
        print("  " + s)
    for e in errors[:30]:
        print("ERROR:", e)
    print("OK" if not errors else f"{len(errors)} error(s)")
    return 0 if not errors else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
