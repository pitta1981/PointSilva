# ooc_import — memory-safe LAS / E57 importer and OOC1 writer

A Rust re-implementation of PointSilva Core's import path:

| Module | Replaces (C++) | What it does |
|---|---|---|
| `las.rs` | `CloudReader::readLas/probeLas/peekBbox/prescan/pointDecoder` | Native LAS 1.0–1.4 reader, formats 0–10, raw records kept verbatim |
| `e57.rs`, `e57meta.rs` | `CloudReader::readE57/probeE57`, `E57Metadata.cpp` | E57 points (via the pure-Rust [`e57`](https://crates.io/crates/e57) crate), scan/image metadata read from the XML exactly as libE57Format's Simple API reads it |
| `octree.rs` | `OocCloud::build/buildNode/buildRange` | In-memory octree build |
| `streaming.rs`, `spill.rs` | `OocCloud::buildStreaming`, `SpillWriter` | Out-of-core build: plan, binning to temporary files, on-disk splits, waves |
| `writer.rs`, `format.rs` | `OocCloud::beginOutput/writeNodePayload/finalizeOutput`, `OocFormat.h` | OOC1 v3 file writer |
| `rng.rs` | `nodeSampleRng`, `drawSortedSample`, libc++ `uniform_int_distribution`/`shuffle` | Deterministic sampling, bit-compatible with the C++ builder |
| `ffi.rs` | — | C ABI used by `RustImporter.cpp` (header: `include/ooc_import.h`) |

LAZ is not handled here; it stays on the C++ laz-perf path.

## Memory safety

* `#![deny(unsafe_code)]` crate-wide. The only exception is `ffi.rs`, where
  the C boundary needs it: reading C strings, the parameter and result structs,
  and invoking callbacks.
* Every size and offset taken from the file is checked before use. A record
  length too short for X/Y/Z, a point block past EOF or a truncated section
  is reported as an error, or read as far as the data goes.
* Parallel workers receive disjoint `&mut` sub-slices carved with
  `split_at_mut`, so the compiler proves no two of them touch the same memory.
  The C++ builder relies on index arithmetic for the same guarantee.
* The writer checks what the C++ one trusts: payloads that would overflow
  their region, node slots past the reserved table, and at finalize the points
  actually written against the points declared.
* Panics are caught at the FFI boundary and become an import error, so a bug
  in the importer can never unwind into C++ or bring the viewer down.

## Equivalence with the C++ importer

Same file layout, same blobs, same plan and the same sampling seeds, so on
macOS (libc++) both importers write **the same tree**: same nodes, same point
and attribute payload in every node, same metadata. Node indices and payload
offsets can differ between any two parallel runs, of either importer, so files
are compared canonically:

```bash
PointSilvaStudio --import scan.las a.ooc --importer cpp
PointSilvaStudio --import scan.las b.ooc --importer rust
python3 tests/compare_ooc.py a.ooc b.ooc     # IDENTICAL TREE: …
```

Known, deliberate differences:

* The manifest blob says `"importedBy": "PointSilva Core OOC1 v3 importer (Rust)"`.
* Streaming an E57 whose scans carry no `cartesianBounds`: the header box is
  infinite, and the C++ builder plans on it (NaN octant boxes, a degenerate
  tree). The Rust importer does one extra read pass to compute the real box.
* LAS files whose record length cannot hold X/Y/Z are rejected. The C++
  reader decodes them by reading beyond each record.

## Building and testing

CMake builds the crate automatically (`OOC_RUST_IMPORTER=ON`, default, when
`cargo` is found). By hand:

```bash
cargo build --release            # staticlib + rlib
cargo test --release             # unit tests (RNG reference values, dates)
cargo run --release --bin ooc-import -- scan.las scan.ooc [--streaming]
cargo run --release --bin ooc-import -- --merge a.las b.e57 merged.ooc [--preserve-order]
cargo run --release --bin ooc-import -- --append cloud.ooc more.las other.e57 [--output out.ooc]
cargo run --release --bin ooc-import -- --append cloud.ooc scan.e57 --transform-file M.txt   # aligned, not registered
cargo run --release --bin ooc-import -- --compact cloud.ooc
cargo run --release --example make_test_e57 -- test.e57   # two-scan E57 with poses, for tests
cargo run --release --example make_test_e57 -- multiscan.e57
```

The streaming build reads the same testing knobs as the C++ one:
`OOC_BUILD_MEM_BUDGET_MB` (replaces the measured memory budget) and
`OOC_BUILD_NO_PRESCAN` (forces the no-prescan plan) and `OOC_TMPDIR` (where the
streaming build keeps its temporary files). By default they go next to the output,
except in a folder synced by OneDrive, iCloud Drive, Dropbox, Google Drive or Box,
where the sync client makes the file system time out: there the system temp folder
is used. Timeouts and interruptions on temporary files are retried for ~15 s before
the build fails, and the error names the file and the operating-system message.

### Merging many files

`--merge` probes every source (headers, and a bounding-box pass for sources whose
header carries no usable box) on all cores at once, then decodes the sources
concurrently: an E57 decodes on one core, so reading scales with the number of
files. The decoded batches reach the builder in a fixed order — round-robin over
a window of the lowest unfinished sources, one batch each — so the result does not
depend on thread scheduling (two runs give the same tree). It differs from the
order "source 0 whole, then source 1…", which is why a merged tree is not
byte-comparable with one made by an older build. `OOC_MERGE_READERS=N` sets the
number of concurrent readers (1 = one source at a time); `OOC_FORCE_BBOX_PASS=1`
forces the bounding-box pass (testing).

### Adding registered data to an existing file

`--append TARGET.ooc SRC...` (`append.rs`; `PointSilvaStudio --append`, File → Add
registered data to this cloud…) inserts LAS / E57 / OOC1 points that are already
in the target's coordinate system into its octree instead of rebuilding it. The
target is cloned (copy-on-write where the file system can: no data copied), only
the nodes whose content changes are appended to the clone, the index, blobs and
header are rewritten, and the clone replaces the target only once it is complete
and synced — or goes to `--output`, leaving the target untouched.

Internal nodes stay uniform samples of their subtrees: a node whose subtree
receives new points redraws its sample over old and new points in proportion and
passes the rest down; a subtree that receives only points displaced from above
absorbs them into its root (a uniform sample again, just larger — up to 1.5 ×
internalMax, then the surplus goes further down), leaving the rest of the subtree
byte for byte as it was; overflowing leaves become subtrees built by the regular
TreeBuilder; points outside the root box grow the tree upwards, the new roots'
samples pulled up from below. The result is multi-source: a single-source target
becomes source 0 (its attribute blocks are rewritten once with the record header),
each added file a new source. `.ooc1mask` is carried over point by point,
`.ooc1stats` and `.dens` are deleted, `.ooc1sources` stays valid (ids and names are
unchanged).

The added data can be larger than memory. When it does not fit the budget (half
the available memory; `--memory MB` sets it on the command line) it is written to
temporary files next to the output (`bigset.rs`) and distributed down the tree one
level per sequential pass — a node's share of the new points drawn by index in
the pass that splits the rest into per-octant files — until each piece fits and
takes the in-memory path. A piece lying in one octant of a node gives the node its
sample by random access and goes down without being rewritten, so a root box far
larger than the data costs no passes. Changed nodes are written as soon as their
subtree is done once they take more than a quarter of the budget. The temporary
files need up to about twice the size of the added data. In tests (20 M points,
1.4 GB of work records, a 128 MB budget) the result is identical in its points to
the in-memory insertion; the passes read 2.7–3 × the new data from temporary
files (11 s for data overlapping the cloud, 16–27 s for data far outside it).

The old payloads of rewritten nodes (and, for a converted single-source target,
its old attribute blocks) are obsolete once the tree references their new
versions, and are removed before the commit (`compact.rs`): a frontier is chosen,
the payloads past it move into the gaps before it where they fit (largest first,
best fit) or slide down right after it, and the file is cut short. Payloads before
the frontier are not touched, and the frontier is picked among candidates whose
cost stays bounded — in proportion to the obsolete bytes plus the bytes the append
itself wrote (moving those again costs no more than writing them did). Within that
bound the smallest file wins, in steps of 64 bytes, then the one moving least.
`--compact FILE.ooc` runs the same compaction on its own, for any v3 file (node
indices and point order unchanged, so sidecars stay valid).

### Files as small as the format allows

Every file the crate writes — import (in memory or streaming), merge, append,
compact — is laid out by the same planner and verified before it is reported
done:

* **Packing.** The node table of a fresh file is reserved for an upper bound on
  the node count; at the end the slack the real count leaves is filled with
  payloads from the end of the file, or, when none is small enough, the payloads
  slide down (a fresh file may be moved whole up to 1 GiB). The attribute table,
  the blobs and their directory go wherever the planner puts them. Blobs added
  after a build (the merge's source list) are laid out again with the rest, not
  appended after the old directory.
* **Alignment** is 8 bytes, what the readers need (points are read in place as
  floats, attribute records may start with doubles, the tables hold u64): the
  only unused bytes are < 8 after a piece whose length is not a multiple of 8.
* **Verification** (`compact::check_layout`): every byte of the written file is
  accounted to a piece — header, node table, attribute table, payloads, blobs,
  directory — no two pieces overlap and none runs past the end (an error
  otherwise), and the unused bytes are reported. `tests/ooc_space.py FILE.ooc
  [--max-waste N]` does the same accounting from Python, with a breakdown.

Measured (synthetic LAS, 1.5 M + 2 M points): import, streaming import, merge,
streaming merge, append and compact all leave 0 bytes of waste and 13–116 bytes
of alignment padding; before, the node-table slack and the compaction residue
left 75–275 KB.

### Adding aligned (unregistered) data

`--transform` / `--transform-file` (FFI: `ooc_rs_append(…, transform16, …)`)
gives the append a rigid transformation — row-major 4×4, world → world — found
by aligning the data to the cloud (PointSilva Studio: File → Import and align data…,
`PointSilvaStudio --align`, `PointSilvaStudio --register`). The added points are moved before
they are inserted, and the archive follows them (`rigid.rs`), so an export gives
the aligned data: LAS records get their X/Y/Z recomputed from the record's own
integers under the new offset T·(old offset) (requantisation ≤ half a scale
step), E57 records stay untouched and every scan and image pose becomes T·pose.
The aligned source takes the cloud's CRS (WKT blob, LAS projection VLRs, E57
coordinateMetadata), and its SRCL entry records the transformation
(`registration.matrix`, composed with any earlier one).

Checks: `tests/check_ooc_tree.py` (tree invariants, file regions, sampling
uniformity, mask), `tests/check_merged_ooc.py` (records against the originals).
