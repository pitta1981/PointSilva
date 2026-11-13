# ooc_import — memory-safe LAS / E57 importer and OOC1 writer

A Rust re-implementation of OocViewer's import path:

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
OocViewer --import scan.las a.ooc --importer cpp
OocViewer --import scan.las b.ooc --importer rust
python3 tests/compare_ooc.py a.ooc b.ooc     # IDENTICAL TREE: …
```

Known, deliberate differences:

* The manifest blob says `"importedBy": "OocViewer OOC1 v3 importer (Rust)"`.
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
