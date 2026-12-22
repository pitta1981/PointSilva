# PointSilva — large point clouds, out of core

PointSilva is two products built from this repository:

* **PointSilva Core** ([`core/`](core/)) — the library that reads, writes,
  converts and serves point clouds: the OOC1 format, the Potree and COPC
  backends, LAS/LAZ/E57 import and export.
* **PointSilva Studio** ([`studio/`](studio/)) — the desktop application that
  views and processes them, built on Core. The executable is `PointSilvaStudio`.

Studio is an interactive viewer for LiDAR/point cloud datasets of arbitrary
size. It uses a greedy screen-space LOD system over Core's out-of-core octree
to render hundreds of millions of points in real time.

## Downloading a ready-to-run build

GitHub **Releases** provides native archives for `ubuntu-latest`, `macos-latest`
and `windows-latest`, including Qt/VTK, PDAL, ONNX Runtime CPU and the KPConv
models with their JSON contracts. Extract the archive and run `bin/PointSilvaStudio`
(Linux), `bin/PointSilvaStudio.exe` (Windows) or `PointSilvaStudio.app` (macOS). Select an ONNX
file from the included `models` directory when configuring AI classification.

The Linux build requires a graphical desktop, OpenGL drivers and a glibc version
at least as recent as the Ubuntu runner. The macOS archive targets the runner's
CPU architecture and is ad-hoc signed, without Apple notarization.

Push a version tag to build and publish all three archives together:

```bash
git tag v1.0.0
git push origin v1.0.0
```

The version itself is set in one place, `project(PointSilva VERSION …)` in
`CMakeLists.txt`: update it before tagging. With `PS_EXPECTED_VERSION=v1.0.0` in
the environment, a build whose version differs stops with an error.

**Actions → Build and release → Run workflow** builds downloadable artifacts
without publishing a release. Pull requests do not trigger the workflows.
The workflows call `build_unix.sh` (Linux/macOS) and `build_windows.ps1`
(Windows). The same scripts initialize the Git submodules, prepare PDAL with
pinned vcpkg ports, download a
checksum-verified ONNX Runtime SDK, build the application and package it with
CMake/CPack. VTK is built automatically when missing. Dependencies stay in
`.deps/`, build output in `build-release/`, and archives in `dist/`.

To reproduce a release locally, install Git,
CMake, Ninja, Python 3, a C++20 compiler and Rust/Cargo. Qt is detected by
CMake; if missing (or older than 6.7 for packaging), the superbuild downloads
and compiles Qt **6.10.2**, on both local machines and GitHub runners. An
existing Qt SDK can optionally be selected with `QT_ROOT_DIR`, pointing to the
directory containing `lib/cmake/Qt6`. On Windows use the Visual Studio C++
tools and an MSVC x64 SDK if selecting an existing Qt installation.

Linux (Ubuntu) also needs:

```bash
sudo apt-get install curl zip unzip tar bison flex perl build-essential cmake git ninja-build python3 libx11-dev libx11-xcb-dev libxcb1-dev libxcb-glx0-dev libxcb-randr0-dev libxcb-shape0-dev libxcb-shm0-dev libxcb-sync-dev libxcb-util-dev libxcb-xfixes0-dev libxext-dev libxfixes-dev libxi-dev libxrender-dev libxcb-cursor-dev libxcb-keysyms1-dev libxcb-icccm4-dev libxcb-image0-dev libxcb-render-util0-dev libxcb-xkb-dev libxkbcommon-dev libxkbcommon-x11-dev libfontconfig1-dev libfreetype-dev libsm-dev libice-dev libegl1-mesa-dev autoconf autoconf-archive automake libtool pkg-config patchelf libxerces-c-dev libgl1-mesa-dev libglu1-mesa-dev libxkbcommon-x11-0 libxcb-cursor0
bash ./build_unix.sh
```

On macOS, install the Xcode command line tools and Homebrew prerequisites:

```bash
brew install cmake git ninja python xerces-c libomp autoconf autoconf-archive automake libtool pkg-config
bash ./build_unix.sh
```

On Windows, from PowerShell:

```powershell
./build_windows.ps1
```

The default runs all phases. To run them separately, pass `dependencies`,
`build` or `package` to the Unix script, or `-Phase dependencies`, `-Phase build`
or `-Phase package` to the Windows script. GitHub Actions uses these phases to
restore/save caches between steps. `BUILD_JOBS` defaults to 3; `BUILD_TYPE`
defaults to Release, `QT_VERSION` to 6.10.2 and `VTK_VERSION` to 9.6.0. System
tools must already be installed; the scripts do not run apt or brew. The
workflow installs system prerequisites, then invokes these same scripts.

The first build can take several hours; subsequent builds reuse
cached PDAL dependencies and installed Qt/VTK libraries. Each is saved after a
complete installation even if the application build or packaging later fails.
The Qt/VTK caches are specific to the OS, CPU architecture, runner image/toolchain, Qt
and VTK versions, build configuration and dependency build settings. Changes
to application code or packaging alone do not invalidate it.

## Storage backends

The octree the renderer walks can come from either of two storage backends,
chosen automatically from the file's content. Everything above them — LOD
selection, lasso/plane selection, neighbour search, noise and tresse detection,
AI classification — talks to the same `ICloudSource` interface and neither knows
nor cares which one is in use.

| | **OOC1** (native) | **COPC** (standard) |
|---|---|---|
| File | `.ooc`, produced by importing | `.copc.laz`, opened as delivered |
| Import step | full read + octree build | **none** |
| On disk | ~16 B/point + attributes | ~2–8 B/point (LAZ-compressed) |
| Node access | memcpy from mmap, or zero-copy pointer | LASzip decode per node |
| Interoperability | exports back to LAS/LAZ/E57 | reads/writes with PDAL, QGIS, untwine, … |

Neither is strictly better: OOC1 buys read speed with disk space and a one-off
conversion, COPC buys zero setup and a standard on-disk format with per-access
decode cost. `--bench` measures the trade-off on your own data (see below).

## OOC1 v3 — a container, not just a cache

Up to v2 a `.ooc` was a rendering cache: 16-byte points and a bounding box, with
georeferencing, per-point attributes and the source file's own header discarded
at import. It could be drawn, but never handed to anyone.

v3 keeps everything and stays exactly as fast to draw, by keeping the two
concerns in physically separate regions of the file:

* the **render payload** is unchanged — a flat `Point3f` array per node,
  memory-mapped, zero-copy. `--bench` reports the same 16 B/point of file
  traffic on a v3 file as on a v2 one, because the archive side is never touched
  while rendering.
* the **archive payload** is a parallel per-node attribute stream plus a
  directory of source-metadata blobs, read only when something asks for them.

What survives an import:

| Source | Per point | Metadata |
|---|---|---|
| LAS / LAZ | the point record **verbatim** — every field, including extra bytes and vendor dimensions this code has never parsed | public header, VLRs and EVLRs byte for byte; CRS extracted to WKT |
| E57 | a declared canonical field set (cartesian and/or spherical in the scanner-local frame, intensity, colour, row/column, returns, timestamps, normals, invalid flags, scan index) | the XML section verbatim, plus a JSON projection of every scan header, pose, limits, and the embedded Image2D photographs |

The local origin the coordinates were shifted by is recorded too, so a v3 file
knows where on Earth it is — a v1/v2 file does not.

**Round-trip fidelity.** `--preserve-order` additionally stores each point's
index in the source file (+8 B/point, off by default). With it, a LAS import
followed by an export is **byte-identical to the original**; without it, every
value is still preserved and only record order differs. E57 export rebuilds
scans, poses, images and all stored point fields; it is faithful but not
byte-identical, since E57 has no fixed record layout to copy and the physical
encoding is libE57Format's to choose.

## Formats

| Format | Import | Export |
|--------|--------|--------|
| `.ooc` | Native — opened directly | — |
| `.copc.laz` | When laz-perf is present (submodule, auto-built) — opened directly, no import | — |
| `.las` | Always, lossless | Always |
| `.laz` | With laz-perf, lossless; PDAL fallback is geometry-only | With laz-perf |
| `.e57` | When libE57Format is present (submodule, auto-built), lossless | When libE57Format is present |

`.las` and `.e57` are imported by default by the **Rust importer**
(`core/rust/ooc_import`, see [its README](core/rust/ooc_import/README.md)): a
memory-safe re-implementation of the LAS/E57 readers and of the OOC1 writer
that produces the same files as the C++ code. The C++ importer stays available
with `--importer cpp` or `OOC_IMPORTER=cpp`, and always handles `.laz`.

### Merging several clouds into one file

Several `.las` / `.e57` files (mixed freely), or several `.ooc` files, can be
merged into **one** `.ooc` and viewed together — select them when opening the
viewer, use **File → Import & merge clouds…** (Ctrl+Shift+O), or use `--merge`.
The result can contain up to 255 original sources. OOC and LAS/E57 inputs
cannot be mixed in one merge. Rust importer only.

The GUI asks for a destination directory before converting or merging.
An OOC merge rebuilds the octree over all input points, retaining source
records and any original point indices already present. Hidden-point masks and
labels are carried to the rebuilt tree; labels with the same name and different
colours are kept separately with automatically disambiguated names. The merge
fails if the combined labels exceed 64 or a mask is invalid. Source visibility,
colour and lock sidecars are not copied.
Inputs must already share a coordinate system; no reprojection is performed.

* All points share one octree, in one common frame (origin = centre of the
  union of the sources' boxes). Sources are merged as given, **without
  reprojection**: they must already share a coordinate system. The import
  warns when the merged extent is so large that float32 render coordinates
  lose millimetre resolution (typically: one source local, one georeferenced).
* Every point keeps the id of its source file, in two places: the spare byte
  of the 16-byte render point (`Point3f::pad`), and the first two bytes of its
  attribute record. **View → Color by → Source file** colours by it.
* The **Sources** drop-down in the toolbar (merged files only) lists every
  source with its id, colour, visibility and lock. Colour: click the swatch
  (the view switches to *Source file* colouring). Visibility: a source that is
  off is not drawn and not selectable — lasso, surface, noise, tress and AI
  results all keep only the sources that are on. Lock: a locked source stays
  visible but Hide / Label / Unhide-all leave its points untouched. The state
  is saved next to the cloud, in `<cloud>.ooc1sources`.
  Limitation: tools that look at neighbourhoods (noise, AI classification)
  still read the points of hidden sources as context; only their *results*
  are restricted. The point budget is also still planned on whole nodes, so
  with most sources off the view is correct but not denser.
* Each source keeps its own record (raw LAS record / canonical E57 record) and
  its own metadata (LAS header + VLRs, E57 XML, scans, images, CRS), so each
  can be **exported back on its own**: File → Export cloud… asks which source,
  or `--export merged.ooc out.las --source N`. With `--preserve-order` the
  exported LAS is byte-identical to the original.
* Each source's records keep their own size in the file: inside every node
  the points are grouped by source and stored as one run per source, so a
  LAS next to a field-rich E57 pays no padding (8 B/point of source header
  on top of the record, plus 8 with `--preserve-order`). The render payload
  stays 16 B/pt and is drawn exactly as any other file.

Layout details: *Multi-source files* in [OocFormat.h](core/format/OocFormat.h) and
[merge.rs](core/rust/ooc_import/src/merge.rs). `tests/check_merged_ooc.py` checks a
merged file point by point against its sources.

### Adding data to an existing cloud, registered or not

* **File → Add registered data to this cloud…** (`--append`): `.las` / `.e57` /
  `.ooc` data already in the cloud's coordinate system is inserted into its
  octree; only the nodes that change are rewritten, the old copies of those
  nodes are removed from the file, and each added file becomes a source.
* **File → Import and align data to this cloud…**: data that is *not*
  registered is first read into a temporary `.ooc` (any size: it is viewed
  with the same LOD), then aligned in a window with three views — the cloud,
  the data, and an overlay of the two:
  1. *coarse*: click the same point in the cloud and in the data, at least
     three well-spread pairs; the rigid transformation that minimises the
     distances between the pairs is computed in closed form (Horn's
     quaternion method), with each pair's residual shown to catch a wrong
     click. Pairs can be saved and loaded (`rx ry rz  mx my mz` per line,
     world coordinates);
  2. *fine*: Generalized-ICP (plane-to-plane, Segal et al. 2009) on samples of
     the overlap, with a correspondence distance halved round after round
     down to a few point spacings.
  The data is then inserted with that transformation; its archived LAS
  records / E57 poses are moved too, so an export gives the aligned data, and
  it takes the cloud's coordinate system. Rigid transformations only. The
  matrix can be saved and loaded again (*Load matrix… / Save matrix…*), and is
  offered for saving if the insertion fails.
* Both insert data of any size: what does not fit in memory goes through
  temporary files next to the cloud (up to about twice the size of the added
  data; free space is checked before the alignment starts).
* Without the main window: `--align ref.ooc data.ooc` opens the alignment
  window, `--register ref.ooc data.ooc --pairs pairs.txt` does it headless;
  both print the matrix that `--append … --transform-file` takes.

### Exporting sources, aligned or as they were

**File → Export sources…** (Ctrl+Shift+E) writes chosen sources of the cloud —
the files imported, merged, added or aligned into it — with a dialog that lists
them (format, points, alignment: angle and shift, matrix in the tooltip):

* **Format**: LAS, LAZ or E57, whatever format a source came from. A source
  written to its own format keeps everything (LAS: every record byte, header and
  VLRs; E57: scans, poses, images, stored fields). A conversion keeps what the two
  formats share — coordinates, intensity, colour, returns, time — and the dialog
  says what it drops (LAS classification has no E57 field; E57 spherical
  coordinates, row/column, normals and images have no LAS one).
* **Files**: one per source, or all in one. One LAS file is LAS 1.4 point
  format 6 (7 with colour), each point keeping its source's point source id (the
  scan index for E57 sources); one E57 file has the E57 sources' scans and images
  and one scan per LAS source.
* **Coordinates of aligned sources**: *aligned* (as the cloud stores them, in its
  coordinate system) or *original* — moved back by the inverse of their
  registration and declaring the coordinate system they had before (recorded at
  alignment). LAS sources get X/Y/Z requantised at their own scale under a moved
  offset, every other byte kept; E57 sources get their poses moved, records
  untouched. Unaligned sources are written as they are.
* **Registration matrix**: next to each file from an aligned source,
  `<name>_registration.txt` — 4×4 row-major, original → cloud coordinates — which
  *Load matrix…* in the alignment window and `--append --transform-file` read.

Verified on a cloud with an unaligned LAS, an aligned LAS and an aligned
two-scan E57: every combination (LAS/E57, per source/combined, aligned/original)
read back within the LAS quantisation of the expected coordinates; exports in
original coordinates reproduce the files as they were before alignment exactly
(same LAS integers and offset, same E57 coordinates); the coordinate system is the
cloud's in aligned exports and the original one in original exports.

## Command line

`--version` prints version, build, commit and date and exits; `--no-splash`
starts the application without the splash screen (the command-line modes below
never show it).

```bash
PointSilvaStudio <file>                       # open (imports first if needed)

PointSilvaStudio --import <src> [<out.ooc>] [--preserve-order] [--streaming]
                                       # headless conversion to .ooc

PointSilvaStudio --importer rust|cpp ...      # which importer handles .las/.e57
                                       # (also: OOC_IMPORTER=rust|cpp)

PointSilvaStudio --export <in.ooc> [<out.las|.laz|.e57>] [--no-order] [--source N]
                                       # write it back out (merged file: source N)

PointSilvaStudio --export-sources <in.ooc> [--sources all|aligned|0,2,...]
          [--format las|laz|e57] [--frame aligned|original]
          (--out-dir DIR | --out FILE | --combined FILE) [--no-matrix] [--no-order]
                                       # File → Export sources… headless
PointSilvaStudio --export-sources-dialog <in.ooc>
                                       # its dialog on its own

PointSilvaStudio --merge <out.ooc> <src1> <src2> ... [--preserve-order] [--streaming]
                                       # several .las/.e57 → one multi-source .ooc

PointSilvaStudio --append <cloud.ooc> <src1> [<src2> ...] [--output <out.ooc>]
          [--transform "m00 ... m33" | --transform-file M.txt]
                                       # add data to an existing cloud (moved by a rigid 4x4)

PointSilvaStudio --align <ref.ooc> <data.ooc> [--pairs pairs.txt] [--out M.txt]
                                       # alignment window: pairs + G-ICP → matrix
PointSilvaStudio --register <ref.ooc> <data.ooc> [--pairs pairs.txt] [--init M]
          [--max-dist D] [--samples N] [--no-fine] [--out M.txt]
                                       # the same, headless

PointSilvaStudio --bench <file> [<file2>] \
          [--repeat N] [--threads N] [--budget N|0] \
          [--first-frame N] [--first-frame-warm N] [--first-frame-level N] \
          [--file-order] [--priority-order] [--priority-spacing PX] \
          [--random-hint] [--no-prefetch] [--sector-prefetch [BYTES]] [--csv]
```

A round trip, and the check that it was one:

```bash
PointSilvaStudio --import scan.las scan.ooc --preserve-order
PointSilvaStudio --export scan.ooc roundtrip.las
cmp scan.las roundtrip.las          # identical
```

In the GUI the same actions are **File → Open cloud…** and
**File → Export cloud…** (Ctrl+E); the import dialog reports up front exactly
what this build can preserve from the source you picked.

## Navigating the view

Besides the mouse trackball, the round **view gizmo** in the bottom-left corner
of the 3-D view moves the camera by plane and by axis. It always shows the world
axes as the camera sees them.

* **Rings** (one per plane — XY, XZ, YZ): drag along a ring to rotate the view
  in that plane, i.e. around the perpendicular axis, through the point the
  camera looks at.
* **Arrows** (X, Y, Z): drag an arrow to move the view along that axis.
  Double-click an arrow tip to look at the scene from that axis.

Both grab the scene: what is under the cursor follows it. Each gesture is one
step of *Previous view*, and the cloud is drawn at interactive quality while it
lasts, as with the trackball. Outside the round area the mouse reaches the view
as usual.

## Colouring by attribute

**View → Color by** switches what a point's colour means, live and without
reimporting. Always available: **Original colour** (the stored RGB, or an
elevation ramp baked in at import for a file with none), **Elevation**
(recomputed live from height, independent of stored colour) and **Density**
(local point density, same as the toolbar ◈ button — the two stay in sync).

For a file imported with attributes (see above), the menu additionally lists
every per-point field it actually carries — the entries for fields the loaded
file *doesn't* have stay disabled rather than showing nothing useful:

| Field | LAS/LAZ | E57 |
|---|---|---|
| Intensity | ✓ | ✓ |
| Classification | ✓ | — |
| Return number / number of returns | ✓ | ✓ |
| Scan angle | ✓ | — |
| GPS time / timestamp | ✓ (formats with GPS time) | ✓ |
| User data | ✓ | — |
| Point source ID | ✓ | — |
| Near-infrared (NIR) | ✓ (formats 8/10) | — |
| Scan index (which scan a point came from) | — | ✓ |

Discrete fields (classification, return counts, scan index) get a fixed
categorical palette; continuous fields (intensity, scan angle, GPS time, …)
get a ramp normalised to whatever range is actually on screen, so it stays
readable as you zoom in.

`--bench` runs the viewer's own access pattern — breadth-first octree descent,
loading node payloads with the same reader concurrency LodManager uses
(32 readers by default on an 8-core machine: node loads are page-fault-wait
bound, not CPU-bound, so oversubscribing the core count keeps more reads in
flight — see `ICloudSource::ioThreadCount()`) — against a file and reports
open time, first-frame latency, throughput, file traffic, decode time and
per-thread CPU time (to tell a CPU-bound bottleneck from an I/O-bound one).
Given two files it also prints a side-by-side comparison and verifies that
both decoded the *same* cloud, so the timings are known to be measuring
identical work:

```bash
PointSilvaStudio --import scan.las scan.ooc
pdal pipeline copc.json                       # scan.las -> scan.copc.laz
PointSilvaStudio --bench scan.ooc scan.copc.laz --repeat 3
```

Every run additionally measures a *level-capped* first frame — replaying
`preloadTopLevels(2)` exactly, BFS by octree level rather than by point
budget — next to the usual points-budget one, since the two answer different
questions (backend comparison vs. the real preload latency the viewer pays
on open).

Two flags exist to measure the traversal against something other than plain
BFS-to-budget, both diagnostic rather than defaults (the viewer's actual
`LodManager::selectCut` cut and prefetch pattern don't generalise across
backends the way BFS does, which is why BFS stays the default for
comparing backends):

- `--priority-order` replays `selectCut`'s camera-driven octree cut — same
  priority queue, frustum culling and coverage criterion — against a
  synthetic camera framing the whole cloud, and reports how far it diverges
  from BFS at the same point budget.
- `--sector-prefetch [BYTES]` merges the upcoming nodes' byte ranges into
  contiguous `madvise` blocks (default 8 MB) instead of one call per node,
  and reports how many prefetch calls each strategy issued. Whether it helps
  is dataset-dependent — a clear win when traversal order happens to
  correlate with on-disk layout, negligible when the octree is scattered
  across a much larger file — so it stays opt-in rather than replacing
  per-node prefetch.

Storage metrics for the file currently open are also available in the GUI under
**File → Storage metrics…**, including what the running session has actually
fetched so far. The panel also reports metadata-based world-coordinate bounds,
box center and dimensions, box-based density ratios, octree statistics and,
for multi-source OOC files, each source's point count and stored bounds. Bounds
may be conservative; the box center is not the centroid of the points, and
box-based ratios are not local or surface densities. The point centroid is also
computed in the background by reading all stored points; the operation can be
cancelled and its reads contribute to subsequent session I/O metrics. Counts and
the centroid include hidden points.

## Source layout

The code is split in two, along the line between *having* the points and
*using* them:

| Directory | Builds | Contents |
|-----------|--------|----------|
| [`core/`](core/) | PointSilva Core — static library `pointsilva_core` (CMake alias `PointSilva::Core`) | Reads, writes, converts and serves point clouds. Depends on Qt Core only: no VTK, no Qt Widgets. |
| &nbsp;&nbsp;`base/` | | `ICloudSource` (the contract every backend serves points through), `SelectionResult`, `RigidTransform`, mmap / spill / threading helpers, build metrics |
| &nbsp;&nbsp;`format/` | | OOC1: on-disk layout, reader and octree builder, per-point attributes, `.ooc1mask` flag sidecar |
| &nbsp;&nbsp;`sources/` | | the other backends (Potree 1/2, COPC) and the factory that opens any of them by path |
| &nbsp;&nbsp;`io/` | | import from LAS/LAZ/E57 (C++ readers and the Rust importer), export, multi-source export, E57 metadata |
| &nbsp;&nbsp;`rust/ooc_import/` | | the Rust importer crate |
| [`studio/`](studio/) | PointSilva Studio — executable `PointSilvaStudio` | Visualisation and processing, on top of Core. |
| &nbsp;&nbsp;`app/` | | `main` (GUI and command line), `MainWindow`, macOS integration |
| &nbsp;&nbsp;`ui/` | | dialogs and widgets |
| &nbsp;&nbsp;`render/` | | LOD selection and drawing (VTK), interaction, colour by attribute, per-source view state |
| &nbsp;&nbsp;`processing/` | | selection, neighbour search, noise filter, tree detection, KPConv classification, registration, statistics, density |
| &nbsp;&nbsp;`benchmark/` | | the storage benchmark behind `--bench` |

The dependency goes one way only. Core is compiled with its own include
directories and nothing else, so a Core file that includes a Studio header
does not build.

The file format keeps its own name — OOC1, `.ooc` files, `OOC_*` build
options and environment variables — independent of the product names.

## Requirements

| Dependency | Version | Required |
|------------|---------|----------|
| CMake | ≥ 3.20 | Yes |
| C++20 compiler | GCC 11 / Clang 14 / MSVC 2022 | Yes |
| Qt | 6.x | Yes |
| VTK | ≥ 9.0, built with Qt6 | Yes |
| OpenMP | any | No (single-thread fallback) |
| PDAL | any | No (enables `.laz` import) |
| laz-perf | ≥ 3 | No (enables the COPC backend) |
| Rust (cargo) | ≥ 1.82 | No (enables the memory-safe Rust importer; `brew install rust` or https://rustup.rs) |

libE57Format (`.e57` support) and laz-perf (COPC support) are included as git
submodules and built automatically — no manual installation needed.

---

## Getting the source

Always clone with `--recurse-submodules` to pull libE57Format and laz-perf:

```bash
git clone --recurse-submodules https://github.com/<user>/viewLargePointCloud.git
cd viewLargePointCloud
```

If you already cloned without it:

```bash
git submodule update --init --recursive
```

---

## Building on Linux (Ubuntu 24.04)

Run the CMake commands from the repository root, which configures both `core/`
and `studio/` with their shared dependencies. Use a fresh build directory if an
older one was configured directly from a subdirectory.

> **Note:** The VTK packages available in the Ubuntu APT repository are built
> against Qt 5. PointSilva Studio requires Qt 6, so VTK must be compiled from source.

### 1 — Install build tools and Qt 6

```bash
sudo apt update
sudo apt install -y \
    build-essential cmake ninja-build git \
    libgl-dev libglu1-mesa-dev \
    qt6-base-dev libqt6concurrent6-dev \
    libomp-dev
```

Optional, for `.laz` support:

```bash
sudo apt install -y libpdal-dev
```

### 2 — Build VTK from source with Qt 6

```bash
git clone --branch v9.3.1 --depth 1 https://github.com/Kitware/VTK.git /tmp/vtk-src

cmake -S /tmp/vtk-src -B /tmp/vtk-build -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DVTK_QT_VERSION=6 \
    -DVTK_GROUP_ENABLE_Qt=YES \
    -DVTK_MODULE_ENABLE_VTK_GUISupportQt=YES \
    -DVTK_MODULE_ENABLE_VTK_RenderingCore=YES \
    -DVTK_MODULE_ENABLE_VTK_RenderingOpenGL2=YES \
    -DVTK_MODULE_ENABLE_VTK_InteractionStyle=YES \
    -DVTK_BUILD_TESTING=OFF \
    -DVTK_BUILD_EXAMPLES=OFF \
    -DCMAKE_INSTALL_PREFIX=/opt/vtk

cmake --build /tmp/vtk-build --target install -j$(nproc)
```

This takes 15–30 minutes. You can reuse the install across projects.

### 3 — Configure and build PointSilva

```bash
cmake -S . -B build -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DVTK_DIR=/opt/vtk/lib/cmake/vtk-9.3

cmake --build build -j$(nproc)
```

The executable is at `build/PointSilvaStudio`.

---

## Building on Windows

The recommended approach uses [vcpkg](https://github.com/microsoft/vcpkg) to
install Qt 6 and VTK, and Visual Studio 2022 to compile.

### 1 — Prerequisites

- [Visual Studio 2022](https://visualstudio.microsoft.com/) with the
  **Desktop development with C++** workload
- [CMake ≥ 3.20](https://cmake.org/download/) (check *Add to PATH* during install)
- [Git for Windows](https://git-scm.com/download/win)

### 2 — Install vcpkg

```powershell
git clone https://github.com/microsoft/vcpkg.git C:\vcpkg
C:\vcpkg\bootstrap-vcpkg.bat
```

### 3 — Install dependencies via vcpkg

```powershell
C:\vcpkg\vcpkg install vtk[qt,openmp] --triplet x64-windows
```

> This downloads and compiles VTK and Qt 6 — expect 60–120 minutes on first run.
> The result is cached for subsequent builds.

Optional, for `.laz` support:

```powershell
C:\vcpkg\vcpkg install pdal --triplet x64-windows
```

### 4 — Configure and build PointSilva

Open a **Developer Command Prompt for VS 2022** (or any terminal where `cl.exe`
is in PATH), then:

```powershell
cmake -S . -B build ^
    -DCMAKE_TOOLCHAIN_FILE=C:\vcpkg\scripts\buildsystems\vcpkg.cmake ^
    -DVCPKG_TARGET_TRIPLET=x64-windows ^
    -DCMAKE_BUILD_TYPE=Release

cmake --build build --config Release -j %NUMBER_OF_PROCESSORS%
```

The executable is at `build\Release\PointSilvaStudio.exe`.

---

## Building on macOS (Homebrew)

```bash
brew install qt vtk libomp

cmake -S . -B build -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="$(brew --prefix qt);$(brew --prefix vtk)"

cmake --build build -j$(sysctl -n hw.logicalcpu)
```

---

## Automatic dependency builds

CMake first looks for installed Qt 6, VTK (with Qt support), and Xerces-C++
(when the bundled E57 library needs it). Existing `Qt6_DIR`, `VTK_DIR`,
`XercesC_*`, and `CMAKE_PREFIX_PATH` settings take precedence. Missing libraries
are downloaded from their upstream Git repositories and built automatically:

```powershell
cmake -S . -B build
cmake --build build --config Release
```

The defaults are QtBase 6.10.2, VTK 9.6.0 and Xerces-C++ 3.3.0. Only required
VTK modules are enabled. Downloads, build trees and installations are kept
under `build/_deps`; the application sub-build is under `build/app`. The
executable remains `build/Release/PointSilvaStudio.exe` with Visual Studio, including
its runtime DLLs and Qt plugins. Single-configuration generators put it directly
in `build`.

The first build can take a long time and needs internet access and Git. Building
Qt additionally requires Python 3, Ninja and the platform's native development
libraries (for example OpenGL/X11 development packages on Linux). On MSVC with
the Visual Studio generator, CMake finds VS's bundled Ninja and initializes the
VS compiler environment automatically. With other MSVC generators, use a VS
Developer Command Prompt. Dependency compilation uses two jobs by default;
change `OOC_DEPS_JOBS` to adjust memory usage and build speed.

Qt is built separately before VTK because [Qt does not support direct
FetchContent integration](https://doc.qt.io/qt-6/cmake-making-qt-available.html).
Cross-compilation continues to require externally supplied dependencies.

To require installed libraries and prohibit automatic downloads, configure with
`-DOOC_FETCH_DEPENDENCIES=OFF`. For an offline source build, provide
`OOC_QT_SOURCE_DIR`, `OOC_VTK_SOURCE_DIR`, and/or `OOC_XERCES_SOURCE_DIR` pointing
to complete upstream source trees for the missing libraries.

## CMake options

| Option | Default | Description |
|--------|---------|-------------|
| `OOC_ENABLE_OPENMP` | `ON` | Parallel acceleration for the OOC builder |
| `OOC_RUST_IMPORTER` | `ON` | Build the Rust LAS/E57 importer when `cargo` is found |
| `OOC_BUILD_TESTS` | `ON` | Build the C++ unit tests (`ctest --test-dir build`) |
| `OOC_FETCH_DEPENDENCIES` | `ON` | Download/build missing Qt, VTK and Xerces |
| `OOC_DEPS_ROOT` | `build/_deps` | Dependency sources, build trees and installations |
| `OOC_DEPS_JOBS` | `2` | Parallel compilation jobs per dependency |
| `OOC_QT_VERSION` | `6.10.2` | QtBase version when Qt is missing |
| `OOC_VTK_VERSION` | `9.6.0` | VTK version when VTK is missing |
| `OOC_XERCES_VERSION` | `3.3.0` | Xerces-C++ version when Xerces is missing |
| `Qt6_DIR` | Auto-detected | Directory containing `Qt6Config.cmake`, e.g. `C:/Qt/6.10.2/msvc2022_64/lib/cmake/Qt6` |
| `VTK_DIR` | Auto-detected | Directory containing `vtk-config.cmake` or `VTKConfig.cmake`, e.g. `C:/Libraries/vtk/build/lib/cmake/vtk-9.6` |
| `CMAKE_PREFIX_PATH` | System search paths | Installation prefixes to search for dependencies, separated by `;`, e.g. `C:/Qt/6.10.2/msvc2022_64;C:/vcpkg/installed/x64-windows` |
| `XercesC_INCLUDE_DIR` | Auto-detected | Include directory containing `xercesc/`, e.g. `C:/Libraries/xerces/include` |
| `XercesC_LIBRARY_RELEASE` | Auto-detected | Full path to the Xerces release library (`.lib`, `.so` or `.dylib`) |
| `XercesC_LIBRARY_DEBUG` | Auto-detected | Full path to the Xerces debug library, if available |
| `E57Format_DIR` | — | Path to a system-installed libE57Format (overrides submodule) |
| `LAZPERF_DIR` | — | Path to a system-installed laz-perf (overrides submodule) |

---

To use existing installations on Windows (PowerShell):

```powershell
cmake -S . -B build `
    -DQt6_DIR="C:/Qt/6.10.2/msvc2022_64/lib/cmake/Qt6" `
    -DVTK_DIR="C:/Libraries/vtk/build/lib/cmake/vtk-9.6" `
    -DCMAKE_PREFIX_PATH="C:/vcpkg/installed/x64-windows"
```

For Xerces, normally point `CMAKE_PREFIX_PATH` at its installation prefix.
The project uses CMake's `FindXercesC` module, so `XercesC_DIR` is not used.
If automatic discovery fails, specify its headers and libraries explicitly:

```powershell
cmake -S . -B build `
    -DXercesC_INCLUDE_DIR="C:/vcpkg/installed/x64-windows/include" `
    -DXercesC_LIBRARY_RELEASE="C:/vcpkg/installed/x64-windows/lib/xerces-c_3.lib" `
    -DXercesC_LIBRARY_DEBUG="C:/vcpkg/installed/x64-windows/debug/lib/xerces-c_3D.lib"
```

Adjust library filenames to your installation and omit `XercesC_LIBRARY_DEBUG`
if no debug library is installed. Add `-DOOC_FETCH_DEPENDENCIES=OFF` to require
installed dependencies and report an error instead of downloading missing ones.

## Troubleshooting

**`Could not find a package configuration file provided by "VTK"`**
Pass `-DVTK_DIR=<path/to/vtk/lib/cmake/vtk-X.Y>` to cmake, or set the
`VTK_DIR` environment variable.

**`Could not find a package configuration file provided by "Qt6"`**
Pass `-DCMAKE_PREFIX_PATH=<Qt6 install dir>` (e.g. `C:\Qt\6.8.0\msvc2022_64`
on Windows or `/opt/homebrew/opt/qt` on macOS).

**E57 or laz-perf submodule missing**
Run `git submodule update --init --recursive` from the repository root.
Without laz-perf, COPC files are not recognised and `.laz` input falls back to
the PDAL import path.

**OpenMP not found on macOS**
Install via `brew install libomp`; CMake will detect it automatically.

## License

© 2026 Simone Pittaluga, Daniela Cabiddu (IMATI-GE / CNR). PointSilva is
dual-licensed: under the [GNU General Public License](LICENSE), version 3 or (at
your option) any later version, or under a commercial license agreed with the
authors and IMATI-GE / CNR.
See [LICENSING.md](LICENSING.md). Third-party components keep their own licenses,
listed in **About PointSilva Studio → Third-party components…** and in
[`studio/legal/`](studio/legal/). After changing the Rust dependencies, run
`python3 studio/legal/generate_rust_crates.py`.
