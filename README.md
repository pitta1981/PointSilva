# OocViewer — Large Point Cloud Viewer

Interactive desktop viewer for LiDAR/point cloud datasets of arbitrary size.
Uses an out-of-core octree format (OOC1) with memory-mapped I/O and a greedy
screen-space LOD system to render hundreds of millions of points in real time.

## Features

| Format | Support |
|--------|---------|
| `.las` / `.laz` (uncompressed) | Always — no extra dependencies |
| `.e57` | When libE57Format submodule is present (auto-built) |
| `.laz` (compressed) | When PDAL is installed |

## Requirements

| Dependency | Version | Required |
|------------|---------|----------|
| CMake | ≥ 3.20 | Yes |
| C++20 compiler | GCC 11 / Clang 14 / MSVC 2022 | Yes |
| Qt | 6.x | Yes |
| VTK | ≥ 9.0, built with Qt6 | Yes |
| OpenMP | any | No (single-thread fallback) |
| PDAL | any | No (enables `.laz`) |

libE57Format (`.e57` support) is included as a git submodule and built
automatically — no manual installation needed.

---

## Getting the source

Always clone with `--recurse-submodules` to pull libE57Format:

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

> **Note:** The VTK packages available in the Ubuntu APT repository are built
> against Qt 5. OocViewer requires Qt 6, so VTK must be compiled from source.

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

### 3 — Configure and build OocViewer

```bash
cmake -S . -B build -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DVTK_DIR=/opt/vtk/lib/cmake/vtk-9.3

cmake --build build -j$(nproc)
```

The executable is at `build/OocViewer`.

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

### 4 — Configure and build OocViewer

Open a **Developer Command Prompt for VS 2022** (or any terminal where `cl.exe`
is in PATH), then:

```powershell
cmake -S . -B build ^
    -DCMAKE_TOOLCHAIN_FILE=C:\vcpkg\scripts\buildsystems\vcpkg.cmake ^
    -DVCPKG_TARGET_TRIPLET=x64-windows ^
    -DCMAKE_BUILD_TYPE=Release

cmake --build build --config Release -j %NUMBER_OF_PROCESSORS%
```

The executable is at `build\Release\OocViewer.exe`.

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

## CMake options

| Option | Default | Description |
|--------|---------|-------------|
| `OOC_ENABLE_OPENMP` | `ON` | Parallel acceleration for the OOC builder |
| `E57Format_DIR` | — | Path to a system-installed libE57Format (overrides submodule) |

---

## Troubleshooting

**`Could not find a package configuration file provided by "VTK"`**
Pass `-DVTK_DIR=<path/to/vtk/lib/cmake/vtk-X.Y>` to cmake, or set the
`VTK_DIR` environment variable.

**`Could not find a package configuration file provided by "Qt6"`**
Pass `-DCMAKE_PREFIX_PATH=<Qt6 install dir>` (e.g. `C:\Qt\6.8.0\msvc2022_64`
on Windows or `/opt/homebrew/opt/qt` on macOS).

**E57 submodule missing**
Run `git submodule update --init --recursive` from the repository root.

**OpenMP not found on macOS**
Install via `brew install libomp`; CMake will detect it automatically.
