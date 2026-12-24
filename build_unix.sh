#!/usr/bin/env bash
# Build the same release locally and on GitHub Actions (Linux/macOS).
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
root="$PWD"
phase="${1:-all}"
case "$phase" in all|dependencies|build|package) ;; *) echo "Usage: $0 [all|dependencies|build|package]" >&2; exit 2 ;; esac
BUILD_TYPE="${BUILD_TYPE:-Release}"
QT_VERSION="${QT_VERSION:-6.10.2}"
VTK_VERSION="${VTK_VERSION:-9.6.0}"
BUILD_JOBS="${BUILD_JOBS:-3}"
case "$(uname -s)/$(uname -m)" in
  Linux/x86_64) system=Linux; arch=x64; sdk=linux-x64; sha=1fa4dcaef22f6f7d5cd81b28c2800414350c10116f5fdd46a2160082551c5f9b ;;
  Darwin/arm64) system=Darwin; arch=arm64; sdk=osx-arm64; sha=b4d513ab2b26f088c66891dbbc1408166708773d7cc4163de7bdca0e9bbb7856 ;;
  Darwin/x86_64) system=Darwin; arch=x64; sdk=osx-x86_64; sha=d10359e16347b57d9959f7e80a225a5b4a66ed7d7e007274a15cae86836485a6 ;;
  *) echo 'Supported platforms: Linux x64, macOS arm64/x64.' >&2; exit 1 ;;
esac
export OOC_PDAL_PREFIX="$root/.deps/vcpkg/installed/release"
export ONNXRUNTIME_ROOT="$root/.deps/onnxruntime-$sdk-1.23.2"
export VCPKG_BINARY_SOURCES="${VCPKG_BINARY_SOURCES:-clear;files,$root/.cache/vcpkg,readwrite}"
if [[ -n "${QT_ROOT_DIR:-}" ]]; then
  [[ -f "$QT_ROOT_DIR/lib/cmake/Qt6/Qt6Config.cmake" ]] || { echo 'Qt6Config.cmake not found under QT_ROOT_DIR.' >&2; exit 1; }
fi
if [[ "$phase" == all || "$phase" == dependencies ]]; then
  git submodule update --init --recursive
  mkdir -p .deps/triplets .cache/vcpkg
  if [[ ! -d .deps/vcpkg/.git ]]; then
    [[ ! -e .deps/vcpkg ]] || { echo '.deps/vcpkg exists but is not a Git checkout.' >&2; exit 1; }
    git clone --branch 2025.10.17 --depth 1 https://github.com/microsoft/vcpkg.git .deps/vcpkg
  fi
  # Refuse to overwrite a locally maintained checkout of another vcpkg version.
  [[ "$(git -C .deps/vcpkg rev-parse HEAD)" == "$(git -C .deps/vcpkg rev-parse '2025.10.17^{commit}')" ]] || { echo 'Expected vcpkg 2025.10.17 in .deps/vcpkg.' >&2; exit 1; }
  git -C .deps/vcpkg fetch --depth 1 origin c6ce9a33bfc559512901ccf71bcfdc947ae34f63
  git -C .deps/vcpkg checkout FETCH_HEAD -- ports/json-schema-validator
  cat > .deps/triplets/release.cmake <<TRIPLET
set(VCPKG_TARGET_ARCHITECTURE $arch)
set(VCPKG_CRT_LINKAGE dynamic)
set(VCPKG_LIBRARY_LINKAGE dynamic)
set(VCPKG_BUILD_TYPE release)
set(VCPKG_CMAKE_SYSTEM_NAME $system)
TRIPLET
  if [[ "$system" == Darwin ]]; then
    echo 'set(VCPKG_LINKER_FLAGS "-Wl,-headerpad_max_install_names")' >> .deps/triplets/release.cmake
    # vcpkg cleans the environment: the minimum macOS must be set in the triplet.
    if [[ -n "${MACOSX_DEPLOYMENT_TARGET:-}" ]]; then
      echo "set(VCPKG_OSX_DEPLOYMENT_TARGET $MACOSX_DEPLOYMENT_TARGET)" >> .deps/triplets/release.cmake
    fi
    # An SDK newer than the target can make configure checks pick up functions
    # that older systems lack (curl: pipe2 with the macOS 27 SDK).
    if [[ -n "${SDKROOT:-}" ]]; then
      echo "set(VCPKG_OSX_SYSROOT $SDKROOT)" >> .deps/triplets/release.cmake
    fi
  fi
  .deps/vcpkg/bootstrap-vcpkg.sh -disableMetrics
  .deps/vcpkg/vcpkg install 'pdal[core]:release' --overlay-triplets="$root/.deps/triplets" --disable-metrics
  archive="onnxruntime-$sdk-1.23.2.tgz"
  if [[ ! -f ".deps/$archive" ]]; then
    curl --fail --location --retry 3 "https://github.com/microsoft/onnxruntime/releases/download/v1.23.2/$archive" -o ".deps/$archive.part"
    mv ".deps/$archive.part" ".deps/$archive"
  fi
  actual="$(cmake -E sha256sum ".deps/$archive")"
  [[ "${actual%% *}" == "$sha" ]] || { echo "Checksum mismatch: .deps/$archive" >&2; exit 1; }
  cmake -E chdir .deps cmake -E tar xf "$archive"
fi
if [[ "$phase" == all || "$phase" == build ]]; then
  cargo --version
  set -- -S . -B build-release -DCMAKE_BUILD_TYPE="$BUILD_TYPE" -DOOC_DEPS_JOBS="$BUILD_JOBS" -DOOC_PACKAGE=ON -DOOC_FETCH_DEPENDENCIES=ON -DOOC_QT_VERSION="$QT_VERSION" -DOOC_VTK_VERSION="$VTK_VERSION" \
    -DCMAKE_PREFIX_PATH="$OOC_PDAL_PREFIX;${QT_ROOT_DIR:-};$root/build-release/_deps/install/qt-$QT_VERSION;$root/build-release/_deps/install/vtk-$VTK_VERSION"
  if [[ -n "${QT_ROOT_DIR:-}" ]]; then set -- "$@" "-DQt6_DIR=$QT_ROOT_DIR/lib/cmake/Qt6"; fi
  # e.g. /opt/homebrew, to keep its libraries out of a portable package.
  if [[ -n "${OOC_IGNORE_PREFIX:-}" ]]; then set -- "$@" "-DCMAKE_IGNORE_PREFIX_PATH=$OOC_IGNORE_PREFIX"; fi
  cmake "$@"
  cmake --build build-release --config "$BUILD_TYPE" --parallel "$BUILD_JOBS"
fi
if [[ "$phase" == all || "$phase" == package ]]; then
  config=build-release/CPackConfig.cmake
  if [[ ! -f "$config" ]]; then config=build-release/app/CPackConfig.cmake; fi
  cpack --config "$config" -C "$BUILD_TYPE" -B dist
fi
