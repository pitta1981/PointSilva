#!/usr/bin/env bash
#
# Compila i due convertitori PotreeConverter usati da run-benchmark.sh per
# generare dati Potree 1.x e Potree 2.0 di confronto. Da eseguire una tantum
# (o ogni volta che si vuole aggiornare la versione):
#
#   ./bench/build-potree-converters.sh
#
# Output:
#   bench/tools/PotreeConverter-1.7/build/PotreeConverter   (formato legacy)
#   bench/tools/PotreeConverter-2/build/PotreeConverter     (formato 2.0)
#
# La 1.7 richiede LASzip di sistema (il suo CMakeLists non usa find_package,
# le variabili vanno passate a mano): brew install laszip
# La 2.x è invece autosufficiente (laszip/brotli/json sono vendored).
#
# Entrambe le versioni upstream non compilano out-of-the-box su clang/libc++
# (macOS): la 1.7 è un codebase del 2018 senza std=c++17 e con un binding a
# temporaneo che clang recente rifiuta; la 2.1.3 usa std::execution::par
# (mai implementato da libc++) e /proc-only per CPU/memoria. I fix sono in
# bench/patches/*.patch, applicati qui subito dopo il clone.

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TOOLS="$ROOT/bench/tools"
PATCHES="$ROOT/bench/patches"
mkdir -p "$TOOLS"

# ── PotreeConverter 1.7 (formato legacy: cloud.js + un .bin per nodo) ───────
# L'eseguibile finisce nidificato (vedi nota più sotto): controlla il file,
# non la cartella che lo contiene, o [[ -x ]] la troverebbe "eseguibile" per
# sbaglio ancor prima che la build sia mai partita.
DIR1="$TOOLS/PotreeConverter-1.7"
if [[ -x "$DIR1/build/PotreeConverter/PotreeConverter" ]]; then
    echo "▸ PotreeConverter 1.7 già compilato: $DIR1/build/PotreeConverter/PotreeConverter"
else
    command -v laszip >/dev/null 2>&1 || command -v brew >/dev/null 2>&1 || {
        echo "brew non trovato: installa manualmente laszip prima di continuare" >&2
        exit 1
    }
    LASZIP_PREFIX="$(brew --prefix laszip 2>/dev/null || true)"
    if [[ -z "$LASZIP_PREFIX" ]]; then
        echo "▸ installo laszip (richiesto solo dal convertitore 1.7)"
        brew install laszip
        LASZIP_PREFIX="$(brew --prefix laszip)"
    fi

    if [[ ! -d "$DIR1/src" ]]; then
        echo "▸ clono PotreeConverter 1.7"
        git clone --depth 1 --branch 1.7 \
            https://github.com/potree/PotreeConverter.git "$DIR1/src"

        echo "▸ applico le patch di portabilità macOS/libc++"
        git -C "$DIR1/src" apply "$PATCHES/PotreeConverter-1.7-macos.patch"
    fi

    echo "▸ compilo PotreeConverter 1.7"
    cmake -S "$DIR1/src" -B "$DIR1/build" \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_CXX_STANDARD=17 -DCMAKE_CXX_STANDARD_REQUIRED=ON \
        -DLASZIP_INCLUDE_DIRS="$LASZIP_PREFIX/include/laszip" \
        -DLASZIP_LIBRARY="$LASZIP_PREFIX/lib/liblaszip.dylib"
    cmake --build "$DIR1/build" -j"$(sysctl -n hw.ncpu 2>/dev/null || echo 4)"
fi

# ── PotreeConverter 2.1.3 (formato attuale: metadata.json/octree.bin/hierarchy.bin) ──
DIR2="$TOOLS/PotreeConverter-2"
if [[ -x "$DIR2/build/PotreeConverter" ]]; then
    echo "▸ PotreeConverter 2.x già compilato: $DIR2/build/PotreeConverter"
else
    if [[ ! -d "$DIR2/src" ]]; then
        echo "▸ clono PotreeConverter 2.1.3"
        git clone --depth 1 --branch 2.1.3 \
            https://github.com/potree/PotreeConverter.git "$DIR2/src"

        echo "▸ applico le patch di portabilità macOS/libc++"
        git -C "$DIR2/src" apply "$PATCHES/PotreeConverter-2.1.3-macos.patch"
    fi

    echo "▸ compilo PotreeConverter 2.1.3"
    cmake -S "$DIR2/src" -B "$DIR2/build" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$DIR2/build" -j"$(sysctl -n hw.ncpu 2>/dev/null || echo 4)"
fi

echo
echo "Fatto:"
# La 1.7 nidifica l'eseguibile una cartella più in profondità: la sua
# sottodirectory e il suo target CMake si chiamano entrambi "PotreeConverter".
echo "  $DIR1/build/PotreeConverter/PotreeConverter"
echo "  $DIR2/build/PotreeConverter"
