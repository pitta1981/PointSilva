#!/usr/bin/env bash
#
# Sweep OOC1 vs COPC vs Potree1 vs Potree2 across a range of synthetic
# point-cloud sizes, to see how each backend's cost SCALES with N rather
# than just its value at one size.
#
#   ./bench/run-benchmark-sweep.sh
#   ./bench/run-benchmark-sweep.sh --sizes 100000,1000000,10000000,50000000
#   ./bench/run-benchmark-sweep.sh --repeat 5 --out /path/to/dir
#
# Produces, under $BENCH_OUT (default ./bench-data/sweep):
#   sweep-bench.csv   one row per (backend, size): same columns as
#                     CloudBenchmark's --csv output (open/first-frame/
#                     traverse ms, disk bytes/point, throughput, ...).
#   sweep-import.csv  one row per (backend, size): the one-time cost paid
#                     before the file can be opened at all (OOC1 import,
#                     COPC/Potree1/Potree2 conversion) — columns:
#                     points,backend,build_ms,output_mb
#
# Runs in its own output directory (default bench-data/sweep, separate from
# bench-data/ used by run-benchmark.sh) so import timings are never skipped
# because a file happens to already be cached from an unrelated manual run.
# Within a sweep, re-running with a longer --sizes list is still cheap: any
# size already built is left alone and only re-benchmarked, not reimported.
#
# Requires PDAL (brew install pdal). Potree1/Potree2 are optional — built via
# ./bench/build-potree-converters.sh; if missing, they are skipped and the
# sweep still runs OOC1 vs COPC.
#
# ── Memory guard (bench/lib-memguard.sh) ───────────────────────────────────
# Every heavy command (synthetic LAS generation, OOC1 import, COPC, Potree1,
# Potree2) runs under a monitor that KILLS it if it outgrows available RAM
# or starts swapping heavily, instead of thrashing for however long. A guard
# kill is recorded in sweep-import.csv with status "oom" — a result, not a
# hidden error: it means that backend does not scale in memory at that N on
# this machine. See bench/lib-memguard.sh for thresholds.

set -uo pipefail
# NB: no `set -e` — every heavy command goes through run_step inside an
# `if`, whose outcome (ok / oom / other error) is handled explicitly and
# recorded, instead of letting the whole sweep die partway through a size.

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=bench/lib-memguard.sh
source "$ROOT/bench/lib-memguard.sh"

OUT="${BENCH_OUT:-$ROOT/bench-data/sweep}"
SIZES_CSV="100000,200000,500000,1000000,2000000,5000000,10000000,20000000,40000000"
REPEAT=3

while [[ $# -gt 0 ]]; do
    case "$1" in
        --sizes)  SIZES_CSV="$2"; shift 2 ;;
        --repeat) REPEAT="$2";    shift 2 ;;
        --out)    OUT="$2";       shift 2 ;;
        *) echo "opzione sconosciuta: $1" >&2; exit 2 ;;
    esac
done
IFS=',' read -r -a SIZES <<< "$SIZES_CSV"

# ── Trova l'eseguibile ───────────────────────────────────────────────────────
VIEWER=""
for d in build-rust build; do
    [[ -x "$ROOT/$d/PointSilvaStudio" ]] && { VIEWER="$ROOT/$d/PointSilvaStudio"; break; }
done
if [[ -z "$VIEWER" ]]; then
    echo "PointSilvaStudio non trovato. Compila prima, es.:" >&2
    echo "  cmake -S '$ROOT' -B '$ROOT/build-rust' -DCMAKE_BUILD_TYPE=Release" >&2
    echo "  cmake --build '$ROOT/build-rust' -j8" >&2
    exit 1
fi
command -v pdal >/dev/null || { echo "pdal non trovato (brew install pdal)" >&2; exit 1; }

# ── Eviction reale della page cache prima di ogni bench ───────────────────
# Senza questo, il bench di una taglia gira subito dopo averne costruito i
# file: sono ancora caldi in cache perché l'OS li ha appena scritti, quindi
# il "first frame cold" misura una cache calda a caso a seconda di quanto
# ci ha messo la conversione — esattamente il bug che ha fatto sembrare
# Potree1.x più veloce a N grandi nello sweep sintetico (vedi
# run-benchmark-real.sh per lo stesso problema sullo sweep di budget).
EVICT="$ROOT/bench/evict"
if [[ ! -x "$EVICT" ]]; then
    cc -O2 -o "$EVICT" "$ROOT/bench/evict.c" || { echo "compilazione di evict fallita" >&2; exit 1; }
fi

# evict_dataset_files <file> [<file2> ...] — invalida la page cache dei file
# di payload dietro ciascuna entry di FILES (per Potree1/Potree2 il file
# passato a --bench è l'indice, non il payload: si evince la cartella o
# octree.bin).
evict_dataset_files() {
    local f tgt
    for f in "$@"; do
        case "$f" in
            *cloud.js)      tgt="$(dirname "$f")" ;;
            *metadata.json) tgt="$(dirname "$f")/octree.bin" ;;
            *)              tgt="$f" ;;
        esac
        if [[ -d "$tgt" ]]; then
            find "$tgt" -type f -print0 | xargs -0 "$EVICT" 2>/dev/null
        else
            "$EVICT" "$tgt" 2>/dev/null
        fi
    done
}

TOOLS="$ROOT/bench/tools"
POTREE1_CONVERTER="${POTREE1_CONVERTER:-$TOOLS/PotreeConverter-1.7/build/PotreeConverter/PotreeConverter}"
POTREE2_CONVERTER="${POTREE2_CONVERTER:-$TOOLS/PotreeConverter-2/build/PotreeConverter}"
[[ -x "$POTREE1_CONVERTER" ]] || { echo "▸ Potree1 saltato: converter non trovato (./bench/build-potree-converters.sh)"; POTREE1_CONVERTER=""; }
[[ -x "$POTREE2_CONVERTER" ]] || { echo "▸ Potree2 saltato: converter non trovato (./bench/build-potree-converters.sh)"; POTREE2_CONVERTER=""; }

mkdir -p "$OUT"
cd "$OUT"

BENCH_CSV="$OUT/sweep-bench.csv"
IMPORT_CSV="$OUT/sweep-import.csv"
[[ -f "$IMPORT_CSV" ]] || echo "points,backend,status,build_ms,output_mb" > "$IMPORT_CSV"
[[ -f "$BENCH_CSV" ]]  || : > "$BENCH_CSV"
BENCH_HEADER_WRITTEN=$([[ -s "$BENCH_CSV" ]] && echo 1 || echo 0)

# record_import <points> <backend> <status: ok|oom|error> <ms|-> <output-path|->
record_import() {
    local points="$1" backend="$2" status="$3" ms="$4" path="$5" mb="-"
    if [[ "$status" == "ok" ]]; then
        local bytes
        bytes=$(stat -f%z "$path" 2>/dev/null || echo 0)
        mb=$(awk -v b="$bytes" 'BEGIN{printf "%.3f", b/1048576}')
    else
        ms="-"
    fi
    echo "$points,$backend,$status,$ms,$mb" >> "$IMPORT_CSV"
}

for POINTS in "${SIZES[@]}"; do
    NAME="synth${POINTS}"
    LAS="$OUT/$NAME.las"
    echo "── $POINTS punti ────────────────────────────────────────────────"

    if [[ ! -f "$LAS" ]]; then
        echo "▸ genero $POINTS punti sintetici → $NAME.las"
        cat > "$OUT/gen-$NAME.json" <<EOF
{ "pipeline": [
  { "type":"readers.faux", "mode":"random", "count":$POINTS,
    "bounds":"([500000,500500],[4200000,4200500],[0,80])" },
  { "type":"filters.colorinterp", "dimension":"Z" },
  { "type":"writers.las", "filename":"$LAS",
    "minor_version":4, "dataformat_id":7,
    "scale_x":0.001, "scale_y":0.001, "scale_z":0.001,
    "offset_x":"auto", "offset_y":"auto", "offset_z":"auto" } ] }
EOF
        if ! run_step "genera $NAME.las" "$LAS" pdal pipeline "$OUT/gen-$NAME.json"; then
            echo "▸ salto $POINTS punti: generazione fallita" >&2
            rm -f "$STEP_STDOUT_FILE"
            continue
        fi
        rm -f "$STEP_STDOUT_FILE"
    fi

    OOC="$OUT/$NAME.ooc"
    if [[ ! -f "$OOC" ]]; then
        echo "▸ import → $NAME.ooc  (costo che COPC/Potree non pagano allo stesso modo)"
        if run_step "import $NAME.ooc" "$OOC" "$VIEWER" --import "$LAS" "$OOC"; then
            LOG=$(cat "$STEP_STDOUT_FILE")
            echo "$LOG"
            MS=$(echo "$LOG" | grep -oE 'in [0-9.]+ ms' | grep -oE '[0-9.]+')
            record_import "$POINTS" OOC1 ok "$MS" "$OOC"
        else
            record_import "$POINTS" OOC1 "$([[ $? -eq 137 ]] && echo oom || echo error)" - -
        fi
        rm -f "$STEP_STDOUT_FILE"
    fi

    COPC="$OUT/$NAME.copc.laz"
    if [[ ! -f "$COPC" ]]; then
        echo "▸ converto → $NAME.copc.laz"
        cat > "$OUT/copc-$NAME.json" <<EOF
{ "pipeline": [ "$LAS", { "type":"writers.copc", "filename":"$COPC" } ] }
EOF
        T0=$(date +%s%N)
        if run_step "COPC $NAME" "$COPC" pdal pipeline "$OUT/copc-$NAME.json"; then
            T1=$(date +%s%N)
            record_import "$POINTS" COPC ok "$(( (T1 - T0) / 1000000 ))" "$COPC"
        else
            record_import "$POINTS" COPC "$([[ $? -eq 137 ]] && echo oom || echo error)" - -
        fi
        rm -f "$STEP_STDOUT_FILE"
    fi

    POTREE1_CLOUDJS=""
    if [[ -n "$POTREE1_CONVERTER" ]]; then
        POTREE1_CLOUDJS="$OUT/$NAME.potree1/cloud.js"
        if [[ ! -f "$POTREE1_CLOUDJS" ]]; then
            echo "▸ converto → $NAME.potree1"
            T0=$(date +%s%N)
            if run_step "Potree1 $NAME" "$OUT/$NAME.potree1" "$POTREE1_CONVERTER" "$LAS" -o "$OUT/$NAME.potree1" -a RGB --overwrite; then
                T1=$(date +%s%N)
                record_import "$POINTS" Potree1 ok "$(( (T1 - T0) / 1000000 ))" "$POTREE1_CLOUDJS"
            else
                record_import "$POINTS" Potree1 "$([[ $? -eq 137 ]] && echo oom || echo error)" - -
                POTREE1_CLOUDJS=""
            fi
            rm -f "$STEP_STDOUT_FILE"
        fi
    fi

    POTREE2_METADATA=""
    if [[ -n "$POTREE2_CONVERTER" ]]; then
        POTREE2_METADATA="$OUT/$NAME.potree2/metadata.json"
        if [[ ! -f "$POTREE2_METADATA" ]]; then
            echo "▸ converto → $NAME.potree2"
            T0=$(date +%s%N)
            if run_step "Potree2 $NAME" "$OUT/$NAME.potree2" "$POTREE2_CONVERTER" "$LAS" -o "$OUT/$NAME.potree2" --encoding UNCOMPRESSED; then
                T1=$(date +%s%N)
                record_import "$POINTS" Potree2 ok "$(( (T1 - T0) / 1000000 ))" "$POTREE2_METADATA"
            else
                record_import "$POINTS" Potree2 "$([[ $? -eq 137 ]] && echo oom || echo error)" - -
                POTREE2_METADATA=""
            fi
            rm -f "$STEP_STDOUT_FILE"
        fi
    fi

    FILES=()
    [[ -f "$OOC" ]] && FILES+=("$OOC")
    [[ -f "$COPC" ]] && FILES+=("$COPC")
    [[ -n "$POTREE1_CLOUDJS" && -f "$POTREE1_CLOUDJS" ]] && FILES+=("$POTREE1_CLOUDJS")
    [[ -n "$POTREE2_METADATA" && -f "$POTREE2_METADATA" ]] && FILES+=("$POTREE2_METADATA")

    if [[ ${#FILES[@]} -eq 0 ]]; then
        echo "▸ nessun backend disponibile per $POINTS punti, salto il bench" >&2
        continue
    fi

    evict_dataset_files "${FILES[@]}"
    OUTPUT=$("$VIEWER" --bench "${FILES[@]}" --repeat "$REPEAT" --csv 2>/dev/null)
    if [[ "$BENCH_HEADER_WRITTEN" -eq 0 ]]; then
        echo "$OUTPUT" | head -1 > "$BENCH_CSV"
        BENCH_HEADER_WRITTEN=1
    fi
    echo "$OUTPUT" | tail -n +2 >> "$BENCH_CSV"
done

echo
echo "Fatto."
echo "  $BENCH_CSV"
echo "  $IMPORT_CSV"
