#!/usr/bin/env bash
#
# Scaling benchmark on a SERIES of field datasets of increasing size (default:
# bench-data/real/Terrazzo/real_*.las, 77 M → 864 M points): construction
# cost and read performance of OOC1, COPC, Potree 1.x and Potree 2.0.
#
#   ./bench/run-benchmark-scaling.sh                       # whole series, all backends
#   ./bench/run-benchmark-scaling.sh --only real_1,real_2
#   ./bench/run-benchmark-scaling.sh --backends OOC1,Potree2
#   ./bench/run-benchmark-scaling.sh --force               # redo what is already in the CSVs
#   ./bench/run-benchmark-scaling.sh --keep                # don't delete what was built
#   ./bench/run-benchmark-scaling.sh --data /dir --out /dir/results
#   ./bench/run-benchmark-scaling.sh --data bench-data/sweep --out bench-data/sweep/results \
#                                    --ooc-import memory       # synthetic sweep
#   ./bench/run-benchmark-scaling.sh --only real_1 --out …/results-threads \
#                                    --passes threads --threads-list 4,8,16,32,64,128
#
# then the tables and figures:
#   /Users/pitta1981/Develop/venv/bin/python3 bench/make_scaling_report.py
#
# ── One artefact on disk at a time ────────────────────────────────────────
# The converted files are large (OOC1 alone is ~40 bytes/point, 35 GB for the
# biggest input) and can always be rebuilt, so for every (dataset, backend)
# pair the script BUILDS, MEASURES, then DELETES before the next pair starts.
# Only the CSVs are kept. --keep disables the deletion.
#
# ── What is measured ─────────────────────────────────────────────────────
# Build (scaling-build.csv), one row per (dataset, backend):
#   wall_ms        wall-clock time of the converter process, same clock for all
#                  four backends (OOC1's own in-process figure is in tool_ms)
#   peak_rss_mb    kernel high-water mark of the converter (/usr/bin/time -l)
#   output_bytes   size of the result (sum of file sizes for Potree folders)
#   peak_disk_mb   largest drop in free disk space during the build, i.e. the
#                  output plus every temporary the converter created
#   status         ok | oom (memory guard) | nospace (disk guard or a
#                  pre-check that it cannot fit) | timeout (MEMGUARD_TIMEOUT_S)
#                  | error
# The source LAS is evicted from the page cache before every build, so each
# converter starts from a cold input rather than from the previous one's.
#
# Reads (scaling-bench.csv), the bench's own CSV row prefixed by
# dataset,pass,trial:
#   firstframe  ×3  file evicted before each trial → first_frame_ms is COLD,
#                   first_frame_warm_ms the best of 3 warm passes right after.
#                   Same reader count as the traversal, as the viewer's preload
#                   (column first_frame_threads; rows without it used 1 reader)
#   budget      ×1  traversal at the 2e7-point budget, best of 3 repeats,
#                   cache state as the first-frame trials left it (steady state)
#   full        ×1  file evicted, then whole-file traversal (budget 0), best of
#                   3 repeats — on files larger than RAM, all of them are cold
#   cold        ×3  (only with --passes cold) file evicted before each trial,
#                   then ONE traversal at the budget (repeat 1): a cold
#                   budgeted traversal, reported as the median of the trials
#   threads     (only with --passes threads) reader-count sweep: for every T
#                   in --threads-list, evict + one traversal at the budget
#                   (pass threads-budget, trial=T) and evict + one whole-file
#                   traversal (pass threads-full, trial=T)
# --passes picks which of firstframe,budget,full,cold,threads run (default: the
# first three).
#
# OOC1 is built with the out-of-core (--streaming) builder by default, as for
# every field dataset so far; --ooc-import memory uses the in-memory one, which
# is what the synthetic sweep has always measured.
#
# ── Resuming ─────────────────────────────────────────────────────────────
# A (dataset, backend) pair whose build row is already in scaling-build.csv is
# skipped, so an interrupted run picks up where it stopped; --force redoes it
# (its old rows are dropped first). Failed builds count as done too: rerun
# them with --force --only <dataset> --backends <backend>.
#
# ── Guards ───────────────────────────────────────────────────────────────
# Every converter runs under bench/lib-memguard.sh: killed if it outgrows RAM
# or starts swapping (status oom) or if free disk space falls under
# MEMGUARD_MIN_FREE_MB (default here 6144; status nospace). Before starting a
# build the script also estimates its disk footprint from the largest
# peak_disk_mb/point that backend has shown so far and skips it outright
# (status nospace) if it clearly cannot fit — no point spending an hour to
# hit the guard.

set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export MEMGUARD_POLL_SECONDS="${MEMGUARD_POLL_SECONDS:-2}"
export MEMGUARD_MIN_FREE_MB="${MEMGUARD_MIN_FREE_MB:-6144}"
# shellcheck source=bench/lib-memguard.sh
source "$ROOT/bench/lib-memguard.sh"

DATA="$ROOT/bench-data/real/Terrazzo"
OUT=""
ONLY=""
BACKENDS="OOC1,COPC,Potree1,Potree2"
FORCE=0
KEEP=0
REPEAT=3
TRIALS=3
BUDGET=20000000
OOC_IMPORT=streaming
PASSES="firstframe,budget,full"
THREADS_LIST="4,8,16,32,64,128"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --data)     DATA="$2"; shift 2 ;;
        --out)      OUT="$2"; shift 2 ;;
        --only)     ONLY="$2"; shift 2 ;;
        --backends) BACKENDS="$2"; shift 2 ;;
        --force)    FORCE=1; shift ;;
        --keep)     KEEP=1; shift ;;
        --repeat)   REPEAT="$2"; shift 2 ;;
        --trials)   TRIALS="$2"; shift 2 ;;
        --ooc-import) OOC_IMPORT="$2"; shift 2 ;;
        --passes)   PASSES="$2"; shift 2 ;;
        --threads-list) THREADS_LIST="$2"; shift 2 ;;
        -h|--help)  sed -n '2,80p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "opzione sconosciuta: $1" >&2; exit 2 ;;
    esac
done
case "$OOC_IMPORT" in memory) OOC_FLAG=() ;; streaming) OOC_FLAG=(--streaming) ;;
    *) echo "--ooc-import: memory|streaming" >&2; exit 2 ;; esac
DATA="$(cd "$DATA" && pwd)" || { echo "cartella dati non trovata" >&2; exit 1; }
OUT="${OUT:-$DATA/results}"
WORK="$OUT/work"
mkdir -p "$OUT" "$WORK"
export MEMGUARD_DISK_PATH="$WORK"

# ── Tools ────────────────────────────────────────────────────────────────
VIEWER=""
for d in build-rust build; do
    [[ -x "$ROOT/$d/PointSilvaStudio" ]] && { VIEWER="$ROOT/$d/PointSilvaStudio"; break; }
done
[[ -n "$VIEWER" ]] || { echo "PointSilvaStudio non trovato: compila prima build-rust" >&2; exit 1; }
EVICT="$ROOT/bench/evict"
[[ -x "$EVICT" ]] || cc -O2 -o "$EVICT" "$ROOT/bench/evict.c" || exit 1
TOOLS="$ROOT/bench/tools"
POTREE1="${POTREE1_CONVERTER:-$TOOLS/PotreeConverter-1.7/build/PotreeConverter/PotreeConverter}"
POTREE2="${POTREE2_CONVERTER:-$TOOLS/PotreeConverter-2/build/PotreeConverter}"
want() { [[ ",$BACKENDS," == *",$1,"* ]]; }
want COPC    && { command -v pdal >/dev/null || { echo "pdal non trovato (brew install pdal)" >&2; exit 1; }; }
want Potree1 && { [[ -x "$POTREE1" ]] || { echo "Potree1 converter mancante: ./bench/build-potree-converters.sh" >&2; exit 1; }; }
want Potree2 && { [[ -x "$POTREE2" ]] || { echo "Potree2 converter mancante: ./bench/build-potree-converters.sh" >&2; exit 1; }; }

BUILD_CSV="$OUT/scaling-build.csv"
BENCH_CSV="$OUT/scaling-bench.csv"
[[ -s "$BUILD_CSV" ]] || echo "dataset,points,las_bytes,backend,status,wall_ms,tool_ms,peak_rss_mb,output_bytes,peak_disk_mb,date" > "$BUILD_CSV"

# Machine/software context, rewritten every run (cheap, and it is what a
# reader of the CSVs will ask first).
{
    echo "date: $(date '+%Y-%m-%d %H:%M:%S')"
    echo "cpu: $(sysctl -n machdep.cpu.brand_string), $(sysctl -n hw.ncpu) logical cores"
    echo "ram_bytes: $(sysctl -n hw.memsize)"
    echo "os: $(sw_vers -productName) $(sw_vers -productVersion)"
    echo "PointSilvaStudio: $VIEWER (git $(git -C "$ROOT" rev-parse --short HEAD 2>/dev/null)$(git -C "$ROOT" diff --quiet 2>/dev/null || echo ', dirty'))"
    echo "pdal: $(pdal --version 2>/dev/null | grep -oE 'pdal [0-9.]+' | head -1)"
    echo "potree1: $POTREE1"
    echo "potree2: $POTREE2"
    echo "ooc_import: $OOC_IMPORT"
    echo "memguard: rss<=${MEMGUARD_RSS_LIMIT_PCT}% swap_growth<=${MEMGUARD_SWAP_GROWTH_LIMIT_MB}MB min_free=${MEMGUARD_MIN_FREE_MB}MB timeout=${MEMGUARD_TIMEOUT_S}s"
} > "$OUT/machine.txt"

# ── Helpers ──────────────────────────────────────────────────────────────
las_points() {   # point count from the LAS header (1.4: 64-bit field, else legacy)
    python3 -I -c '
import struct, sys
h = open(sys.argv[1], "rb").read(375)
legacy = struct.unpack("<I", h[107:111])[0]
print(struct.unpack("<Q", h[247:255])[0] if (h[24], h[25]) >= (1, 4) else legacy)' "$1"
}

bytes_of() {     # total size of a file, or of every file under a folder
    if [[ -d "$1" ]]; then
        find "$1" -type f -print0 | xargs -0 stat -f%z | awk '{s+=$1} END{printf "%d", s}'
    else
        stat -f%z "$1" 2>/dev/null || echo 0
    fi
}

evict_target() { # drop the payload of a built artefact from the page cache
    local f="$1" tgt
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
}

has_pass() { [[ ",$PASSES," == *",$1,"* ]]; }

already_done() { awk -F, -v d="$1" -v b="$2" '$1==d && $4==b {f=1} END{exit !f}' "$BUILD_CSV"; }

drop_rows() {    # --force: forget earlier results for this pair
    local tmp; tmp="$(mktemp)"
    awk -F, -v d="$1" -v b="$2" 'NR==1 || !($1==d && $4==b)' "$BUILD_CSV" > "$tmp" && mv "$tmp" "$BUILD_CSV"
    if [[ -s "$BENCH_CSV" ]]; then
        # bench rows: dataset,pass,trial,backend,...
        awk -F, -v d="$1" -v b="$2" 'NR==1 || !($1==d && $4==b)' "$BENCH_CSV" > "$tmp" && mv "$tmp" "$BENCH_CSV"
    fi
}

# Largest disk footprint per point seen so far for a backend (0 = no data).
disk_per_point() {
    awk -F, -v b="$1" 'NR>1 && $4==b && $5=="ok" && $2>0 {r=$10*1048576/$2; if (r>m) m=r} END{printf "%.3f", m+0}' "$BUILD_CSV"
}

record_build() { # <dataset> <points> <las_bytes> <backend> <status> <wall_ms> <tool_ms> <rss_mb> <out_bytes> <disk_mb>
    local IFS=,
    echo "$*,$(date '+%Y-%m-%dT%H:%M:%S')" >> "$BUILD_CSV"
}

BENCH_HEADER_DONE=$([[ -s "$BENCH_CSV" ]] && echo 1 || echo 0)
bench_row() {    # <dataset> <pass> <trial> <file> <bench args...>
    local ds="$1" pass="$2" trial="$3" file="$4"; shift 4
    local out
    out="$("$VIEWER" --bench "$file" --csv "$@" 2>/dev/null)"
    if [[ -z "$out" || "$(echo "$out" | wc -l)" -lt 2 ]]; then
        echo "     ✗ bench fallito ($pass/$trial)" >&2
        return 1
    fi
    if [[ "$BENCH_HEADER_DONE" -eq 0 ]]; then
        echo "dataset,pass,trial,$(echo "$out" | head -1)" > "$BENCH_CSV"
        BENCH_HEADER_DONE=1
    fi
    echo "$out" | tail -1 | sed "s/^/$ds,$pass,$trial,/" >> "$BENCH_CSV"
}

# ── One (dataset, backend) pair: build → measure → delete ────────────────
run_pair() {
    local ds="$1" src="$2" n="$3" lasb="$4" backend="$5"
    local target bench_file cmd=()
    case "$backend" in
        OOC1)    target="$WORK/$ds.ooc";       bench_file="$target"
                 cmd=("$VIEWER" --import ${OOC_FLAG[@]+"${OOC_FLAG[@]}"} "$src" "$target") ;;
        COPC)    target="$WORK/$ds.copc.laz";  bench_file="$target"
                 printf '{ "pipeline": [ "%s", { "type":"writers.copc", "filename":"%s" } ] }\n' \
                        "$src" "$target" > "$WORK/copc.json"
                 cmd=(pdal pipeline "$WORK/copc.json") ;;
        Potree1) target="$WORK/$ds.potree1";   bench_file="$target/cloud.js"
                 cmd=("$POTREE1" "$src" -o "$target" -a RGB --overwrite) ;;
        Potree2) target="$WORK/$ds.potree2";   bench_file="$target/metadata.json"
                 cmd=("$POTREE2" "$src" -o "$target" --encoding UNCOMPRESSED) ;;
    esac

    if already_done "$ds" "$backend"; then
        if [[ "$FORCE" -eq 0 ]]; then echo "   · $backend: già misurato, salto (--force per rifarlo)"; return; fi
        drop_rows "$ds" "$backend"
    fi
    rm -rf "$target"

    # Pre-check: would it fit, judging by what this backend needed so far?
    local dpp free_mb need_mb
    dpp="$(disk_per_point "$backend")"
    free_mb=$(( $(_memguard_free_kb "$WORK") / 1024 ))
    need_mb="$(awk -v r="$dpp" -v n="$n" 'BEGIN{printf "%d", r*n*1.1/1048576}')"
    if [[ "$need_mb" -gt 0 && $(( free_mb - MEMGUARD_MIN_FREE_MB )) -lt "$need_mb" ]]; then
        echo "   ✗ $backend: servono ~${need_mb} MB, liberi $free_mb MB (riserva $MEMGUARD_MIN_FREE_MB) — salto"
        record_build "$ds" "$n" "$lasb" "$backend" nospace - - - - "$need_mb"
        return
    fi

    echo "   ▸ $backend: costruzione"
    "$EVICT" "$src"
    local t0 t1 rc status=ok wall="-" tool="-" rss="-" outb="-" disk
    t0=$(date +%s%N)
    run_step "$backend" "$target" /usr/bin/time -l "${cmd[@]}"
    rc=$?
    t1=$(date +%s%N)
    disk=$(( (MEMGUARD_DISK_FREE0_KB - MEMGUARD_DISK_MIN_FREE_KB) / 1024 ))
    rss="$(awk '/maximum resident set size/ {printf "%.0f", $1/1048576}' "$STEP_STDOUT_FILE")"
    [[ -z "$rss" ]] && rss=$(( MEMGUARD_PEAK_RSS_KB / 1024 ))
    case "$rc" in
        # /usr/bin/time's own "real" (10 ms resolution): the outer clock also
        # counts up to one guard poll interval of latency after the exit.
        0)   wall="$(awk '$2=="real" {printf "%d", $1*1000; exit}' "$STEP_STDOUT_FILE")"
             [[ -z "$wall" ]] && wall=$(( (t1 - t0) / 1000000 ))
             [[ "$backend" == OOC1 ]] && tool="$(grep -oE 'in [0-9.]+ ms' "$STEP_STDOUT_FILE" | grep -oE '[0-9.]+' | head -1)"
             [[ -z "$tool" ]] && tool="-"
             if [[ ! -e "$bench_file" ]]; then
                 status=error; echo "   ✗ $backend: terminato senza produrre $bench_file" >&2
                 sed 's/^/     /' "$STEP_STDOUT_FILE" | tail -20 >&2
             else
                 outb="$(bytes_of "$target")"
             fi ;;
        137) status=oom ;;
        138) status=nospace ;;
        139) status=timeout ;;
        *)   status=error ;;
    esac
    # Converter logs are small and are the only trace of a failure: keep them.
    cp "$STEP_STDOUT_FILE" "$OUT/log-$ds-$backend.txt"; rm -f "$STEP_STDOUT_FILE"
    # A build may leave its own temporaries beside the output (pdal, Potree):
    # the run guard already wiped $target on a kill, this covers plain errors.
    [[ "$status" != ok ]] && rm -rf "$target"
    record_build "$ds" "$n" "$lasb" "$backend" "$status" "$wall" "$tool" "$rss" "$outb" "$disk"
    echo "     $status  wall=${wall} ms  rss=${rss} MB  out=$(awk -v b="${outb/-/0}" 'BEGIN{printf "%.2f", b/1e9}') GB  disk-peak=${disk} MB"
    [[ "$status" == ok ]] || return

    local t
    if has_pass firstframe; then
        echo "   ▸ $backend: first frame (cold ×$TRIALS)"
        for ((t = 1; t <= TRIALS; ++t)); do
            evict_target "$bench_file"
            bench_row "$ds" firstframe "$t" "$bench_file" --budget "$BUDGET" --repeat 1 --first-frame-warm 3
        done
    fi
    if has_pass budget; then
        echo "   ▸ $backend: traversal @$BUDGET (best of $REPEAT)"
        bench_row "$ds" budget 1 "$bench_file" --budget "$BUDGET" --repeat "$REPEAT"
    fi
    if has_pass full; then
        echo "   ▸ $backend: traversal file intero (evict, best of $REPEAT)"
        evict_target "$bench_file"
        bench_row "$ds" full 1 "$bench_file" --budget 0 --repeat "$REPEAT"
    fi
    if has_pass cold; then
        echo "   ▸ $backend: traversal @$BUDGET a freddo (×$TRIALS)"
        for ((t = 1; t <= TRIALS; ++t)); do
            evict_target "$bench_file"
            bench_row "$ds" cold "$t" "$bench_file" --budget "$BUDGET" --repeat 1
        done
    fi
    if has_pass threads; then
        echo "   ▸ $backend: sweep reader ($THREADS_LIST), a freddo"
        local T
        IFS=',' read -r -a TL <<< "$THREADS_LIST"
        for T in "${TL[@]}"; do
            evict_target "$bench_file"
            bench_row "$ds" threads-budget "$T" "$bench_file" --budget "$BUDGET" --repeat 1 --threads "$T"
            evict_target "$bench_file"
            bench_row "$ds" threads-full "$T" "$bench_file" --budget 0 --repeat 1 --threads "$T"
        done
    fi

    if [[ "$KEEP" -eq 0 ]]; then
        rm -rf "$target"
        echo "   ▸ $backend: rimosso"
    fi
}

# ── Main loop: datasets in increasing size ───────────────────────────────
DATASETS=()
while IFS= read -r f; do DATASETS+=("$f"); done < <(ls "$DATA"/*.las 2>/dev/null | sort -V)
[[ ${#DATASETS[@]} -gt 0 ]] || { echo "nessun .las in $DATA" >&2; exit 1; }

IFS=',' read -r -a BACKEND_LIST <<< "$BACKENDS"
for src in "${DATASETS[@]}"; do
    ds="$(basename "$src" .las)"
    [[ -n "$ONLY" && ",$ONLY," != *",$ds,"* ]] && continue
    n="$(las_points "$src")"
    lasb="$(stat -f%z "$src")"
    echo "── $ds  ($n punti, $(awk -v b="$lasb" 'BEGIN{printf "%.1f", b/1e9}') GB LAS) ─────────────────"
    for b in "${BACKEND_LIST[@]}"; do
        run_pair "$ds" "$src" "$n" "$lasb" "$b"
    done
done
rm -f "$WORK/copc.json"
[[ "$KEEP" -eq 0 ]] && rmdir "$WORK" 2>/dev/null

echo
echo "Fatto."
echo "  $BUILD_CSV"
echo "  $BENCH_CSV"
echo "  report: /Users/pitta1981/Develop/venv/bin/python3 $ROOT/bench/make_scaling_report.py --out $OUT"
