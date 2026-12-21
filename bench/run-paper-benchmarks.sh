#!/usr/bin/env bash
#
# Every benchmark behind the paper's numbers, in one go, then the report.
#
#   ./bench/run-paper-benchmarks.sh            # all steps
#   ./bench/run-paper-benchmarks.sh field      # only one step: field | threads | synth | report
#   RUN_ID=old ./bench/run-paper-benchmarks.sh # results into results-old/ etc.
#
# Every run writes into FRESH directories tagged with RUN_ID (default: today's
# date, YYYYMMDD): Terrazzo/results-$RUN_ID, Terrazzo/results-threads-$RUN_ID,
# sweep/results-$RUN_ID. Older runs are never mixed in or overwritten; rerun
# with the same RUN_ID to resume an interrupted run. RUN_ID= (empty) uses the
# historical untagged directories.
#
# Steps (each resumable: a (dataset, backend) already in its CSV is skipped;
# delete the CSV, or use run-benchmark-scaling.sh --force, to redo):
#   field    Terrazzo series real_1..8, four backends: build, first frame,
#            traversal @2e7 (warm and cold) and whole file
#                                                 → bench-data/real/Terrazzo/results-$RUN_ID
#   threads  reader-count sweep 4..128, cold, on real_1 (fits in RAM, all four
#            backends) and real_4 (OOC1 output larger than RAM; COPC left out,
#            its build alone takes hours there)  → bench-data/real/Terrazzo/results-threads-$RUN_ID
#   synth    synthetic sweep 1e5..4e7 (bench-data/sweep/synth*.las, generated
#            if missing), OOC1 with the in-memory builder as in every earlier
#            synthetic run                        → bench-data/sweep/results
#   report   bench/make_scaling_report.py on all three
#
# Nothing that is built is kept: see run-benchmark-scaling.sh.
#
# ── Memory guard policy ──────────────────────────────────────────────────
# A build is killed when its RSS passes 85% of RAM, when free disk falls under
# 6 GB, or after MEMGUARD_TIMEOUT_S (default 3 h). The guard's swap-growth
# trigger is OFF here (MEMGUARD_SWAP_GROWTH_LIMIT_MB very large): on macOS
# compressed and swapped pages do not count in RSS, so 2 GB of swap growth is
# reached by a converter that would still finish — the question the paper
# asks is whether it finishes, not whether it swaps. A build that thrashes
# without finishing is stopped by the timeout and recorded as "timeout".

set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export MEMGUARD_SWAP_GROWTH_LIMIT_MB="${MEMGUARD_SWAP_GROWTH_LIMIT_MB:-100000000}"
export MEMGUARD_TIMEOUT_S="${MEMGUARD_TIMEOUT_S:-10800}"
RUN="$ROOT/bench/run-benchmark-scaling.sh"
PY="${PYTHON:-/Users/pitta1981/Develop/venv/bin/python3}"
TERRAZZO="$ROOT/bench-data/real/Terrazzo"
SWEEP="$ROOT/bench-data/sweep"
RUN_ID="${RUN_ID-$(date +%Y%m%d)}"
SFX="${RUN_ID:+-$RUN_ID}"
R_FIELD="$TERRAZZO/results$SFX"
R_THREADS="$TERRAZZO/results-threads$SFX"
R_SWEEP="$SWEEP/results$SFX"
echo "RUN_ID=${RUN_ID:-<none>}  →  $R_FIELD  $R_THREADS  $R_SWEEP"
STEP="${1:-all}"
step() { [[ "$STEP" == all || "$STEP" == "$1" ]]; }

if step field; then
    echo "════ field: Terrazzo series ════"
    "$RUN" --data "$TERRAZZO" --out "$R_FIELD" --passes firstframe,budget,full,cold
fi

if step threads; then
    echo "════ threads: reader-count sweep ════"
    "$RUN" --data "$TERRAZZO" --out "$R_THREADS" --passes threads --only real_1
    "$RUN" --data "$TERRAZZO" --out "$R_THREADS" --passes threads --only real_4 \
           --backends OOC1,Potree1,Potree2
fi

if step synth; then
    echo "════ synth: synthetic sweep ════"
    for n in 100000 200000 500000 1000000 2000000 5000000 10000000 20000000 40000000; do
        las="$SWEEP/synth$n.las"
        [[ -f "$las" ]] && continue
        echo "▸ genero $las"
        printf '%s\n' "{ \"pipeline\": [
  { \"type\":\"readers.faux\", \"mode\":\"random\", \"count\":$n,
    \"bounds\":\"([500000,500500],[4200000,4200500],[0,80])\" },
  { \"type\":\"filters.colorinterp\", \"dimension\":\"Z\" },
  { \"type\":\"writers.las\", \"filename\":\"$las\", \"minor_version\":4, \"dataformat_id\":7,
    \"scale_x\":0.001, \"scale_y\":0.001, \"scale_z\":0.001,
    \"offset_x\":\"auto\", \"offset_y\":\"auto\", \"offset_z\":\"auto\" } ] }" > "$SWEEP/gen-synth$n.json"
        pdal pipeline "$SWEEP/gen-synth$n.json" || { echo "generazione fallita: $las" >&2; exit 1; }
    done
    "$RUN" --data "$SWEEP" --out "$R_SWEEP" --ooc-import memory
fi

if step report; then
    echo "════ report ════"
    "$PY" "$ROOT/bench/make_scaling_report.py" --out "$R_FIELD" --sweep "$R_SWEEP"
    "$PY" "$ROOT/bench/make_scaling_report.py" --out "$R_THREADS" --no-figures
    "$PY" "$ROOT/bench/make_scaling_report.py" --out "$R_SWEEP" --no-figures
fi
