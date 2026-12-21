#!/usr/bin/env bash
#
# Confronto OOC1 vs COPC vs Potree1 vs Potree2 su dataset REALI, con la
# stessa logica di run-benchmark.sh ma su una LISTA di file — per accumulare
# i risultati in un unico CSV e confrontarli con la legge di scala trovata
# sui dati sintetici (bench/run-benchmark-sweep.sh).
#
#   ./bench/run-benchmark-real.sh                    # tutti i dataset di bench/real-datasets.conf
#   ./bench/run-benchmark-real.sh --only piazza
#   ./bench/run-benchmark-real.sh --only catania1,donnalina --skip-potree
#   ./bench/run-benchmark-real.sh --skip-potree1   # solo Potree1, non anche Potree2
#   ./bench/run-benchmark-real.sh --config mio.conf --out /altro/path
#   ./bench/run-benchmark-real.sh --bench-only      # solo misura, zero conversioni
#
# --bench-only misura i file già costruiti e non ne costruisce nessuno: è il
# modo giusto di rimisurare dopo aver cambiato il codice del benchmark, e
# soprattutto non ritenta le conversioni che erano fallite (catania1/COPC
# ripartirebbe da zero a ogni run per poi rifarsi uccidere dal memory guard).
#
# Formato di bench/real-datasets.conf (o del file passato a --config): una
# riga "nome|percorso" per dataset; righe vuote e '#' ignorate.
#
# ── File .e57 ─────────────────────────────────────────────────────────────
# OOC1 importa l'originale .e57 direttamente (è il suo punto di forza: nessuna
# conversione richiesta). COPC/Potree1/Potree2 leggono solo LAS/LAZ, quindi il
# file viene tradotto una volta con PDAL (`readers.e57` → `writers.las`); quel
# costo va nella sua riga a parte nel CSV di import (backend "e57_translate"),
# NON nel build_ms di COPC/Potree — altrimenti il loro costo di conversione
# non sarebbe più confrontabile con il caso LAS-nativo (Piazza, Catania1). Se
# la traduzione fallisce, COPC/Potree per quel dataset vengono saltati ma
# OOC1 viene comunque tentato (importa l'originale, non dipende dal LAS).
#
# ── File su cloud storage (OneDrive/iCloud) non ancora scaricati ──────────
# Se un percorso punta a un file "online-only" (placeholder, 0 byte allocati),
# il primo accesso forza il download completo: con file da decine di GB può
# richiedere molto tempo e banda. Lo script lo segnala ma non lo impedisce.
#
# ── Import OOC1: sempre --streaming ────────────────────────────────────────
# `PointSilvaStudio --import` da riga di comando NON sceglie mai da solo la build
# out-of-core in base alla RAM disponibile — quell'euristica esiste solo nel
# flusso della GUI. Senza --streaming, un dataset reale che non ci sta in RAM
# va in OOM-kill A METÀ COSTRUZIONE, silenziosamente, lasciando un .ooc di
# dimensione plausibile ma CORROTTO. Per questo lo script forza sempre
# --streaming sull'import reale (vedi il commento su forceStreaming in
# main.cpp) — e in più c'è il memory guard qui sotto, come seconda rete.
#
# ── Memory guard (bench/lib-memguard.sh) ───────────────────────────────────
# Ogni comando pesante (traduzione e57, import OOC1, COPC, Potree1, Potree2)
# gira sotto un monitor che lo TERMINA se sfora la RAM disponibile o inizia a
# swappare pesantemente, invece di lasciarlo scaricare per ore verso un esito
# che non arriverà mai. Un kill del guard viene registrato nel CSV di import
# con status "oom" — è un risultato, non un errore da nascondere: significa
# che quel backend, con quello strumento, non scala in memoria su quel
# dataset. Vedi bench/lib-memguard.sh per le soglie (sovrascrivibili via
# env: MEMGUARD_RSS_LIMIT_PCT, MEMGUARD_SWAP_GROWTH_LIMIT_MB).
#
# ── Potree1/Potree2 ────────────────────────────────────────────────────────
# Opzionali (richiedono ./bench/build-potree-converters.sh) e MOLTO più lenti
# di OOC1/COPC su dataset grandi — usa --skip-potree per limitarsi a OOC1 vs
# COPC sui dataset più pesanti.

set -uo pipefail
# NB: niente `set -e` qui — ogni comando pesante passa da run_with_memory_guard
# dentro un `if`, il cui esito (successo / oom / altro errore) viene gestito
# esplicitamente e registrato, invece di far morire l'intero script a metà
# lista (è esattamente quello che ha nascosto il primo fallimento OOM).

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=bench/lib-memguard.sh
source "$ROOT/bench/lib-memguard.sh"

OUT="${BENCH_OUT:-$ROOT/bench-data/real}"
CONFIG="$ROOT/bench/real-datasets.conf"
ONLY=""
SKIP_POTREE=0
SKIP_POTREE1=0
BENCH_ONLY=0
REPEAT=3
# --budgets: comma-separated list of --budget values to sweep per dataset.
# Default is the single 20M ceiling used everywhere else, so plain runs are
# unchanged. On the real datasets (Catania1 1.28B pts, Donna Lina 486M pts)
# that ceiling covers only 1.6%/4.1% of the file — a legitimate concern
# raised after the fact: does traversal throughput measured on that shallow
# a slice actually hold once the descent goes deeper into the tree, touches
# more of the disk layout, and evicts more of what the earlier levels warmed
# in page cache? Passing e.g. --budgets "20000000,100000000,0" answers that
# empirically instead of assuming it. Budget 0 = whole file, see main.cpp.
# Swept rows go to a separate CSV (real-bench-budgets.csv), not real-bench.csv,
# so the existing single-budget schema/consumers are untouched.
BUDGETS="20000000"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --config)      CONFIG="$2"; shift 2 ;;
        --only)        ONLY="$2";   shift 2 ;;
        --skip-potree) SKIP_POTREE=1; shift ;;
        --skip-potree1) SKIP_POTREE1=1; shift ;;
        --bench-only)  BENCH_ONLY=1; shift ;;
        --repeat)      REPEAT="$2"; shift 2 ;;
        --out)         OUT="$2";    shift 2 ;;
        --budgets)     BUDGETS="$2"; shift 2 ;;
        *) echo "opzione sconosciuta: $1" >&2; exit 2 ;;
    esac
done
[[ -f "$CONFIG" ]] || { echo "config non trovato: $CONFIG" >&2; exit 1; }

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

# ── Eviction reale della page cache, usata solo dallo sweep --budgets ─────
# (vedi evict_dataset_files più sotto: senza questo uno sweep multi-budget
# misura budget crescenti via via più CALDI, non budget diversi a parità di
# condizioni — è il bug che ha fatto sembrare Potree1 più veloce a budget
# alti, vedi bench/measure-cold-firstframe.sh per lo stesso problema sul
# first-frame).
EVICT="$ROOT/bench/evict"
if [[ ! -x "$EVICT" ]]; then
    cc -O2 -o "$EVICT" "$ROOT/bench/evict.c" || { echo "compilazione di evict fallita" >&2; exit 1; }
fi

TOOLS="$ROOT/bench/tools"
POTREE1_CONVERTER="${POTREE1_CONVERTER:-$TOOLS/PotreeConverter-1.7/build/PotreeConverter/PotreeConverter}"
POTREE2_CONVERTER="${POTREE2_CONVERTER:-$TOOLS/PotreeConverter-2/build/PotreeConverter}"
if [[ "$SKIP_POTREE" -eq 0 ]]; then
    [[ -x "$POTREE1_CONVERTER" ]] || { echo "▸ Potree1 saltato: converter non trovato (./bench/build-potree-converters.sh)"; POTREE1_CONVERTER=""; }
    [[ -x "$POTREE2_CONVERTER" ]] || { echo "▸ Potree2 saltato: converter non trovato (./bench/build-potree-converters.sh)"; POTREE2_CONVERTER=""; }
else
    POTREE1_CONVERTER=""; POTREE2_CONVERTER=""
fi
if [[ "$SKIP_POTREE1" -eq 1 ]]; then
    POTREE1_CONVERTER=""
fi

mkdir -p "$OUT"

BENCH_CSV="$OUT/real-bench.csv"
IMPORT_CSV="$OUT/real-import.csv"
BUDGET_CSV="$OUT/real-bench-budgets.csv"
[[ -f "$IMPORT_CSV" ]] || echo "dataset,backend,status,build_ms,output_mb" > "$IMPORT_CSV"
[[ -f "$BENCH_CSV" ]]  || : > "$BENCH_CSV"
BENCH_HEADER_WRITTEN=$([[ -s "$BENCH_CSV" ]] && echo 1 || echo 0)
# Sweeping more than the default single budget writes to BUDGET_CSV instead
# of BENCH_CSV (different schema: extra leading "budget" column) and starts
# that file fresh each run, since it's meant to be re-run to completion, not
# accumulated across calls the way the single-budget CSV is.
SWEEPING_BUDGETS=$([[ "$BUDGETS" == *,* ]] && echo 1 || echo 0)
if [[ "$SWEEPING_BUDGETS" -eq 1 ]]; then
    : > "$BUDGET_CSV"
    BUDGET_HEADER_WRITTEN=0
fi

# record_import <dataset> <backend> <status: ok|oom|error> <ms|-> <output-path|->
# Con status diverso da "ok", ms e path sono ignorati e scritti come "-".
record_import() {
    local dataset="$1" backend="$2" status="$3" ms="$4" path="$5" mb="-"
    if [[ "$status" == "ok" ]]; then
        local bytes
        bytes=$(stat -f%z "$path" 2>/dev/null || echo 0)
        mb=$(awk -v b="$bytes" 'BEGIN{printf "%.3f", b/1048576}')
    else
        ms="-"
    fi
    echo "$dataset,$backend,$status,$ms,$mb" >> "$IMPORT_CSV"
}

# evict_dataset_files <file> [<file2> ...] — invalida la page cache dei file
# di payload dietro ciascuna entry di FILES, stessa logica di risoluzione
# target di measure-cold-firstframe.sh: per Potree1/Potree2 il file passato
# a --bench è l'indice (cloud.js/metadata.json), non il payload, quindi si
# evince la cartella (Potree1, un file per nodo) o octree.bin (Potree2).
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

# run_step (usata sotto per ogni comando pesante) vive in lib-memguard.sh,
# condivisa con run-benchmark-sweep.sh. Il chiamante legge
# $STEP_STDOUT_FILE per il testo di successo (es. la riga "imported ... in
# N ms" di --import) e chiama record_import di conseguenza.

# macOS ships bash 3.2 (no associative arrays) — a comma-wrapped substring
# match keeps --only portable instead of relying on bash 4's `declare -A`.
ONLY_CSV=",$ONLY,"

# fd 3, non stdin: i comandi lanciati dentro il loop (pdal, i converter,
# PointSilvaStudio) non devono ereditare lo stdin del ciclo `read`.
while IFS='|' read -r -u3 NAME SRC || [[ -n "${NAME:-}" ]]; do
    [[ -z "$NAME" || "$NAME" == \#* ]] && continue
    if [[ -n "$ONLY" && "$ONLY_CSV" != *",$NAME,"* ]]; then continue; fi

    echo "── $NAME ────────────────────────────────────────────────────────"
    echo "   sorgente: $SRC"
    if [[ ! -f "$SRC" ]]; then
        echo "   ATTENZIONE: file non trovato, salto" >&2
        continue
    fi
    if [[ "$(stat -f%b "$SRC" 2>/dev/null || echo 1)" == "0" ]]; then
        echo "   ATTENZIONE: file placeholder cloud (non ancora scaricato) —" \
             "il primo accesso ne forza il download completo, può richiedere molto tempo" >&2
    fi

    EXT="${SRC##*.}"
    EXT="$(printf '%s' "$EXT" | tr '[:upper:]' '[:lower:]')"
    DATASET_DIR="$OUT/$NAME"
    mkdir -p "$DATASET_DIR"
    LAS=""

    case "$EXT" in
        las|laz) LAS="$SRC" ;;
        e57)
            LAS="$DATASET_DIR/$NAME.las"
            if [[ "$BENCH_ONLY" -eq 0 && ! -f "$LAS" ]]; then
                echo "   ▸ traduco e57 → las (richiesto da COPC/Potree; OOC1 importerà l'originale)"
                cat > "$DATASET_DIR/e57-translate.json" <<EOF
{ "pipeline": [ "$SRC",
  { "type":"writers.las", "filename":"$LAS", "minor_version":4, "dataformat_id":7 } ] }
EOF
                T0=$(date +%s%N)
                if run_step "e57→las" "$LAS" pdal pipeline "$DATASET_DIR/e57-translate.json"; then
                    T1=$(date +%s%N)
                    record_import "$NAME" e57_translate ok "$(( (T1-T0)/1000000 ))" "$LAS"
                else
                    record_import "$NAME" e57_translate "$([[ $? -eq 137 ]] && echo oom || echo error)" - -
                    LAS=""   # niente LAS: COPC/Potree per questo dataset verranno saltati sotto
                fi
                rm -f "$STEP_STDOUT_FILE"
            fi
            ;;
        *)
            echo "   ATTENZIONE: estensione .$EXT non supportata, salto" >&2
            continue
            ;;
    esac

    OOC="$DATASET_DIR/$NAME.ooc"
    if [[ "$BENCH_ONLY" -eq 0 && ! -f "$OOC" ]]; then
        echo "   ▸ import OOC1 --streaming (dall'originale .$EXT)"
        if run_step "OOC1 import" "$OOC" "$VIEWER" --import --streaming "$SRC" "$OOC"; then
            LOG=$(cat "$STEP_STDOUT_FILE")
            echo "   $LOG"
            MS=$(echo "$LOG" | grep -oE 'in [0-9.]+ ms' | grep -oE '[0-9.]+')
            record_import "$NAME" OOC1 ok "$MS" "$OOC"
        else
            record_import "$NAME" OOC1 "$([[ $? -eq 137 ]] && echo oom || echo error)" - -
        fi
        rm -f "$STEP_STDOUT_FILE"
    fi

    COPC="$DATASET_DIR/$NAME.copc.laz"
    if [[ "$BENCH_ONLY" -eq 0 && -n "$LAS" && ! -f "$COPC" ]]; then
        echo "   ▸ converto → COPC"
        cat > "$DATASET_DIR/copc.json" <<EOF
{ "pipeline": [ "$LAS", { "type":"writers.copc", "filename":"$COPC" } ] }
EOF
        T0=$(date +%s%N)
        if run_step "COPC" "$COPC" pdal pipeline "$DATASET_DIR/copc.json"; then
            T1=$(date +%s%N)
            record_import "$NAME" COPC ok "$(( (T1-T0)/1000000 ))" "$COPC"
        else
            record_import "$NAME" COPC "$([[ $? -eq 137 ]] && echo oom || echo error)" - -
        fi
        rm -f "$STEP_STDOUT_FILE"
    elif [[ "$BENCH_ONLY" -eq 0 && -z "$LAS" ]]; then
        echo "   ▸ COPC saltato: nessun LAS disponibile (traduzione e57 fallita sopra)"
    fi

    POTREE1_CLOUDJS=""
    if [[ -n "$LAS" && -n "$POTREE1_CONVERTER" ]]; then
        POTREE1_CLOUDJS="$DATASET_DIR/potree1/cloud.js"
        if [[ "$BENCH_ONLY" -eq 0 && ! -f "$POTREE1_CLOUDJS" ]]; then
            echo "   ▸ converto → Potree1"
            T0=$(date +%s%N)
            if run_step "Potree1" "$DATASET_DIR/potree1" "$POTREE1_CONVERTER" "$LAS" -o "$DATASET_DIR/potree1" -a RGB --overwrite; then
                T1=$(date +%s%N)
                record_import "$NAME" Potree1 ok "$(( (T1-T0)/1000000 ))" "$POTREE1_CLOUDJS"
            else
                record_import "$NAME" Potree1 "$([[ $? -eq 137 ]] && echo oom || echo error)" - -
                POTREE1_CLOUDJS=""
            fi
            rm -f "$STEP_STDOUT_FILE"
        fi
    fi

    POTREE2_METADATA=""
    if [[ -n "$LAS" && -n "$POTREE2_CONVERTER" ]]; then
        POTREE2_METADATA="$DATASET_DIR/potree2/metadata.json"
        if [[ "$BENCH_ONLY" -eq 0 && ! -f "$POTREE2_METADATA" ]]; then
            echo "   ▸ converto → Potree2"
            T0=$(date +%s%N)
            if run_step "Potree2" "$DATASET_DIR/potree2" "$POTREE2_CONVERTER" "$LAS" -o "$DATASET_DIR/potree2" --encoding UNCOMPRESSED; then
                T1=$(date +%s%N)
                record_import "$NAME" Potree2 ok "$(( (T1-T0)/1000000 ))" "$POTREE2_METADATA"
            else
                record_import "$NAME" Potree2 "$([[ $? -eq 137 ]] && echo oom || echo error)" - -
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
        echo "   ATTENZIONE: nessun backend disponibile per $NAME, salto il bench" >&2
        continue
    fi

    if [[ "$SWEEPING_BUDGETS" -eq 1 ]]; then
        IFS=',' read -r -a BUDGET_LIST <<< "$BUDGETS"
        for B in "${BUDGET_LIST[@]}"; do
            echo "   ▸ evict + bench --budget $B"
            evict_dataset_files "${FILES[@]}"
            OUTPUT=$("$VIEWER" --bench "${FILES[@]}" --repeat "$REPEAT" --budget "$B" --csv 2>/dev/null)
            if [[ "$BUDGET_HEADER_WRITTEN" -eq 0 ]]; then
                echo "dataset,budget,$(echo "$OUTPUT" | head -1)" > "$BUDGET_CSV"
                BUDGET_HEADER_WRITTEN=1
            fi
            echo "$OUTPUT" | tail -n +2 | sed "s/^/$NAME,$B,/" >> "$BUDGET_CSV"
        done
    else
        OUTPUT=$("$VIEWER" --bench "${FILES[@]}" --repeat "$REPEAT" --csv 2>/dev/null)
        if [[ "$BENCH_HEADER_WRITTEN" -eq 0 ]]; then
            echo "dataset,$(echo "$OUTPUT" | head -1)" > "$BENCH_CSV"
            BENCH_HEADER_WRITTEN=1
        fi
        echo "$OUTPUT" | tail -n +2 | sed "s/^/$NAME,/" >> "$BENCH_CSV"
    fi

done 3< "$CONFIG"

echo
echo "Fatto."
if [[ "$SWEEPING_BUDGETS" -eq 1 ]]; then
    echo "  $BUDGET_CSV"
else
    echo "  $BENCH_CSV"
fi
echo "  $IMPORT_CSV"
