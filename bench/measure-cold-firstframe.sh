#!/usr/bin/env bash
#
# First-frame a freddo, con eviction REALE della page cache prima di ogni
# misura. Gli sweep normali non lo fanno: campionano il "primo tocco in un
# processo nuovo", che è freddo solo se nessuno ha letto quel file da abbastanza
# tempo — e dopo una build, o dopo un'altra misura, non lo è. Il risultato è
# bimodale (~3 ms o ~100 ms sullo stesso file) e non confrontabile.
#
# L'eviction via `dd` NON funziona su macOS: le pagine lette in streaming
# vengono riciclate per conto loro e lasciano intatte quelle mappate. Serve
# msync(MS_INVALIDATE) + madvise(MADV_DONTNEED) sul file, che è ciò che fa
# bench/evict.c.
#
#   ./bench/measure-cold-firstframe.sh <file.ooc|...> [<file2> ...]
#   ./bench/measure-cold-firstframe.sh --trials 5 <file>

set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TRIALS=3
FILES=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --trials) TRIALS="$2"; shift 2 ;;
        *) FILES+=("$1"); shift ;;
    esac
done
[[ ${#FILES[@]} -gt 0 ]] || { echo "uso: $0 [--trials N] <file> [<file2> ...]" >&2; exit 2; }

VIEWER=""
for d in build-rust build; do
    [[ -x "$ROOT/$d/PointSilvaStudio" ]] && { VIEWER="$ROOT/$d/PointSilvaStudio"; break; }
done
[[ -n "$VIEWER" ]] || { echo "PointSilvaStudio non trovato" >&2; exit 1; }

EVICT="$ROOT/bench/evict"
if [[ ! -x "$EVICT" ]]; then
    cc -O2 -o "$EVICT" "$ROOT/bench/evict.c" || { echo "compilazione di evict fallita" >&2; exit 1; }
fi

echo "path,dataset,backend,trial,first_frame_cold_ms,first_frame_warm_ms,traverse_ms"
for f in "${FILES[@]}"; do
    for ((t = 1; t <= TRIALS; ++t)); do
        # Il target dell'eviction è il file che contiene davvero il payload:
        # per Potree quello passato è cloud.js/metadata.json, non i dati.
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
        case "$f" in
            *.ooc)          backend=OOC1 ;;
            *.copc.laz)     backend=COPC ;;
            *cloud.js)      backend=Potree1 ;;
            *metadata.json) backend=Potree2 ;;
            *)              backend=? ;;
        esac
        # Il dataset e' la cartella che contiene i dati (o il file stesso per
        # i sintetici, dove il nome porta gia' la taglia).
        # Due layout diversi: i reali stanno in <dataset>/potree1/cloud.js,
        # i sintetici in <dataset>.potree1/cloud.js. Il nome della cartella
        # genitore distingue i due casi.
        case "$f" in
            *cloud.js|*metadata.json)
                parent="$(basename "$(dirname "$f")")"
                case "$parent" in
                    potree1|potree2) dataset="$(basename "$(dirname "$(dirname "$f")")")" ;;
                    *)               dataset="${parent%.potree[12]}" ;;
                esac ;;
            *) dataset="$(basename "$f")"; dataset="${dataset%%.*}" ;;
        esac
        row=$("$VIEWER" --bench "$f" --budget 20000000 --repeat 1 \
                        --first-frame-warm 3 --csv 2>/dev/null | tail -1)
        echo "$f,$dataset,$backend,$t,$(echo "$row" | cut -d, -f10),$(echo "$row" | cut -d, -f11),$(echo "$row" | cut -d, -f12)"
    done
done
