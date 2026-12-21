#!/usr/bin/env bash
#
# Confronto OOC1 vs COPC vs Potree 1.x vs Potree 2.0 sullo stesso identico dato.
#
#   ./bench/run-benchmark.sh                    # dataset sintetico da 3 M punti
#   ./bench/run-benchmark.sh --points 20000000  # dataset più grande
#   ./bench/run-benchmark.sh --src scan.las     # un tuo file LAS/LAZ reale
#
# Produce, nella cartella di lavoro, il cloud nei quattro formati:
#   <nome>.las              sorgente
#   <nome>.ooc              backend nativo    (import: lettura + costruzione octree)
#   <nome>.copc.laz         backend standard  (nessun import)
#   <nome>.potree1/cloud.js backend legacy    (un .bin per nodo octree)
#   <nome>.potree2/metadata.json  backend attuale (octree.bin + hierarchy.bin)
# e stampa il report comparativo.
#
# Richiede PDAL (brew install pdal) solo per PRODURRE il .copc.laz: la lettura
# COPC nel viewer usa laz-perf e non dipende da PDAL.
#
# I due dataset Potree sono OPZIONALI: se i rispettivi PotreeConverter non
# sono stati compilati (./bench/build-potree-converters.sh), lo script li
# salta con un avviso e confronta comunque OOC1 vs COPC come prima.

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${BENCH_OUT:-$PWD/bench-data}"
POINTS=3000000
SRC=""
REPEAT=3

while [[ $# -gt 0 ]]; do
    case "$1" in
        --points) POINTS="$2"; shift 2 ;;
        --src)    SRC="$2";    shift 2 ;;
        --repeat) REPEAT="$2"; shift 2 ;;
        --out)    OUT="$2";    shift 2 ;;
        *) echo "opzione sconosciuta: $1" >&2; exit 2 ;;
    esac
done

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

mkdir -p "$OUT"
cd "$OUT"

# ── 1. Sorgente ──────────────────────────────────────────────────────────────
if [[ -n "$SRC" ]]; then
    NAME="$(basename "${SRC%.*}")"
    LAS="$SRC"
else
    NAME="synth${POINTS}"
    LAS="$OUT/$NAME.las"
    if [[ ! -f "$LAS" ]]; then
        echo "▸ genero $POINTS punti sintetici → $NAME.las"
        # Coordinate in scala UTM: mette alla prova lo shift dell'origine che
        # entrambi i backend applicano prima di ridurre a float32.
        cat > "$OUT/gen.json" <<EOF
{ "pipeline": [
  { "type":"readers.faux", "mode":"random", "count":$POINTS,
    "bounds":"([500000,500500],[4200000,4200500],[0,80])" },
  { "type":"filters.colorinterp", "dimension":"Z" },
  { "type":"writers.las", "filename":"$LAS",
    "minor_version":4, "dataformat_id":7,
    "scale_x":0.001, "scale_y":0.001, "scale_z":0.001,
    "offset_x":"auto", "offset_y":"auto", "offset_z":"auto" } ] }
EOF
        pdal pipeline "$OUT/gen.json"
    fi
fi

# ── 2. I quattro backend, dallo stesso sorgente ──────────────────────────────
OOC="$OUT/$NAME.ooc"
COPC="$OUT/$NAME.copc.laz"

if [[ ! -f "$OOC" ]]; then
    echo "▸ import → $NAME.ooc  (questo è il costo che COPC non paga)"
    "$VIEWER" --import "$LAS" "$OOC"
fi

if [[ ! -f "$COPC" ]]; then
    echo "▸ converto → $NAME.copc.laz"
    cat > "$OUT/copc.json" <<EOF
{ "pipeline": [ "$LAS", { "type":"writers.copc", "filename":"$COPC" } ] }
EOF
    pdal pipeline "$OUT/copc.json"
fi

# Potree 1.x e 2.0: opzionali, un PotreeConverter per formato (build via
# bench/build-potree-converters.sh, oppure $POTREE1_CONVERTER/$POTREE2_CONVERTER
# per puntare a un binario già compilato altrove).
TOOLS="$ROOT/bench/tools"
# The 1.7 build nests its executable one level deeper: its subdirectory and
# its CMake project/target are both literally named "PotreeConverter", so
# the Makefile generator mirrors that source subdir under build/ too.
POTREE1_CONVERTER="${POTREE1_CONVERTER:-$TOOLS/PotreeConverter-1.7/build/PotreeConverter/PotreeConverter}"
POTREE2_CONVERTER="${POTREE2_CONVERTER:-$TOOLS/PotreeConverter-2/build/PotreeConverter}"

POTREE1_CLOUDJS=""
if [[ -x "$POTREE1_CONVERTER" ]]; then
    POTREE1_CLOUDJS="$OUT/$NAME.potree1/cloud.js"
    if [[ ! -f "$POTREE1_CLOUDJS" ]]; then
        echo "▸ converto → $NAME.potree1  (Potree 1.x, un .bin per nodo)"
        # -a RGB è necessario: senza, il convertitore 1.7 non scrive alcun
        # colore e il confronto "same cloud" con gli altri backend fallirebbe.
        "$POTREE1_CONVERTER" "$LAS" -o "$OUT/$NAME.potree1" -a RGB --overwrite
    fi
else
    echo "▸ Potree1 saltato: $POTREE1_CONVERTER non trovato" \
        "(esegui ./bench/build-potree-converters.sh)"
fi

POTREE2_METADATA=""
if [[ -x "$POTREE2_CONVERTER" ]]; then
    POTREE2_METADATA="$OUT/$NAME.potree2/metadata.json"
    if [[ ! -f "$POTREE2_METADATA" ]]; then
        echo "▸ converto → $NAME.potree2  (Potree 2.0, octree.bin + hierarchy.bin)"
        "$POTREE2_CONVERTER" "$LAS" -o "$OUT/$NAME.potree2" --encoding UNCOMPRESSED
    fi
else
    echo "▸ Potree2 saltato: $POTREE2_CONVERTER non trovato" \
        "(esegui ./bench/build-potree-converters.sh)"
fi

# ── 3. Confronto ─────────────────────────────────────────────────────────────
FILES=("$OOC" "$COPC")
[[ -n "$POTREE1_CLOUDJS" ]] && FILES+=("$POTREE1_CLOUDJS")
[[ -n "$POTREE2_METADATA" ]] && FILES+=("$POTREE2_METADATA")

echo
"$VIEWER" --bench "${FILES[@]}" --repeat "$REPEAT"

echo
echo "Righe CSV (per accumulare più run in un foglio/grafico):"
"$VIEWER" --bench "${FILES[@]}" --repeat "$REPEAT" --csv 2>/dev/null
