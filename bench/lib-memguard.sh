#!/usr/bin/env bash
#
# bench/lib-memguard.sh — kill a heavy subprocess the moment it outgrows RAM
# and starts swapping, instead of letting it thrash for minutes/hours before
# an eventual (or, worse, silent) OOM-kill. Sourced by bench/run-*.sh, not
# run directly.
#
# Why this exists: an OOC1 import on a 486M-point real dataset ballooned
# past physical RAM, got OOM-killed by the kernel mid-write with NO crash
# report and NO visible error (stderr had been silenced by the caller), and
# left a plausible-sized but CORRUPT .ooc file that only failed when
# reopened much later. This guard turns that failure mode into an immediate,
# labeled result — "does not scale in memory" — instead of a silent
# multi-hour dead end.
#
# Two independent triggers, either one fires the kill:
#   - RSS of the monitored process exceeds MEMGUARD_RSS_LIMIT_PCT% of total
#     physical RAM (heading for OOM)
#   - system-wide swap USED has grown by more than
#     MEMGUARD_SWAP_GROWTH_LIMIT_MB since the process started (already
#     thrashing, even if the kernel hasn't killed it yet)
#
# A third, optional trigger guards the DISK rather than RAM: with
# MEMGUARD_DISK_PATH set, the process is also killed (exit 138) when free
# space on that volume drops below MEMGUARD_MIN_FREE_MB — a converter that
# fills the system disk mid-build takes the whole machine down with it.
# While polling, the guard also records the lowest free space it saw
# (MEMGUARD_DISK_MIN_FREE_KB, vs MEMGUARD_DISK_FREE0_KB at start: their
# difference is the build's peak disk footprint, temporaries included) and
# the highest RSS of the process TREE (MEMGUARD_PEAK_RSS_KB), so a command
# wrapped in e.g. /usr/bin/time is still measured and guarded by its child.
#
# All thresholds are overridable via environment variables before sourcing.

MEMGUARD_TOTAL_RAM_BYTES="${MEMGUARD_TOTAL_RAM_BYTES:-$(sysctl -n hw.memsize)}"
MEMGUARD_RSS_LIMIT_PCT="${MEMGUARD_RSS_LIMIT_PCT:-85}"
MEMGUARD_SWAP_GROWTH_LIMIT_MB="${MEMGUARD_SWAP_GROWTH_LIMIT_MB:-2048}"
MEMGUARD_POLL_SECONDS="${MEMGUARD_POLL_SECONDS:-5}"
MEMGUARD_DISK_PATH="${MEMGUARD_DISK_PATH:-}"
MEMGUARD_MIN_FREE_MB="${MEMGUARD_MIN_FREE_MB:-4096}"
# Optional wall-clock cap in seconds (0 = none): exit 139 when exceeded.
MEMGUARD_TIMEOUT_S="${MEMGUARD_TIMEOUT_S:-0}"

# Set by run_with_memory_guard on a kill, for the caller to log/record.
MEMGUARD_LAST_REASON=""
MEMGUARD_PEAK_RSS_KB=0
MEMGUARD_DISK_FREE0_KB=0
MEMGUARD_DISK_MIN_FREE_KB=0

_memguard_free_kb() {
    df -k "$1" 2>/dev/null | awk 'NR==2{print $4}'
}

# The pid and all of its descendants, one per line.
_memguard_tree_pids() {
    local p="$1" c
    echo "$p"
    for c in $(pgrep -P "$p" 2>/dev/null); do _memguard_tree_pids "$c"; done
}

_memguard_swap_used_mb() {
    # `sysctl vm.swapusage` → "vm.swapusage: total = 6144.00M  used = 4801.69M  free = ..."
    sysctl -n vm.swapusage 2>/dev/null | sed -E 's/.*used *= *([0-9.]+)M.*/\1/'
}

# run_with_memory_guard <output-path-to-wipe-on-kill> <stdout-capture-file> <cmd> [args...]
#
# Runs cmd (its stdout+stderr redirected to <stdout-capture-file>, so the
# caller can inspect it after the fact regardless of outcome) and polls it.
# On a memory kill: deletes <output-path-to-wipe-on-kill> (file or
# directory — a partial build must never look like a finished one), sets
# MEMGUARD_LAST_REASON, and returns 137 (138 disk trigger, 139 timeout). Otherwise returns cmd's own exit
# status untouched.
run_with_memory_guard() {
    local victim_output="$1" stdout_file="$2"; shift 2
    local rss_limit_bytes=$(( MEMGUARD_TOTAL_RAM_BYTES * MEMGUARD_RSS_LIMIT_PCT / 100 ))
    local swap0; swap0="$(_memguard_swap_used_mb)"
    [[ -z "$swap0" ]] && swap0=0
    MEMGUARD_LAST_REASON=""
    MEMGUARD_PEAK_RSS_KB=0
    local rc_kill=137 min_free_kb=$(( MEMGUARD_MIN_FREE_MB * 1024 ))
    if [[ -n "$MEMGUARD_DISK_PATH" ]]; then
        MEMGUARD_DISK_FREE0_KB="$(_memguard_free_kb "$MEMGUARD_DISK_PATH")"
        MEMGUARD_DISK_MIN_FREE_KB="$MEMGUARD_DISK_FREE0_KB"
    fi

    local started=$SECONDS
    "$@" > "$stdout_file" 2>&1 &
    local pid=$!
    local reason=""

    while kill -0 "$pid" 2>/dev/null; do
        sleep "$MEMGUARD_POLL_SECONDS"
        kill -0 "$pid" 2>/dev/null || break

        if (( MEMGUARD_TIMEOUT_S > 0 && SECONDS - started > MEMGUARD_TIMEOUT_S )); then
            reason="oltre il tempo massimo di ${MEMGUARD_TIMEOUT_S} s"
            rc_kill=139
            break
        fi

        if [[ -n "$MEMGUARD_DISK_PATH" ]]; then
            local free_kb
            free_kb="$(_memguard_free_kb "$MEMGUARD_DISK_PATH")"
            if [[ -n "$free_kb" ]]; then
                (( free_kb < MEMGUARD_DISK_MIN_FREE_KB )) && MEMGUARD_DISK_MIN_FREE_KB="$free_kb"
                if (( free_kb < min_free_kb )); then
                    reason="spazio libero su disco sceso a $(( free_kb / 1024 )) MB (soglia ${MEMGUARD_MIN_FREE_MB} MB)"
                    rc_kill=138
                    break
                fi
            fi
        fi

        local rss_kb
        rss_kb="$(ps -o rss= -p "$(_memguard_tree_pids "$pid" | paste -sd, -)" 2>/dev/null \
                  | awk '{s+=$1} END{if (NR) print s}')"
        if [[ -n "$rss_kb" ]]; then
            (( rss_kb > MEMGUARD_PEAK_RSS_KB )) && MEMGUARD_PEAK_RSS_KB="$rss_kb"
            local rss_bytes=$(( rss_kb * 1024 ))
            if (( rss_bytes > rss_limit_bytes )); then
                reason="RSS $(( rss_bytes / 1048576 )) MB > ${MEMGUARD_RSS_LIMIT_PCT}% della RAM fisica ($(( rss_limit_bytes / 1048576 )) MB)"
                break
            fi
        fi

        local swap_now
        swap_now="$(_memguard_swap_used_mb)"
        if [[ -n "$swap_now" ]]; then
            local swap_growth
            swap_growth="$(awk -v a="$swap_now" -v b="$swap0" 'BEGIN{printf "%.0f", a-b}')"
            if (( swap_growth > MEMGUARD_SWAP_GROWTH_LIMIT_MB )); then
                reason="swap di sistema cresciuto di ${swap_growth} MB da quando è partito (soglia ${MEMGUARD_SWAP_GROWTH_LIMIT_MB} MB) — sta swappando"
                break
            fi
        fi
    done

    if [[ -n "$reason" ]]; then
        echo "   ⚠ MEMORY GUARD: $reason — termino il processo (pid $pid)" >&2
        # The whole tree: with a wrapper such as /usr/bin/time, killing only
        # $pid would orphan the real worker and leave it running.
        local tree; tree="$(_memguard_tree_pids "$pid")"
        kill -TERM $tree 2>/dev/null
        sleep 3
        kill -KILL $tree 2>/dev/null
        wait "$pid" 2>/dev/null
        [[ -n "$victim_output" && -e "$victim_output" ]] && rm -rf "$victim_output"
        MEMGUARD_LAST_REASON="$reason"
        return "$rc_kill"
    fi

    wait "$pid"
    return $?
}

# run_step <label-per-i-log> <output-path-da-ripulire-se-kill> <cmd...>
#
# Wrapper comune ai vari bench/run-*.sh: lancia cmd sotto il guard, stampa un
# messaggio chiaro su fallimento (distinguendo OOM da un errore qualunque),
# e lascia lo stdout+stderr catturato di cmd in $STEP_STDOUT_FILE (il
# chiamante lo legge per il proprio parsing e poi lo cancella con
# `rm -f "$STEP_STDOUT_FILE"` quando ha finito). Ritorna 0, 137 (oom guard),
# 138 (disk guard), 139 (timeout) o il codice d'errore originale di cmd.
run_step() {
    local label="$1" victim="$2"; shift 2
    STEP_STDOUT_FILE="$(mktemp "${TMPDIR:-/tmp}/memguard.XXXXXX")"
    # NB: capture $? on the line right after the call, NOT via `if CMD; then
    # ...; fi` with no else — POSIX defines a bare if's own exit status as 0
    # when neither branch runs, which silently overwrites CMD's real status
    # before a later `local rc=$?` ever sees it. (Exactly the bug that mid-
    # labeled a memory-guard kill as "ok" in the CSV once already.)
    run_with_memory_guard "$victim" "$STEP_STDOUT_FILE" "$@"
    local rc=$?
    if [[ "$rc" -eq 0 ]]; then
        return 0
    fi
    if [[ "$rc" -eq 137 ]]; then
        echo "   ✗ $label: NON SCALA IN MEMORIA — $MEMGUARD_LAST_REASON" >&2
    elif [[ "$rc" -eq 139 ]]; then
        echo "   ✗ $label: TEMPO SCADUTO — $MEMGUARD_LAST_REASON" >&2
    elif [[ "$rc" -eq 138 ]]; then
        echo "   ✗ $label: SPAZIO DISCO INSUFFICIENTE — $MEMGUARD_LAST_REASON" >&2
    else
        echo "   ✗ $label fallito (exit $rc):" >&2
        sed 's/^/     /' "$STEP_STDOUT_FILE" >&2
    fi
    return "$rc"
}
