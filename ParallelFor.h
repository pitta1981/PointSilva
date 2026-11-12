#pragma once
#include <QSemaphore>
#include <QThreadPool>
#include <algorithm>
#include <atomic>
#include <functional>

// ── parallelFor ──────────────────────────────────────────────────────────────
//   Runs fn(0) … fn(n-1) on the calling thread plus whatever threads `pool`
//   can spare at this moment, and returns when all of them are done. fn must
//   be safe to call concurrently for different indices.
//
//   Indices are handed out from one atomic counter, so the split adapts by
//   itself to items of uneven cost and the caller never sits idle while work
//   is left.
//
//   Helpers are taken with tryStart(), never queued: the caller is typically
//   itself a task running on that same pool (a selection tool's background
//   job), and a helper that had to WAIT for a free thread could wait for the
//   very thread that is waiting for it. With tryStart() a busy pool simply
//   means fewer helpers — in the limit none, and the caller does all the work.
template <class Fn>
void parallelFor(QThreadPool* pool, int n, Fn&& fn)
{
    if (n <= 0) return;

    std::atomic<int> next{0};
    auto work = [&next, &fn, n] {
        for (int i; (i = next.fetch_add(1, std::memory_order_relaxed)) < n; ) fn(i);
    };

    QSemaphore done;
    int helpers = 0;
    if (pool && n > 1) {
        const int want = std::min(n - 1, pool->maxThreadCount());
        for (int h = 0; h < want; ++h) {
            if (!pool->tryStart([&work, &done] { work(); done.release(); })) break;
            ++helpers;
        }
    }
    work();
    done.acquire(helpers);   // every helper has returned: nothing captured outlives us
}
