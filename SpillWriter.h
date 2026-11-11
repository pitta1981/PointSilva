#pragma once
#include <QString>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

// ── SpillWriter ──────────────────────────────────────────────────────────────
//   Appends batches of records to a fixed set of temporary files from a
//   background thread, so the thread that produces the records never waits on
//   the disk.
//
//   A batch is one buffer in which each file's records form a contiguous run.
//   Exactly two buffers exist: the one the producer is filling and the one the
//   writer is writing. submit() hands the filled buffer over and gives back
//   the one just drained, for reuse — so the memory held is two batches,
//   whatever the size of the file, and nothing is allocated per batch.
//
//   Records reach each file in submission order, which is what keeps a spill
//   file in source order and the build deterministic.
class SpillWriter
{
public:
    // A growable byte buffer that is NOT zero-filled: every byte the producer
    // hands over has been written by it, and a vector's resize() would clear
    // the whole batch first on every reuse.
    struct Buffer {
        std::unique_ptr<uint8_t[]> data;
        size_t                     capacity = 0;
        void ensure(size_t bytes) {
            if (bytes > capacity) { data.reset(new uint8_t[bytes]); capacity = bytes; }
        }
    };
    struct Run {
        uint32_t file;     // index into the paths given to open()
        uint64_t offset;   // within the buffer
        uint64_t bytes;
    };

    SpillWriter() = default;
    ~SpillWriter();
    SpillWriter(const SpillWriter&)            = delete;
    SpillWriter& operator=(const SpillWriter&) = delete;

    // Starts the writer thread. A file is created (truncated) on its first
    // write, so a set of hundreds of mostly-empty targets costs neither file
    // handles nor empty files on disk.
    bool open(const std::vector<QString>& paths);

    // Queues `buf`'s runs and returns, in `buf`, the buffer the writer has
    // finished with. Blocks while the previous batch is still being written.
    // `runs` is consumed (left empty, capacity kept).
    void submit(Buffer& buf, std::vector<Run>& runs);

    // Waits for the last batch, closes every file. False if any write or
    // close failed (disk full, I/O error) at any point.
    bool finish();

    bool failed() const { return failed_.load(std::memory_order_relaxed); }

private:
    void loop();

    std::vector<QString>    paths_;
    std::vector<std::FILE*> files_;
    std::thread             thread_;
    std::mutex              mu_;
    std::condition_variable cv_;
    Buffer                  jobBuf_;
    std::vector<Run>        jobRuns_;
    bool                    hasJob_ = false;
    bool                    stop_   = false;
    std::atomic<bool>       failed_{false};
};
