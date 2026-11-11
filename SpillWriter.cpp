#include "SpillWriter.h"
#include <QFile>

SpillWriter::~SpillWriter()
{
    finish();
}

bool SpillWriter::open(const std::vector<QString>& paths)
{
    paths_   = paths;
    files_.assign(paths.size(), nullptr);
    stop_    = false;
    thread_  = std::thread([this] { loop(); });
    return true;
}

void SpillWriter::submit(Buffer& buf, std::vector<Run>& runs)
{
    std::unique_lock<std::mutex> lk(mu_);
    cv_.wait(lk, [this] { return !hasJob_; });
    std::swap(jobBuf_, buf);
    jobRuns_.swap(runs);
    runs.clear();
    hasJob_ = true;
    cv_.notify_all();
}

void SpillWriter::loop()
{
    std::unique_lock<std::mutex> lk(mu_);
    for (;;) {
        cv_.wait(lk, [this] { return hasJob_ || stop_; });
        if (!hasJob_) return;   // stop requested and nothing left

        // The job stays owned by the writer while hasJob_ is set: submit()
        // cannot swap it out from under the writes below.
        lk.unlock();
        if (!failed_.load(std::memory_order_relaxed)) {
            // Small runs (a target that received a handful of records from a
            // batch) are coalesced by stdio; runs larger than its buffer go
            // straight to write().
            constexpr size_t STDIO_BUF = size_t{64} << 10;
            for (const Run& r : jobRuns_) {
                if (r.bytes == 0) continue;
                std::FILE*& f = files_[r.file];
                if (!f) {
                    f = std::fopen(QFile::encodeName(paths_[r.file]).constData(), "wb");
                    if (!f) { failed_ = true; break; }
                    std::setvbuf(f, nullptr, _IOFBF, STDIO_BUF);
                }
                if (std::fwrite(jobBuf_.data.get() + r.offset, 1, r.bytes, f) != r.bytes) {
                    failed_ = true;
                    break;
                }
            }
        }
        lk.lock();
        jobRuns_.clear();
        hasJob_ = false;
        cv_.notify_all();
    }
}

bool SpillWriter::finish()
{
    if (thread_.joinable()) {
        {
            std::lock_guard<std::mutex> lk(mu_);
            stop_ = true;
        }
        cv_.notify_all();
        thread_.join();
    }
    for (std::FILE*& f : files_)
        if (f) { if (std::fclose(f) != 0) failed_ = true; f = nullptr; }
    return !failed_.load(std::memory_order_relaxed);
}
