#pragma once
#include <QString>
#include <cstddef>
#include <cstdint>

// ── FileMapping ─────────────────────────────────────────────────────────────
//   Read-only whole-file memory map behind one pointer, so callers stay
//   platform-agnostic. Random-access hinted: both backends jump between node
//   payloads in LOD-traversal order, not sequentially.
//
//   OocCloud predates this helper and keeps its own equivalent mmap code;
//   CopcCloud uses this one. Mapping the compressed file matters just as much
//   for COPC as for OOC1 — it is what keeps the comparison honest, since both
//   backends then read their bytes from the OS page cache and the only
//   remaining difference is the decode work.
class FileMapping {
public:
    FileMapping() = default;
    ~FileMapping() { unmap(); }

    FileMapping(const FileMapping&)            = delete;
    FileMapping& operator=(const FileMapping&) = delete;

    bool map(const QString& path);
    void unmap();

    bool          valid() const { return data_ != nullptr; }
    const char*   data()  const { return static_cast<const char*>(data_); }
    size_t        size()  const { return size_; }

    // Starts reading [offset, offset+len) in the background (MADV_WILLNEED)
    // and returns at once. See ICloudSource::prefetchNode.
    void prefetch(uint64_t offset, uint64_t len) const { willNeed(data_, size_, offset, len); }
    static void willNeed(const void* base, size_t mapSize, uint64_t offset, uint64_t len);

private:
    void*  data_ = nullptr;
    size_t size_ = 0;
#ifdef _WIN32
    void*  mapObject_ = nullptr;   // HANDLE to the Windows file-mapping object
#endif
};
