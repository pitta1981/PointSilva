#include "FileMapping.h"
#include <algorithm>

#ifdef _WIN32
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#else
#  include <sys/mman.h>
#  include <sys/stat.h>
#  include <fcntl.h>
#  include <unistd.h>
#endif

void FileMapping::unmap()
{
#ifdef _WIN32
    if (data_) {
        UnmapViewOfFile(data_);
        data_ = nullptr;
    }
    if (mapObject_) {
        CloseHandle(static_cast<HANDLE>(mapObject_));
        mapObject_ = nullptr;
    }
#else
    if (data_) {
        munmap(data_, size_);
        data_ = nullptr;
    }
#endif
    size_ = 0;
}

bool FileMapping::map(const QString& path)
{
    unmap();

#ifdef _WIN32
    std::wstring wpath = path.toStdWString();
    HANDLE hFile = CreateFileW(wpath.c_str(), GENERIC_READ, FILE_SHARE_READ,
                               nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (hFile == INVALID_HANDLE_VALUE) return false;

    LARGE_INTEGER sz;
    if (!GetFileSizeEx(hFile, &sz) || sz.QuadPart <= 0) {
        CloseHandle(hFile);
        return false;
    }

    HANDLE hMap = CreateFileMappingW(hFile, nullptr, PAGE_READONLY, 0, 0, nullptr);
    CloseHandle(hFile);   // the mapping object holds its own reference
    if (!hMap) return false;

    void* m = MapViewOfFile(hMap, FILE_MAP_READ, 0, 0, 0);
    if (!m) { CloseHandle(hMap); return false; }

    data_      = m;
    size_      = static_cast<size_t>(sz.QuadPart);
    mapObject_ = hMap;
    return true;
#else
    int fd = ::open(path.toStdString().c_str(), O_RDONLY);
    if (fd < 0) return false;

    struct stat sb;
    if (fstat(fd, &sb) != 0 || sb.st_size <= 0) { ::close(fd); return false; }

    size_t size = static_cast<size_t>(sb.st_size);
    void* m = mmap(nullptr, size, PROT_READ, MAP_SHARED, fd, 0);
    ::close(fd);
    if (m == MAP_FAILED) return false;

    data_ = m;
    size_ = size;
    madvise(data_, size_, MADV_RANDOM);   // LOD traversal hits nodes out of order
    return true;
#endif
}

void FileMapping::willNeed(const void* base, size_t mapSize, uint64_t offset, uint64_t len)
{
    if (!base || len == 0 || offset >= mapSize) return;
#ifdef _WIN32
    // PrefetchVirtualMemory is the equivalent; not wired up until measured there.
#else
    const uint64_t page  = static_cast<uint64_t>(sysconf(_SC_PAGESIZE));
    const uint64_t begin = offset & ~(page - 1);
    const uint64_t end   = std::min<uint64_t>(offset + len, mapSize);
    madvise(static_cast<char*>(const_cast<void*>(base)) + begin,
            static_cast<size_t>(end - begin), MADV_WILLNEED);
#endif
}
