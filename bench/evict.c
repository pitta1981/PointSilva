// Drops a file's resident pages from the unified buffer cache, without sudo.
// dd-style streaming reads do NOT do this on macOS: sequentially streamed
// pages are recycled on their own and leave mapped pages alone.
#include <fcntl.h>
#include <stdio.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
// Takes any number of paths: a Potree 1.x tree is hundreds of thousands of
// per-node files, and one process per file would cost more than the benchmark
// it is preparing for.
static void evictOne(const char* path) {
    int fd = open(path, O_RDONLY);
    if (fd < 0) return;
    struct stat sb;
    if (fstat(fd, &sb) != 0 || sb.st_size <= 0) { close(fd); return; }
    void* m = mmap(0, (size_t)sb.st_size, PROT_READ, MAP_SHARED, fd, 0);
    if (m != MAP_FAILED) {
        msync(m, (size_t)sb.st_size, MS_INVALIDATE);
        madvise(m, (size_t)sb.st_size, MADV_DONTNEED);
        munmap(m, (size_t)sb.st_size);
    }
    close(fd);
}

int main(int argc, char** argv) {
    if (argc < 2) return 2;
    for (int i = 1; i < argc; ++i) evictOne(argv[i]);
    return 0;
}
