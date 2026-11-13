/* ooc_import.h — C ABI of the Rust LAS/E57 importer and OOC1 v3 writer.
 *
 * Implemented in rust/ooc_import/src/ffi.rs. All strings are UTF-8 and
 * NUL-terminated. Callbacks may be invoked from worker threads and must be
 * thread-safe. No function in this header throws or unwinds: a panic inside
 * the importer is caught and reported as an error. */
#ifndef OOC_IMPORT_H
#define OOC_IMPORT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct OocRsProbe {
    uint32_t format;            /* OocSourceFormat */
    uint32_t schema;            /* OocAttrSchema */
    uint32_t attr_stride;       /* per-point attribute bytes, without source index */
    uint32_t canon_field_mask;  /* CanonicalE57 only */
    uint32_t las_record_len;    /* RawLas only */
    uint32_t las_point_format;  /* RawLas only */
    int64_t  estimated_points;
    float    bbox_min[3];       /* local coordinates (world = local + origin) */
    float    bbox_max[3];
    int32_t  bbox_valid;
    int32_t  has_crs;
    double   origin[3];
} OocRsProbe;

/* Return 0 to cancel the import. */
typedef int32_t (*OocRsProgressFn)(void* user, int64_t done, int64_t total);
/* level: 0 = info, 1 = warning */
typedef void (*OocRsLogFn)(void* user, int32_t level, const char* msg);
typedef void (*OocRsPhaseFn)(void* user, const char* phase);

typedef struct OocRsImportParams {
    const char* src_path;
    const char* dst_path;
    uint32_t internal_max;
    uint32_t leaf_max;
    uint32_t max_level;
    int32_t  store_source_index;
    int32_t  mode;              /* 0 = auto, 1 = in-memory, 2 = streaming */
    int32_t  threads;           /* <= 0: all cores */
    int32_t  file_limit;        /* open files the streaming build may hold */
    int64_t  available_memory;  /* bytes, <= 0 = unknown */
    int64_t  reclaimable_memory;/* bytes incl. droppable file cache, <= 0 = unknown */
    void*    user;
    OocRsProgressFn progress;   /* may be NULL */
    OocRsLogFn      log;        /* may be NULL (messages go to stderr) */
    OocRsPhaseFn    phase;      /* may be NULL */
} OocRsImportParams;

typedef struct OocRsImportResult {
    uint64_t points;
    uint64_t nodes;
    uint64_t file_bytes;
    int32_t  streaming;
    char     error[1024];
} OocRsImportResult;

/* 1 when the Rust importer handles this file's format (.las, .e57). */
int32_t ooc_rs_handles(const char* path);

/* Static version string. */
const char* ooc_rs_version(void);

/* Header/metadata probe. Returns 1 on success, 0 with a message in err. */
int32_t ooc_rs_probe(const char* path, int32_t store_source_index,
                     OocRsProbe* out, char* err, size_t err_len);

/* Full import. Returns 1 on success, 0 with result->error set. */
int32_t ooc_rs_import(const OocRsImportParams* params, OocRsImportResult* result);

/* Merges src_count LAS/E57 files into one multi-source .ooc at
 * base->dst_path (base->src_path is ignored; everything else as for
 * ooc_rs_import). Every point keeps its source id: in Point3f::pad and at the
 * front of its attribute record (schema Multi). Returns 1 on success, 0 with
 * result->error set. */
int32_t ooc_rs_merge(const char* const* src_paths, int32_t src_count,
                     const OocRsImportParams* base, OocRsImportResult* result);

#ifdef __cplusplus
}
#endif

#endif /* OOC_IMPORT_H */
