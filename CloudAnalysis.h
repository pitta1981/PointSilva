#pragma once

#include "OocCloud.h"

enum class CloudSourceLayout { Single, Multi, MultiUnavailable, Unknown };

// Metadata-only report: no point payloads are read.
QString formatCloudAnalysis(const ICloudSource& cloud, CloudSourceLayout layout,
                            const std::vector<OocSourceDesc>& sources);

struct CloudCentroid {
    enum class Status { Complete, Empty, Cancelled, ReadError, InvalidPoint, InvalidOrigin, CountMismatch };
    Status status = Status::Empty;
    double world[3] = {0, 0, 0};
    uint64_t points = 0;
    int node = -1;
};

// Reads every point once, including hidden points. Safe to run on a worker.
CloudCentroid computeCloudCentroid(const ICloudSource& cloud, const std::atomic_bool& cancel,
                                   std::atomic<uint64_t>& progress);
