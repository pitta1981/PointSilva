#pragma once
#include <cstdint>
#include <unordered_map>
#include <vector>

// ── SelectionResult ───────────────────────────────────────────────────────────
//   A set of points of an octree cloud, addressed by node: byNode maps
//   nodeIdx → local point indices within that node's data block.
//
//   The common currency between whatever picks points (lasso, plane, noise
//   filter, classifier, … in the viewer) and whatever acts on them (PointMask
//   flags, export), so it lives with the cloud types rather than with any one
//   of its producers.
struct SelectionResult {
    uint64_t totalSelected = 0;
    std::unordered_map<int, std::vector<uint32_t>> byNode;
};
