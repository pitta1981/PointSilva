#include "../CloudAnalysis.h"

#include <cassert>
#include <limits>

class TestCloud final : public ICloudSource {
public:
    float lo[3] = {-2, -4, -1};
    float hi[3] = {2, 4, 3};
    double offset[3] = {1000000, 2000000, 100};
    uint64_t count = 80;

    TestCloud() {
        NodeDesc root{};
        root.level = 0;
        root.pointCount = 20;
        root.childMask = 1;
        NodeDesc leaf{};
        leaf.level = 1;
        leaf.pointCount = 60;
        nodes_ = {root, leaf};
    }
    const float* globalBmin() const override { return lo; }
    const float* globalBmax() const override { return hi; }
    const double* origin() const override { return offset; }
    uint64_t totalPoints() const override { return count; }
    bool loadNodeData(int, std::vector<Point3f>&) const override {
        assert(false && "analysis must not read point payloads");
        return false;
    }
    const char* backendName() const override { return "test"; }
};

class PointCloud final : public ICloudSource {
public:
    std::vector<std::vector<Point3f>> points = {
        {{0, 0, 0, 0, 0, 0, 0}},
        {{0, 3, 0, 0, 0, 0, 0}, {9, 3, 6, 0, 0, 0, 0}}
    };
    float bounds[3] = {};
    double offset[3] = {1000000, 2000000, 100};
    uint64_t count = 3;
    bool fail = false;
    bool mapped = false;

    PointCloud() {
        for (const auto& data : points) {
            NodeDesc node{};
            node.pointCount = static_cast<uint32_t>(data.size());
            nodes_.push_back(node);
        }
    }
    const float* globalBmin() const override { return bounds; }
    const float* globalBmax() const override { return bounds; }
    const double* origin() const override { return offset; }
    uint64_t totalPoints() const override { return count; }
    const Point3f* nodeDataView(int i) const override {
        return mapped ? points[static_cast<size_t>(i)].data() : nullptr;
    }
    bool loadNodeData(int i, std::vector<Point3f>& out) const override {
        if (fail) return false;
        out = points[static_cast<size_t>(i)];
        return true;
    }
    void clear() { points.clear(); nodes_.clear(); count = 0; }
    const char* backendName() const override { return "test"; }
};

int main()
{
    TestCloud cloud;
    OocSourceDesc source;
    source.id = 0;
    source.file = "scan.las";
    source.pointCount = 40;
    source.hasPointCount = true;
    source.hasBbox = true;
    source.bboxMin[0] = source.bboxMax[0] = 123;
    source.bboxMin[1] = source.bboxMax[1] = 456;
    source.bboxMin[2] = source.bboxMax[2] = 789;
    OocSourceDesc missing;
    missing.id = 1;
    missing.file = "missing.las";
    const QString report = formatCloudAnalysis(cloud, CloudSourceLayout::Multi, {source, missing});
    assert(report.contains("min XYZ        (999998, 1999996, 99)"));
    assert(report.contains("box center     (1000000, 2000000, 101)"));
    assert(report.contains("extent XYZ     (4, 8, 4)"));
    assert(report.contains("points / XY box area  2.5"));
    assert(report.contains("points / box volume   0.625"));
    assert(report.contains("[0] scan.las\n   points         40 (50.00% of cloud)"));
    assert(report.contains("min XYZ        (123, 456, 789)"));
    assert(report.contains("[1] missing.las\n   points         unavailable"));
    assert(report.contains("bounds         unavailable"));
    assert(report.contains("2 (2 non-empty, 1 leaves)"));
    assert(report.contains("40.00 average, 60 maximum"));

    cloud.hi[0] = cloud.lo[0];
    const QString flat = formatCloudAnalysis(cloud, CloudSourceLayout::Single, {});
    assert(flat.contains("Multi-source   no"));
    assert(!flat.contains("points / XY box area"));
    assert(!flat.contains("points / box volume"));
    cloud.hi[0] = std::numeric_limits<float>::quiet_NaN();
    assert(formatCloudAnalysis(cloud, CloudSourceLayout::Unknown, {}).contains("bounds         unavailable"));
    cloud.count = 0;
    assert(formatCloudAnalysis(cloud, CloudSourceLayout::MultiUnavailable, {})
               .contains("source list unavailable or invalid"));

    PointCloud input;
    std::atomic_bool cancel{false};
    std::atomic<uint64_t> progress{0};
    CloudCentroid centroid = computeCloudCentroid(input, cancel, progress);
    assert(centroid.status == CloudCentroid::Status::Complete);
    assert(centroid.points == 3 && progress.load() == 3);
    assert(centroid.world[0] == 1000003 && centroid.world[1] == 2000002
           && centroid.world[2] == 102);
    input.mapped = true;
    assert(computeCloudCentroid(input, cancel, progress).world[0] == 1000003);
    input.mapped = false;
    input.fail = true;
    assert(computeCloudCentroid(input, cancel, progress).status == CloudCentroid::Status::ReadError);
    input.fail = false;
    input.points[1][0].x = std::numeric_limits<float>::quiet_NaN();
    assert(computeCloudCentroid(input, cancel, progress).status == CloudCentroid::Status::InvalidPoint);
    input.points[1][0].x = 0;
    input.count = 4;
    assert(computeCloudCentroid(input, cancel, progress).status == CloudCentroid::Status::CountMismatch);
    input.count = 3;
    input.offset[0] = std::numeric_limits<double>::infinity();
    assert(computeCloudCentroid(input, cancel, progress).status == CloudCentroid::Status::InvalidOrigin);
    input.offset[0] = 1000000;
    cancel.store(true);
    assert(computeCloudCentroid(input, cancel, progress).status == CloudCentroid::Status::Cancelled);
    cancel.store(false);
    PointCloud empty;
    empty.count = 0;
    for (auto& data : empty.points) data.clear();
    // Both nodes still advertise points: a truncated payload must not be reported as a centroid.
    assert(computeCloudCentroid(empty, cancel, progress).status == CloudCentroid::Status::ReadError);
    empty.clear();
    assert(computeCloudCentroid(empty, cancel, progress).status == CloudCentroid::Status::Empty);
}
