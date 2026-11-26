#include "CloudAnalysis.h"

#include <algorithm>
#include <cmath>

namespace {
QString number(double v)
{
    return QString::number(v, 'g', 15);
}

QString vector3(const double v[3])
{
    return QString("(%1, %2, %3)").arg(number(v[0]), number(v[1]), number(v[2]));
}

bool validBox(const double lo[3], const double hi[3])
{
    for (int i = 0; i < 3; ++i)
        if (!std::isfinite(lo[i]) || !std::isfinite(hi[i]) || lo[i] > hi[i])
            return false;
    return true;
}

QString boxReport(const double lo[3], const double hi[3])
{
    if (!validBox(lo, hi)) return "   bounds         unavailable\n";
    double size[3], center[3];
    for (int i = 0; i < 3; ++i) {
        size[i] = hi[i] - lo[i];
        center[i] = lo[i] + size[i] / 2.0;
    }
    return QString("   min XYZ        %1\n   max XYZ        %2\n"
                   "   box center     %3\n   extent XYZ     %4\n")
        .arg(vector3(lo), vector3(hi), vector3(center), vector3(size));
}
}

QString formatCloudAnalysis(const ICloudSource& cloud, CloudSourceLayout layout,
                            const std::vector<OocSourceDesc>& sources)
{
    QString text = "── Cloud geometry (metadata, world coordinates) ───────────\n";
    text += "   Bounds may be conservative; center is the box center, not the point centroid.\n";
    double lo[3], hi[3], size[3];
    for (int i = 0; i < 3; ++i) {
        lo[i] = double(cloud.globalBmin()[i]) + cloud.origin()[i];
        hi[i] = double(cloud.globalBmax()[i]) + cloud.origin()[i];
        size[i] = hi[i] - lo[i];
    }
    if (cloud.totalPoints() && validBox(lo, hi)) {
        text += boxReport(lo, hi);
        const double area = size[0] * size[1];
        const double volume = area * size[2];
        text += QString("   XY box area    %1 square coordinate units\n").arg(number(area));
        text += QString("   box volume     %1 cubic coordinate units\n").arg(number(volume));
        if (area > 0.0 && std::isfinite(area))
            text += QString("   points / XY box area  %1 per square coordinate unit\n")
                        .arg(number(double(cloud.totalPoints()) / area));
        if (volume > 0.0 && std::isfinite(volume))
            text += QString("   points / box volume   %1 per cubic coordinate unit\n")
                        .arg(number(double(cloud.totalPoints()) / volume));
        text += "   Box-based ratios are not measured surface or local point densities.\n";
    } else {
        text += "   bounds         unavailable\n";
    }
    text += QString("   local origin   %1\n").arg(vector3(cloud.origin()));
    text += "   Counts and bounds describe the stored cloud, including hidden points.\n\n";

    text += "── Sources ─────────────────────────────────────────────────\n";
    switch (layout) {
    case CloudSourceLayout::Single:
        text += "   Multi-source   no\n";
        break;
    case CloudSourceLayout::Unknown:
        text += "   Multi-source   unknown (source metadata unavailable for this backend)\n";
        break;
    case CloudSourceLayout::MultiUnavailable:
        text += "   Multi-source   yes; source list unavailable or invalid\n";
        break;
    case CloudSourceLayout::Multi:
        text += QString("   Multi-source   yes (%1 sources)\n").arg(sources.size());
        text += "   Source bounds and counts are stored metadata.\n";
        for (const auto& source : sources) {
            text += QString("\n   [%1] %2\n   points         ")
                        .arg(source.id).arg(source.file.isEmpty() ? "(unnamed)" : source.file);
            text += source.hasPointCount ? QString::number(source.pointCount) : "unavailable";
            if (source.hasPointCount && cloud.totalPoints())
                text += QString(" (%1% of cloud)")
                            .arg(100.0 * double(source.pointCount) / double(cloud.totalPoints()), 0, 'f', 2);
            text += "\n";
            if (source.hasBbox)
                text += boxReport(source.bboxMin, source.bboxMax);
            else
                text += "   bounds         unavailable\n";
            text += QString("   CRS metadata   %1\n").arg(source.hasCrs ? "present" : "not recorded");
        }
        break;
    }

    uint64_t nonEmpty = 0, leaves = 0, maxPoints = 0;
    int maxLevel = -1;
    for (int i = 0; i < cloud.nodeCount(); ++i) {
        const NodeDesc& node = cloud.node(i);
        if (node.pointCount) ++nonEmpty;
        if (!node.childMask) ++leaves;
        maxPoints = std::max(maxPoints, uint64_t(node.pointCount));
        maxLevel = std::max(maxLevel, int(node.level));
    }
    text += "\n── Octree (metadata) ───────────────────────────────────────\n";
    text += QString("   nodes          %1 (%2 non-empty, %3 leaves)\n")
                .arg(cloud.nodeCount()).arg(nonEmpty).arg(leaves);
    if (maxLevel >= 0)
        text += QString("   deepest level  %1 (root = 0)\n").arg(maxLevel);
    if (cloud.nodeCount() > 0)
        text += QString("   points / node  %1 average, %2 maximum\n")
                    .arg(double(cloud.totalPoints()) / cloud.nodeCount(), 0, 'f', 2).arg(maxPoints);
    text += "\n";
    return text;
}

CloudCentroid computeCloudCentroid(const ICloudSource& cloud, const std::atomic_bool& cancel,
                                   std::atomic<uint64_t>& progress)
{
    CloudCentroid result;
    double sum[3] = {}, correction[3] = {};
    std::vector<Point3f> buffer;
    progress.store(0, std::memory_order_relaxed);

    for (int i = 0; i < cloud.nodeCount(); ++i) {
        if (cancel.load(std::memory_order_relaxed)) {
            result.status = CloudCentroid::Status::Cancelled;
            return result;
        }
        const uint32_t count = cloud.node(i).pointCount;
        if (!count) continue;
        const Point3f* points = cloud.nodeDataView(i);
        if (!points) {
            if (!cloud.loadNodeData(i, buffer) || buffer.size() != count) {
                result.status = CloudCentroid::Status::ReadError;
                result.node = i;
                return result;
            }
            points = buffer.data();
        }
        for (uint32_t start = 0; start < count;) {
            if (cancel.load(std::memory_order_relaxed)) {
                result.status = CloudCentroid::Status::Cancelled;
                return result;
            }
            const uint32_t end = start + std::min<uint32_t>(count - start, 16384);
            for (uint32_t j = start; j < end; ++j) {
                const double xyz[3] = {points[j].x, points[j].y, points[j].z};
                for (int axis = 0; axis < 3; ++axis) {
                    if (!std::isfinite(xyz[axis])) {
                        result.status = CloudCentroid::Status::InvalidPoint;
                        result.node = i;
                        return result;
                    }
                    const double y = xyz[axis] - correction[axis];
                    const double t = sum[axis] + y;
                    correction[axis] = (t - sum[axis]) - y;
                    sum[axis] = t;
                }
            }
            result.points += end - start;
            progress.store(result.points, std::memory_order_relaxed);
            start = end;
        }
    }
    if (cancel.load(std::memory_order_relaxed)) {
        result.status = CloudCentroid::Status::Cancelled;
    } else if (result.points != cloud.totalPoints()) {
        result.status = CloudCentroid::Status::CountMismatch;
    } else if (result.points) {
        for (int axis = 0; axis < 3; ++axis) {
            result.world[axis] = sum[axis] / double(result.points) + cloud.origin()[axis];
            if (!std::isfinite(result.world[axis])) {
                result.status = CloudCentroid::Status::InvalidOrigin;
                return result;
            }
        }
        result.status = CloudCentroid::Status::Complete;
    }
    return result;
}
