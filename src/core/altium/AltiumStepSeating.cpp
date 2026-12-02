#include "AltiumStepSeating.h"

#include <QRegularExpression>
#include <QStringList>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <map>

namespace EasyKiConverter {

namespace {

/**
 * @brief 坐标 outlier 上限（毫米）；超出视为导出器占位“无限远”点，忽略。
 */
constexpr double outlierLimit = 100.0;

/**
 * @brief 切片 Z 键的量化精度（毫米）。
 */
constexpr double zKeyPrecision = 1000.0;

/**
 * @brief 两点距离（毫米）。
 */
double distance(const QPointF& a, const QPointF& b) {
    return std::hypot(a.x() - b.x(), a.y() - b.y());
}

/**
 * @brief 点到线段的最短距离。
 */
double distanceToSegment(const QPointF& p, const QPointF& a, const QPointF& b) {
    const double dx = b.x() - a.x();
    const double dy = b.y() - a.y();
    const double lengthSquared = dx * dx + dy * dy;
    if (lengthSquared <= 0.0) {
        return distance(p, a);
    }
    double t = ((p.x() - a.x()) * dx + (p.y() - a.y()) * dy) / lengthSquared;
    t = std::clamp(t, 0.0, 1.0);
    return std::hypot(p.x() - (a.x() + t * dx), p.y() - (a.y() + t * dy));
}

/**
 * @brief 把点旋转到孔局部坐标系（绕孔中心反向旋转 rotationDeg）。
 */
QPointF toHoleFrame(const QPointF& p, const AltiumSeatingHole& hole) {
    const double angleRad = hole.rotationDeg * M_PI / 180.0;
    const double dx = p.x() - hole.center.x();
    const double dy = p.y() - hole.center.y();
    return QPointF(dx * std::cos(angleRad) + dy * std::sin(angleRad),
                   -dx * std::sin(angleRad) + dy * std::cos(angleRad));
}

}  // namespace

std::vector<AltiumStepPoint> AltiumStepSeating::parseStepVertices(const QByteArray& stepData) {
    static const QRegularExpression cpRe(
        QStringLiteral("#(\\d+) = CARTESIAN_POINT\\s*\\(\\s*'[^']*'\\s*,\\s*\\(([^)]*)\\)"));
    static const QRegularExpression vpRe(
        QStringLiteral("#\\d+ = VERTEX_POINT\\s*\\(\\s*'[^']*'\\s*,\\s*#(\\d+)"));

    struct StepPoint3 {
        double x;
        double y;
        double z;
    };
    std::map<int, StepPoint3> points;  // 实体编号 → 坐标。
    auto cpIt = cpRe.globalMatch(QString::fromLatin1(stepData));
    while (cpIt.hasNext()) {
        const auto match = cpIt.next();
        const QStringList parts = match.captured(2).split(QStringLiteral(","));
        if (parts.size() < 3) {
            continue;
        }
        bool okX = false;
        bool okY = false;
        bool okZ = false;
        const double x = parts.at(0).trimmed().toDouble(&okX);
        const double y = parts.at(1).trimmed().toDouble(&okY);
        const double z = parts.at(2).trimmed().toDouble(&okZ);
        if (!okX || !okY || !okZ) {
            continue;
        }
        points.emplace(match.captured(1).toInt(), StepPoint3{x, y, z});
    }

    std::vector<AltiumStepPoint> vertices;
    auto vpIt = vpRe.globalMatch(QString::fromLatin1(stepData));
    while (vpIt.hasNext()) {
        const auto match = vpIt.next();
        const auto it = points.find(match.captured(1).toInt());
        if (it == points.end()) {
            continue;
        }
        if (std::abs(it->second.x) > outlierLimit || std::abs(it->second.y) > outlierLimit
            || std::abs(it->second.z) > outlierLimit) {
            continue;
        }
        vertices.push_back({it->second.x, it->second.y, it->second.z});
    }
    return vertices;
}

std::vector<QPointF> AltiumStepSeating::convexHull(const std::vector<QPointF>& points) {
    if (points.size() < 3) {
        return points;
    }
    std::vector<QPointF> sorted = points;
    std::sort(sorted.begin(), sorted.end(), [](const QPointF& a, const QPointF& b) {
        return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
    });
    // 单调链：下链与上链拼接为逆时针凸包（共线点被剔除）。
    std::vector<QPointF> hull;
    for (const QPointF& p : sorted) {
        while (hull.size() >= 2) {
            const QPointF& a = hull[hull.size() - 2];
            const QPointF& b = hull[hull.size() - 1];
            const double cross = (b.x() - a.x()) * (p.y() - a.y()) - (b.y() - a.y()) * (p.x() - a.x());
            if (cross <= 0.0) {
                hull.pop_back();
            } else {
                break;
            }
        }
        hull.push_back(p);
    }
    const std::size_t lowerSize = hull.size();
    for (auto it = sorted.rbegin(); it != sorted.rend(); ++it) {
        while (hull.size() > lowerSize) {
            const QPointF& a = hull[hull.size() - 2];
            const QPointF& b = hull[hull.size() - 1];
            const double cross = (b.x() - a.x()) * (it->y() - a.y()) - (b.y() - a.y()) * (it->x() - a.x());
            if (cross <= 0.0) {
                hull.pop_back();
            } else {
                break;
            }
        }
        hull.push_back(*it);
    }
    if (hull.size() > 1) {
        hull.pop_back();  // 首尾重复点。
    }
    return hull;
}

/**
 * @brief 判定凸包平移到孔中心（质心对齐孔轴）后能否装进孔形状——“若脚图案与
 *          孔图案对齐则本碎片可穿孔”的测试，仅用于板面之下薄片的忽略判定。
 */
bool fitsHoleWhenCentered(const std::vector<QPointF>& hull, const AltiumSeatingHole& hole) {
    if (hull.empty() || hole.radius <= 0.0) {
        return false;
    }
    double sumX = 0.0;
    double sumY = 0.0;
    for (const QPointF& vertex : hull) {
        sumX += vertex.x();
        sumY += vertex.y();
    }
    const QPointF centroid(sumX / static_cast<double>(hull.size()), sumY / static_cast<double>(hull.size()));
    const QPointF offset = hole.center - centroid;
    for (const QPointF& vertex : hull) {
        if (!AltiumStepSeating::pointInHole(vertex + offset, hole)) {
            return false;
        }
    }
    return true;
}

bool AltiumStepSeating::pointInHole(const QPointF& point, const AltiumSeatingHole& hole) {
    switch (hole.shape) {
        case AltiumSeatingHole::Shape::Slot: {
            const double angleRad = hole.rotationDeg * M_PI / 180.0;
            const QPointF axisUnit(std::cos(angleRad), std::sin(angleRad));
            const QPointF a = hole.center - QPointF(axisUnit.x() * hole.segmentHalfLength,
                                                    axisUnit.y() * hole.segmentHalfLength);
            const QPointF b = hole.center + QPointF(axisUnit.x() * hole.segmentHalfLength,
                                                    axisUnit.y() * hole.segmentHalfLength);
            return distanceToSegment(point, a, b) <= hole.radius;
        }
        case AltiumSeatingHole::Shape::Square: {
            const QPointF local = toHoleFrame(point, hole);
            return std::abs(local.x()) <= hole.radius && std::abs(local.y()) <= hole.radius;
        }
        case AltiumSeatingHole::Shape::Circle:
            return distance(point, hole.center) <= hole.radius;
    }
    return false;
}

/**
 * @brief 判定切片 outline 能否按原始坐标通过孔（刚体孔通行判定，不重定位）。
 * @details 脚与孔按同一 origin authored（XY 放置把网格中心对齐封装原点，脚轴
 *          线落在孔轴上），故 outline 顶点按原始坐标直接落在孔空腔内才算通过。
 *          不做质心重定位——本体底缘环、凸缘、安装耳片即使能装进孔形状也不算
 *          通行（它们不在孔轴上，下探即与板面碰撞）；脚弯折只要弯后轮廓仍在孔
 *          空腔内仍通过。
 */
bool AltiumStepSeating::outlineFitsHole(const std::vector<QPointF>& outline, const AltiumSeatingHole& hole) {
    if (outline.empty() || hole.radius <= 0.0) {
        return false;
    }
    const std::vector<QPointF> hull = convexHull(outline);
    if (hull.empty()) {
        return false;
    }
    for (const QPointF& vertex : hull) {
        if (!pointInHole(vertex, hole)) {
            return false;
        }
    }
    return true;
}

/**
 * @brief 通道连接阈值：不超过孔间最小间距的一半（相邻孔通道必然分离）；单孔
 *          回退按最小孔径分通道；零孔径回退按最小网格粒度。
 */
double channelThreshold(const std::vector<AltiumSeatingHole>& holes) {
    double minRadius = holes.front().radius;
    double minHoleSpacing = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < holes.size(); ++i) {
        minRadius = std::min(minRadius, holes[i].radius);
        for (std::size_t j = i + 1; j < holes.size(); ++j) {
            minHoleSpacing = std::min(minHoleSpacing, distance(holes[i].center, holes[j].center));
        }
    }
    double threshold = minHoleSpacing * 0.5;
    if (threshold <= 0.0 || minHoleSpacing == std::numeric_limits<double>::max()) {
        threshold = 2.0 * minRadius;  // 单孔回退：按最小孔径分通道。
    }
    if (threshold <= 0.0) {
        threshold = 0.1;  // 零孔径回退：按最小网格粒度分通道。
    }
    return threshold;
}

/**
 * @brief 切片按 Z 量化分组，切片内按 XY 连通分量（桶散列 + 并查集）分组：
 *          每根脚/每个耳片一段。
 */
std::map<double, std::map<std::size_t, std::vector<QPointF>>> sliceComponents(const std::vector<AltiumStepPoint>& points,
                                                                              double threshold) {
    std::map<double, std::vector<QPointF>> slicePoints;
    for (const AltiumStepPoint& point : points) {
        const double zKey = std::round(point.z * zKeyPrecision) / zKeyPrecision;
        slicePoints[zKey].push_back(QPointF(point.x, point.y));
    }
    std::map<double, std::map<std::size_t, std::vector<QPointF>>> slices;
    for (const auto& slice : slicePoints) {
        const std::vector<QPointF>& pts = slice.second;
        std::map<std::pair<int, int>, std::vector<std::size_t>> buckets;
        for (std::size_t i = 0; i < pts.size(); ++i) {
            buckets[std::make_pair(std::floor(pts[i].x() / threshold), std::floor(pts[i].y() / threshold))].push_back(i);
        }
        std::vector<std::size_t> parent(pts.size());
        for (std::size_t i = 0; i < pts.size(); ++i) {
            parent[i] = i;
        }
        auto findRoot = [&](std::size_t index) {
            while (parent[index] != index) {
                parent[index] = parent[parent[index]];
                index = parent[index];
            }
            return index;
        };
        for (const auto& entry : buckets) {
            for (int dx = -1; dx <= 1; ++dx) {
                for (int dy = -1; dy <= 1; ++dy) {
                    const auto neighbor = buckets.find(std::make_pair(entry.first.first + dx, entry.first.second + dy));
                    if (neighbor == buckets.end()) {
                        continue;
                    }
                    for (const std::size_t a : entry.second) {
                        for (const std::size_t b : neighbor->second) {
                            if (a == b) {
                                continue;
                            }
                            const double dxv = pts[a].x() - pts[b].x();
                            const double dyv = pts[a].y() - pts[b].y();
                            if (dxv * dxv + dyv * dyv < threshold * threshold) {
                                const std::size_t rootA = findRoot(a);
                                const std::size_t rootB = findRoot(b);
                                if (rootA != rootB) {
                                    parent[rootA] = rootB;
                                }
                            }
                        }
                    }
                }
            }
        }
        std::map<std::size_t, std::vector<QPointF>> components;
        for (std::size_t i = 0; i < pts.size(); ++i) {
            components[findRoot(i)].push_back(pts[i]);
        }
        slices[slice.first] = std::move(components);
    }
    return slices;
}

/**
 * @brief outline 凸包的质心（退化 outline 的质心即其唯一点）。
 */
QPointF hullCentroid(const std::vector<QPointF>& hull) {
    double sumX = 0.0;
    double sumY = 0.0;
    for (const QPointF& vertex : hull) {
        sumX += vertex.x();
        sumY += vertex.y();
    }
    return QPointF(sumX / static_cast<double>(hull.size()), sumY / static_cast<double>(hull.size()));
}

AltiumSeatingResult AltiumStepSeating::computeSeat(const std::vector<AltiumStepPoint>& points,
                                                   const std::vector<AltiumSeatingHole>& holes) {
    AltiumSeatingResult result;
    if (points.empty() || holes.empty()) {
        return result;
    }
    const bool passabilityDebug = std::getenv("EKC_SEAT_DEBUG") != nullptr;

    // 通道连接阈值（见 channelThreshold）。不设孔径上限——宽轮廓（本体底缘环、
    // 矩形本体）的网格弦需保持连通，其凸包才能超出孔空腔判为触板；稀疏孤立
    // 碎片（耳片角点、脚尖点）单独判定。切片内按 XY 连通分量分组。
    const auto slices = sliceComponents(points, channelThreshold(holes));

    // 下降首触（刚体孔通行判定）：元件沿 Z 下降到板面，切片能通过当且仅当
    // 其每个 XY 连通分量的凸包按原始坐标落在某个孔的空腔内——脚与孔按同一
    // origin authored（XY 放置把网格中心对齐封装原点），脚轴线落在孔轴上；
    // 不在孔空腔内的分量（本体底缘环、宽凸缘、偏轴耳片、跨孔长条）与板面
    // 碰撞——该切片触板，坐面即其 Z，再往下坐没有意义。例外：凸包平移到孔
    // 中心后能装进孔空腔的碎片（脚图案与孔图案对齐即可穿孔的细脚/脚尖点）
    // 位于板面之下（Z<0，板背面侧）时不构成板面碰撞、不限制下降——它们悬在
    // 板下；装不进孔的碎片（leg extension 凸缘、宽弦）在其平面触板停住。
    for (const auto& slice : slices) {
        const std::map<std::size_t, std::vector<QPointF>>& components = slice.second;

        bool passes = true;
        for (const auto& component : components) {
            bool fits = false;
            for (const AltiumSeatingHole& hole : holes) {
                if (outlineFitsHole(component.second, hole)) {
                    fits = true;
                    break;
                }
            }

            // 板面之下薄片的忽略判定：凸包平移到孔中心后能装进孔形状（脚图案
            // 与孔图案对齐即可穿孔的细脚/脚尖/弦碎片）——悬在板背面侧，不触
            // 板面、不限制下降；装不进孔的碎片（leg extension 凸缘、安装耳片
            // 的宽弦）是板面碰撞，在其平面触板停住。
            const std::vector<QPointF> hull = convexHull(component.second);
            bool centerPasses = false;
            for (const AltiumSeatingHole& hole : holes) {
                if (fitsHoleWhenCentered(hull, hole)) {
                    centerPasses = true;
                    break;
                }
            }
            const bool thinBelowPlane = !fits && centerPasses && slice.first < 0.0;

            if (passabilityDebug) {
                const QPointF centroid = hullCentroid(hull);
                double axisDist = std::numeric_limits<double>::max();
                for (const AltiumSeatingHole& hole : holes) {
                    axisDist = std::min(axisDist, distance(centroid, hole.center));
                }
                fprintf(stderr, "[slice] z=%.3f comp n=%zu cx=%.2f cy=%.2f axisDist=%.2f %s\n",
                        slice.first, component.second.size(), centroid.x(), centroid.y(), axisDist,
                        fits ? "pass" : (thinBelowPlane ? "ignore" : "fail"));
            }
            if (!fits && !thinBelowPlane) {
                passes = false;
                break;
            }
        }
        if (!passes) {
            result.valid = true;
            result.seat = slice.first;
            return result;
        }
    }
    return result;
}

AltiumXYAlign AltiumStepSeating::computeXYDelta(const std::vector<AltiumStepPoint>& points,
                                                const std::vector<AltiumSeatingHole>& holes) {
    AltiumXYAlign align;
    align.holesTotal = holes.size();
    if (points.empty() || holes.empty()) {
        align.warning = QString::asprintf("%zu drill hole(s): no STEP vertices below board plane; "
                                          "XY placement unchanged",
                                          holes.size());
        return align;
    }
    const bool debug = std::getenv("EKC_SEAT_DEBUG") != nullptr;
    const auto slices = sliceComponents(points, channelThreshold(holes));

    const auto median = [](std::vector<double> values) {
        std::sort(values.begin(), values.end());
        const std::size_t n = values.size();
        return (values[n / 2] + values[(n - 1) / 2]) / 2.0;
    };
    const auto toX = [](const std::vector<QPointF>& pts) {
        std::vector<double> values;
        for (const QPointF& point : pts) {
            values.push_back(point.x());
        }
        return values;
    };
    const auto toY = [](const std::vector<QPointF>& pts) {
        std::vector<double> values;
        for (const QPointF& point : pts) {
            values.push_back(point.y());
        }
        return values;
    };

    // 脚碎片：板面之下（Z<0）切片的实心截面（凸包面积 ≥ 0.2×外接圆——圆/扁方
    // 脚截面通过，薄条弦/耳壁 ≈0 不通过）。判定不依赖当前放置：孔图案可能整体
    // 错位，绑定最近孔会把真脚误杀——脚柱独立识别，对齐由候选平移搜索决定。
    struct legFragment {
        QPointF centroid;
        double hullRadius = 0.0;  // 外接圆半径（截面比孔宽时的告警用）。
        double inradius = 0.0;    // 内切圆半径（质心到最近凸包边）——扁平引脚按
        double z = 0.0;           // 宽度穿圆孔，穿孔判定用这个而非外接半径。
    };
    std::vector<legFragment> fragments;
    for (const auto& slice : slices) {
        if (slice.first >= 0.0) {
            continue;
        }
        for (const auto& component : slice.second) {
            const std::vector<QPointF> hull = convexHull(component.second);
            if (hull.size() < 3) {
                continue;
            }
            double hullArea = 0.0;
            for (std::size_t i = 0; i < hull.size(); ++i) {
                hullArea += hull[i].x() * hull[(i + 1) % hull.size()].y()
                    - hull[i].y() * hull[(i + 1) % hull.size()].x();
            }
            hullArea = std::abs(hullArea) / 2.0;
            const QPointF centroid = hullCentroid(hull);
            double hullRadius = 0.0;
            double inradius = std::numeric_limits<double>::max();
            for (std::size_t i = 0; i < hull.size(); ++i) {
                const QPointF& a = hull[i];
                const QPointF& b = hull[(i + 1) % hull.size()];
                hullRadius = std::max(hullRadius, distance(a, centroid));
                const double edgeLength = std::hypot(b.x() - a.x(), b.y() - a.y());
                if (edgeLength > 0.0) {
                    inradius = std::min(inradius,
                        std::abs((b.x() - a.x()) * (centroid.y() - a.y())
                                 - (b.y() - a.y()) * (centroid.x() - a.x())) / edgeLength);
                }
            }
            // 实心截面判定：0.2×外接圆面积——脚是实心柱（圆/扁方截面 ≥0.28），
            // 薄条弦/耳壁 ≈0。
            if (hullRadius <= 0.0 || hullArea < 0.2 * M_PI * hullRadius * hullRadius) {
                continue;
            }
            fragments.push_back({centroid, hullRadius, inradius, slice.first});
            if (debug) {
                fprintf(stderr, "[frag] c=(%.2f,%.2f) r=%.2f in=%.2f area=%.2f\n",
                        centroid.x(), centroid.y(), hullRadius, inradius, hullArea);
            }
        }
    }

    // 脚柱聚类：同一根垂直脚的各切片截面在 XY 上重叠——质心距 ≤ 两柱半径和
    // + 0.35mm 容差即合并（网格三角化噪声 ±0.3mm 仍同柱）。绕孔轴的盘缘弧碎片
    // 质心间距为弧长（远超半径和）不成同柱；弧柱虽可能被误识别为“脚”，但多脚
    // 元件要求候选平移至少覆盖 2 脚才移动放置，单弧碎片不足以误移。
    struct legColumn {
        std::vector<QPointF> centroids;
        std::vector<double> hullRadii;  // 各切片外接半径（聚组容差用）。
        double repZ = 0.0;              // 代表切片 = 最靠板面（z 最大）的切片——
        double repInradius = 0.0;       // 脚穿过板面时的截面：穿孔判定用其内切
        double repHullRadius = 0.0;     // 半径（脚比孔宽的告警用外接半径）。
        double sumX = 0.0;
        double sumY = 0.0;
    };
    std::vector<legColumn> columns;
    for (const legFragment& fragment : fragments) {
        legColumn* match = nullptr;
        for (legColumn& column : columns) {
            const QPointF columnCentroid(column.sumX / column.centroids.size(),
                                         column.sumY / column.centroids.size());
            double columnRadius = 0.0;
            for (double radius : column.hullRadii) {
                columnRadius = std::max(columnRadius, radius);
            }
            if (distance(fragment.centroid, columnCentroid) <= fragment.hullRadius + columnRadius + 0.35) {
                match = &column;
                break;
            }
        }
        if (match == nullptr) {
            columns.push_back({{fragment.centroid}, {fragment.hullRadius}, fragment.z, fragment.inradius,
                               fragment.hullRadius, fragment.centroid.x(), fragment.centroid.y()});
        } else {
            match->centroids.push_back(fragment.centroid);
            match->hullRadii.push_back(fragment.hullRadius);
            match->sumX += fragment.centroid.x();
            match->sumY += fragment.centroid.y();
            if (fragment.z > match->repZ) {
                match->repZ = fragment.z;
                match->repInradius = fragment.inradius;
                match->repHullRadius = fragment.hullRadius;
            }
        }
    }
    std::vector<QPointF> legs;
    std::vector<double> legInradii;
    std::vector<double> legHullRadii;
    for (const legColumn& column : columns) {
        const QPointF centroid(median(toX(column.centroids)), median(toY(column.centroids)));
        double spread = 0.0;
        for (const QPointF& fragmentCentroid : column.centroids) {
            spread = std::max(spread, distance(fragmentCentroid, centroid));
        }
        if (debug) {
            fprintf(stderr, "[leg] c=(%.2f,%.2f) n=%zu spread=%.2f r=%.2f in=%.2f z=%.2f\n",
                    centroid.x(), centroid.y(), column.centroids.size(), spread, column.repHullRadius,
                    column.repInradius, column.repZ);
        }
        if (spread > 0.45) {
            continue;  // 沿切片漂移的弦/耳缘不算垂直脚柱。
        }
        legs.push_back(centroid);
        legInradii.push_back(column.repInradius);
        legHullRadii.push_back(column.repHullRadius);
    }
    align.legsTotal = legs.size();
    if (legs.empty()) {
        align.warning = QString::asprintf("%zu drill hole(s): no solid leg cross-section found "
                                          "below board plane; XY placement unchanged",
                                          holes.size());
        return align;
    }

    // 完全二分匹配（Kuhn 增广路）：脚落进孔 = 平移 δ 后脚轴落在孔轴上，容差为
    // 孔半径 − 脚内切半径 + 质心中位数的网格三角化抖动容差 0.15mm（扁平引脚
    // 按宽度穿圆孔；脚比孔宽出 ≤容差仍算落进孔并如实告警，远超孔的脚不算）。
    // 每孔独占一脚。
    const double centroidNoiseTolerance = 0.15;
    const auto legFitsHole = [&](const QPointF& leg, double inradius, const QPointF& delta,
                                 const AltiumSeatingHole& hole) {
        return distance(leg + delta, hole.center) <= hole.radius - inradius + centroidNoiseTolerance + 1e-6;
    };
    const auto matchLegs = [&](const QPointF& delta) {
        std::vector<int> holeOwner(holes.size(), -1);  // 孔 → 脚编号（独占）。
        for (std::size_t leg = 0; leg < legs.size(); ++leg) {
            std::vector<bool> visited(holes.size(), false);
            std::function<bool(std::size_t)> tryHole = [&](std::size_t hole) {
                if (visited[hole]) {
                    return false;
                }
                visited[hole] = true;
                if (!legFitsHole(legs[leg], legInradii[leg], delta, holes[hole])) {
                    return false;
                }
                const int owner = holeOwner[hole];
                if (owner == -1 || tryHole(static_cast<std::size_t>(owner))) {
                    holeOwner[hole] = static_cast<int>(leg);
                    return true;
                }
                return false;
            };
            for (std::size_t hole = 0; hole < holes.size(); ++hole) {
                if (tryHole(hole)) {
                    break;
                }
            }
        }
        return holeOwner;
    };
    const auto coverage = [&](const QPointF& delta) {
        std::size_t matched = 0;
        for (int owner : matchLegs(delta)) {
            if (owner != -1) {
                ++matched;
            }
        }
        return matched;
    };

    // 候选平移：δ=0（当前放置——已对齐的均匀库同覆盖取最小 |δ|，零位移胜出）
    // + 每对“孔 − 脚质心”（脚中心落在孔中心的必要平移；若存在完全对齐方案，
    // 其 δ 必在其中之一——完全对齐时每个脚都落在某个孔中心）+ 各脚“最近孔 −
    // 脚”向量的分量中位数（对称脚图案的整体错位：脚绕中心两侧偏移方向相反时
    // {孔 − 脚} 候选里没有只对齐一个分轴的平移——PJ-313 脚 y 对称偏 0.27、x 统
    // 一偏 0.35，中位数给出 (-0.35, 0)）。
    std::vector<QPointF> candidates;
    candidates.reserve(legs.size() * holes.size() + 2);
    const auto addCandidate = [&](const QPointF& candidate) {
        for (const QPointF& existing : candidates) {
            if (distance(candidate, existing) < 1e-6) {
                return;
            }
        }
        candidates.push_back(candidate);
    };
    addCandidate(QPointF(0.0, 0.0));
    for (const QPointF& leg : legs) {
        for (const AltiumSeatingHole& hole : holes) {
            addCandidate(hole.center - leg);
        }
    }
    {
        std::vector<double> offsetX, offsetY;
        for (const QPointF& leg : legs) {
            const AltiumSeatingHole* nearest = nullptr;
            double nearestDist = std::numeric_limits<double>::max();
            for (const AltiumSeatingHole& hole : holes) {
                const double d = distance(leg, hole.center);
                if (d < nearestDist) {
                    nearestDist = d;
                    nearest = &hole;
                }
            }
            if (nearest != nullptr) {
                offsetX.push_back(nearest->center.x() - leg.x());
                offsetY.push_back(nearest->center.y() - leg.y());
            }
        }
        if (!offsetX.empty()) {
            addCandidate(QPointF(median(offsetX), median(offsetY)));
        }
    }

    const std::size_t baseCoverage = coverage(QPointF(0.0, 0.0));
    QPointF delta;
    std::size_t bestCoverage = baseCoverage;
    double bestNorm = 0.0;
    for (const QPointF& candidate : candidates) {
        const double norm = std::hypot(candidate.x(), candidate.y());
        const std::size_t candidateCoverage = coverage(candidate);
        if (candidateCoverage > bestCoverage || (candidateCoverage == bestCoverage && norm < bestNorm)) {
            bestCoverage = candidateCoverage;
            bestNorm = norm;
            delta = candidate;
        }
    }

    if (bestCoverage > baseCoverage) {
        // 只有把多数脚落进孔的平移才是整体 authoring 错位（脚↔孔图案整体平移
        // 时多数脚重合）；少数脚落进孔是巧合/图案不匹配（间距、形状差异），
        // 保持当前放置并告警。至少 2 脚——单根脚（宽板/耳片质心碰巧落在孔上）
        // 不足以移动放置。全部脚落进孔（≥2 根）是确凿的图案重合，不受 8mm
        // 上限约束——EC11 的脚↔孔 authoring 错位本身就有 9.7mm；上限只约束
        // 部分覆盖的平移（远超 8mm 的部分重合视为数据异常，不动）。
        const std::size_t required = std::max<std::size_t>(2, (legs.size() + 1) / 2);
        const bool fullLegs = bestCoverage == legs.size() && legs.size() >= 2;
        if (bestNorm > 8.0 && !fullLegs) {
            delta = QPointF(0.0, 0.0);
            align.warning = QString::asprintf("best leg-to-hole alignment shift %.2fmm exceeds 8mm; "
                                              "placement unchanged",
                                              bestNorm);
        } else if (bestCoverage < required) {
            delta = QPointF(0.0, 0.0);
            align.warning = QString::asprintf("%zu leg(s): best shift aligns only %zu of them, below %zu needed "
                                              "for a pattern match; placement unchanged",
                                              legs.size(), bestCoverage, required);
        }
    }

    const std::vector<int> owners = matchLegs(delta);
    align.delta = delta;
    for (int owner : owners) {
        if (owner != -1) {
            ++align.holesFilled;
        }
    }
    align.legsPlaced = align.holesFilled;
    align.valid = align.legsPlaced == legs.size() && align.holesFilled == holes.size();

    if (!align.valid && align.warning.isEmpty()) {
        QStringList details;
        std::vector<bool> legPlaced(legs.size(), false);
        for (int owner : owners) {
            if (owner >= 0) {
                legPlaced[static_cast<std::size_t>(owner)] = true;
            }
        }
        for (std::size_t leg = 0; leg < legs.size() && details.size() < 8; ++leg) {
            if (!legPlaced[leg]) {
                std::size_t nearest = 0;
                double nearestAxis = std::numeric_limits<double>::max();
                for (std::size_t hole = 0; hole < holes.size(); ++hole) {
                    const double d = distance(legs[leg] + delta, holes[hole].center);
                    if (d < nearestAxis) {
                        nearestAxis = d;
                        nearest = hole;
                    }
                }
                if (legHullRadii[leg] > holes[nearest].radius) {
                    details.append(QString::asprintf("leg (%.2f,%.2f) cross-section %.2fmm wide > hole %.2fmm",
                                                     legs[leg].x(), legs[leg].y(), legHullRadii[leg] * 2.0,
                                                     holes[nearest].radius * 2.0));
                } else {
                    details.append(QString::asprintf("leg (%.2f,%.2f) %.2fmm off any hole axis",
                                                     legs[leg].x(), legs[leg].y(), nearestAxis));
                }
            }
        }
        for (std::size_t hole = 0; hole < owners.size() && details.size() < 8; ++hole) {
            if (owners[hole] == -1) {
                details.append(QString::asprintf("hole (%.2f,%.2f) r=%.2f has no leg",
                                                 holes[hole].center.x(), holes[hole].center.y(),
                                                 holes[hole].radius));
            }
        }
        align.warning = QString::asprintf("legs %zu/%zu placed, holes %zu/%zu filled%s%s",
                                          align.legsPlaced, legs.size(), align.holesFilled, holes.size(),
                                          details.isEmpty() ? "" : "; ",
                                          details.join(QLatin1String("; ")).toLatin1().constData());
    }
    return align;
}

}  // namespace EasyKiConverter
