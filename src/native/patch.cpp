#include "meshkit/patch.hpp"
#include "meshkit/cdt.hpp"
/**
 * @file      patch.cpp
 * @brief     Structured quad patches (workplans/TRI_QUAD_MESHING_PLAN_2026-09-06.md §3.2, phase
 *            G3).
 * @author    Caleb Buahin <caleb.buahin@gmail.com>
 * @date      2026
 * @license   Apache-2.0
 *
 * Structured quad patches (TRI_QUAD_MESHING_PLAN §3.2, phase G3): transfinite
 * four-sided patches and swept channel patches, in local indices. The
 * polyline-side transfinite overload and makeMappedPatch serve the quad-region
 * redesign (QUAD_MESHING_REDESIGN_PLAN_2026-09-06.md §4.2).
 * @copyright Copyright (c) 2026 Caleb Buahin. All rights reserved.
 */

#include <algorithm>
#include <cmath>
#include <limits>

namespace meshkit::plan
{

namespace
{

/**
 * @brief Check both Cartesian coordinates for finite numeric values.
 * @param[in] p Borrowed point, unchanged.
 * @return True iff both finite, no CRS/location validity guarantee, allocation or state
 * mutation.
 */
bool finitePt(const Point2 &p) noexcept
{
    return std::isfinite(p.x()) && std::isfinite(p.y());
}

/**
 * @brief Compute a planar vector determinant.
 * @param[in] a Borrowed vector in common XY units, unchanged.
 * @param[in] b Borrowed compatible vector, unchanged.
 * @return Signed determinant in squared units; no finite/overflow validation, allocation or
 * mutation.
 */
double cross(const Point2 &a, const Point2 &b) noexcept
{
    return a.x() * b.y() - a.y() * b.x();
}

/**
 * @brief Compute local-origin signed shoelace area with implicit ring closure.
 * @param[in] ring Borrowed Cartesian points, unchanged; finite geometry expected, no closing
 * duplicate required.
 * @return Signed squared-unit area, positive CCW, zero for empty. Local origin reduces
 * large-coordinate cancellation; does not validate simplicity, finiteness or overflow. No
 * allocation/mutation.
 *
 * @details Signed area of a closed ring (positive = CCW).
 */
double ringSignedArea(const Vector<Point2> &ring) noexcept
{
    double s = 0.0;
    const int n = ring.size();
    if (n == 0)
        return s;
    const Point2 origin = ring.first();
    for (int i = 0; i < n; ++i)
        s += cross(ring[i] - origin, ring[(i + 1) % n] - origin);
    return 0.5 * s;
}

/**
 * @brief Require every cyclic turn to have one nonzero sign.
 * @param[in] ring Borrowed finite cyclic points, unchanged; caller ensures meaningful polygon
 * count.
 * @return False for zero/mixed turns, true otherwise (including empty loop). No independent
 * simplicity, count, finite audit or tolerant predicate; used with four-corner input checks. No
 * allocation/mutation.
 *
 * @details Every consecutive turn of the ring has the same strict sign.
 */
bool ringIsStrictlyConvex(const Vector<Point2> &ring) noexcept
{
    const int n = ring.size();
    int sign = 0;
    for (int i = 0; i < n; ++i) {
        const Point2 &p = ring[i], &q = ring[(i + 1) % n], &r = ring[(i + 2) % n];
        const double c = cross(q - p, r - q);
        const int s = (c > 0.0) ? 1 : (c < 0.0) ? -1 : 0;
        if (s == 0 || (sign != 0 && s != sign))
            return false;
        sign = s;
    }
    return true;
}

/*! A polyline parametrized by normalized arc length t in [0,1]. */
struct ArcPolyline {
    Vector<Point2> pts;
    Vector<double> cum; ///< cum[i] = arc length from pts[0] to pts[i].
    double length = 0.0;

    /**
     * @brief Copy a polyline and precompute cumulative Euclidean arc length.
     * @param[in] p Borrowed finite Cartesian points, unchanged; stored arrays own copies after
     * return. Empty produces length zero; repeated points can repeat cumulative values. No
     * validation, count budget, source-pointer retention, CRS transform or IO. Caller ensures
     * >=2 nondegenerate points before at().
     */
    explicit ArcPolyline(const Vector<Point2> &p) : pts(p), cum(p.size(), 0.0)
    {
        for (int i = 1; i < pts.size(); ++i)
            cum[i] =
                cum[i - 1] + std::hypot(pts[i].x() - pts[i - 1].x(), pts[i].y() - pts[i - 1].y());
        length = pts.isEmpty() ? 0.0 : cum.last();
    }

    /**
     * @brief Interpolate the copied arc polyline at a normalized fraction with endpoint
     * clamping.
     * @param[in] t Finite fraction, <=0 returns first and >=1 last; interior expected [0,1].
     * @return Point in stored XY frame. Requires >=2 stored points for interior query and
     * consistent finite arc arrays; no count/NaN checks. Zero located interval uses lower point.
     * No allocation/mutation.
     */
    Point2 at(double t) const
    {
        if (t <= 0.0)
            return pts.first();
        if (t >= 1.0)
            return pts.last();
        const double s = t * length;
        // First vertex whose cumulative length exceeds s: segment (k-1, k).
        const int k = std::max(1, int(std::upper_bound(cum.begin(), cum.end(), s) - cum.begin()));
        const int kk = std::min(k, int(pts.size()) - 1);
        const double seg = cum[kk] - cum[kk - 1];
        const double f = seg > 0.0 ? (s - cum[kk - 1]) / seg : 0.0;
        return pts[kk - 1] + (pts[kk] - pts[kk - 1]) * f;
    }
};

/*! A broad phase over boundary edges; cells are never compared pairwise.
 *  Positive cells with canceling interior edges and a simple boundary have
 *  winding number one inside that boundary, so they cannot overlap. */
struct BoundaryIndex {
    struct Box {
        double x0, y0, x1, y1;
        /**
         * @brief Test inclusive overlap of two axis-aligned edge bounds.
         * @param[in] b Borrowed compatible finite normalized box, unchanged.
         * @return True for overlap or touching edges/corners. No polygon test, allocation or
         * state mutation.
         */
        bool intersects(const Box &b) const
        {
            return x0 <= b.x1 && b.x0 <= x1 && y0 <= b.y1 && b.y0 <= y1;
        }
    };
    struct Node {
        Box box;
        int begin, end, left = -1, right = -1;
    };
    const Polygon &ring;
    Vector<Box> boxes;
    Vector<int> order;
    Vector<Node> nodes;

    /**
     * @brief Build a median-split bounding-volume tree over an immutable closed boundary's
     * edges.
     * @param[in] points Borrowed NONEMPTY finite open-ring vertices, stored by reference: must
     * outlive this index and remain unchanged. Each last-to-first edge gets owned bounds/order
     * metadata. Allocates recursive tree with <=8-edge leaves, splitting widest axis; counts
     * must fit int. No polygon validation or source ownership transfer. Queries require
     * immutable ring/index; no IO.
     */
    explicit BoundaryIndex(const Polygon &points) : ring(points)
    {
        boxes.reserve(ring.size());
        order.reserve(ring.size());
        for (int i = 0; i < ring.size(); ++i) {
            const auto &a = ring[i], &b = ring[(i + 1) % ring.size()];
            boxes.append({std::min(a.x(), b.x()), std::min(a.y(), b.y()), std::max(a.x(), b.x()),
                          std::max(a.y(), b.y())});
            order.append(i);
        }
        build(0, order.size());
    }
    /**
     * @brief Recursively partition a nonempty range of boundary-edge order indices.
     * @param[in] begin Inclusive valid order-array position.
     * @param[in] end Exclusive valid position, strictly greater than begin, unchecked.
     * @return Appended tree node index. Reorders owned edge indices by median center along
     * widest bound axis; ties use edge ID. Source ring/boxes unchanged; allocates
     * nodes/recursive stack, no retained arguments.
     */
    int build(int begin, int end)
    {
        Box box = boxes[order[begin]];
        for (int k = begin + 1; k < end; ++k) {
            const auto &b = boxes[order[k]];
            box.x0 = std::min(box.x0, b.x0);
            box.y0 = std::min(box.y0, b.y0);
            box.x1 = std::max(box.x1, b.x1);
            box.y1 = std::max(box.y1, b.y1);
        }
        const int node = nodes.size();
        nodes.append({box, begin, end});
        if (end - begin > 8) {
            const bool xAxis = box.x1 - box.x0 >= box.y1 - box.y0;
            const int mid = begin + (end - begin) / 2;
            std::nth_element(
                order.begin() + begin, order.begin() + mid, order.begin() + end, [&](int a, int b) {
                    const auto &u = boxes[a], &v = boxes[b];
                    const double uc = xAxis ? 0.5 * u.x0 + 0.5 * u.x1 : 0.5 * u.y0 + 0.5 * u.y1;
                    const double vc = xAxis ? 0.5 * v.x0 + 0.5 * v.x1 : 0.5 * v.y0 + 0.5 * v.y1;
                    return uc == vc ? a < b : uc < vc;
                });
            const int left = build(begin, mid), right = build(mid, end);
            nodes[node].left = left;
            nodes[node].right = right;
        }
        return node;
    }
    /**
     * @brief Compute three-point orientation using long-double intermediate
     * differences/products.
     * @param[in] a Borrowed finite origin point, unchanged.
     * @param[in] b Borrowed finite second point in same XY frame, unchanged.
     * @param[in] c Borrowed finite third point, unchanged.
     * @return Signed determinant in squared units, positive CCW. No adaptive exact
     * predicate/overflow audit, allocation, input retention or state mutation.
     */
    static long double orient(const Point2 &a, const Point2 &b, const Point2 &c)
    {
        return (static_cast<long double>(b.x()) - a.x()) *
                   (static_cast<long double>(c.y()) - a.y()) -
               (static_cast<long double>(b.y()) - a.y()) *
                   (static_cast<long double>(c.x()) - a.x());
    }
    /**
     * @brief Test exact collinearity and inclusive axis bounds for a point on a segment.
     * @param[in] a Borrowed finite segment start, unchanged.
     * @param[in] b Borrowed finite segment end, unchanged.
     * @param[in] p Borrowed compatible query, unchanged.
     * @return True iff long-double orientation exactly zero and coordinates within both endpoint
     * ranges. No tolerance, full geometry validation, allocation, pointer retention or source
     * mutation.
     */
    static bool onSegment(const Point2 &a, const Point2 &b, const Point2 &p)
    {
        return orient(a, b, p) == 0 && p.x() >= std::min(a.x(), b.x()) &&
               p.x() <= std::max(a.x(), b.x()) && p.y() >= std::min(a.y(), b.y()) &&
               p.y() <= std::max(a.y(), b.y());
    }
    /**
     * @brief Detect forbidden boundary-edge intersections including nonadjacent
     * touches/collinear overlap.
     * @param[in] i Valid zero-based ring edge index, unchecked.
     * @param[in] j Valid distinct ring edge index, unchecked.
     * @return True for proper crossing/contact or adjacent backtracking; prescribed shared
     * endpoint of consecutive edges alone allowed. Uses long-double orientation with exact zero
     * comparisons, not an adaptive robust predicate/tolerance. Ring finite/immutable
     * prerequisite; no allocation/mutation.
     */
    bool intersects(int i, int j) const
    {
        const int n = ring.size();
        const Point2 &a = ring[i], &b = ring[(i + 1) % n], &c = ring[j], &d = ring[(j + 1) % n];
        // Consecutive edges may share their prescribed endpoint, but may
        // not double back along each other.
        if ((i + 1) % n == j)
            return onSegment(a, b, d) || onSegment(c, d, a);
        if ((j + 1) % n == i)
            return onSegment(a, b, c) || onSegment(c, d, b);
        const long double abC = orient(a, b, c), abD = orient(a, b, d), cdA = orient(c, d, a),
                          cdB = orient(c, d, b);
        if (((abC > 0 && abD < 0) || (abC < 0 && abD > 0)) &&
            ((cdA > 0 && cdB < 0) || (cdA < 0 && cdB > 0)))
            return true;
        return (abC == 0 && onSegment(a, b, c)) || (abD == 0 && onSegment(a, b, d)) ||
               (cdA == 0 && onSegment(c, d, a)) || (cdB == 0 && onSegment(c, d, b));
    }
    /**
     * @brief Find one later-ID boundary edge conflicting with a queried edge through tree
     * pruning.
     * @param[in] edge Valid source edge index, unchecked.
     * @param[in] node Valid subtree node, default root zero; nonempty built tree required.
     * @return First found conflicting edge >edge, or -1. Tree traversal order determines first
     * result, not globally smallest edge ID. Inclusive bounds filter then detailed segment
     * check. Read-only, uses recursive stack, no source mutation or retained query references.
     */
    int conflict(int edge, int node = 0) const
    {
        const auto &n = nodes[node];
        if (!boxes[edge].intersects(n.box))
            return -1;
        if (n.left >= 0) {
            const int left = conflict(edge, n.left);
            return left >= 0 ? left : conflict(edge, n.right);
        }
        for (int k = n.begin; k < n.end; ++k) {
            const int other = order[k];
            if (other > edge && boxes[edge].intersects(boxes[other]) && intersects(edge, other))
                return other;
        }
        return -1;
    }
};

/**
 * @brief Station spacing a swept patch asks for: SweptPatch::along, or the length of an
 * aspect-shaped cell when SweptPatch::aspect is positive.
 * @param[in] p Borrowed swept input, unchanged; across >= 1 and finite width > 0 are required when
 * aspect is positive (validate() checks them first).
 * @return aspect × width / across when aspect > 0, otherwise along. No allocation or mutation.
 */
double sweptAlong(const SweptPatch &p) noexcept
{
    return p.aspect > 0 ? p.aspect * p.width / p.across : p.along;
}

/**
 * @brief Audit swept subdivision/index capacity before allocating the final patch.
 * @param[in] p Borrowed validated swept input, unchanged; across>=1 and finite nonnegative along
 * (or aspect, see sweptAlong()) required before division, finite nonzero centerline segments
 * checked here.
 * @param[in,out] segmentParts Optional borrowed vector, appends each segment subdivision count
 * without clearing; failure may retain prior partial entries. Not retained.
 * @param[out] stationCount Optional borrowed final station count, assigned only on success.
 * @return Empty when vertex/cell/perimeter counts fit int, otherwise first diagnostic.
 * Near-integer length/along ratios snap only within capped coordinate-representation tolerance;
 * positive spacing otherwise rounds up. No practical memory cap, allocation exception handling
 * or source mutation.
 */
Text sweptStationCounts(const SweptPatch &p, Vector<int> *segmentParts = nullptr,
                        int *stationCount = nullptr)
{
    const std::int64_t indexLimit = std::numeric_limits<int>::max();
    const std::int64_t maxStations = indexLimit / (std::int64_t(p.across) + 1);
    if (maxStations < 2 || p.centreline.size() > maxStations)
        return Text("Swept patch station/across counts exceed the vertex index capacity.");
    std::int64_t stations = 1;
    const double along = sweptAlong(p);
    for (int i = 1; i < p.centreline.size(); ++i) {
        const auto &a = p.centreline[i - 1], &b = p.centreline[i];
        const double length = std::hypot(b.x() - a.x(), b.y() - a.y());
        if (!(length > 0) || !std::isfinite(length))
            return Text("Swept patch segment ending at station %1 has a non-finite or zero length.")
                .arg(i);
        double parts = 1;
        if (along > 0) {
            const double ratio = length / along;
            if (!std::isfinite(ratio) || ratio > maxStations)
                return Text("Swept patch along-spacing requests too many stations at segment %1.")
                    .arg(i - 1);
            // UTM coordinate subtraction can perturb an exact station count.
            // Snap only within a small representational tolerance; never
            // coarsen a meaningful fraction of a requested interval.
            const double coordinateScale =
                std::max({1.0, std::abs(a.x()), std::abs(a.y()), std::abs(b.x()), std::abs(b.y())});
            const double tolerance =
                std::min(1e-6, std::max(1e-9, 8 * std::numeric_limits<double>::epsilon() *
                                                  coordinateScale / along));
            const double rounded = std::round(ratio);
            parts =
                std::max(1.0, std::ceil(std::abs(ratio - rounded) <= tolerance ? rounded : ratio));
        }
        if (parts > maxStations - stations)
            return Text(
                       "Swept patch station count exceeds the vertex index capacity at segment %1.")
                .arg(i - 1);
        stations += std::int64_t(parts);
        if (segmentParts)
            segmentParts->append(int(parts));
    }
    if ((stations - 1) * p.across > indexLimit ||
        2 * (stations - 1) + 2 * std::int64_t(p.across) > indexLimit)
        return Text("Swept patch cell or boundary count exceeds the index capacity.");
    if (stationCount)
        *stationCount = int(stations);
    return {};
}

/**
 * @brief Check positive grid subdivisions and int-safe vertex/cell/perimeter products.
 * @param[in] n Subdivisions along one logical side, >=1 required.
 * @param[in] m Subdivisions along other side, >=1 required.
 * @return Empty on representable products, diagnostic otherwise. Uses 64-bit arithmetic; no
 * practical memory budget, mesh generation, caller-state mutation or IO.
 */
Text gridDimensions(int n, int m)
{
    if (n < 1 || m < 1)
        return Text("Patch subdivisions must be >= 1 (n=%1, m=%2).").arg(n).arg(m);
    const std::int64_t limit = std::numeric_limits<int>::max();
    if ((std::int64_t(n) + 1) * (std::int64_t(m) + 1) > limit || std::int64_t(n) * m > limit ||
        2 * (std::int64_t(n) + m) > limit)
        return Text(
                   "Patch subdivisions exceed the vertex, cell or boundary index capacity (n=%1, m=%2).")
            .arg(n)
            .arg(m);
    return {};
}

} // namespace

// ---------------------------------------------------------------------------
// Validation
// ---------------------------------------------------------------------------

/**
 * @brief Check four finite convex cyclic corners and representable subdivision products.
 * @param[in] p Borrowed structured patch, unchanged; corners may use either winding,
 * subdivisions >=1.
 * @return Empty when these prerequisites pass, first owned diagnostic otherwise. Does not
 * generate cells, inspect tag syntax, impose practical memory budget or certify final
 * interpolated arithmetic.
 */
Text validate(const StructuredPatch &p)
{
    if (p.corners.size() != 4)
        return Text("Structured patch needs exactly 4 corners (got %1).").arg(p.corners.size());
    for (const Point2 &c : p.corners)
        if (!finitePt(c))
            return Text("Structured patch has a non-finite corner coordinate.");
    const Text dimensions = gridDimensions(p.n, p.m);
    if (!dimensions.isEmpty())
        return dimensions;
    if (!ringIsStrictlyConvex(p.corners))
        return Text("Structured patch corners must form a convex quadrilateral "
                    "(a concave or self-intersecting outline folds the "
                    "transfinite map).");
    return Text();
}

/**
 * @brief Check swept input geometry and representable station/cell/boundary counts.
 * @param[in] p Borrowed patch, unchanged; >=2 finite nonduplicate consecutive centerline
 * vertices, positive finite width, across>=1 and finite nonnegative along spacing required,
 * common XY units.
 * @return Empty on input/count success, first owned diagnostic otherwise. Does not certify
 * offset folding/global overlap; those checks occur after makeSweptPatch generation. May
 * calculate counts, no mesh/source mutation, CRS transform or IO.
 */
Text validate(const SweptPatch &p)
{
    if (p.centreline.size() < 2)
        return Text("Swept patch centerline needs at least 2 points.");
    for (int i = 0; i < p.centreline.size(); ++i)
        if (!finitePt(p.centreline[i]))
            return Text("Swept patch centerline has a non-finite coordinate at station %1.").arg(i);
    if (!(p.width > 0.0) || !std::isfinite(p.width))
        return Text("Swept patch width must be > 0.");
    if (p.across < 1)
        return Text("Swept patch needs at least 1 quad across.");
    if (p.along < 0.0 || !std::isfinite(p.along))
        return Text("Swept patch along-spacing must be >= 0.");
    if (!std::isfinite(p.aspect) || p.aspect < 0.0 || p.aspect > 8.0)
        return Text("Swept patch aspect must be finite and at most 8.");
    if (p.aspect > 0.0 && p.along != 0.0)
        return Text("Swept patch along spacing must be 0 when aspect is given.");
    for (int i = 1; i < p.centreline.size(); ++i)
        if (p.centreline[i].x() == p.centreline[i - 1].x() &&
            p.centreline[i].y() == p.centreline[i - 1].y())
            return Text("Swept patch centerline has a repeated vertex at station %1.").arg(i);
    return sweptStationCounts(p);
}

/**
 * @brief Validate finite convex CCW cells, canceling shared edges and one exact simple
 * perimeter.
 * @param[in] pm Borrowed patch, unchanged; patches with no vertices/quads or excessive counts
 * reject.
 * @param[out] boundary Optional borrowed ring, assigned only on success in open CCW order,
 * untouched failure.
 * @param[out] badVertex Optional borrowed diagnostic vertex, set on failure (-1 when
 * unavailable), untouched on success; not retained.
 * @param[out] otherVertex Optional distinct borrowed conflicting vertex, same assignment rules.
 * @return Empty on success or first owned diagnostic. Validates cell/boundary indices, winding,
 * convexity, manifold shared edges, boundary closure/coverage/intersection; validates declared line edge chains; ignores
 * attributes. Allocates copied geometry/maps/BVH, no repair, source mutation, file/engine access
 * or retained pointers.
 */
static Text validatePatchMesh(const PatchMesh &pm, Polygon *boundary = nullptr,
                              int *badVertex = nullptr, int *otherVertex = nullptr)
{
    const auto fail = [&](const Text &message, int vertex = -1, int other = -1) {
        if (badVertex)
            *badVertex = vertex;
        if (otherVertex)
            *otherVertex = other;
        return message;
    };
    if (pm.xy.isEmpty() || pm.quads.isEmpty())
        return fail(Text("Patch must contain vertices and quadrilateral cells."));
    if (pm.xy.size() > std::numeric_limits<int>::max() ||
        pm.quads.size() > std::numeric_limits<int>::max() ||
        pm.boundarySegments.size() > std::numeric_limits<int>::max())
        return fail(Text("Patch exceeds the vertex or cell index capacity."));
    Vector<MeshVertex> verts;
    verts.reserve(pm.xy.size());
    for (int i = 0; i < pm.xy.size(); ++i) {
        if (!finitePt(pm.xy[i]))
            return fail(Text("Patch vertex %1 has a non-finite coordinate.").arg(i), i);
        MeshVertex v;
        v.xy = pm.xy[i];
        verts.append(v);
    }
    struct EdgeUse {
        int count = 0, direction = 0;
    };
    Map<std::pair<int, int>, EdgeUse> edges;
    const auto key = [](int a, int b) {
        return a < b ? std::make_pair(a, b) : std::make_pair(b, a);
    };
    for (int k = 0; k < pm.quads.size(); ++k) {
        const auto &q = pm.quads[k];
        if (!q.isQuad())
            return fail(Text("Patch cell %1 is not a quadrilateral.").arg(k));
        for (int i = 0; i < 4; ++i)
            if (q.vertex(i) < 0 || q.vertex(i) >= pm.xy.size())
                return fail(Text("Patch cell %1 references a vertex outside the patch.").arg(k));
        if (!cellIsConvex(verts, q))
            return fail(Text("Patch%1 quad %2 is folded or concave.")
                            .arg(pm.tag.isEmpty() ? Text() : Text(" '%1'").arg(pm.tag))
                            .arg(k),
                        q.v0);
        const auto &a = pm.xy[q.v0], &b = pm.xy[q.v1], &c = pm.xy[q.v2], &d = pm.xy[q.v3];
        const double twiceArea = cross(b - a, c - a) + cross(c - a, d - a);
        if (!(twiceArea > 0) || !std::isfinite(twiceArea))
            return fail(Text("Patch%1 quad %2 is clockwise, degenerate or has non-finite area.")
                            .arg(pm.tag.isEmpty() ? Text() : Text(" '%1'").arg(pm.tag))
                            .arg(k),
                        q.v0);
        for (int i = 0; i < 4; ++i) {
            const int from = q.vertex(i), to = q.vertex((i + 1) % 4);
            auto &edge = edges[key(from, to)];
            ++edge.count;
            edge.direction += from < to ? 1 : -1;
            if (edge.count > 2 || (edge.count == 2 && edge.direction != 0))
                return fail(
                    Text("Patch has duplicated or inconsistently shared cell edges at vertex %1.")
                        .arg(from),
                    from);
        }
    }

    for (const auto &line : pm.lines) {
        if (line.path.size() < 2)
            return fail("Patch line requires at least two vertices.");
        for (int v : line.path)
            if (v < 0 || v >= pm.xy.size())
                return fail("Patch line references an invalid vertex.");
        for (int k = 1; k < line.path.size(); ++k)
            if (!edges.contains(key(line.path[k - 1], line.path[k])))
                return fail("Patch line is not an incident quadrilateral edge chain.");
    }

    Set<std::pair<int, int>> expectedBoundary;
    for (auto it = edges.cbegin(); it != edges.cend(); ++it)
        if (it.value().count == 1)
            expectedBoundary.insert(it.key());
    if (expectedBoundary.isEmpty() || pm.boundarySegments.isEmpty())
        return fail(Text("Patch has no closed boundary."));
    Map<int, Vector<int>> adjacency;
    for (const auto &edge : pm.boundarySegments) {
        const int a = edge.first, b = edge.second;
        if (a < 0 || b < 0 || a >= pm.xy.size() || b >= pm.xy.size() || a == b)
            return fail(Text("Patch boundary references an invalid vertex."));
        if (!expectedBoundary.remove(key(a, b)))
            return fail(
                Text("Patch boundary contains an extra or repeated edge at vertex %1.").arg(a), a);
        adjacency[a].append(b);
        adjacency[b].append(a);
    }
    if (!expectedBoundary.isEmpty())
        return fail(Text("Patch boundary is missing cell edges."));
    for (auto it = adjacency.cbegin(); it != adjacency.cend(); ++it)
        if (it.value().size() != 2)
            return fail(Text("Patch boundary branches or is open at vertex %1.").arg(it.key()),
                        it.key());

    Polygon ring;
    Vector<int> vertices;
    Set<int> visited;
    const int start = pm.boundarySegments.first().first;
    int previous = -1, current = start;
    for (int i = 0; i < pm.boundarySegments.size(); ++i) {
        if (visited.contains(current))
            return fail(
                Text("Patch boundary must form one loop without holes or disconnected pieces."),
                current);
        visited.insert(current);
        vertices.append(current);
        ring.append(pm.xy[current]);
        const auto &neighbours = adjacency[current];
        const int next = neighbours[0] == previous ? neighbours[1] : neighbours[0];
        previous = current;
        current = next;
    }
    if (current != start || visited.size() != adjacency.size())
        return fail(Text("Patch boundary does not close into one loop."));
    const BoundaryIndex index(ring);
    for (int i = 0; i < ring.size(); ++i) {
        const int other = index.conflict(i);
        if (other >= 0)
            return fail(Text("Patch boundary intersects or touches itself near vertices %1 and %2.")
                            .arg(vertices[i])
                            .arg(vertices[other]),
                        vertices[i], vertices[other]);
    }
    const double area = ringSignedArea(ring);
    if (!std::isfinite(area) || area == 0)
        return fail(Text("Patch boundary has degenerate or non-finite area."));
    if (boundary) {
        if (area < 0)
            std::reverse(ring.begin(), ring.end());
        *boundary = std::move(ring);
    }
    return {};
}

/**
 * @brief Validate complete convex CCW quad patch topology and one simple matching boundary.
 * @param[in] pm Borrowed local-index patch, unchanged; vertex/cell/boundary counts must fit int.
 * @return Empty on finite coordinates, valid indices/convex positive-area cells, opposite
 * shared-edge directions and one nonintersecting/non-touching closed boundary matching outer
 * edges. Rejects holes, duplicates, remote boundary contacts and disconnected loops. Patch
 * attribute values are not validated; line indices and incident edges are checked. Allocates vertex/edge/boundary index storage; no
 * source mutation, repair, transform or IO.
 */
Text validate(const PatchMesh &pm)
{
    return validatePatchMesh(pm);
}

/**
 * @brief Validate a quad patch and extract its ordered open CCW perimeter.
 * @param[in] pm Borrowed patch, unchanged; full validatePatchMesh checks apply.
 * @param[out] err Optional borrowed diagnostic, set on failure, not retained; success clearing
 * is stated below.
 * @return Owned ring without closing duplicate, empty on failure. err is assigned on EVERY call,
 * including cleared to empty on success. Segment input order/orientation is immaterial. No
 * source mutation or retained pointers; allocates validation/index/ring storage.
 */
Polygon orderedPatchBoundary(const PatchMesh &pm, Text *err)
{
    Polygon ring;
    const Text error = validatePatchMesh(pm, &ring);
    if (err)
        *err = error;
    return ring;
}

// ---------------------------------------------------------------------------
// Transfinite (Coons) patch on four straight sides
// ---------------------------------------------------------------------------

/**
 * @brief Generate a bilinear grid between four straight convex sides.
 * @param[in] p Borrowed cyclic four-corner patch, unchanged, common finite XY frame; n,m>=1
 * checked.
 * @param[out] err Optional borrowed diagnostic, set on failure, not retained; success clearing
 * is stated below.
 * @return Owned XY-only patch with local-index CCW quads/boundary and copied tag; empty on
 * checked failure. No elevations, source mutation, coordinate conversion, engine/file access or
 * retained inputs. Index capacity checks do not constitute a practical memory budget or
 * allocation-failure handling. Produces (n+1)*(m+1) vertices and n*m cells, accepts either
 * corner winding then emits CCW cells. Validates inputs and complete output; err is not cleared
 * on success. No cancellation or terrain sampling.
 */
PatchMesh makeTransfinitePatch(const StructuredPatch &p, Text *err)
{
    PatchMesh pm;
    const Text msg = validate(p);
    if (!msg.isEmpty()) {
        if (err)
            *err = msg;
        return pm;
    }

    pm.tag = p.tag;
    const int n = p.n, m = p.m;
    const Point2 &P0 = p.corners[0], &P1 = p.corners[1], &P2 = p.corners[2], &P3 = p.corners[3];

    // Coons interpolation with linear side curves: the two ruled surfaces
    // and the bilinear correction coincide, so the map is bilinear in (u,v).
    pm.xy.reserve((n + 1) * (m + 1));
    for (int j = 0; j <= m; ++j) {
        const double v = double(j) / m;
        for (int i = 0; i <= n; ++i) {
            const double u = double(i) / n;
            pm.xy.append((1 - u) * (1 - v) * P0 + u * (1 - v) * P1 + u * v * P2 + (1 - u) * v * P3);
        }
    }
    auto idx = [n](int i, int j) { return j * (n + 1) + i; };

    const bool ccw = ringSignedArea(p.corners) > 0.0;
    pm.quads.reserve(n * m);
    for (int j = 0; j < m; ++j)
        for (int i = 0; i < n; ++i) {
            MeshTriangle q;
            q.tag = p.tag;
            if (ccw) {
                q.v0 = idx(i, j);
                q.v1 = idx(i + 1, j);
                q.v2 = idx(i + 1, j + 1);
                q.v3 = idx(i, j + 1);
            } else {
                q.v0 = idx(i, j);
                q.v1 = idx(i, j + 1);
                q.v2 = idx(i + 1, j + 1);
                q.v3 = idx(i + 1, j);
            }
            pm.quads.append(q);
        }

    pm.boundarySegments.reserve(2 * (n + m));
    for (int i = 0; i < n; ++i) {
        pm.boundarySegments.append(std::make_pair(idx(i, 0), idx(i + 1, 0)));
        pm.boundarySegments.append(std::make_pair(idx(i, m), idx(i + 1, m)));
    }
    for (int j = 0; j < m; ++j) {
        pm.boundarySegments.append(std::make_pair(idx(0, j), idx(0, j + 1)));
        pm.boundarySegments.append(std::make_pair(idx(n, j), idx(n, j + 1)));
    }

    const Text bad = validate(pm);
    if (!bad.isEmpty()) {
        if (err)
            *err = bad;
        return PatchMesh();
    }
    return pm;
}

// ---------------------------------------------------------------------------
// Transfinite (Coons) patch on four polyline sides (redesign plan §4.2)
// ---------------------------------------------------------------------------

/**
 * @brief Generate a Coons grid between four ordered arc-length-parametrized polyline sides.
 * @param[in] sides Borrowed four finite >=2-point sides in cyclic forward order, unchanged.
 * Adjacent endpoints must agree within 1e-9*max(1,absolute coordinate scale); positive arc
 * lengths required.
 * @param[in] n Positive subdivisions along opposite sides 0/2, index products checked.
 * @param[in] m Positive subdivisions along opposite sides 1/3, index products checked.
 * @param[in] tag Borrowed patch/cell tag copied verbatim, no token-grammar validation.
 * @param[out] err Optional borrowed diagnostic, set on failure, not retained; success clearing
 * is stated below.
 * @param[in] stationed True when the sides are already stationed: their vertices are used
 * directly as boundary stations (no arc-length resampling) and adjacent endpoints must match
 * exactly. False samples each side by arc length.
 * @return Owned XY-only patch with local-index CCW quads/boundary and copied tag; empty on
 * checked failure. No elevations, source mutation, coordinate conversion, engine/file access or
 * retained inputs. Index capacity checks do not constitute a practical memory budget or
 * allocation-failure handling. Boundary samples lie directly on supplied polyline curves;
 * interior uses Coons correction. Does not automatically preserve every intermediate side vertex
 * as a mesh station. Final full patch validation rejects folding/invalid boundary. err not
 * cleared on success. No callbacks/cancellation.
 */
static PatchMesh transfiniteImpl(const Vector<Vector<Point2>> &sides, int n, int m, const Text &tag,
                                 Text *err, bool stationed)
{
    PatchMesh pm;
    auto fail = [&](const Text &msg) {
        if (err)
            *err = msg;
        return PatchMesh();
    };

    if (sides.size() != 4)
        return fail(Text("Transfinite patch needs exactly 4 sides (got %1).").arg(sides.size()));
    const Text dimensions = gridDimensions(n, m);
    if (!dimensions.isEmpty())
        return fail(dimensions);
    double scale = 1.0;
    for (int k = 0; k < 4; ++k) {
        if (sides[k].size() < 2)
            return fail(Text("Transfinite patch side %1 needs at least 2 points.").arg(k));
        for (const Point2 &p : sides[k]) {
            if (!finitePt(p))
                return fail(Text("Transfinite patch side %1 has a non-finite coordinate.").arg(k));
            scale = std::max({scale, std::abs(p.x()), std::abs(p.y())});
        }
    }
    for (int k = 0; k < 4; ++k) {
        const Point2 &a = sides[k].last(), &b = sides[(k + 1) % 4].first();
        if (stationed ? (a.x() != b.x() || a.y() != b.y())
                      : (std::abs(a.x() - b.x()) > 1e-9 * scale ||
                         std::abs(a.y() - b.y()) > 1e-9 * scale))
            return fail(Text("Transfinite patch side %1 does not end where side %2 starts.")
                            .arg(k)
                            .arg((k + 1) % 4));
    }

    // Side curves, all arc-length parametrized on [0,1]:
    //   B(u) = sides[0], c0 -> c1        (bottom, v = 0)
    //   R(v) = sides[1], c1 -> c2        (right,  u = 1)
    //   T(u) = sides[2] reversed, c3 -> c2   (top,  v = 1)
    //   L(v) = sides[3] reversed, c0 -> c3   (left, u = 0)
    // so that B(0)=L(0)=c0, B(1)=R(0)=c1, R(1)=T(1)=c2, T(0)=L(1)=c3.
    const ArcPolyline B(sides[0]), R(sides[1]), Tr(sides[2]), Lr(sides[3]);
    const ArcPolyline *arcs[4] = {&B, &R, &Tr, &Lr};
    for (int k = 0; k < 4; ++k)
        if (!(arcs[k]->length > 0.0))
            return fail(Text("Transfinite patch side %1 has zero length.").arg(k));
    const Point2 P00 = sides[0].first(), P10 = sides[1].first();
    const Point2 P11 = sides[2].first(), P01 = sides[3].first();
    auto T = [&](double u) { return Tr.at(1.0 - u); };
    auto L = [&](double v) { return Lr.at(1.0 - v); };
    auto bottom = [&](int i) { return stationed ? sides[0][i] : B.at(double(i) / n); };
    auto top = [&](int i) { return stationed ? sides[2][n - i] : T(double(i) / n); };
    auto left = [&](int j) { return stationed ? sides[3][m - j] : L(double(j) / m); };
    auto right = [&](int j) { return stationed ? sides[1][j] : R.at(double(j) / m); };

    pm.tag = tag;
    pm.xy.reserve((n + 1) * (m + 1));
    for (int j = 0; j <= m; ++j) {
        const double v = double(j) / m;
        for (int i = 0; i <= n; ++i) {
            const double u = double(i) / n;
            // Boundary vertices sit exactly ON the polylines (the Coons formula
            // reproduces them only up to rounding).
            if (j == 0) {
                pm.xy.append(bottom(i));
                continue;
            }
            if (j == m) {
                pm.xy.append(top(i));
                continue;
            }
            if (i == 0) {
                pm.xy.append(left(j));
                continue;
            }
            if (i == n) {
                pm.xy.append(right(j));
                continue;
            }
            if (stationed) {
                pm.xy.append(
                    P00 + (1 - v) * (bottom(i) - P00) + v * (top(i) - P00) +
                    (1 - u) * (left(j) - P00) + u * (right(j) - P00) -
                    (u * (1 - v) * (P10 - P00) + (1 - u) * v * (P01 - P00) + u * v * (P11 - P00)));
                continue;
            }
            pm.xy.append(
                (1 - v) * B.at(u) + v * T(u) + (1 - u) * L(v) + u * R.at(v) -
                ((1 - u) * (1 - v) * P00 + u * (1 - v) * P10 + (1 - u) * v * P01 + u * v * P11));
        }
    }
    auto idx = [n](int i, int j) { return j * (n + 1) + i; };

    // Orientation from the full boundary loop (c0 -> c1 -> c2 -> c3).
    Vector<Point2> loop;
    for (int k = 0; k < 4; ++k)
        for (int i = 0; i + 1 < sides[k].size(); ++i)
            loop.append(sides[k][i]);
    const bool ccw = ringSignedArea(loop) > 0.0;
    pm.quads.reserve(n * m);
    for (int j = 0; j < m; ++j)
        for (int i = 0; i < n; ++i) {
            MeshTriangle q;
            q.tag = tag;
            if (ccw) {
                q.v0 = idx(i, j);
                q.v1 = idx(i + 1, j);
                q.v2 = idx(i + 1, j + 1);
                q.v3 = idx(i, j + 1);
            } else {
                q.v0 = idx(i, j);
                q.v1 = idx(i, j + 1);
                q.v2 = idx(i + 1, j + 1);
                q.v3 = idx(i + 1, j);
            }
            pm.quads.append(q);
        }

    pm.boundarySegments.reserve(2 * (n + m));
    for (int i = 0; i < n; ++i) {
        pm.boundarySegments.append(std::make_pair(idx(i, 0), idx(i + 1, 0)));
        pm.boundarySegments.append(std::make_pair(idx(i, m), idx(i + 1, m)));
    }
    for (int j = 0; j < m; ++j) {
        pm.boundarySegments.append(std::make_pair(idx(0, j), idx(0, j + 1)));
        pm.boundarySegments.append(std::make_pair(idx(n, j), idx(n, j + 1)));
    }

    const Text bad = validate(pm);
    if (!bad.isEmpty())
        return fail(bad);
    return pm;
}

PatchMesh makeTransfinitePatch(const Vector<Vector<Point2>> &sides, int n, int m, const Text &tag,
                               Text *err)
{
    return transfiniteImpl(sides, n, m, tag, err, false);
}

PatchMesh makeTransfinitePatchAtStations(const Vector<Vector<Point2>> &sides, const Text &tag,
                                         Text *err)
{
    if (sides.size() != 4 || sides[0].size() < 2 || sides[1].size() < 2 ||
        sides[0].size() != sides[2].size() || sides[1].size() != sides[3].size()) {
        if (err)
            *err = Text("Stationed patch needs four cyclic sides with matching opposite counts.");
        return {};
    }
    return transfiniteImpl(sides, sides[0].size() - 1, sides[1].size() - 1, tag, err, true);
}

namespace
{
/**
 * @brief Validate mapped sides, associate optional physical axis and generate a tagged Coons
 * patch.
 * @param[in] ring Borrowed finite ring, either winding/exact closing duplicate, unchanged.
 * @param[in] corners Borrowed four strictly increasing open-ring corner positions, unchanged.
 * @param[in] hAlong Positive finite first physical/logical spacing in ring horizontal units.
 * @param[in] hAcross Positive finite second spacing in same units.
 * @param[in] alongAngleDeg Optional borrowed finite undirected degrees from +x; null preserves
 * logical side-pair assignment, nonnull associates pair by mean squared chord-axis projection.
 * Not retained.
 * @param[in] tag Borrowed copied patch/cell tag, unchanged.
 * @param[out] err Optional borrowed diagnostic, set on failure, not retained; success clearing
 * is stated below.
 * @return Owned XY-only patch with local-index CCW quads/boundary and copied tag; empty on
 * checked failure. No elevations, source mutation, coordinate conversion, engine/file access or
 * retained inputs. Index capacity checks do not constitute a practical memory budget or
 * allocation-failure handling. Clears err at entry. Rejects ambiguous axis association, invalid
 * endpoints/sides, nonfinite lengths and unsafe rounded subdivision products; delegates full
 * output validation. No callbacks/cancellation.
 */
PatchMesh makeMappedPatchImpl(const Polygon &ring, const Vector<int> &corners, double hAlong,
                              double hAcross, const double *alongAngleDeg, const Text &tag,
                              Text *err)
{
    if (err)
        err->clear();
    auto fail = [&](const Text &msg) {
        if (err)
            *err = msg;
        return PatchMesh();
    };
    if (!(hAlong > 0.0) || !std::isfinite(hAlong) || !(hAcross > 0.0) || !std::isfinite(hAcross))
        return fail(Text("Mapped patch spacing must be finite and > 0."));
    if (alongAngleDeg && !std::isfinite(*alongAngleDeg))
        return fail(Text("Mapped patch along-axis angle must be finite."));
    if (corners.size() != 4)
        return fail(Text("Mapped patch needs exactly 4 corners (got %1).").arg(corners.size()));

    // Corner indices refer to the caller's ring. Both windings work; only an
    // exact closing duplicate is removed (Point2 equality is coordinate-relative).
    int nr = ring.size();
    if (nr >= 2 && ring.first().x() == ring.last().x() && ring.first().y() == ring.last().y())
        --nr;
    if (nr < 4)
        return fail(Text("Mapped patch ring needs at least 4 vertices (got %1).").arg(nr));
    for (const auto &point : ring)
        if (!finitePt(point))
            return fail(Text("Mapped patch ring has a non-finite coordinate."));
    for (int k = 0; k < 4; ++k) {
        if (corners[k] < 0 || corners[k] >= nr)
            return fail(Text("Mapped patch corner %1 (ring index %2) is out of range.")
                            .arg(k)
                            .arg(corners[k]));
        if (k > 0 && corners[k] <= corners[k - 1])
            return fail(Text("Mapped patch corners must be strictly increasing ring indices."));
    }

    // Side k walks the ring forward from corners[k] to corners[(k+1)%4].
    Vector<Vector<Point2>> sides(4);
    double len[4] = {0.0, 0.0, 0.0, 0.0};
    for (int k = 0; k < 4; ++k) {
        int i = corners[k];
        const int end = corners[(k + 1) % 4];
        sides[k].append(ring[i]);
        do {
            const int nx = (i + 1) % nr;
            len[k] += std::hypot(ring[nx].x() - ring[i].x(), ring[nx].y() - ring[i].y());
            if (!std::isfinite(len[k]))
                return fail(Text("Mapped patch side %1 has a non-finite length.").arg(k));
            sides[k].append(ring[nx]);
            i = nx;
        } while (i != end);
        if (!(len[k] > 0.0))
            return fail(Text("Mapped patch side %1 has zero length.").arg(k));
    }

    double h0 = hAlong, h1 = hAcross;
    if (alongAngleDeg) {
        // Chords identify logical sides independently of intermediate vertices.
        // Squared projections are undirected and give equal weight to each side,
        // so changing the first corner, winding or side lengths cannot swap the
        // physical axes. Arc lengths below still determine subdivision counts.
        const double radians = std::remainder(*alongAngleDeg, 180.0) * (std::acos(-1.0) / 180.0);
        const Point2 axis(std::cos(radians), std::sin(radians));
        double score[2] = {0.0, 0.0};
        for (int k = 0; k < 4; ++k) {
            const Point2 delta = sides[k].last() - sides[k].first();
            const double chord = std::hypot(delta.x(), delta.y());
            if (!(chord > 0.0) || !std::isfinite(chord))
                return fail(
                    Text("Mapped patch side %1 has no finite distinct endpoint direction.").arg(k));
            const double projection =
                (delta.x() / chord) * axis.x() + (delta.y() / chord) * axis.y();
            score[k % 2] += 0.5 * projection * projection;
        }
        if (std::abs(score[0] - score[1]) <= 1e-10)
            return fail(Text(
                "Mapped patch along-axis association is ambiguous between the two opposite side pairs. Choose an axis more clearly aligned with one pair."));
        if (score[1] > score[0])
            std::swap(h0, h1);
    }

    // Preserve the scalar API's nearest-integer counts, but validate before any
    // integer conversion. Half-sums avoid overflowing two individually finite
    // lengths; gridDimensions also checks vertex/cell/perimeter products.
    auto count = [](double a, double b, double spacing, int &out) {
        const double ratio = (0.5 * a + 0.5 * b) / spacing;
        if (!std::isfinite(ratio))
            return false;
        const double rounded = std::max(1.0, std::floor(ratio + 0.5));
        if (rounded > double(std::numeric_limits<int>::max() - 1))
            return false;
        out = int(rounded);
        return true;
    };
    int n = 0, m = 0;
    if (!count(len[0], len[2], h0, n) || !count(len[1], len[3], h1, m))
        return fail(Text("Mapped patch spacing exceeds the subdivision index capacity."));
    const Text dimensions = gridDimensions(n, m);
    if (!dimensions.isEmpty())
        return fail(dimensions);
    return makeTransfinitePatch(sides, n, m, tag, err);
}
} // namespace

/**
 * @brief Choose isotropic subdivision counts from opposite-side arc lengths and build a Coons
 * patch.
 * @param[in] ring Borrowed finite ring in either winding, unchanged; exact repeated closing
 * point allowed.
 * @param[in] corners Borrowed four strictly increasing indices in original open-ring order,
 * unchanged.
 * @param[in] h Positive finite target spacing in ring XY units; opposite mean lengths round to
 * nearest positive integer count, so h is a target rather than strict maximum gap.
 * @param[in] tag Borrowed copied patch/cell tag, unchanged.
 * @param[out] err Optional borrowed diagnostic, set on failure, not retained; success clearing
 * is stated below.
 * @return Owned XY-only patch with local-index CCW quads/boundary and copied tag; empty on
 * checked failure. No elevations, source mutation, coordinate conversion, engine/file access or
 * retained inputs. Index capacity checks do not constitute a practical memory budget or
 * allocation-failure handling. err is cleared at entry, then set on failure. Side
 * geometry/count/final patch checks apply.
 */
PatchMesh makeMappedPatch(const Polygon &ring, const Vector<int> &corners, double h,
                          const Text &tag, Text *err)
{
    return makeMappedPatchImpl(ring, corners, h, h, nullptr, tag, err);
}

/**
 * @brief Associate physical directional spacings with opposite logical side pairs before Coons
 * generation.
 * @param[in] ring Borrowed finite cyclic ring, either winding, unchanged; exact closing
 * duplicate allowed.
 * @param[in] corners Borrowed four strictly increasing open-ring indices, unchanged.
 * @param[in] hAlong Positive finite target spacing along the selected physical axis, ring
 * horizontal units.
 * @param[in] hAcross Positive finite orthogonal target spacing in same units.
 * @param[in] alongAngleDeg Finite undirected axis counterclockwise from +x, degrees modulo 180.
 * @param[in] tag Borrowed copied tag, unchanged.
 * @param[out] err Optional borrowed diagnostic, set on failure, not retained; success clearing
 * is stated below.
 * @return Owned XY-only patch with local-index CCW quads/boundary and copied tag; empty on
 * checked failure. No elevations, source mutation, coordinate conversion, engine/file access or
 * retained inputs. Index capacity checks do not constitute a practical memory budget or
 * allocation-failure handling. Mean squared chord-axis projections choose which side pair
 * receives hAlong; equal scores within 1e-10 reject as ambiguous. Arc lengths set
 * nearest-integer counts. err cleared at entry. Rotation of ring start/winding does not
 * intentionally exchange physical spacings; no CRS/geodesic operations.
 */
PatchMesh makeMappedPatch(const Polygon &ring, const Vector<int> &corners, double hAlong,
                          double hAcross, double alongAngleDeg, const Text &tag, Text *err)
{
    return makeMappedPatchImpl(ring, corners, hAlong, hAcross, &alongAngleDeg, tag, err);
}

// ---------------------------------------------------------------------------
// Swept patch along a centerline
// ---------------------------------------------------------------------------

/**
 * @brief Sweep a finite centerline with mitred offsets into a globally validated quad strip.
 * @param[in] p Borrowed centerline/positive width/across/along spacing/tag, unchanged, common XY
 * units. Original vertices retained and each segment subdivided to target along spacing when
 * positive.
 * @param[out] err Optional borrowed diagnostic, set on failure, not retained; success clearing
 * is stated below.
 * @return Owned XY-only patch with local-index CCW quads/boundary and copied tag; empty on
 * checked failure. No elevations, source mutation, coordinate conversion, engine/file access or
 * retained inputs. Index capacity checks do not constitute a practical memory budget or
 * allocation-failure handling. err cleared at entry. Checks counts before allocation, rejects
 * collapsed station geometry, reversals/excessively sharp mitres, nonfinite offsets, invalid
 * cells and remote boundary contacts. No snapping/automatic bend repair, terrain z, callbacks or
 * cancellation.
 */
PatchMesh makeSweptPatch(const SweptPatch &p, Text *err)
{
    PatchMesh pm;
    if (err)
        err->clear();
    const Text msg = validate(p);
    if (!msg.isEmpty()) {
        if (err)
            *err = msg;
        return pm;
    }
    pm.tag = p.tag;

    // Stations: the centerline vertices, each segment resampled to the
    // target along-spacing (original vertices always kept).
    Vector<int> segmentParts;
    int ns = 0;
    const Text countError = sweptStationCounts(p, &segmentParts, &ns);
    if (!countError.isEmpty()) {
        if (err)
            *err = countError;
        return pm;
    }
    Vector<Point2> st;
    st.reserve(ns);
    st.append(p.centreline.first());
    for (int i = 1; i < p.centreline.size(); ++i) {
        const Point2 &a = p.centreline[i - 1], &b = p.centreline[i];
        const int parts = segmentParts[i - 1];
        for (int k = 1; k <= parts; ++k) {
            const Point2 point = k == parts ? b : a + (b - a) * (double(k) / parts);
            if (point.x() == st.last().x() && point.y() == st.last().y()) {
                if (err)
                    *err =
                        Text(
                            "Swept patch stations collapse at station %1; increase the along-spacing.")
                            .arg(st.size());
                return PatchMesh();
            }
            st.append(point);
        }
    }

    // Left-hand unit normal of each segment, mitred at interior stations.
    Vector<Point2> segN(ns - 1);
    for (int i = 0; i < ns - 1; ++i) {
        const Point2 d = st[i + 1] - st[i];
        const double len = std::hypot(d.x(), d.y());
        if (!(len > 0) || !std::isfinite(len)) {
            if (err)
                *err = Text("Swept patch has an invalid interval at station %1.").arg(i);
            return PatchMesh();
        }
        segN[i] = Point2(-d.y() / len, d.x() / len);
    }
    Vector<Point2> offs(ns); // per-station offset vector for unit distance
    for (int i = 0; i < ns; ++i) {
        if (i == 0) {
            offs[i] = segN[0];
            continue;
        }
        if (i == ns - 1) {
            offs[i] = segN[ns - 2];
            continue;
        }
        const Point2 &n0 = segN[i - 1], &n1 = segN[i];
        Point2 nb = n0 + n1;
        const double lb = std::hypot(nb.x(), nb.y());
        if (lb < 1e-12) {
            if (err)
                *err = Text("Swept patch centerline reverses on itself at station %1.").arg(i);
            return PatchMesh();
        }
        nb /= lb;
        const double c = nb.x() * n0.x() + nb.y() * n0.y(); // cos(half turn)
        if (c < 1e-6) {
            if (err)
                *err = Text("Swept patch centerline turns too sharply at station %1.").arg(i);
            return PatchMesh();
        }
        offs[i] = nb / c; // mitre length
    }

    const int na = p.across;
    auto idx = [na](int i, int j) { return i * (na + 1) + j; };
    pm.xy.reserve(ns * (na + 1));
    for (int i = 0; i < ns; ++i)
        for (int j = 0; j <= na; ++j) {
            const double s = p.width * (double(j) / na - 0.5);
            const Point2 point = st[i] + offs[i] * s;
            if (!finitePt(point)) {
                if (err)
                    *err = Text("Swept patch offset is non-finite at station %1.").arg(i);
                return PatchMesh();
            }
            pm.xy.append(point);
        }

    // Along the tangent then across to the left: CCW.
    pm.quads.reserve((ns - 1) * na);
    for (int i = 0; i < ns - 1; ++i)
        for (int j = 0; j < na; ++j) {
            MeshTriangle q;
            q.tag = p.tag;
            q.v0 = idx(i, j);
            q.v1 = idx(i + 1, j);
            q.v2 = idx(i + 1, j + 1);
            q.v3 = idx(i, j + 1);
            pm.quads.append(q);
        }

    pm.boundarySegments.reserve(2 * (ns - 1) + 2 * na);
    for (int i = 0; i < ns - 1; ++i) {
        pm.boundarySegments.append(std::make_pair(idx(i, 0), idx(i + 1, 0)));
        pm.boundarySegments.append(std::make_pair(idx(i, na), idx(i + 1, na)));
    }
    for (int j = 0; j < na; ++j) {
        pm.boundarySegments.append(std::make_pair(idx(0, j), idx(0, j + 1)));
        pm.boundarySegments.append(std::make_pair(idx(ns - 1, j), idx(ns - 1, j + 1)));
    }

    // Check the whole offset boundary as well as individual cells. Distant
    // stations can cross even when every local quad remains convex.
    int badVertex = -1, otherVertex = -1;
    const Text bad = validatePatchMesh(pm, nullptr, &badVertex, &otherVertex);
    if (!bad.isEmpty()) {
        if (err) {
            if (otherVertex >= 0)
                *err = Text("Swept patch offsets conflict near stations %1 and %2: %3")
                           .arg(badVertex / (na + 1))
                           .arg(otherVertex / (na + 1))
                           .arg(bad);
            else if (badVertex >= 0)
                *err = Text("Swept patch offset is invalid near station %1: %2")
                           .arg(badVertex / (na + 1))
                           .arg(bad);
            else
                *err = bad;
        }
        return PatchMesh();
    }
    return pm;
}

namespace
{

/*! A canonical bank polyline parametrized by normalized arc length (makeBankPairPatch). */
struct BankArc {
    const Vector<Point2> *points;
    Vector<double> fractions;
    double length = 0;
    /* @brief Retain a borrowed immutable canonical bank for local arc correspondence.
     * @param[in] bank Nonempty finite bank; must outlive this local helper, not owned.
     * No validation or allocation here; prepare() establishes the normalized ladder.
     */
    explicit BankArc(const Vector<Point2> &bank) : points(&bank) {}
    /* @brief Accumulate strictly representable bank arc intervals then normalize fractions.
     * @param[in] number One-based bank number used only in diagnostics.
     * @return Empty success, diagnostic on collapsed/nonfinite interval; failure retains partial
     * fractions/length. Single-use fresh helper, finite >=2-point bank required; allocates ladder.
     */
    Text prepare(int number)
    {
        fractions.reserve(points->size());
        fractions.append(0);
        for (int i = 1; i < points->size(); ++i) {
            const auto delta = points->at(i) - points->at(i - 1);
            const double segment = std::hypot(delta.x(), delta.y());
            const double next = length + segment;
            if (!(segment > 0) || !std::isfinite(next) || !(next > length))
                return Text("Bank %1 has an unrepresentable arc interval at vertex %2.")
                    .arg(number)
                    .arg(i);
            length = next;
            fractions.append(length);
        }
        for (int i = 1; i < fractions.size(); ++i) {
            fractions[i] /= length;
            if (!(fractions[i] > fractions[i - 1]))
                return Text("Bank %1 normalized stations collapse at vertex %2.")
                    .arg(number)
                    .arg(i);
        }
        fractions.last() = 1;
        return {};
    }
    /* @brief Interpolate a prepared bank at an exact or bracketed normalized station.
     * @param[in] fraction Finite [0,1] normalized arc coordinate, intended bounds unchecked.
     * @return Bank-frame point; exact fractions preserve original vertices, above range clamps
     * last. Requires successful prepare and immutable bank; no allocation or mutation.
     */
    Point2 at(double fraction) const
    {
        const auto it = std::lower_bound(fractions.cbegin(), fractions.cend(), fraction);
        if (it == fractions.cend())
            return points->last();
        const int right = int(it - fractions.cbegin());
        if (*it == fraction || right == 0)
            return points->at(right);
        const double t =
            (fraction - fractions[right - 1]) / (fractions[right] - fractions[right - 1]);
        return points->at(right - 1) + (points->at(right) - points->at(right - 1)) * t;
    }
};

/**
 * @brief Unsigned angle between two direction vectors.
 * @param[in] u Borrowed nonzero finite direction, unchanged.
 * @param[in] v Borrowed nonzero finite direction, unchanged.
 * @return Degrees in [0, 180]; no allocation or mutation.
 */
double angleDegrees(const Point2 &u, const Point2 &v) noexcept
{
    return std::atan2(std::abs(cross(u, v)), Point2::dotProduct(u, v)) * (180.0 / pi);
}

/*! One sample of the traced corridor midline (BankPairPatch::aspect > 0). */
struct MidlineSample {
    Point2 m;              ///< Midpoint between the paired bank points.
    Point2 t;              ///< Unit tangent of the midline (central difference over a window).
    Point2 a, b;           ///< Paired points on bank A and bank B.
    double ta = 0, tb = 0; ///< Normalized arc fractions of #a and #b on their banks.
    double w = 0;          ///< Local width |a - b|.
    double w0 = 0;         ///< Width of the arc-fraction pairing; bounds the cross-line search.
    double s = 0;          ///< Arc length along the midline from its start.
    double f = 0;          ///< Cumulative station density, the integral of across / (aspect w).
    bool paired = false;   ///< True once both cross-line intersections were found.
};

/*! A station: the cross line through a midline point, meeting both banks. */
struct MidlineStation {
    enum Kind { End, Length, Turn, Deviation };
    double s = 0;          ///< Midline arc length of the station.
    Point2 m, t;           ///< Midline point and unit tangent there.
    Point2 a, b;           ///< Where the cross line meets bank A and bank B.
    double ta = 0, tb = 0; ///< Normalized arc fractions of #a and #b.
    double w = 0;          ///< Cross-line width |a - b|.
    Kind kind = Length;    ///< Which rule placed the station.
};

/**
 * @brief Midline stations for makeBankPairPatch() when BankPairPatch::aspect is positive.
 *
 * The arc-fraction midline (A(t) + B(t)) / 2 is sampled densely and re-paired twice by
 * projection: the cross line through each midpoint, perpendicular to the midline tangent, is
 * intersected with both banks and the midpoint moves to the middle of the two intersections.
 * Stations are then placed along the midline so each cell is aspect × local width / across long
 * (the per-cell target is scaled by at most half a cell so the last station lands on the end),
 * shortened where the midline turns by more than the limit over one cell, and where a bank chord
 * would leave a bank vertex farther than the allowed deviation. The two end stations are the
 * exact bank ends. Borrows the banks and arcs, which must outlive the builder.
 */
class MidlineCorridor
{
public:
    /**
     * @brief Bind the validated, canonically oriented banks.
     * @param[in] p Borrowed request; aspect > 0, across >= 1, maximumTurnDegrees in (0, 90] and
     * bankDeviation >= 0 already validated. Retained by reference.
     * @param[in] arcA Prepared arc ladder of canonical bank A, retained.
     * @param[in] arcB Prepared arc ladder of canonical bank B (running the same way), retained.
     * @param[in] ccw True when the outline (bank A forward, bank B back) is counterclockwise, so
     * bank B lies to the left of bank A's direction.
     */
    MidlineCorridor(const BankPairPatch &p, const BankArc &arcA, const BankArc &arcB, bool ccw)
        : p_(p), arcA_(arcA), arcB_(arcB), ccw_(ccw), sideA_(ccw ? -1 : 1)
    {
    }

    /**
     * @brief Trace the midline, place the stations and lay out the patch.
     * @param[in] maxStations Largest station count the vertex index capacity allows.
     * @param[out] err Optional diagnostic, set on failure only.
     * @param[out] shaping Optional report, filled on success only.
     * @return The validated patch, or an empty one with @p err set.
     */
    PatchMesh build(std::int64_t maxStations, Text *err, BankPairShaping *shaping);

private:
    const BankPairPatch &p_;
    const BankArc &arcA_, &arcB_;
    const bool ccw_;
    const int sideA_; ///< Sign of the cross-line parameter (along the left normal) toward bank A.
    Vector<MidlineSample> samples_;
    Vector<MidlineStation> stations_;
    int turnLimited_ = 0, deviationLimited_ = 0;

    /**
     * @brief Nearest intersection of a cross line with a bank, walking the bank's segments
     * outward from a starting arc position while they stay within arc reach of it.
     * @param[in] arc Prepared bank.
     * @param[in] t0 Normalized arc fraction where the walk starts (the current pairing).
     * @param[in] from Bank point at @p t0.
     * @param[in] m Point on the cross line (the midpoint).
     * @param[in] normal Unit direction of the cross line.
     * @param[in] side Required sign of the line parameter: the bank lies at m + s normal with
     * s × side >= 0.
     * @param[in] reach Largest |s| accepted.
     * @param[out] hit Intersection point, exact bank vertices when met.
     * @param[out] fraction Normalized arc fraction of @p hit.
     * @return True when an intersection within reach exists on the required side.
     */
    static bool crossBank(const BankArc &arc, double t0, const Point2 &from, const Point2 &m,
                          const Point2 &normal, int side, double reach, Point2 *hit,
                          double *fraction);
    Text trace();
    void tangents();
    int segmentAt(double s) const;
    double densityAt(double s) const;
    MidlineStation station(double s, MidlineStation::Kind kind) const;
    double requestedLength(const MidlineStation &left, const MidlineStation &right) const;
    Text place(std::int64_t maxStations);
    bool needsSplit(const MidlineStation &left, const MidlineStation &right, double *split) const;
    double nearestParameter(const Point2 &vertex, double s0, double s1) const;
    Text deviation(std::int64_t maxStations);
};

bool MidlineCorridor::crossBank(const BankArc &arc, double t0, const Point2 &from, const Point2 &m,
                                const Point2 &normal, int side, double reach, Point2 *hit,
                                double *fraction)
{
    const Vector<Point2> &pts = *arc.points;
    const int segments = int(pts.size()) - 1;
    if (segments < 1 || !(reach > 0))
        return false;
    int k0 = int(std::upper_bound(arc.fractions.cbegin(), arc.fractions.cend(), t0) -
                 arc.fractions.cbegin()) -
             1;
    k0 = std::clamp(k0, 0, segments - 1);
    const double arc0 = t0 * arc.length;
    // A bank point within reach of m is within reach + |from - m| of `from`; twice that arc
    // length on each side covers any bank that does not fold back on itself inside the corridor.
    const double arcReach = 2 * (reach + std::hypot(from.x() - m.x(), from.y() - m.y()));
    double best = std::numeric_limits<double>::infinity();
    bool found = false;
    const auto test = [&](int k) {
        const Point2 &P = pts[k], &Q = pts[k + 1];
        const Point2 d = Q - P;
        const double denominator = cross(normal, d);
        const double dLength = std::hypot(d.x(), d.y());
        if (!(std::abs(denominator) > 1e-12 * dLength))
            return; // parallel to the cross line
        const Point2 pm = P - m;
        const double s = cross(pm, d) / denominator;
        const double u = cross(pm, normal) / denominator;
        if (!std::isfinite(s) || !std::isfinite(u) || u < -1e-9 || u > 1 + 1e-9)
            return;
        if (s * side < -1e-12 * reach || std::abs(s) > reach || std::abs(s) >= best)
            return;
        best = std::abs(s);
        found = true;
        if (u <= 0) {
            *hit = P;
            *fraction = arc.fractions[k];
        } else if (u >= 1) {
            *hit = Q;
            *fraction = arc.fractions[k + 1];
        } else {
            *hit = P + d * u;
            *fraction = arc.fractions[k] + (arc.fractions[k + 1] - arc.fractions[k]) * u;
        }
    };
    test(k0);
    for (int step = 1;; ++step) {
        bool any = false;
        const int left = k0 - step, right = k0 + step;
        if (left >= 0 && arc0 - arc.fractions[left + 1] * arc.length <= arcReach) {
            test(left);
            any = true;
        }
        if (right < segments && arc.fractions[right] * arc.length - arc0 <= arcReach) {
            test(right);
            any = true;
        }
        if (!any)
            break;
    }
    return found;
}

void MidlineCorridor::tangents()
{
    const int n = samples_.size();
    double length = 0, width = 0;
    for (int k = 0; k < n; ++k) {
        width += samples_[k].w0;
        if (k > 0) {
            const Point2 d = samples_[k].m - samples_[k - 1].m;
            length += std::hypot(d.x(), d.y());
        }
    }
    // Central difference over a window of about a quarter width each side, at least one
    // sample: bank polygonization and survey noise do not then wobble the cross lines.
    const double ds = length / std::max(1, n - 1);
    width /= std::max(1, n);
    int h = 1;
    if (ds > 0 && std::isfinite(width / ds))
        h = int(std::min(double(std::max(1, (n - 1) / 4)),
                         std::max(1.0, std::round(0.25 * width / ds))));
    Point2 previous(1, 0);
    for (int k = 0; k < n; ++k) {
        const int lo = std::max(0, k - h), hi = std::min(n - 1, k + h);
        const Point2 d = samples_[hi].m - samples_[lo].m;
        const double len = std::hypot(d.x(), d.y());
        if (len > 0 && std::isfinite(len))
            previous = d / len;
        samples_[k].t = previous;
    }
}

Text MidlineCorridor::trace()
{
    double shortest = std::numeric_limits<double>::infinity();
    for (const BankArc *arc : {&arcA_, &arcB_})
        for (int i = 1; i < arc->fractions.size(); ++i)
            shortest =
                std::min(shortest, (arc->fractions[i] - arc->fractions[i - 1]) * arc->length);
    const double longest = std::max(arcA_.length, arcB_.length);
    if (!(shortest > 0) || !std::isfinite(longest))
        return Text("Bank-pair midline cannot be sampled: a bank interval is not representable.");
    // About four samples per shortest bank interval, between 200 and 20000.
    const double wanted = std::ceil(4 * longest / shortest);
    const int n = int(std::clamp(std::isfinite(wanted) ? wanted : 20000.0, 200.0, 20000.0));
    samples_.resize(n);
    for (int k = 0; k < n; ++k) {
        const double t = double(k) / (n - 1);
        MidlineSample &sample = samples_[k];
        sample.a = arcA_.at(t);
        sample.b = arcB_.at(t);
        sample.ta = sample.tb = t;
        sample.m = sample.a + (sample.b - sample.a) * 0.5;
        sample.w0 = sample.w =
            std::hypot(sample.b.x() - sample.a.x(), sample.b.y() - sample.a.y());
    }
    tangents();
    // Re-pair by projection, twice. The end samples stay the exact bank ends; a sample whose
    // cross line misses a bank (near a slanted end, a concave bank) keeps its pairing.
    for (int iteration = 0; iteration < 2; ++iteration) {
        Vector<MidlineSample> next = samples_;
        for (int k = 1; k + 1 < n; ++k) {
            const MidlineSample &sample = samples_[k];
            const Point2 normal(-sample.t.y(), sample.t.x());
            const double reach = 2 * sample.w0;
            Point2 hitA, hitB;
            double fractionA = 0, fractionB = 0;
            if (!crossBank(arcA_, sample.ta, sample.a, sample.m, normal, sideA_, reach, &hitA,
                           &fractionA) ||
                !crossBank(arcB_, sample.tb, sample.b, sample.m, normal, -sideA_, reach, &hitB,
                           &fractionB))
                continue;
            MidlineSample &out = next[k];
            out.a = hitA;
            out.b = hitB;
            out.ta = fractionA;
            out.tb = fractionB;
            out.m = hitA + (hitB - hitA) * 0.5;
            out.w = std::hypot(hitB.x() - hitA.x(), hitB.y() - hitA.y());
            out.paired = true;
        }
        samples_ = std::move(next);
        tangents();
    }
    int paired = 0;
    for (int k = 1; k + 1 < n; ++k)
        paired += samples_[k].paired ? 1 : 0;
    if (2 * paired < n - 2)
        return Text("Bank-pair midline cross lines miss a bank at most samples; the banks do not "
                    "face each other closely enough for midline stations (use aspect 0).");
    // Arc length and the station density across / (aspect × width) along the midline.
    for (int k = 0; k < n; ++k)
        if (!(samples_[k].w > 0) || !std::isfinite(samples_[k].w))
            return Text("Bank-pair midline width vanishes at sample %1; the banks touch or cross.")
                .arg(k);
    const auto density = [&](const MidlineSample &sample) {
        return double(p_.across) / (p_.aspect * sample.w);
    };
    samples_[0].s = 0;
    samples_[0].f = 0;
    for (int k = 1; k < n; ++k) {
        const Point2 d = samples_[k].m - samples_[k - 1].m;
        samples_[k].s = samples_[k - 1].s + std::hypot(d.x(), d.y());
        samples_[k].f = samples_[k - 1].f +
                        0.5 * (density(samples_[k - 1]) + density(samples_[k])) *
                            (samples_[k].s - samples_[k - 1].s);
    }
    const double total = samples_.last().s;
    if (!(total > 0) || !std::isfinite(total) || !std::isfinite(samples_.last().f))
        return Text("Bank-pair midline has zero or non-finite length.");
    return {};
}

int MidlineCorridor::segmentAt(double s) const
{
    // Largest k with samples_[k].s <= s, clamped so k + 1 is a sample.
    const auto it = std::upper_bound(samples_.cbegin(), samples_.cend(), s,
                                     [](double v, const MidlineSample &x) { return v < x.s; });
    const int k = int(it - samples_.cbegin()) - 1;
    return std::clamp(k, 0, int(samples_.size()) - 2);
}

double MidlineCorridor::densityAt(double s) const
{
    const int k = segmentAt(s);
    const MidlineSample &lo = samples_[k], &hi = samples_[k + 1];
    const double span = hi.s - lo.s;
    const double f = span > 0 ? std::clamp((s - lo.s) / span, 0.0, 1.0) : 0.0;
    return lo.f + (hi.f - lo.f) * f;
}

MidlineStation MidlineCorridor::station(double s, MidlineStation::Kind kind) const
{
    MidlineStation st;
    st.kind = kind;
    if (kind == MidlineStation::End) {
        const MidlineSample &sample = s <= 0 ? samples_.first() : samples_.last();
        st.s = sample.s;
        st.m = sample.m;
        st.t = sample.t;
        st.a = sample.a;
        st.b = sample.b;
        st.ta = sample.ta;
        st.tb = sample.tb;
        st.w = sample.w;
        return st;
    }
    const int k = segmentAt(s);
    const MidlineSample &lo = samples_[k], &hi = samples_[k + 1];
    const double span = hi.s - lo.s;
    const double f = span > 0 ? std::clamp((s - lo.s) / span, 0.0, 1.0) : 0.0;
    st.s = s;
    st.m = lo.m + (hi.m - lo.m) * f;
    const Point2 t = lo.t + (hi.t - lo.t) * f;
    const double tLength = std::hypot(t.x(), t.y());
    st.t = tLength > 0 ? t / tLength : lo.t;
    const double ta0 = lo.ta + (hi.ta - lo.ta) * f, tb0 = lo.tb + (hi.tb - lo.tb) * f;
    const double reach = 2 * std::max(lo.w0 + (hi.w0 - lo.w0) * f, lo.w + (hi.w - lo.w) * f);
    const Point2 normal(-st.t.y(), st.t.x());
    Point2 hitA, hitB;
    double fractionA = 0, fractionB = 0;
    if (crossBank(arcA_, ta0, arcA_.at(ta0), st.m, normal, sideA_, reach, &hitA, &fractionA) &&
        crossBank(arcB_, tb0, arcB_.at(tb0), st.m, normal, -sideA_, reach, &hitB, &fractionB)) {
        st.a = hitA;
        st.b = hitB;
        st.ta = fractionA;
        st.tb = fractionB;
    } else {
        // The cross line misses a bank: fall back to the pairing of the bracketing samples.
        st.ta = ta0;
        st.tb = tb0;
        st.a = arcA_.at(ta0);
        st.b = arcB_.at(tb0);
    }
    st.w = std::hypot(st.b.x() - st.a.x(), st.b.y() - st.a.y());
    return st;
}

double MidlineCorridor::requestedLength(const MidlineStation &left,
                                        const MidlineStation &right) const
{
    return p_.aspect * 0.5 * (left.w + right.w) / p_.across;
}

Text MidlineCorridor::place(std::int64_t maxStations)
{
    const int n = samples_.size();
    const double total = samples_.last().s, totalDensity = samples_.last().f;
    const double maxTurn = p_.maximumTurnDegrees;
    const double tiny = total * 1e-9;
    const std::int64_t limit = std::min<std::int64_t>(maxStations, 4 * std::int64_t(n) + 2);
    stations_.clear();
    turnLimited_ = deviationLimited_ = 0;
    stations_.append(station(0, MidlineStation::End));
    // Whole cells of the requested length fit the midline only by chance; scaling the target by
    // at most half a cell makes the last station land on the end instead of leaving a remnant.
    // A turn-limited station resets the count, so the walk resumes from the last one with the
    // remaining midline rescaled, until no turn-limited station is placed.
    int anchor = 0;
    for (int pass = 0; pass < 64; ++pass) {
        while (stations_.size() > anchor + 1) {
            if (stations_.last().kind == MidlineStation::Turn)
                --turnLimited_;
            stations_.pop_back();
        }
        MidlineStation current = stations_[anchor];
        double fStation = densityAt(current.s);
        const double remaining = totalDensity - fStation;
        const double delta = remaining / std::max(1.0, std::round(remaining));
        double sPrev = current.s, fPrev = fStation, turnPrev = 0;
        int lastTurn = -1;
        int k = segmentAt(current.s) + 1;
        while (k < n) {
            const MidlineSample &sample = samples_[k];
            if (!(sample.s > current.s)) {
                ++k;
                continue;
            }
            const double turn = angleDegrees(current.t, sample.t);
            // Both rules may trigger within one sample step; the one met first along the
            // midline places the station (positions interpolated linearly within the step).
            double sNew = -1;
            MidlineStation::Kind kind = MidlineStation::Length;
            if (sample.f - fStation >= delta) {
                const double fraction =
                    sample.f > fPrev
                        ? std::clamp((delta - (fPrev - fStation)) / (sample.f - fPrev), 0.0, 1.0)
                        : 1.0;
                sNew = sPrev + fraction * (sample.s - sPrev);
            }
            if (turn >= maxTurn) {
                const double fraction =
                    turn > turnPrev
                        ? std::clamp((maxTurn - turnPrev) / (turn - turnPrev), 0.0, 1.0)
                        : 1.0;
                const double sTurn = sPrev + fraction * (sample.s - sPrev);
                if (sNew < 0 || sTurn < sNew) {
                    sNew = sTurn;
                    kind = MidlineStation::Turn;
                }
            }
            if (!(sNew > current.s)) {
                // No station in [sPrev, sample.s] (or a numerically empty one): advance.
                sPrev = sample.s;
                fPrev = sample.f;
                turnPrev = turn;
                ++k;
                continue;
            }
            if (sNew >= total - tiny)
                break; // the end station closes the interval
            if (stations_.size() + 1 >= limit)
                return Text("Bank-pair midline station count exceeds the vertex index capacity.");
            current = station(sNew, kind);
            if (kind == MidlineStation::Turn) {
                ++turnLimited_;
                lastTurn = stations_.size();
            }
            stations_.append(current);
            sPrev = current.s;
            fPrev = fStation = densityAt(current.s);
            turnPrev = 0;
            // The same sample is judged again against the new station.
        }
        if (lastTurn < 0)
            break;
        anchor = lastTurn;
    }
    stations_.append(station(total, MidlineStation::End));
    // A last interval shorter than half a cell joins the one before it when the merged cell
    // stays within 1.25 cells and within the turn limit.
    if (stations_.size() >= 3) {
        const int last = stations_.size() - 1;
        const MidlineStation &end = stations_[last], &previous = stations_[last - 1],
                             &before = stations_[last - 2];
        if (end.s - previous.s < 0.5 * requestedLength(previous, end)) {
            const double merged = end.s - before.s;
            if (merged <= 1.25 * requestedLength(before, end) &&
                angleDegrees(before.t, end.t) <= maxTurn) {
                if (previous.kind == MidlineStation::Turn)
                    --turnLimited_;
                stations_.erase(stations_.begin() + (last - 1));
            }
        }
    }
    return {};
}

double MidlineCorridor::nearestParameter(const Point2 &vertex, double s0, double s1) const
{
    const int n = samples_.size();
    const int k0 = segmentAt(s0), k1 = std::min(n - 1, segmentAt(s1) + 1);
    // g changes sign where the cross line passes through the vertex.
    const auto g = [&](int k) {
        return Point2::dotProduct(vertex - samples_[k].m, samples_[k].t);
    };
    int bestK = k0;
    double best = std::numeric_limits<double>::infinity();
    for (int k = k0; k <= k1; ++k) {
        const double value = std::abs(g(k));
        if (value < best) {
            best = value;
            bestK = k;
        }
    }
    double s = samples_[bestK].s;
    const double gk = g(bestK);
    for (int other : {bestK - 1, bestK + 1}) {
        if (other < k0 || other > k1)
            continue;
        const double go = g(other);
        if ((gk > 0) != (go > 0) && gk != go) {
            const double f = gk / (gk - go);
            s = samples_[bestK].s + f * (samples_[other].s - samples_[bestK].s);
            break;
        }
    }
    return std::clamp(s, s0, s1);
}

bool MidlineCorridor::needsSplit(const MidlineStation &left, const MidlineStation &right,
                                 double *split) const
{
    const double length = right.s - left.s;
    const double target = requestedLength(left, right);
    if (!(length >= 0.25 * target))
        return false; // accepted as is
    const double tolerance =
        p_.bankDeviation > 0 ? p_.bankDeviation : 0.1 * 0.5 * (left.w + right.w);
    double worst = tolerance;
    Point2 worstVertex;
    bool found = false;
    // Bank vertices strictly between the two bank stations against the chord between them.
    const auto scan = [&](const BankArc &arc, double t0, double t1, const Point2 &c0,
                          const Point2 &c1) {
        const Vector<Point2> &pts = *arc.points;
        const int lo = int(std::upper_bound(arc.fractions.cbegin(), arc.fractions.cend(), t0) -
                           arc.fractions.cbegin());
        const int hi = int(std::lower_bound(arc.fractions.cbegin(), arc.fractions.cend(), t1) -
                           arc.fractions.cbegin());
        const Point2 chord = c1 - c0;
        const double chordLength2 = Point2::dotProduct(chord, chord);
        for (int v = lo; v < hi && v < pts.size(); ++v) {
            const Point2 d = pts[v] - c0;
            const double u = chordLength2 > 0
                                 ? std::clamp(Point2::dotProduct(d, chord) / chordLength2, 0.0, 1.0)
                                 : 0.0;
            const Point2 offset = d - chord * u;
            const double distance = std::hypot(offset.x(), offset.y());
            if (distance > worst) {
                worst = distance;
                worstVertex = pts[v];
                found = true;
            }
        }
    };
    scan(arcA_, left.ta, right.ta, left.a, right.a);
    scan(arcB_, left.tb, right.tb, left.b, right.b);
    if (!found)
        return false;
    // Split where the cross line passes nearest the worst vertex, kept at least a quarter cell
    // (or half the interval) from both ends so no sliver cell is created.
    const double margin = std::min(0.25 * target, 0.5 * length);
    *split = std::clamp(nearestParameter(worstVertex, left.s, right.s), left.s + margin,
                        right.s - margin);
    return true;
}

Text MidlineCorridor::deviation(std::int64_t maxStations)
{
    const std::int64_t limit =
        std::min<std::int64_t>(maxStations, 4 * std::int64_t(samples_.size()) + 2);
    int i = 0;
    while (i + 1 < stations_.size()) {
        double split = 0;
        if (!needsSplit(stations_[i], stations_[i + 1], &split)) {
            ++i;
            continue;
        }
        if (stations_.size() + 1 >= limit)
            return Text("Bank-pair midline station count exceeds the vertex index capacity.");
        const MidlineStation inserted = station(split, MidlineStation::Deviation);
        if (!(inserted.s > stations_[i].s) || !(inserted.s < stations_[i + 1].s)) {
            ++i; // cannot split further
            continue;
        }
        stations_.insert(stations_.begin() + (i + 1), inserted);
        ++deviationLimited_;
        // The left half is judged next; the right half when i advances past it.
    }
    return {};
}

PatchMesh MidlineCorridor::build(std::int64_t maxStations, Text *err, BankPairShaping *shaping)
{
    const auto fail = [&](const Text &message) {
        if (err)
            *err = message;
        return PatchMesh();
    };
    Text error = trace();
    if (error.isEmpty())
        error = place(maxStations);
    if (error.isEmpty())
        error = deviation(maxStations);
    if (!error.isEmpty())
        return fail(error);

    const int ns = stations_.size(), na = p_.across;
    if (ns < 2)
        return fail(Text("Bank-pair midline produced fewer than two stations."));
    error = gridDimensions(ns - 1, na);
    if (!error.isEmpty())
        return fail(error);
    // Stations must advance along the midline and both banks, or the cells between them fold.
    for (int i = 1; i < ns; ++i) {
        const MidlineStation &previous = stations_[i - 1], &current = stations_[i];
        if (!(current.s > previous.s) || !(current.ta > previous.ta) ||
            !(current.tb > previous.tb))
            return fail(Text("Bank-pair midline cells fold at station %1 (a tight bend or a sharp "
                             "bank corner); reduce the aspect or the cells across, or use aspect 0 "
                             "for the station-union rule.")
                            .arg(i));
    }

    PatchMesh pm;
    pm.tag = p_.tag;
    pm.xy.reserve(ns * (na + 1));
    for (int i = 0; i < ns; ++i) {
        const Point2 aPoint = stations_[i].a, bPoint = stations_[i].b;
        for (int across = 0; across <= na; ++across) {
            // Bank points exact; interior rows divide the cross line evenly.
            const Point2 point = across == 0 ? aPoint
                                 : across == na
                                     ? bPoint
                                     : aPoint + (bPoint - aPoint) * (double(across) / na);
            if (!finitePt(point))
                return fail(Text("Bank-pair interpolation is non-finite at station %1.").arg(i));
            pm.xy.append(point);
        }
    }
    const auto vertex = [na](int i, int j) { return i * (na + 1) + j; };
    pm.quads.reserve((ns - 1) * na);
    for (int i = 0; i + 1 < ns; ++i)
        for (int j = 0; j < na; ++j) {
            MeshTriangle quad;
            quad.tag = p_.tag;
            quad.v0 = vertex(i, j);
            quad.v1 = ccw_ ? vertex(i + 1, j) : vertex(i, j + 1);
            quad.v2 = vertex(i + 1, j + 1);
            quad.v3 = ccw_ ? vertex(i, j + 1) : vertex(i + 1, j);
            pm.quads.append(quad);
        }
    pm.boundarySegments.reserve(2 * (ns - 1) + 2 * na);
    for (int i = 0; i + 1 < ns; ++i) {
        pm.boundarySegments.append(std::make_pair(vertex(i, 0), vertex(i + 1, 0)));
        pm.boundarySegments.append(std::make_pair(vertex(i, na), vertex(i + 1, na)));
    }
    for (int j = 0; j < na; ++j) {
        pm.boundarySegments.append(std::make_pair(vertex(0, j), vertex(0, j + 1)));
        pm.boundarySegments.append(std::make_pair(vertex(ns - 1, j), vertex(ns - 1, j + 1)));
    }
    int badVertex = -1, otherVertex = -1;
    error = validatePatchMesh(pm, nullptr, &badVertex, &otherVertex);
    if (!error.isEmpty()) {
        if (otherVertex >= 0)
            return fail(Text("Bank-pair cells conflict near stations %1 and %2: %3")
                            .arg(badVertex / (na + 1))
                            .arg(otherVertex / (na + 1))
                            .arg(error));
        if (badVertex >= 0)
            return fail(Text("Bank-pair midline cells fold at station %1 (a tight bend or a sharp "
                             "bank corner); reduce the aspect or the cells across, or use aspect 0 "
                             "for the station-union rule: %2")
                            .arg(badVertex / (na + 1))
                            .arg(error));
        return fail(Text("Bank-pair patch is invalid: %1").arg(error));
    }

    if (shaping) {
        BankPairShaping report;
        report.stations = ns;
        report.turnLimited = turnLimited_;
        report.deviationLimited = deviationLimited_;
        double widthIntegral = 0;
        for (int k = 1; k < samples_.size(); ++k)
            widthIntegral += 0.5 * (samples_[k - 1].w + samples_[k].w) *
                             (samples_[k].s - samples_[k - 1].s);
        report.requestedAlong = p_.aspect * (widthIntegral / samples_.last().s) / na;
        report.shortestAlong = std::numeric_limits<double>::infinity();
        for (int i = 1; i < ns; ++i) {
            report.shortestAlong =
                std::min(report.shortestAlong, stations_[i].s - stations_[i - 1].s);
            report.largestTurnDegrees = std::max(
                report.largestTurnDegrees, angleDegrees(stations_[i - 1].t, stations_[i].t));
        }
        const auto length = [&](int u, int v) {
            const Point2 d = pm.xy[v] - pm.xy[u];
            return std::hypot(d.x(), d.y());
        };
        double aspectSum = 0;
        for (int i = 0; i + 1 < ns; ++i)
            for (int j = 0; j < na; ++j) {
                const double along = 0.5 * (length(vertex(i, j), vertex(i + 1, j)) +
                                            length(vertex(i, j + 1), vertex(i + 1, j + 1)));
                const double across = 0.5 * (length(vertex(i, j), vertex(i, j + 1)) +
                                             length(vertex(i + 1, j), vertex(i + 1, j + 1)));
                const double longer = std::max(along, across), shorter = std::min(along, across);
                aspectSum += shorter > 0 ? longer / shorter : 0.0;
            }
        report.meanAspect = aspectSum / double((ns - 1) * na);
        *shaping = report;
    }
    return pm;
}

} // namespace

/**
 * @brief Build a conforming strip between two finite simple disjoint open banks.
 * @param[in] p Borrowed bank arrays/across/along/tag, unchanged. across>=1, finite nonnegative
 * along; each bank >=2 finite nonduplicate consecutive points and not explicitly closed. Common
 * XY units. A positive aspect selects midline stations (MidlineCorridor); along must then be 0.
 * @param[out] err Optional borrowed diagnostic, set on failure, not retained; success clearing
 * is stated below.
 * @param[out] shaping Optional borrowed report, zero-filled at entry and filled on success for
 * midline stations (aspect > 0); it stays zero for the station-union rule and on failure.
 * @return Owned XY-only patch with local-index CCW quads/boundary and copied tag; empty on
 * checked failure. No elevations, source mutation, coordinate conversion, engine/file access or
 * retained inputs. Index capacity checks do not constitute a practical memory budget or
 * allocation-failure handling. err cleared at entry. Pairs ends by minimum total connection
 * length, rejects near ties, canonicalizes bank direction/order, and requires simple outline
 * including connectors. With aspect 0: unions exact normalized arc-vertex fractions so every
 * original bend survives; positive along subdivides using longer bank advance. This is
 * normalized arc correspondence, not a surveyed station match. With aspect > 0: midline stations
 * (see MidlineCorridor), whose cross lines are perpendicular to the traced midline and whose
 * bank points are the cross-line intersections, bank ends exact. Both reject unrepresentable
 * fractions/counts/points, folded cells and remote contacts. No source reordering or
 * cancellation.
 */
PatchMesh makeBankPairPatch(const BankPairPatch &p, Text *err, BankPairShaping *shaping)
{
    if (err)
        err->clear();
    if (shaping)
        *shaping = BankPairShaping();
    const auto fail = [&](const Text &message) {
        if (err)
            *err = message;
        return PatchMesh();
    };
    if (p.across < 1)
        return fail(Text("Bank-pair across count must be positive."));
    if (!std::isfinite(p.along) || p.along < 0)
        return fail(Text("Bank-pair along spacing must be finite and nonnegative."));
    if (!std::isfinite(p.aspect) || p.aspect < 0 || p.aspect > 8)
        return fail(Text("Bank-pair aspect must be finite and at most 8."));
    if (p.aspect > 0 && p.along != 0)
        return fail(Text("Bank-pair along spacing must be 0 when aspect is given."));
    if (!std::isfinite(p.maximumTurnDegrees) || !(p.maximumTurnDegrees > 0) ||
        p.maximumTurnDegrees > 90)
        return fail(Text("Bank-pair maximum turn must be finite and in (0, 90] degrees."));
    if (!std::isfinite(p.bankDeviation) || p.bankDeviation < 0)
        return fail(Text("Bank-pair bank deviation must be finite and nonnegative."));
    const std::int64_t maxStations = std::numeric_limits<int>::max() / (std::int64_t(p.across) + 1);
    if (maxStations < 2 || p.bankA.size() > maxStations || p.bankB.size() > maxStations)
        return fail(Text("Bank-pair station/across counts exceed the vertex index capacity."));
    const auto same = [](const Point2 &a, const Point2 &b) {
        return a.x() == b.x() && a.y() == b.y();
    };
    const auto less = [](const Point2 &a, const Point2 &b) {
        return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
    };
    double coordinateScale = 1;
    int bankNumber = 0;
    for (const auto *bank : {&p.bankA, &p.bankB}) {
        ++bankNumber;
        if (bank->size() < 2)
            return fail(Text("Bank %1 needs at least two vertices.").arg(bankNumber));
        for (int i = 0; i < bank->size(); ++i) {
            const auto &point = bank->at(i);
            if (!finitePt(point))
                return fail(Text("Bank %1 has a non-finite vertex at %2.").arg(bankNumber).arg(i));
            coordinateScale = std::max({coordinateScale, std::abs(point.x()), std::abs(point.y())});
            if (i > 0 && same(point, bank->at(i - 1)))
                return fail(Text("Bank %1 has duplicate consecutive vertices at %2.")
                                .arg(bankNumber)
                                .arg(i));
        }
        if (same(bank->first(), bank->last()))
            return fail(
                Text("Bank %1 is closed; two open bank lines are required.").arg(bankNumber));
    }

    Vector<Point2> bankA = p.bankA, bankB = p.bankB;
    const auto distance = [](const Point2 &a, const Point2 &b) {
        return std::hypot(a.x() - b.x(), a.y() - b.y());
    };
    // Half-sums avoid overflow when adding individually representable lengths.
    const double direct =
        0.5 * distance(bankA.first(), bankB.first()) + 0.5 * distance(bankA.last(), bankB.last());
    const double reverse =
        0.5 * distance(bankA.first(), bankB.last()) + 0.5 * distance(bankA.last(), bankB.first());
    if (!std::isfinite(direct) || !std::isfinite(reverse))
        return fail(Text("Bank endpoint connection lengths are non-finite."));
    const double pairingTolerance =
        64 * std::numeric_limits<double>::epsilon() * std::max(direct, reverse);
    if (std::abs(direct - reverse) <= pairingTolerance)
        return fail(Text(
            "Bank endpoint pairing is ambiguous; use bank lines with clearly corresponding ends."));
    if (reverse < direct)
        std::reverse(bankB.begin(), bankB.end());

    // Canonical endpoint pairs make reversed/swapped input use the same arc
    // accumulation order. This is an ordering rule, not a world-space tolerance.
    const auto orderedPair = [&](Point2 a, Point2 b) {
        if (less(b, a))
            std::swap(a, b);
        return std::make_pair(a, b);
    };
    const auto start = orderedPair(bankA.first(), bankB.first());
    const auto end = orderedPair(bankA.last(), bankB.last());
    if (less(end.first, start.first) ||
        (same(end.first, start.first) && less(end.second, start.second))) {
        std::reverse(bankA.begin(), bankA.end());
        std::reverse(bankB.begin(), bankB.end());
    }
    if (less(bankB.first(), bankA.first()))
        std::swap(bankA, bankB);

    // The bank edges and the two endpoint connectors must form one simple
    // boundary before subdivision. Reuse the indexed inclusive-contact check;
    // no all-segment or all-cell quadratic scan is introduced.
    Polygon outline;
    outline.reserve(bankA.size() + bankB.size());
    for (const auto &point : bankA)
        outline.append(point);
    for (auto it = bankB.crbegin(); it != bankB.crend(); ++it)
        outline.append(*it);
    for (int i = 0; i < outline.size(); ++i)
        if (same(outline[i], outline[(i + 1) % outline.size()]))
            return fail(Text("Bank boundaries touch at an endpoint."));
    const BoundaryIndex index(outline);
    for (int edge = 0; edge < outline.size(); ++edge) {
        const int other = index.conflict(edge);
        if (other >= 0)
            return fail(
                Text(
                    "Bank boundaries or endpoint connectors touch, overlap or intersect at segments %1 and %2.")
                    .arg(edge)
                    .arg(other));
    }
    const double boundaryArea = ringSignedArea(outline);
    if (boundaryArea == 0 || !std::isfinite(boundaryArea))
        return fail(Text("Bank boundary has zero or non-finite area."));
    const bool ccw = boundaryArea > 0;

    BankArc arcA(bankA), arcB(bankB);
    Text error = arcA.prepare(1);
    if (error.isEmpty())
        error = arcB.prepare(2);
    if (!error.isEmpty())
        return fail(error);

    if (p.aspect > 0) {
        // Midline stations: cross lines perpendicular to the traced midline, cells
        // aspect × local width / across long. The station-union rule below is not used.
        MidlineCorridor corridor(p, arcA, arcB, ccw);
        return corridor.build(maxStations, err, shaping);
    }

    // Exact fraction equality alone coalesces stations. Near fractions must
    // remain distinct to preserve both bends; unrepresentable resulting cells
    // are rejected instead of silently dropping a bank vertex.
    Vector<double> breaks;
    int a = 0, b = 0;
    while (a < arcA.fractions.size() || b < arcB.fractions.size()) {
        const double fa = a < arcA.fractions.size() ? arcA.fractions[a] : 2;
        const double fb = b < arcB.fractions.size() ? arcB.fractions[b] : 2;
        const double fraction = std::min(fa, fb);
        if (fa == fraction)
            ++a;
        if (fb == fraction)
            ++b;
        if (breaks.size() >= maxStations)
            return fail(Text("Bank-pair station union exceeds the vertex index capacity."));
        breaks.append(fraction);
    }
    Vector<int> parts;
    parts.reserve(breaks.size() - 1);
    std::int64_t stationCount = 1;
    for (int interval = 0; interval + 1 < breaks.size(); ++interval) {
        double subdivisions = 1;
        if (p.along > 0) {
            const double advance =
                (breaks[interval + 1] - breaks[interval]) * std::max(arcA.length, arcB.length);
            const double ratio = advance / p.along;
            if (!std::isfinite(ratio) || ratio > maxStations)
                return fail(
                    Text("Bank-pair along spacing exceeds station index capacity at interval %1.")
                        .arg(interval));
            const double tolerance =
                std::min(1e-6, std::max(1e-9, 8 * std::numeric_limits<double>::epsilon() *
                                                  coordinateScale / p.along));
            const double rounded = std::round(ratio);
            subdivisions =
                std::max(1.0, std::ceil(std::abs(ratio - rounded) <= tolerance ? rounded : ratio));
        }
        if (subdivisions > maxStations - stationCount)
            return fail(Text("Bank-pair station count exceeds index capacity at interval %1.")
                            .arg(interval));
        stationCount += std::int64_t(subdivisions);
        parts.append(int(subdivisions));
    }
    error = gridDimensions(int(stationCount - 1), p.across);
    if (!error.isEmpty())
        return fail(error);

    PatchMesh pm;
    pm.tag = p.tag;
    const int ns = int(stationCount), na = p.across;
    pm.xy.reserve(ns * (na + 1));
    double previousFraction = -1;
    const auto appendStation = [&](double fraction, int station) -> Text {
        if (!(fraction > previousFraction))
            return Text("Bank-pair normalized station %1 collapses at the requested spacing.")
                .arg(station);
        const Point2 aPoint = arcA.at(fraction), bPoint = arcB.at(fraction);
        for (int across = 0; across <= na; ++across) {
            // Keep both physical banks exact, including every original bend.
            const Point2 point = across == 0 ? aPoint
                                 : across == na
                                     ? bPoint
                                     : aPoint + (bPoint - aPoint) * (double(across) / na);
            if (!finitePt(point))
                return Text("Bank-pair interpolation is non-finite at station %1.").arg(station);
            pm.xy.append(point);
        }
        previousFraction = fraction;
        return {};
    };
    error = appendStation(0, 0);
    if (!error.isEmpty())
        return fail(error);
    int station = 0;
    for (int interval = 0; interval < parts.size(); ++interval) {
        const double first = breaks[interval], last = breaks[interval + 1];
        for (int part = 1; part <= parts[interval]; ++part) {
            // Preserve each original union station bit-for-bit; only interior
            // interval stations are computed by interpolation.
            const double fraction = part == parts[interval]
                                        ? last
                                        : first + (last - first) * (double(part) / parts[interval]);
            error = appendStation(fraction, ++station);
            if (!error.isEmpty())
                return fail(error);
        }
    }
    const auto vertex = [na](int i, int j) { return i * (na + 1) + j; };
    pm.quads.reserve((ns - 1) * na);
    for (int i = 0; i + 1 < ns; ++i)
        for (int j = 0; j < na; ++j) {
            MeshTriangle quad;
            quad.tag = p.tag;
            quad.v0 = vertex(i, j);
            quad.v1 = ccw ? vertex(i + 1, j) : vertex(i, j + 1);
            quad.v2 = vertex(i + 1, j + 1);
            quad.v3 = ccw ? vertex(i, j + 1) : vertex(i + 1, j);
            pm.quads.append(quad);
        }
    pm.boundarySegments.reserve(2 * (ns - 1) + 2 * na);
    for (int i = 0; i + 1 < ns; ++i) {
        pm.boundarySegments.append(std::make_pair(vertex(i, 0), vertex(i + 1, 0)));
        pm.boundarySegments.append(std::make_pair(vertex(i, na), vertex(i + 1, na)));
    }
    for (int j = 0; j < na; ++j) {
        pm.boundarySegments.append(std::make_pair(vertex(0, j), vertex(0, j + 1)));
        pm.boundarySegments.append(std::make_pair(vertex(ns - 1, j), vertex(ns - 1, j + 1)));
    }
    int badVertex = -1, otherVertex = -1;
    error = validatePatchMesh(pm, nullptr, &badVertex, &otherVertex);
    if (!error.isEmpty()) {
        if (otherVertex >= 0)
            return fail(Text("Bank-pair cells conflict near stations %1 and %2: %3")
                            .arg(badVertex / (na + 1))
                            .arg(otherVertex / (na + 1))
                            .arg(error));
        if (badVertex >= 0)
            return fail(Text("Bank-pair cell is invalid near station %1: %2")
                            .arg(badVertex / (na + 1))
                            .arg(error));
        return fail(Text("Bank-pair patch is invalid: %1").arg(error));
    }
    return pm;
}

} // namespace meshkit::plan
