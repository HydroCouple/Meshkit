// SPDX-License-Identifier: Apache-2.0
#include "meshkit/job.hpp"
#include "meshkit/cdt.hpp"
#include "operation.hpp"
#include "mixed.hpp"
#include "sourcechains.hpp"
#include "regionlimits.hpp"
#include "meshkit/constraintaudit.hpp"
#include <cstdio>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <unordered_map>
#include <unordered_set>

namespace meshkit
{
namespace
{
using namespace native_detail;
struct Retry {
    int region;
    std::string reason;
};
struct Segment {
    Point2 a, b;
    std::uint32_t owner;
};
struct Node {
    Box2 box;
    int begin = 0, end = 0, left = -1, right = -1;
};
class DomainIndex
{
    std::vector<Segment> segments;
    std::vector<Node> nodes;
    const std::vector<Path> &paths;
    Work &work;
    int build(int begin, int end)
    {
        int at = int(nodes.size());
        Box2 bounds = box(&segments[begin].a, 1); // a/b are not treated as an array.
        bounds = Box2({std::min(segments[begin].a.x(), segments[begin].b.x()),
                       std::min(segments[begin].a.y(), segments[begin].b.y())},
                      {std::max(segments[begin].a.x(), segments[begin].b.x()),
                       std::max(segments[begin].a.y(), segments[begin].b.y())});
        for (int i = begin + 1; i < end; ++i) {
            work.tick();
            const Point2 p[2] = {segments[i].a, segments[i].b};
            bounds = bounds.united(box(p, 2));
        }
        nodes.push_back({bounds, begin, end});
        if (end - begin > 8) {
            int middle = begin + (end - begin) / 2;
            const bool x = bounds.width() >= bounds.height();
            std::nth_element(segments.begin() + begin, segments.begin() + middle,
                             segments.begin() + end, [&](const Segment &a, const Segment &b) {
                                 work.tick();
                                 const double ca = x ? a.a.x() + a.b.x() : a.a.y() + a.b.y(),
                                              cb = x ? b.a.x() + b.b.x() : b.a.y() + b.b.y();
                                 return ca != cb ? ca < cb : a.owner < b.owner;
                             });
            const int left = build(begin, middle), right = build(middle, end);
            nodes[at].left = left;
            nodes[at].right = right;
        }
        return at;
    }

public:
    DomainIndex(const std::vector<Point2> &points, const std::vector<Path> &p, Work &w)
        : paths(p), work(w)
    {
        for (std::uint32_t owner = 0; owner < paths.size(); ++owner) {
            const auto &path = paths[owner];
            if (path.kind != PathKind::Outer && path.kind != PathKind::Hole)
                continue;
            for (std::size_t i = 0; i < path.vertices.size(); ++i) {
                work.tick();
                segments.push_back({points[path.vertices[i]],
                                    points[path.vertices[(i + 1) % path.vertices.size()]], owner});
            }
        }
        if (!segments.empty())
            build(0, int(segments.size()));
    }
    bool contains(Point2 p)
    {
        if (nodes.empty())
            return false;
        std::uint64_t bits = 0;
        std::unordered_set<std::uint32_t> odd;
        const Box2 ray({p.x(), p.y()}, {nodes.front().box.right(), p.y()});
        auto visit = [&](auto &&self, int at) -> void {
            work.tick();
            const auto &node = nodes[at];
            if (!meets(ray, node.box))
                return;
            if (node.left >= 0) {
                self(self, node.left);
                self(self, node.right);
                return;
            }
            for (int i = node.begin; i < node.end; ++i) {
                const auto &s = segments[i];
                if ((s.a.y() > p.y()) == (s.b.y() > p.y()))
                    continue;
                const double turn = ConstrainedDelaunay::orientExact(s.a, s.b, p);
                if ((s.b.y() > s.a.y() && turn > 0) || (s.b.y() < s.a.y() && turn < 0)) {
                    if (paths.size() <= 64)
                        bits ^= std::uint64_t(1) << s.owner;
                    else if (!odd.erase(s.owner))
                        odd.insert(s.owner);
                }
            }
        };
        visit(visit, 0);
        bool outer = false, hole = false;
        auto mark = [&](std::uint32_t i) {
            outer |= paths[i].kind == PathKind::Outer;
            hole |= paths[i].kind == PathKind::Hole;
        };
        if (paths.size() <= 64) {
            for (std::uint32_t i = 0; i < paths.size(); ++i)
                if (bits & (std::uint64_t(1) << i))
                    mark(i);
        } else
            for (auto i : odd)
                mark(i);
        return outer && !hole;
    }
};
void requireFinite(double v, const char *name, bool zero = true)
{
    if (!std::isfinite(v) || (zero ? v < 0 : v <= 0))
        fail("option", std::string("Invalid ") + name + ".");
}
// ── Conduit strips: the desktop generator's (meshgenerator.cpp 1337-1522, 2376-2720) ──
double distance2(Point2 p, Point2 a, Point2 b)
{
    const Point2 d = b - a;
    const double l = d.x() * d.x() + d.y() * d.y(),
                 t = l > 0 ? std::clamp(((p.x() - a.x()) * d.x() + (p.y() - a.y()) * d.y()) / l,
                                        0., 1.)
                           : 0.;
    const double x = a.x() + t * d.x() - p.x(), y = a.y() + t * d.y() - p.y();
    return x * x + y * y;
}
double segmentDistance2(Point2 a, Point2 b, Point2 c, Point2 d)
{
    auto side = [](Point2 o, Point2 p, Point2 q) {
        return (p.x() - o.x()) * (q.y() - o.y()) - (p.y() - o.y()) * (q.x() - o.x());
    };
    const double s1 = side(a, b, c), s2 = side(a, b, d), s3 = side(c, d, a), s4 = side(c, d, b);
    if (((s1 > 0 && s2 < 0) || (s1 < 0 && s2 > 0)) && ((s3 > 0 && s4 < 0) || (s3 < 0 && s4 > 0)))
        return 0;
    return std::min({distance2(a, c, d), distance2(b, c, d), distance2(c, a, b), distance2(d, a, b)});
}
bool inRing(const std::vector<Point2> &ring, Point2 p)
{
    bool in = false;
    for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++)
        if ((ring[i].y() > p.y()) != (ring[j].y() > p.y()) &&
            p.x() < ring[j].x() + (ring[i].x() - ring[j].x()) * (p.y() - ring[j].y()) /
                                      (ring[i].y() - ring[j].y()))
            in = !in;
    return in;
}
// Segment pieces no longer than a cell, filed under every cell their box meets.
class Bins
{
    struct Piece {
        Point2 a, b;
        int owner;
    };
    double cell;
    std::unordered_map<std::uint64_t, std::vector<Piece>> bins;
    std::int64_t at(double v) const { return std::int64_t(std::floor(v / cell)); }
    static std::uint64_t key(std::int64_t i, std::int64_t j)
    {
        return (std::uint64_t(std::uint32_t(i)) << 32) | std::uint32_t(j);
    }

public:
    explicit Bins(double c) : cell(c) {}
    void add(Point2 a, Point2 b, int owner)
    {
        const int n = 1 + int(std::min(1e6, std::hypot(b.x() - a.x(), b.y() - a.y()) / cell));
        for (int k = 0; k < n; ++k) {
            const Point2 p = a + (b - a) * (double(k) / n),
                         q = k + 1 == n ? b : a + (b - a) * (double(k + 1) / n);
            for (auto i = at(std::min(p.x(), q.x())); i <= at(std::max(p.x(), q.x())); ++i)
                for (auto j = at(std::min(p.y(), q.y())); j <= at(std::max(p.y(), q.y())); ++j)
                    bins[key(i, j)].push_back({p, q, owner});
        }
    }
    // Calls f(a, b, owner) for the pieces filed in the cells over the box until it returns true.
    template <class F> bool any(double x0, double y0, double x1, double y1, F &&f) const
    {
        for (auto i = at(x0); i <= at(x1); ++i)
            for (auto j = at(y0); j <= at(y1); ++j) {
                auto it = bins.find(key(i, j));
                if (it != bins.end())
                    for (const auto &piece : it->second)
                        if (f(piece.a, piece.b, piece.owner))
                            return true;
            }
        return false;
    }
    double nearest2(Point2 q, double r, int ignore) const
    {
        double d2 = r * r;
        any(q.x() - r, q.y() - r, q.x() + r, q.y() + r, [&](Point2 a, Point2 b, int owner) {
            if (owner != ignore)
                d2 = std::min(d2, distance2(q, a, b));
            return false;
        });
        return d2;
    }
    bool near(Point2 a, Point2 b, double clear, int ignore) const
    {
        return any(std::min(a.x(), b.x()) - clear, std::min(a.y(), b.y()) - clear,
                   std::max(a.x(), b.x()) + clear, std::max(a.y(), b.y()) + clear,
                   [&](Point2 c, Point2 d, int owner) {
                       return owner != ignore && segmentDistance2(a, b, c, d) < clear * clear;
                   });
    }
};
// A polyline vertex and the source point it is (missingIndex when interpolated).
struct Station {
    Point2 p;
    Index source;
};
double lengthOf(const std::vector<Station> &s)
{
    double l = 0;
    for (std::size_t k = 1; k < s.size(); ++k)
        l += std::hypot(s[k].p.x() - s[k - 1].p.x(), s[k].p.y() - s[k - 1].p.y());
    return l;
}
// The arc-length interval [s0, s1]; a cut exactly at a vertex starts or ends on it.
std::vector<Station> subPolyline(const std::vector<Station> &pts, double s0, double s1)
{
    std::vector<Station> out;
    double arc = 0;
    for (std::size_t k = 0; k + 1 < pts.size(); ++k) {
        const Point2 a = pts[k].p, b = pts[k + 1].p;
        const double len = std::hypot(b.x() - a.x(), b.y() - a.y()), e0 = arc, e1 = arc + len;
        arc = e1;
        if (!(len > 0) || e1 <= s0)
            continue;
        if (e0 > s1)
            break;
        if (out.empty())
            out.push_back(s0 <= e0 ? pts[k] : Station{a + (b - a) * ((s0 - e0) / len), missingIndex});
        if (e1 < s1) {
            if (out.back().p != b)
                out.push_back(pts[k + 1]);
        } else {
            const Station q = s1 >= e1 ? pts[k + 1] : Station{a + (b - a) * ((s1 - e0) / len), missingIndex};
            if (out.back().p != q.p)
                out.push_back(q);
            break;
        }
    }
    return out;
}
// pslg::resampleMinLength: drop vertices closer than minLen to the last kept one while every dropped
// vertex stays within maxDeviation of the chord; the ends stay.
std::vector<Point2> resampleMinLength(const std::vector<Point2> &pts, double minLen,
                                      double maxDeviation)
{
    if (minLen <= 0 || pts.size() <= 2)
        return pts;
    const int n = int(pts.size());
    const double dev2 = std::max(maxDeviation, 0.) * std::max(maxDeviation, 0.);
    auto far = [&](int a, int b) {
        const double dx = pts[b].x() - pts[a].x(), dy = pts[b].y() - pts[a].y();
        return dx * dx + dy * dy >= minLen * minLen;
    };
    auto exceeder = [&](int lo, int hi) {
        for (int m = lo + 1; m < hi; ++m)
            if (distance2(pts[m], pts[lo], pts[hi]) > dev2)
                return m;
        return -1;
    };
    std::vector<int> kept{0};
    int anchor = 0;
    for (int j = 1; j < n - 1; ++j) {
        if (!far(anchor, j))
            continue;
        const int bad = exceeder(anchor, j);
        kept.push_back(bad < 0 ? j : bad);
        anchor = kept.back();
        if (bad >= 0)
            j = bad;
    }
    const int last = n - 1;
    for (int bad; (bad = exceeder(anchor, last)) > 0;)
        kept.push_back(anchor = bad);
    if (!far(anchor, last) && kept.size() >= 2) {
        double worst = 0;
        const int prev = kept[kept.size() - 2];
        for (int m = prev + 1; m < last; ++m)
            worst = std::max(worst, distance2(pts[m], pts[prev], pts[last]));
        if (worst <= dev2)
            kept.pop_back();
    }
    kept.push_back(last);
    std::vector<Point2> out;
    for (int i : kept)
        out.push_back(pts[i]);
    return out;
}
// A plain end beside its strip: outside the outline and at least half of clear from it, except
// where it meets the strip at a cap center.
bool endClearOf(const std::vector<Station> &piece, const std::vector<Point2> &outline, Point2 capA,
                Point2 capB, double clear)
{
    for (std::size_t k = 0; k + 1 < piece.size(); ++k) {
        const Point2 a0 = piece[k].p, b0 = piece[k + 1].p;
        const double len = std::hypot(b0.x() - a0.x(), b0.y() - a0.y());
        if (!(len > 0))
            continue;
        const double t = std::min(clear / len, .5);
        Point2 a = a0, b = b0;
        if (a0 == capA || a0 == capB)
            a = a0 + (b0 - a0) * t;
        if (b0 == capA || b0 == capB)
            b = b0 + (a0 - b0) * t;
        if (inRing(outline, (a + b) / 2.))
            return false;
        for (std::size_t e = 0; e < outline.size(); ++e)
            if (segmentDistance2(a, b, outline[e], outline[(e + 1) % outline.size()]) <
                .25 * clear * clear)
                return false;
    }
    return true;
}
// The desktop's Steiner points: points on no path, or with a marker.
std::vector<Point2> nodesOf(const JobRequest &r)
{
    std::vector<bool> onPath(r.points.size(), false);
    for (const auto &path : r.paths)
        for (auto v : path.vertices)
            onPath[v] = true;
    std::vector<Point2> nodes;
    for (std::size_t i = 0; i < r.points.size(); ++i)
        if (!onPath[i] || (!r.pointMarkers.empty() && r.pointMarkers[i]))
            nodes.push_back(r.points[i]);
    return nodes;
}
// The desktop's floor size hMin, shared by the conduit strips and the terrain lines: the minimum
// target, else a quarter of the smallest target size (the size bound / stripSizeScale) at a
// constraint vertex or node (at most 20 000 sampled), else of maximumSize / stripSizeScale, else 1.
double floorSize(const JobRequest &r, const std::vector<Point2> &nodes,
                 const std::function<double(const Box2 &)> &maximumSize)
{
    const auto &o = r.options;
    if (o.minimumTarget > 0)
        return o.minimumTarget;
    auto hAt = [&](Point2 q) {
        const double h = maximumSize({q, q});
        return h > 0 ? h / o.stripSizeScale : 0.;
    };
    double hs = std::numeric_limits<double>::infinity();
    int sampled = 0;
    for (const auto &path : r.paths)
        for (auto v : path.vertices)
            if (sampled++ <= 20000 && hAt(r.points[v]) > 0)
                hs = std::min(hs, hAt(r.points[v]));
    for (auto q : nodes)
        if (hAt(q) > 0)
            hs = std::min(hs, hAt(q));
    if (!std::isfinite(hs))
        hs = o.maximumSize > 0 ? o.maximumSize / o.stripSizeScale : 1;
    return .25 * hs;
}
// The desktop's StripChecker::misfit: why a strip ring does not fit, or empty. Its corners lie in
// the domain, its edges are hMin clear of the checker's pieces not owned by `ignore`, and no node,
// other constraint (owner other than `ignore` and -3, the strip rings) or strip ring lies inside.
// Ten significant digits, enough to tell state-plane coordinates apart in a message.
static std::string formatNumber(double v)
{
    char text[32];
    std::snprintf(text, sizeof text, "%.10g", v);
    return text;
}
static std::string formatPoint(Point2 p)
{
    return "(" + formatNumber(p.x()) + ", " + formatNumber(p.y()) + ")";
}
std::string stripMisfit(const std::vector<Point2> &ring, int ignore, DomainIndex &domain,
                        const Bins &checker, const std::vector<Point2> &nodes,
                        const std::vector<std::vector<Point2>> &rings, double hMin)
{
    for (auto q : ring)
        if (!domain.contains(q))
            return "it reaches the edge of the meshing domain or a hole (keep it inside, a "
                   "minimum cell size away)";
    for (std::size_t k = 0; k < ring.size(); ++k)
        if (checker.near(ring[k], ring[(k + 1) % ring.size()], hMin, ignore))
            return "it crosses or crowds another constraint or strip (keep a minimum cell "
                   "size apart)";
    double x0 = ring[0].x(), y0 = ring[0].y(), x1 = x0, y1 = y0;
    for (auto q : ring) {
        x0 = std::min(x0, q.x());
        x1 = std::max(x1, q.x());
        y0 = std::min(y0, q.y());
        y1 = std::max(y1, q.y());
    }
    auto inBox = [&](Point2 q) {
        return q.x() >= x0 && q.x() <= x1 && q.y() >= y0 && q.y() <= y1;
    };
    for (auto q : nodes)
        if (inBox(q) && inRing(ring, q))
            return "a node lies inside it";
    if (checker.any(x0, y0, x1, y1, [&](Point2 a, Point2 b, int owner) {
            return owner != ignore && owner != -3 &&
                   ((inBox(a) && inRing(ring, a)) || (inBox(b) && inRing(ring, b)));
        }))
        return "another constraint lies inside it";
    for (const auto &other : rings)
        if (inRing(ring, other.front()) || inRing(other, ring.front()))
            return "it overlaps another strip";
    return {};
}
struct PlacedStrips {
    JobRequest request; // The caller's, strip runs replaced by their plain ends.
    std::vector<plan::PatchDecision> decisions;
    std::size_t firstPatch = 0;          // Index of the first strip in request.fixedPatches.
    std::vector<std::size_t> runOfPatch; // Candidate run of each strip patch.
};
// `regionPatches`, PatchRouting::Legacy's region patches (placed before the strips, as the
// desktop's), join the strip rings of the checker.
PlacedStrips placeConduitStrips(const JobRequest &r,
                                const std::function<double(const Box2 &)> &maximumSize,
                                const std::vector<Point2> &nodes, double hMin,
                                const plan::PatchLimits &limits,
                                const std::set<std::size_t> &leaked,
                                const std::vector<plan::PatchMesh> &regionPatches, Work &work)
{
    constexpr double kStripMaxTurnDeg = 45;
    const auto &o = r.options;
    if (r.stripWidths.size() != r.paths.size())
        fail("strip_width", "Strip widths must be empty or one per path.");
    for (std::size_t i = 0; i < r.paths.size(); ++i) {
        const double w = r.stripWidths[i];
        if (!std::isfinite(w) || w < 0 ||
            (w > 0 && (r.paths[i].kind != PathKind::Line || r.paths[i].closed)))
            fail("strip_width", "A strip width must be finite, >= 0 and only on an open line.");
        if (w > 0 && o.cells == CellPlan::Triangles)
            fail("strip_width", "Conduit strips are quads: they need CellPlan::AutomaticMixed.");
    }
    const double scale = o.stripSizeScale, aspect = o.stripAspect;
    // A strip cell may be aspect times as long as wide; its length is also bounded by the size
    // along the line (hLine below) and audited against aspect times the size bound.
    plan::PatchLimits stripLimits = limits;
    stripLimits.lengthFactor = aspect;
    auto hAt = [&](double x, double y) {
        const double h = maximumSize({{x, y}, {x, y}});
        return h > 0 ? h / scale : 0.;
    };
    auto hClamped = [&](double x, double y) {
        const double h = hAt(x, y);
        return h > 0 ? std::max(h, hMin) : h;
    };
    // Candidate runs: each strip line cut where it turns by more than 45 degrees.
    struct Run {
        std::size_t path;
        std::vector<Station> stations;
        double width;
    };
    std::vector<Run> runs;
    for (std::size_t i = 0; i < r.paths.size(); ++i) {
        if (!(r.stripWidths[i] > 0))
            continue;
        std::vector<Station> pts;
        for (auto v : r.paths[i].vertices)
            pts.push_back({r.points[v], v});
        std::size_t from = 0;
        for (std::size_t k = 1; k < pts.size(); ++k) {
            bool cut = k + 1 == pts.size();
            if (!cut) {
                const Point2 u = pts[k].p - pts[k - 1].p, v = pts[k + 1].p - pts[k].p;
                cut = std::atan2(std::abs(u.x() * v.y() - u.y() * v.x()),
                                 u.x() * v.x() + u.y() * v.y()) *
                          180 / 3.141592653589793 >
                      kStripMaxTurnDeg;
            }
            if (cut) {
                runs.push_back({i, {pts.begin() + from, pts.begin() + k + 1}, r.stripWidths[i]});
                from = k;
            }
        }
    }
    // Owners: path index, then runs after the paths; -1 nodes, -3 strip rings, -4 other rings.
    const int runOwner = int(r.paths.size());
    const double cell = std::max(4 * hMin, 1e-9);
    Bins polyGrid(cell), checker(cell);
    std::vector<std::vector<Point2>> rings;
    auto addPath = [&](const std::vector<Point2> &line, bool closed, int owner) {
        for (std::size_t k = 0; k + 1 < line.size() + (closed ? 1 : 0); ++k) {
            polyGrid.add(line[k], line[(k + 1) % line.size()], owner);
            checker.add(line[k], line[(k + 1) % line.size()], owner);
        }
    };
    for (std::size_t i = 0; i < r.paths.size(); ++i) {
        if (r.stripWidths[i] > 0)
            continue;
        std::vector<Point2> line;
        for (auto v : r.paths[i].vertices)
            line.push_back(r.points[v]);
        addPath(line, closedPath(r.paths[i]), int(i));
    }
    for (std::size_t k = 0; k < runs.size(); ++k) {
        std::vector<Point2> line;
        for (const auto &s : runs[k].stations)
            line.push_back(s.p);
        addPath(line, false, runOwner + int(k));
    }
    for (const auto &region : r.quadRegions)
        addPath({region.ring.begin(), region.ring.end()}, true, -4);
    for (const auto &patch : r.fixedPatches) {
        const auto outline = plan::orderedPatchBoundary(patch);
        std::vector<Point2> ring(outline.begin(), outline.end());
        for (std::size_t k = 0; k < ring.size(); ++k) {
            polyGrid.add(ring[k], ring[(k + 1) % ring.size()], -4);
            checker.add(ring[k], ring[(k + 1) % ring.size()], -3);
        }
        rings.push_back(std::move(ring));
    }
    for (const auto &patch : regionPatches) {
        const auto outline = plan::orderedPatchBoundary(patch);
        std::vector<Point2> ring(outline.begin(), outline.end());
        for (std::size_t k = 0; k < ring.size(); ++k)
            checker.add(ring[k], ring[(k + 1) % ring.size()], -3);
        rings.push_back(std::move(ring));
    }
    for (auto q : nodes)
        polyGrid.add(q, q, -1);
    DomainIndex domain(r.points, r.paths, work);
    auto misfit = [&](const std::vector<Point2> &ring, int ignore) {
        return stripMisfit(ring, ignore, domain, checker, nodes, rings, hMin);
    };
    PlacedStrips out;
    out.request = r;
    out.request.stripWidths.clear();
    out.firstPatch = r.fixedPatches.size();
    std::vector<std::vector<std::vector<Station>>> pieces(runs.size()); // Plain ends when placed.
    for (std::size_t ri = 0; ri < runs.size(); ++ri) {
        work.check();
        const auto &run = runs[ri];
        const double w = run.width, L = lengthOf(run.stations);
        const int owner = runOwner + int(ri);
        plan::PatchMesh pm;
        plan::SweptPatch sp;
        std::vector<Point2> outline, center;
        double cut = 0;
        std::string err = "it is shorter than three widths";
        for (const double c : {w, 2 * w, 4 * w}) {
            if (!(L - 2 * c >= w))
                break;
            center.clear();
            for (const auto &s : subPolyline(run.stations, c, L - c))
                center.push_back(s.p);
            const Point2 mid = center[center.size() / 2];
            const double requested = hClamped(mid.x(), mid.y()),
                         hMid = requested > 0 ? requested : std::max(hMin, w);
            // Clearance: the distance from the centerline to the nearest other constraint,
            // searched out to min(hMid, 2w) + w / 2, at quarter steps.
            const double reach = std::min(hMid, 2 * w) + .5 * w;
            double d2 = reach * reach;
            for (std::size_t k = 0; k + 1 < center.size(); ++k)
                for (int f = 0; f <= 4; ++f)
                    d2 = std::min(d2, polyGrid.nearest2(
                                          center[k] + (center[k + 1] - center[k]) * (f / 4.),
                                          reach, owner));
            const double room = std::sqrt(d2) - .5 * w;
            // The smallest size along the centerline (quarter steps and its end).
            double hOn = std::numeric_limits<double>::infinity();
            for (std::size_t k = 0; k + 1 < center.size(); ++k)
                for (int f = 0; f < 4; ++f) {
                    const Point2 q = center[k] + (center[k + 1] - center[k]) * (f / 4.);
                    if (hClamped(q.x(), q.y()) > 0)
                        hOn = std::min(hOn, hClamped(q.x(), q.y()));
                }
            if (hClamped(center.back().x(), center.back().y()) > 0)
                hOn = std::min(hOn, hClamped(center.back().x(), center.back().y()));
            if (!std::isfinite(hOn))
                hOn = hMin;
            const double hLine = std::max(std::min(hOn, std::max(room, hMin)), 1e-12);
            sp = plan::SweptPatch();
            sp.width = w;
            // Even rows (the line on the middle one), cells no more than `aspect` times as long
            // as wide, either way.
            sp.across = std::max(2, 2 * int(std::lround(w / (2 * hMid))));
            sp.across = std::max(sp.across, 2 * int(std::ceil(w / (2 * aspect * hLine))));
            sp.along = std::min(hLine, aspect * w / sp.across);
            for (auto q : resampleMinLength(center, .5 * sp.along, .05 * w))
                sp.centreline.append(q);
            plan::Text error;
            pm = plan::makeSweptPatch(sp, &error);
            plan::Polygon ring;
            if (error.empty())
                ring = plan::orderedPatchBoundary(pm, &error);
            err = error;
            outline.assign(ring.begin(), ring.end());
            if (err.empty())
                err = misfit(outline, owner);
            if (err.empty())
                for (const auto &piece : {subPolyline(run.stations, 0, c), subPolyline(run.stations, L - c, L)})
                    if (!endClearOf(piece, outline, center.front(), center.back(), hMin)) {
                        err = "its end bends back across the strip";
                        break;
                    }
            if (err.empty()) {
                cut = c;
                break;
            }
        }
        if (err.empty() && leaked.count(ri))
            err = "ring not watertight";
        if (err.empty())
            err = plan::validate(pm);
        if (err.empty()) {
            const auto assessment = plan::assessPlannedPatch(pm, stripLimits);
            if (!assessment.ok)
                err = assessment.reason;
        }
        plan::PatchDecision d;
        const auto &path = r.paths[run.path];
        d.source = "conduit:" + std::to_string(path.id ? path.id : std::int64_t(run.path + 1));
        d.region = -1;
        d.cells = err.empty() ? pm.quads.size() : 0;
        d.reason = err.empty() ? "Preferred conduit strip accepted." : err;
        if (err.empty() && sp.along < aspect * w / sp.across * (1 - 1e-9))
            d.reason = "Preferred conduit strip accepted; cells " + formatNumber(sp.along) +
                       " long, shortened from " + formatNumber(aspect * w / sp.across) +
                       " by the size along the line.";
        d.disposition = err.empty() ? plan::PatchDisposition::Accepted : plan::PatchDisposition::Triangles;
        out.decisions.push_back(d);
        if (!err.empty())
            continue;
        const int na = sp.across, stations = int(pm.xy.size()) / (na + 1);
        plan::PatchLine line;
        line.marker = path.marker;
        for (int s = 0; s < stations; ++s)
            line.path.append(s * (na + 1) + na / 2);
        pm.lines.append(line);
        pieces[ri] = {subPolyline(run.stations, 0, cut), subPolyline(run.stations, L - cut, L)};
        for (const auto &piece : pieces[ri])
            for (std::size_t k = 0; k + 1 < piece.size(); ++k)
                checker.add(piece[k].p, piece[k + 1].p, runOwner + int(runs.size() + ri));
        for (std::size_t k = 0; k < outline.size(); ++k)
            checker.add(outline[k], outline[(k + 1) % outline.size()], -3);
        rings.push_back(outline);
        out.request.fixedPatches.push_back(std::move(pm));
        out.runOfPatch.push_back(ri);
    }
    // The expanded request: every strip line as its unplaced runs and the plain ends of its
    // placed ones; interpolated cut points become new points.
    auto &q = out.request;
    std::int64_t nextId = 0;
    for (auto id : r.pointIds)
        nextId = std::max(nextId, id);
    auto index = [&](const Station &s) {
        if (s.source != missingIndex)
            return s.source;
        q.points.push_back(s.p);
        if (!q.pointIds.empty())
            q.pointIds.push_back(++nextId);
        if (!q.pointMarkers.empty())
            q.pointMarkers.push_back(0);
        if (!q.pointElevations.empty())
            q.pointElevations.push_back(std::numeric_limits<double>::quiet_NaN());
        return Index(q.points.size() - 1);
    };
    q.paths.clear();
    for (std::size_t i = 0, ri = 0; i < r.paths.size(); ++i) {
        if (!(r.stripWidths[i] > 0)) {
            q.paths.push_back(r.paths[i]);
            continue;
        }
        for (; ri < runs.size() && runs[ri].path == i; ++ri) {
            const auto &parts = pieces[ri].empty() ? std::vector<std::vector<Station>>{runs[ri].stations} : pieces[ri];
            for (const auto &part : parts) {
                if (part.size() < 2)
                    continue;
                Path piece = r.paths[i];
                piece.vertices.clear();
                for (const auto &s : part)
                    piece.vertices.push_back(index(s));
                q.paths.push_back(std::move(piece));
            }
        }
    }
    return out;
}
// ── Terrain break lines: the desktop generator's (meshgenerator.cpp 1064-1322, 2004-2036 and
// 2722-2856) ──
double lengthOf(const std::vector<Point2> &pts)
{
    double l = 0;
    for (std::size_t k = 1; k < pts.size(); ++k)
        l += std::hypot(pts[k].x() - pts[k - 1].x(), pts[k].y() - pts[k - 1].y());
    return l;
}
// pslg::simplifyPolyline: Douglas-Peucker by distance to the chord's line, ends kept. The ranges
// are visited from an explicit stack; the kept points do not depend on the order.
std::vector<Point2> simplifyPolyline(const std::vector<Point2> &pts, double epsilon)
{
    if (epsilon <= 0 || pts.size() <= 2)
        return pts;
    const double eps2 = epsilon * epsilon;
    std::vector<char> keep(pts.size(), 0);
    keep.front() = keep.back() = 1;
    std::vector<std::pair<int, int>> ranges{{0, int(pts.size()) - 1}};
    while (!ranges.empty()) {
        const auto [start, end] = ranges.back();
        ranges.pop_back();
        if (end <= start + 1)
            continue;
        const Point2 a = pts[start], b = pts[end];
        const double dx = b.x() - a.x(), dy = b.y() - a.y(), len2 = dx * dx + dy * dy;
        double maxD2 = 0;
        int maxI = start;
        for (int i = start + 1; i < end; ++i) {
            double d2;
            if (len2 < 1e-20) {
                const double ex = pts[i].x() - a.x(), ey = pts[i].y() - a.y();
                d2 = ex * ex + ey * ey;
            } else {
                const double t = ((pts[i].x() - a.x()) * dx + (pts[i].y() - a.y()) * dy) / len2;
                const double px = a.x() + t * dx - pts[i].x(), py = a.y() + t * dy - pts[i].y();
                d2 = px * px + py * py;
            }
            if (d2 > maxD2) {
                maxD2 = d2;
                maxI = i;
            }
        }
        if (maxD2 > eps2) {
            keep[maxI] = 1;
            ranges.push_back({start, maxI});
            ranges.push_back({maxI, end});
        }
    }
    std::vector<Point2> out;
    for (std::size_t i = 0; i < pts.size(); ++i)
        if (keep[i])
            out.push_back(pts[i]);
    return out;
}
// pslg::simplifyRing: the ring (closing point repeated) simplified as the open sequence.
std::vector<Point2> simplifyRing(const std::vector<Point2> &ring, double epsilon)
{
    if (epsilon <= 0 || ring.size() < 4)
        return ring;
    const bool closed = ring.front() == ring.back();
    const std::vector<Point2> open(ring.begin(), ring.end() - (closed ? 1 : 0));
    if (open.size() < 3)
        return ring;
    auto out = simplifyPolyline(open, epsilon);
    if (out.size() < 3)
        return ring;
    if (closed)
        out.push_back(out.front());
    return out;
}
// pslg::resampleRingMinLength: resampleMinLength over the open sequence, then a seam shorter
// than minLen loses its last point when the point stays within maxDeviation of the new seam.
std::vector<Point2> resampleRingMinLength(const std::vector<Point2> &ring, double minLen,
                                          double maxDeviation)
{
    if (minLen <= 0 || ring.size() < 4)
        return ring;
    const bool closed = ring.front() == ring.back();
    const std::vector<Point2> open(ring.begin(), ring.end() - (closed ? 1 : 0));
    if (open.size() < 3)
        return ring;
    auto out = resampleMinLength(open, minLen, maxDeviation);
    if (out.size() < 3)
        return ring;
    const double dx = out.front().x() - out.back().x(), dy = out.front().y() - out.back().y();
    if (dx * dx + dy * dy < minLen * minLen && out.size() > 3 &&
        std::sqrt(distance2(out.back(), out[out.size() - 2], out.front())) <=
            std::max(maxDeviation, 0.))
        out.pop_back();
    if (closed)
        out.push_back(out.front());
    return out;
}
// polylineSelfNear: two nonadjacent segments within r (a ring's last and first are adjacent).
bool selfNear(const std::vector<Point2> &pts, bool closed, double r, Work &work)
{
    const int n = int(pts.size()), edges = closed ? n : n - 1;
    if (edges < 3)
        return false;
    for (int i = 0; i < edges; ++i) {
        work.tick(edges);
        for (int j = i + 2; j < edges; ++j) {
            if (closed && i == 0 && j == edges - 1)
                continue;
            const Point2 a = pts[i], b = pts[(i + 1) % n], c = pts[j], d = pts[(j + 1) % n];
            if (std::max(a.x(), b.x()) + r < std::min(c.x(), d.x()) ||
                std::max(c.x(), d.x()) + r < std::min(a.x(), b.x()) ||
                std::max(a.y(), b.y()) + r < std::min(c.y(), d.y()) ||
                std::max(c.y(), d.y()) + r < std::min(a.y(), b.y()))
                continue;
            if (segmentDistance2(a, b, c, d) < r * r)
                return true;
        }
    }
    return false;
}
struct TerrainPiece {
    std::vector<Point2> points; // A ring's first point is not repeated.
    bool closed = false;
};
// prepareTerrainLines: r.terrainLines, longest first, cut back to the points at least
// D = hMin + 2s + 2dev from r's paths, quad region rings, the patches' boundaries, nodes and the
// pieces already kept (s the line's largest spacing, dev = max(hMin / 4, 0.75 s)) and, with
// patchClearance, three quarters of an edge from each patch boundary edge (the desktop's strip
// edges, of every strip and patch; its preview leaves them out); runs starting outside the domain
// or inside a patch are dropped; then simplified within dev, points closer than hMin dropped,
// split where they fold back, and kept when at least minimumTerrainLineLength (else 4 hMin) long
// and hMin / 4 clear of everything and of themselves. keptLines receives the number of lines with
// a piece.
std::vector<TerrainPiece> prepareTerrainLines(const JobRequest &r,
                                              const std::vector<plan::PatchMesh> &patches,
                                              const std::vector<Point2> &nodes, double hMin,
                                              bool patchClearance, Work &work,
                                              std::size_t *keptLines = nullptr)
{
    std::vector<TerrainPiece> out;
    const auto &lines = r.terrainLines;
    if (keptLines)
        *keptLines = 0;
    if (lines.empty() || !(hMin > 0))
        return out;
    // Spacing per line: one sparse line must not widen every other line's cut-back.
    std::vector<double> lineSeg(lines.size(), 0.);
    for (std::size_t i = 0; i < lines.size(); ++i)
        for (std::size_t k = 1; k < lines[i].size(); ++k) {
            work.tick();
            const double d = std::hypot(lines[i][k].x() - lines[i][k - 1].x(),
                                        lines[i][k].y() - lines[i][k - 1].y());
            if (std::isfinite(d))
                lineSeg[i] = std::max(lineSeg[i], d);
        }
    auto sorted = lineSeg;
    std::sort(sorted.begin(), sorted.end());
    const double typical = sorted[sorted.size() / 2] > 0 ? sorted[sorted.size() / 2] : hMin;
    const double minLen = r.options.minimumTerrainLineLength > 0
                              ? r.options.minimumTerrainLineLength
                              : 4 * hMin;
    const double clear = .25 * hMin;
    // Owner 0 for every obstacle; -1 ignores none.
    Bins grid(hMin + 2 * typical + 2 * std::max(.25 * hMin, .75 * typical));
    auto addLine = [&](const std::vector<Point2> &line, bool closed) {
        for (std::size_t k = 0; k + 1 < line.size() + (closed ? 1 : 0); ++k)
            grid.add(line[k], line[(k + 1) % line.size()], 0);
    };
    for (const auto &path : r.paths) {
        std::vector<Point2> line;
        for (auto v : path.vertices)
            line.push_back(r.points[v]);
        addLine(line, closedPath(path));
    }
    for (const auto &region : r.quadRegions) {
        if (region.isBackground || region.automaticCandidate || region.ring.size() < 3)
            continue;
        addLine({region.ring.begin(), region.ring.end()}, true);
        for (const auto &hole : region.holes)
            addLine({hole.begin(), hole.end()}, true);
    }
    struct ClearEdge {
        Point2 a, b;
        double clear;
    };
    std::vector<ClearEdge> stripEdges;
    std::vector<std::vector<Point2>> patchRings;
    std::vector<Box2> patchBoxes;
    for (const auto &patch : patches) {
        for (const auto &seg : patch.boundarySegments) {
            if (seg.first < 0 || seg.first >= int(patch.xy.size()) || seg.second < 0 ||
                seg.second >= int(patch.xy.size()))
                continue;
            const Point2 a = patch.xy[seg.first], b = patch.xy[seg.second];
            grid.add(a, b, 0);
            if (patchClearance)
                stripEdges.push_back({a, b, .75 * std::hypot(b.x() - a.x(), b.y() - a.y())});
        }
        const auto ring = plan::orderedPatchBoundary(patch);
        if (ring.size() >= 3) {
            patchRings.emplace_back(ring.begin(), ring.end());
            patchBoxes.push_back(ring.boundingRect());
        }
    }
    for (auto q : nodes)
        grid.add(q, q, 0);
    // Lines keep three quarters of an edge away from each strip edge: a line closer than that
    // would leave triangles too small for the strip's fixed edge beside it.
    double stripMax = 0;
    for (const auto &e : stripEdges)
        stripMax = std::max(stripMax, e.clear);
    Bins strips(std::max(stripMax, hMin));
    for (std::size_t i = 0; i < stripEdges.size(); ++i)
        strips.add(stripEdges[i].a, stripEdges[i].b, int(i));
    auto nearStrip = [&](Point2 q) {
        return stripMax > 0 && strips.any(q.x() - stripMax, q.y() - stripMax, q.x() + stripMax,
                                          q.y() + stripMax, [&](Point2 a, Point2 b, int owner) {
                                              const double c = stripEdges[owner].clear;
                                              return distance2(q, a, b) < c * c;
                                          });
    };
    DomainIndex domain(r.points, r.paths, work);
    auto insideDomain = [&](Point2 q) {
        if (!domain.contains(q))
            return false;
        for (std::size_t i = 0; i < patchRings.size(); ++i)
            if (patchBoxes[i].contains(q) && inRing(patchRings[i], q))
                return false;
        return true;
    };
    std::vector<std::size_t> order(lines.size());
    std::vector<double> length(lines.size());
    for (std::size_t i = 0; i < lines.size(); ++i) {
        order[i] = i;
        length[i] = lengthOf(lines[i]);
    }
    std::stable_sort(order.begin(), order.end(),
                     [&](std::size_t a, std::size_t b) { return length[a] > length[b]; });
    // An interior angle under 30 degrees: the line folds back there.
    auto foldsAt = [](Point2 a, Point2 b, Point2 c) {
        const Point2 u = a - b, v = c - b;
        const double lu = std::hypot(u.x(), u.y()), lv = std::hypot(v.x(), v.y());
        if (!(lu > 0) || !(lv > 0))
            return false;
        return (u.x() * v.x() + u.y() * v.y()) / (lu * lv) > .8660254037844386; // cos 30°
    };
    std::vector<char> kept(lines.size(), 0);
    std::size_t current = 0;
    // A fold-free piece: kept when long enough and clear of everything else and of itself.
    auto keep = [&](const std::vector<Point2> &dd, bool closed) {
        auto path = dd;
        if (closed)
            path.push_back(path.front());
        if (lengthOf(path) < minLen)
            return;
        const std::size_t n = dd.size(), edges = closed ? n : n - 1;
        for (std::size_t k = 0; k < edges; ++k) {
            work.tick();
            if (grid.near(dd[k], dd[(k + 1) % n], clear, -1))
                return;
        }
        if (selfNear(dd, closed, clear, work))
            return;
        addLine(dd, closed);
        out.push_back({dd, closed});
        kept[current] = 1;
    };
    // The desktop's accept(): a fold-back splits the piece into its legs, the first kept or not
    // before the second (which then fails the clearance test against the first); a folding ring
    // is dropped. A loop here where the desktop recurses on the second leg.
    auto accept = [&](std::vector<Point2> pts, bool closed) {
        for (;;) {
            std::vector<Point2> dd;
            for (auto q : pts)
                if (dd.empty() || dd.back() != q)
                    dd.push_back(q);
            if (closed && dd.size() > 1 && dd.front() == dd.back())
                dd.pop_back();
            if (dd.size() < (closed ? 3u : 2u))
                return;
            const std::size_t n = dd.size();
            std::size_t fold = n;
            for (std::size_t k = closed ? 0 : 1; fold == n && k < (closed ? n : n - 1); ++k)
                if (foldsAt(dd[(k + n - 1) % n], dd[k], dd[(k + 1) % n]))
                    fold = k;
            if (fold == n) {
                keep(dd, closed);
                return;
            }
            if (closed)
                return;
            keep({dd.begin(), dd.begin() + fold + 1}, false);
            pts.assign(dd.begin() + fold, dd.end());
        }
    };
    for (auto li : order) {
        work.check();
        current = li;
        if (!(lineSeg[li] > 0))
            continue;
        const double dev = std::max(.25 * hMin, .75 * lineSeg[li]),
                     D = hMin + 2 * lineSeg[li] + 2 * dev;
        std::vector<Point2> pts;
        for (auto q : lines[li])
            if (finite(q) && (pts.empty() || pts.back() != q))
                pts.push_back(q);
        const bool closed = pts.size() >= 4 && pts.front() == pts.back();
        if (closed)
            pts.pop_back();
        if (pts.size() < 2)
            continue;
        const std::size_t n = pts.size();
        std::vector<char> blocked(n, 0);
        std::size_t firstBlocked = n;
        for (std::size_t k = 0; k < n; ++k) {
            work.tick();
            blocked[k] = grid.nearest2(pts[k], D, -1) < D * D || nearStrip(pts[k]);
            if (blocked[k] && firstBlocked == n)
                firstBlocked = k;
        }
        if (closed && firstBlocked == n) {
            if (!insideDomain(pts.front()))
                continue;
            auto ring = pts;
            ring.push_back(ring.front());
            ring = simplifyRing(ring, dev);
            ring = resampleRingMinLength(ring, hMin, dev);
            accept(ring, true);
            continue;
        }
        // Open runs; a closed chain is rotated to start on a blocked point so no run wraps.
        std::vector<Point2> seq;
        std::vector<char> seqBlocked;
        if (closed)
            for (std::size_t k = 0; k < n; ++k) {
                seq.push_back(pts[(firstBlocked + k) % n]);
                seqBlocked.push_back(blocked[(firstBlocked + k) % n]);
            }
        else {
            seq = pts;
            seqBlocked = blocked;
        }
        for (std::size_t k = 0; k < seq.size();) {
            if (seqBlocked[k]) {
                ++k;
                continue;
            }
            std::vector<Point2> run;
            while (k < seq.size() && !seqBlocked[k])
                run.push_back(seq[k++]);
            if (run.size() < 2 || !insideDomain(run.front()))
                continue;
            run = simplifyPolyline(run, dev);
            run = resampleMinLength(run, hMin, dev);
            accept(run, false);
        }
    }
    if (keptLines)
        *keptLines = std::size_t(std::count(kept.begin(), kept.end(), 1));
    return out;
}
// ── Streets and ditches: the desktop generator's facing break-line pairs (breaklinestrips.cpp
// findFacingPairs, and meshgenerator.cpp 2741-2848) ──
// Qt's QRectF(a, b).normalized() sides, with its arithmetic.
struct FacingBox {
    double left, top, right, bottom;
};
FacingBox facingBox(Point2 a, Point2 b)
{
    double x = a.x(), y = a.y(), w = b.x() - a.x(), h = b.y() - a.y();
    if (w < 0) {
        x += w;
        w = -w;
    }
    if (h < 0) {
        y += h;
        h = -h;
    }
    return {x, y, x + w, y + h};
}
// breaklinestrips.cpp SegIndex: each segment filed under every cell its box meets; visit() calls f
// once per segment filed in the cells over a box, rows then columns, a cell in filing order.
class FacingIndex
{
    double cell;
    std::unordered_map<std::uint64_t, std::vector<int>> cells;
    std::vector<std::uint32_t> stamp;
    std::uint32_t tick = 0;
    std::int64_t at(double v) const { return std::int64_t(std::floor(v / cell)); }
    static std::uint64_t key(std::int64_t i, std::int64_t j)
    {
        return (std::uint64_t(std::uint32_t(i)) << 32) | std::uint32_t(j);
    }

public:
    FacingIndex(const std::vector<std::pair<Point2, Point2>> &segments, double c)
        : cell(c > 0 ? c : 1), stamp(segments.size(), 0)
    {
        for (std::size_t i = 0; i < segments.size(); ++i) {
            const auto b = facingBox(segments[i].first, segments[i].second);
            for (auto y = at(b.top); y <= at(b.bottom); ++y)
                for (auto x = at(b.left); x <= at(b.right); ++x)
                    cells[key(x, y)].push_back(int(i));
        }
    }
    template <class F> void visit(const FacingBox &b, F &&f)
    {
        ++tick;
        for (auto y = at(b.top); y <= at(b.bottom); ++y)
            for (auto x = at(b.left); x <= at(b.right); ++x) {
                const auto it = cells.find(key(x, y));
                if (it == cells.end())
                    continue;
                for (int i : it->second) {
                    if (stamp[i] == tick)
                        continue;
                    stamp[i] = tick;
                    f(i);
                }
            }
    }
};
// Qt's QPointF ==: each coordinate equal to 12 significant digits (to 1e-12 next to zero).
bool fuzzySame(Point2 a, Point2 b)
{
    auto same = [](double p, double q) {
        return p == 0 || q == 0 ? std::abs(p - q) <= 1e-12
                                : std::abs(p - q) * 1e12 <= std::min(std::abs(p), std::abs(q));
    };
    return same(a.x(), b.x()) && same(a.y(), b.y());
}
struct FacingPair {
    int lineA = -1, lineB = -1;       // Indexes of the two lines.
    std::vector<Point2> bankA, bankB; // The facing portions, each in its own line's direction.
    double width = 0;                 // Median separation.
};
// findFacingPairs with the generator's options (20 degrees, a quarter width change per station,
// four stations, a quarter separation trimmed off each end). From stations every `station` along
// each line a ray is cast both ways along the normal; the first thing it meets within maxWidth
// must be another line, within 20 degrees of parallel and at least minWidth away (an obstacle or
// the line itself blocks it). Consecutive stations meeting the same line at a steady separation,
// moving one way along it, form a run; a run at least three separations long keeps, after its
// ends are trimmed, four stations, and is lower between the lines than outside both (summed
// elevations over the stations, at least half of them sampled) is a candidate. Candidates come
// out longest first and never share a portion of a line.
std::vector<FacingPair> findFacingPairs(const std::vector<std::vector<Point2>> &lines,
                                        const std::vector<std::pair<Point2, Point2>> &obstacles,
                                        double minWidth, double maxWidth, double station,
                                        const std::function<double(double, double)> &elevationAt,
                                        Work &work)
{
    constexpr double maxAngleDeg = 20, widthChange = .25, endTrimFraction = .25;
    constexpr int minStations = 4;
    std::vector<FacingPair> out;
    if (!(minWidth > 0) || !(maxWidth > minWidth) || !(station > 0))
        return out;
    struct Seg {
        Point2 a, b;
        int line = -1;  // -1 for an obstacle.
        int index = -1; // Segment index within its line.
        double s0 = 0;  // Arc length at a along the line.
        double len = 0;
    };
    auto norm = [](Point2 u) { return std::hypot(u.x(), u.y()); };
    auto cross = [](Point2 u, Point2 v) { return u.x() * v.y() - u.y() * v.x(); };
    std::vector<Seg> segs;
    std::vector<double> lineLen(lines.size(), 0.);
    // The segments of line i are [firstSeg[i], firstSeg[i + 1]).
    std::vector<std::size_t> firstSeg(lines.size() + 1, 0);
    for (std::size_t i = 0; i < lines.size(); ++i) {
        firstSeg[i] = segs.size();
        double arc = 0;
        for (std::size_t k = 0; k + 1 < lines[i].size(); ++k) {
            Seg s;
            s.a = lines[i][k];
            s.b = lines[i][k + 1];
            s.line = int(i);
            s.index = int(k);
            s.s0 = arc;
            s.len = norm(s.b - s.a);
            arc += s.len;
            if (s.len > 0)
                segs.push_back(s);
        }
        lineLen[i] = arc;
    }
    firstSeg[lines.size()] = segs.size();
    for (const auto &o : obstacles) {
        Seg s;
        s.a = o.first;
        s.b = o.second;
        s.len = norm(s.b - s.a);
        segs.push_back(s);
    }
    std::vector<std::pair<Point2, Point2>> ends;
    for (const auto &s : segs)
        ends.push_back({s.a, s.b});
    FacingIndex index(ends, .5 * maxWidth);
    const double sinMax = std::sin(maxAngleDeg * 3.141592653589793 / 180);
    struct Station {
        Point2 p, t;
        double s = 0;
        std::size_t seg = 0;
    };
    struct Hit {
        bool ok = false;
        int line = -1;
        double dist = 0, sB = 0;
        Point2 q;
    };
    auto cast = [&](const Station &st, Point2 dir, int self) {
        Hit hit;
        const Point2 end = st.p + dir * maxWidth;
        double best = std::numeric_limits<double>::infinity(), bestU = 0;
        int bestSeg = -1;
        index.visit(facingBox(st.p, end), [&](int i) {
            work.tick();
            const Seg &S = segs[i];
            if (S.line == self && std::abs(S.index - segs[st.seg].index) <= 1)
                return;
            const Point2 e = S.b - S.a;
            const double den = cross(dir, e);
            if (std::abs(den) < 1e-12 * S.len)
                return;
            const double t = cross(S.a - st.p, e) / den;
            const double u = cross(S.a - st.p, dir) / den;
            if (t > 1e-9 * maxWidth && t <= maxWidth && u >= 0 && u <= 1 && t < best) {
                best = t;
                bestSeg = i;
                bestU = u;
            }
        });
        if (bestSeg < 0)
            return hit;
        const Seg &S = segs[bestSeg];
        if (S.line < 0 || S.line == self || best < minWidth)
            return hit;
        const Point2 tb = (S.b - S.a) / S.len;
        if (std::abs(cross(st.t, tb)) > sinMax)
            return hit;
        hit.ok = true;
        hit.line = S.line;
        hit.dist = best;
        hit.sB = S.s0 + bestU * S.len;
        hit.q = st.p + dir * best;
        return hit;
    };
    struct Candidate {
        int a = -1, b = -1;
        double sA0 = 0, sA1 = 0, sB0 = 0, sB1 = 0, width = 0;
    };
    std::vector<Candidate> cands;
    for (std::size_t i = 0; i < lines.size(); ++i) {
        work.check();
        const double L = lineLen[i];
        if (L < minStations * station)
            continue;
        // Stations at the center of each step along the line.
        std::vector<Station> st;
        std::size_t seg = firstSeg[i];
        const std::size_t segEnd = firstSeg[i + 1];
        if (seg >= segEnd)
            continue;
        double segStart = 0;
        for (double s = .5 * station; s < L; s += station) {
            while (seg + 1 < segEnd && segStart + segs[seg].len < s) {
                segStart += segs[seg].len;
                ++seg;
            }
            const Seg &S = segs[seg];
            Station x;
            x.s = s;
            x.seg = seg;
            x.t = (S.b - S.a) / S.len;
            x.p = S.a + x.t * std::clamp(s - segStart, 0., S.len);
            st.push_back(x);
        }
        for (int side : {1, -1}) {
            std::vector<Hit> hits(st.size());
            for (std::size_t k = 0; k < st.size(); ++k)
                hits[k] = cast(st[k], Point2(-st[k].t.y(), st[k].t.x()) * double(side), int(i));
            int k = 0;
            const int count = int(st.size());
            while (k < count) {
                if (!hits[k].ok) {
                    ++k;
                    continue;
                }
                int e = k + 1;
                int dirB = 0;
                while (e < count && hits[e].ok && hits[e].line == hits[k].line &&
                       std::abs(hits[e].dist - hits[e - 1].dist) <=
                           widthChange * hits[e - 1].dist) {
                    const double dsB = hits[e].sB - hits[e - 1].sB;
                    const int d = dsB > 0 ? 1 : (dsB < 0 ? -1 : 0);
                    if (std::abs(dsB) > 3 * station || (dirB != 0 && d != 0 && d != dirB))
                        break;
                    if (d != 0)
                        dirB = d;
                    ++e;
                }
                const int runEnd = e;
                std::vector<double> w;
                for (int m = k; m < e; ++m)
                    w.push_back(hits[m].dist);
                std::sort(w.begin(), w.end());
                const double width = w[w.size() / 2];
                bool keep = (st[e - 1].s - st[k].s) >= 3 * width;
                // Give up the run's ends (intersections).
                const int trim = int(std::ceil(endTrimFraction * width / station));
                const int k0 = k;
                k += trim;
                e -= trim;
                const int n = e - k;
                keep = keep && n >= minStations;
                if (keep) {
                    double zMid = 0, zA = 0, zB = 0;
                    int valid = 0;
                    for (int m = k; m < e; ++m) {
                        const Point2 dir = Point2(-st[m].t.y(), st[m].t.x()) * double(side);
                        const double off = std::min(.5 * hits[m].dist, 2 * station);
                        const Point2 mid = st[m].p + dir * (.5 * hits[m].dist);
                        const Point2 outA = st[m].p - dir * off, outB = hits[m].q + dir * off;
                        const double a = elevationAt(mid.x(), mid.y());
                        const double b = elevationAt(outA.x(), outA.y());
                        const double c = elevationAt(outB.x(), outB.y());
                        if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c))
                            continue;
                        zMid += a;
                        zA += b;
                        zB += c;
                        ++valid;
                    }
                    keep = 2 * valid >= n && zMid < zA && zMid < zB;
                }
                if (keep) {
                    Candidate c;
                    c.a = int(i);
                    c.b = hits[k].line;
                    c.sA0 = st[k].s;
                    c.sA1 = st[e - 1].s;
                    c.sB0 = std::min(hits[k].sB, hits[e - 1].sB);
                    c.sB1 = std::max(hits[k].sB, hits[e - 1].sB);
                    c.width = width;
                    cands.push_back(c);
                }
                k = std::max(runEnd, k0 + 1);
            }
        }
    }
    std::stable_sort(cands.begin(), cands.end(), [](const Candidate &x, const Candidate &y) {
        return (x.sA1 - x.sA0) > (y.sA1 - y.sA0);
    });
    // breaklinestrips.cpp subPolyline: the portion between arc lengths s0 < s1, both ends
    // interpolated, a point equal (as Qt compares) to the last one skipped.
    auto portion = [&](const std::vector<Point2> &pts, double s0, double s1) {
        std::vector<Point2> piece;
        double arc = 0;
        for (std::size_t k = 0; k + 1 < pts.size(); ++k) {
            const double len = norm(pts[k + 1] - pts[k]);
            const double e0 = arc, e1 = arc + len;
            arc = e1;
            if (!(len > 0) || e1 < s0)
                continue;
            if (e0 > s1)
                break;
            if (piece.empty())
                piece.push_back(pts[k] + (pts[k + 1] - pts[k]) * (std::max(0., s0 - e0) / len));
            if (e1 < s1) {
                if (!fuzzySame(piece.back(), pts[k + 1]))
                    piece.push_back(pts[k + 1]);
            } else {
                const Point2 q = pts[k] + (pts[k + 1] - pts[k]) * ((s1 - e0) / len);
                if (!fuzzySame(piece.back(), q))
                    piece.push_back(q);
                break;
            }
        }
        return piece;
    };
    std::vector<std::vector<std::pair<double, double>>> used(lines.size());
    auto overlaps = [](const std::vector<std::pair<double, double>> &intervals, double s0,
                       double s1) {
        for (const auto &u : intervals)
            if (s0 < u.second && u.first < s1)
                return true;
        return false;
    };
    for (const auto &c : cands) {
        if (overlaps(used[c.a], c.sA0, c.sA1) || overlaps(used[c.b], c.sB0, c.sB1))
            continue;
        FacingPair fp;
        fp.lineA = c.a;
        fp.lineB = c.b;
        fp.bankA = portion(lines[c.a], c.sA0, c.sA1);
        fp.bankB = portion(lines[c.b], c.sB0, c.sB1);
        fp.width = c.width;
        if (fp.bankA.size() < 2 || fp.bankB.size() < 2)
            continue;
        used[c.a].push_back({c.sA0, c.sA1});
        used[c.b].push_back({c.sB0, c.sB1});
        out.push_back(std::move(fp));
    }
    return out;
}
// The desktop's patchKey: a patch's identity across attempts, its outline centroid quantized to
// a millionth of the floor size.
using PatchKey = std::pair<std::int64_t, std::int64_t>;
PatchKey patchKey(const std::vector<Point2> &outline, double hMin)
{
    double cx = 0, cy = 0;
    for (auto q : outline) {
        cx += q.x();
        cy += q.y();
    }
    const double n = double(std::max<std::size_t>(1, outline.size())),
                 quantum = std::max(1e-9, 1e-6 * std::max(hMin, 1e-6));
    return {std::llround(cx / n / quantum), std::llround(cy / n / quantum)};
}
// The desktop's Legacy quad regions (meshgenerator.cpp 2571-2621), before the conduit strips: each
// region (in order) whose CCW ring has exactly four corners becomes one mapped patch at its
// spacing (else the smallest size at quarter steps along its ring, at least hMin), kept when it
// fits as a conduit strip would (stripMisfit against r's paths, strip lines whole, the region
// rings, the fixed patches and the patches kept before it), its ring has not leaked and, with
// `gate` (the desktop's terrainToleranceForFootprint), no TrianglesOnly region holds a cell center
// and the patch passes those limits. One decision per region, with the desktop's messages.
LegacyRegions placeLegacyRegions(const JobRequest &r,
                                 const std::function<double(const Box2 &)> &maximumSize,
                                 const std::vector<Point2> &nodes, double hMin,
                                 const plan::PatchLimits *gate, const std::set<PatchKey> *leaked,
                                 Work &work)
{
    const auto &o = r.options;
    auto hClamped = [&](Point2 q) {
        const double bound = maximumSize({q, q}), h = bound > 0 ? bound / o.stripSizeScale : 0.;
        return h > 0 ? std::max(h, hMin) : h;
    };
    // The smallest size along a ring (quarter steps), hMin where none applies.
    auto minSizeOn = [&](const plan::Polygon &ring) {
        double h = std::numeric_limits<double>::infinity();
        for (int k = 0; k < ring.size(); ++k)
            for (int f = 0; f < 4; ++f) {
                const double hq =
                    hClamped(ring[k] + (ring[(k + 1) % ring.size()] - ring[k]) * (f / 4.));
                if (hq > 0)
                    h = std::min(h, hq);
            }
        return std::isfinite(h) ? h : hMin;
    };
    // Owners: path index, then the region rings after the paths; -3 patch rings, -4 fixed patch
    // boundaries (the desktop's patch boundary polys).
    const int regionOwner = int(r.paths.size());
    Bins checker(std::max(4 * hMin, 1e-9));
    auto add = [&](const std::vector<Point2> &line, bool closed, int owner) {
        for (std::size_t k = 0; k + 1 < line.size() + (closed ? 1 : 0); ++k)
            checker.add(line[k], line[(k + 1) % line.size()], owner);
    };
    for (std::size_t i = 0; i < r.paths.size(); ++i) {
        std::vector<Point2> line;
        for (auto v : r.paths[i].vertices)
            line.push_back(r.points[v]);
        add(line, closedPath(r.paths[i]), int(i));
    }
    std::vector<std::vector<Point2>> rings(r.quadRegions.size()), masks;
    for (std::size_t i = 0; i < r.quadRegions.size(); ++i) {
        const auto &region = r.quadRegions[i];
        rings[i] = openRing(region.ring);
        if (!region.isBackground && !region.automaticCandidate && rings[i].size() >= 3)
            add(rings[i], true, regionOwner + int(i));
        if (region.mode == plan::QuadRegionMode::TrianglesOnly)
            masks.push_back(rings[i]);
    }
    std::vector<std::vector<Point2>> patchRings;
    for (const auto &patch : r.fixedPatches) {
        for (const auto &seg : patch.boundarySegments)
            if (seg.first >= 0 && seg.first < int(patch.xy.size()) && seg.second >= 0 &&
                seg.second < int(patch.xy.size()))
                checker.add(patch.xy[seg.first], patch.xy[seg.second], -4);
        const auto outline = plan::orderedPatchBoundary(patch);
        patchRings.emplace_back(outline.begin(), outline.end());
        add(patchRings.back(), true, -3);
    }
    DomainIndex domain(r.points, r.paths, work);
    LegacyRegions out;
    for (std::size_t i = 0; i < r.quadRegions.size(); ++i) {
        work.check();
        const auto &region = r.quadRegions[i];
        plan::PatchDecision d;
        d.source = region.tag.empty() ? "region:" + std::to_string(i) : std::string(region.tag);
        d.region = int(i);
        auto decide = [&](std::string reason, plan::PatchMesh *pm = nullptr) {
            d.reason = std::move(reason);
            d.cells = pm ? pm->quads.size() : 0;
            d.disposition =
                pm ? plan::PatchDisposition::Accepted : plan::PatchDisposition::Triangles;
            out.decisions.push_back(d);
        };
        if (region.isBackground || region.automaticCandidate) {
            decide("Background and automatic candidate regions get no Legacy patch.");
            continue;
        }
        if (rings[i].size() < 3) {
            decide("region ring has fewer than 3 vertices");
            continue;
        }
        if (o.cells == CellPlan::Triangles || region.mode == plan::QuadRegionMode::TrianglesOnly) {
            decide(o.cells == CellPlan::Triangles ? "global triangles-only mode"
                                                  : "triangles requested");
            continue;
        }
        const auto ring = plan::normalizeRingCCW(plan::Polygon(rings[i]));
        plan::Vector<int> corners;
        if (plan::classifyQuadRegion(ring, &corners) != plan::QuadRegionMode::Mapped ||
            corners.size() != 4) {
            decide("not four-sided, so triangles inside (split it into four-sided pieces for "
                   "quads)");
            continue;
        }
        plan::Text error;
        auto pm = region.directionalSpacing
                      ? plan::makeMappedPatch(ring, corners, region.hAlong, region.hAcross,
                                              region.mappedAlongAngleDeg, region.tag, &error)
                      : plan::makeMappedPatch(ring, corners,
                                              region.spacing > 0 ? region.spacing : minSizeOn(ring),
                                              region.tag, &error);
        plan::Polygon boundary;
        if (error.empty())
            boundary = plan::orderedPatchBoundary(pm, &error);
        std::string err = error;
        const std::vector<Point2> outline(boundary.begin(), boundary.end());
        if (err.empty() && gate) {
            for (const auto &cell : pm.quads) {
                const Point2 center =
                    (pm.xy[cell.v0] + pm.xy[cell.v1] + pm.xy[cell.v2] + pm.xy[cell.v3]) * .25;
                for (const auto &mask : masks)
                    if (mask.size() >= 3 && inRing(mask, center))
                        err = "Local triangles-only region takes priority.";
            }
            if (err.empty()) {
                auto limits = *gate;
                if (!region.fitTerrain) {
                    limits.terrainTolerance = 0;
                    limits.terrainToleranceForFootprint = nullptr;
                }
                err = plan::assessPlannedPatch(pm, limits).reason;
            }
        }
        if (err.empty())
            err = stripMisfit(outline, regionOwner + int(i), domain, checker, nodes, patchRings,
                              hMin);
        if (!err.empty()) {
            decide("no quads: " + err);
            continue;
        }
        if (leaked && leaked->count(patchKey(outline, hMin))) {
            decide("ring not watertight");
            continue;
        }
        add(outline, true, -3);
        patchRings.push_back(outline);
        decide("Legacy mapped patch accepted.", &pm);
        out.patches.push_back(std::move(pm));
        out.regions.push_back(int(i));
    }
    return out;
}
// The desktop's streets and ditches (meshgenerator.cpp 2741-2848): facing pairs among the kept
// terrain pieces become bank-pair quad strips, longest first. The obstacles are r's constraints,
// region rings left as triangles, every patch ring and a cross 2 hMin wide at each node. A strip
// has at least two rows; its cells are no longer than the size at its middle, its banks' and caps'
// sizes and their clearance from the caller's constraints (strip lines whole, region and fixed
// patch rings, nodes) and the other pieces. One that does not fit as a conduit strip would not
// (stripMisfit, a leaked ring, the patch limits) is dropped. Placed strips are appended to
// `planned` as patches of region -2; `decisions` gets one record per pair. Returns the number
// placed.
std::size_t placeBankPairs(const JobRequest &r, const JobRequest &caller,
                           const std::vector<TerrainPiece> &pieces,
                           const std::vector<Point2> &nodes, double hMin,
                           const std::function<double(const Box2 &)> &maximumSize,
                           const std::function<double(double, double)> &elevation,
                           const plan::PatchLimits &limits, const std::set<PatchKey> *leaked,
                           PreparedPatches &planned, std::vector<plan::PatchDecision> &decisions,
                           Work &work)
{
    const auto &o = r.options;
    constexpr int kNone = std::numeric_limits<int>::min();
    auto hClamped = [&](Point2 q) {
        const double bound = maximumSize({q, q}), h = bound > 0 ? bound / o.stripSizeScale : 0.;
        return h > 0 ? std::max(h, hMin) : h;
    };
    std::vector<std::vector<Point2>> lines;
    for (const auto &piece : pieces) {
        lines.push_back(piece.points);
        if (piece.closed)
            lines.back().push_back(piece.points.front());
    }
    std::vector<std::pair<Point2, Point2>> obstacles;
    auto addObstacle = [&](const std::vector<Point2> &line, bool closed) {
        const std::size_t n = line.size(), edges = closed ? n : n - 1;
        for (std::size_t k = 0; k < edges; ++k)
            obstacles.push_back({line[k], line[(k + 1) % n]});
    };
    for (const auto &path : r.paths) {
        std::vector<Point2> line;
        for (auto v : path.vertices)
            line.push_back(r.points[v]);
        addObstacle(line, closedPath(path));
    }
    std::set<int> meshed(planned.regions.begin(), planned.regions.end());
    for (const auto &path : planned.extraPaths)
        if (!meshed.count(int(-path.id - 1))) {
            std::vector<Point2> ring;
            for (auto v : path.vertices)
                ring.push_back(planned.points[v]);
            addObstacle(ring, true);
        }
    std::vector<std::vector<Point2>> rings;
    for (const auto &patch : planned.patches) {
        const auto outline = plan::orderedPatchBoundary(patch);
        rings.emplace_back(outline.begin(), outline.end());
        addObstacle(rings.back(), true);
    }
    // A node (a manhole in the street) splits the strip around it rather than keeping the whole
    // street out: a small cross at each node blocks the rays that pass it.
    for (auto q : nodes) {
        obstacles.push_back({q - Point2(hMin, 0), q + Point2(hMin, 0)});
        obstacles.push_back({q - Point2(0, hMin), q + Point2(0, hMin)});
    }
    const double minWidth = 2 * hMin,
                 hUniform = o.maximumSize > 0 ? o.maximumSize / o.stripSizeScale : 0,
                 maxWidth = hUniform > 0 ? std::max(10 * hUniform, 4 * minWidth) : 40 * hMin;
    const auto pairs = findFacingPairs(lines, obstacles, minWidth, maxWidth, hMin, elevation, work);
    if (pairs.empty())
        return 0;
    const double cell = std::max(4 * hMin, 1e-9);
    Bins features(cell), others(cell), checker(cell);
    auto addPath = [&](const std::vector<Point2> &line, bool closed, int owner) {
        for (std::size_t k = 0; k + 1 < line.size() + (closed ? 1 : 0); ++k) {
            features.add(line[k], line[(k + 1) % line.size()], 0);
            checker.add(line[k], line[(k + 1) % line.size()], owner);
        }
    };
    for (const auto &path : caller.paths) {
        std::vector<Point2> line;
        for (auto v : path.vertices)
            line.push_back(caller.points[v]);
        addPath(line, closedPath(path), 0);
    }
    for (const auto &region : caller.quadRegions)
        if (!region.isBackground && !region.automaticCandidate && region.ring.size() >= 3)
            addPath({region.ring.begin(), region.ring.end()}, true, 0);
    for (const auto &patch : caller.fixedPatches) {
        const auto outline = plan::orderedPatchBoundary(patch);
        addPath({outline.begin(), outline.end()}, true, 0);
    }
    for (auto q : nodes)
        features.add(q, q, -1);
    for (const auto &ring : rings)
        for (std::size_t k = 0; k < ring.size(); ++k)
            checker.add(ring[k], ring[(k + 1) % ring.size()], -3);
    for (std::size_t i = 0; i < lines.size(); ++i)
        for (std::size_t k = 0; k + 1 < lines[i].size(); ++k)
            others.add(lines[i][k], lines[i][k + 1], int(i));
    DomainIndex domain(r.points, r.paths, work);
    // The smallest size along an open path (quarter steps and its end), hMin where none applies.
    auto minSizeOn = [&](const std::vector<Point2> &path) {
        double h = std::numeric_limits<double>::infinity();
        for (std::size_t k = 0; k + 1 < path.size(); ++k)
            for (int f = 0; f < 4; ++f) {
                const double hq = hClamped(path[k] + (path[k + 1] - path[k]) * (f / 4.));
                if (hq > 0)
                    h = std::min(h, hq);
            }
        const double hEnd = path.empty() ? 0. : hClamped(path.back());
        if (hEnd > 0)
            h = std::min(h, hEnd);
        return std::isfinite(h) ? h : hMin;
    };
    // The distance from a path to the nearest feature or other piece (not a or b), searched to rr.
    auto clearance = [&](const std::vector<Point2> &path, double rr, int a, int b) {
        double d2 = rr * rr;
        for (std::size_t k = 0; k + 1 < path.size(); ++k)
            for (int f = 0; f <= 4; ++f) {
                const Point2 q = path[k] + (path[k + 1] - path[k]) * (f / 4.);
                d2 = std::min(d2, features.nearest2(q, rr, kNone));
                others.any(q.x() - rr, q.y() - rr, q.x() + rr, q.y() + rr,
                           [&](Point2 c, Point2 d, int owner) {
                               if (owner != a && owner != b)
                                   d2 = std::min(d2, distance2(q, c, d));
                               return false;
                           });
            }
        return std::sqrt(d2);
    };
    std::size_t placed = 0;
    for (const auto &fp : pairs) {
        work.check();
        const Point2 mid = .5 * (fp.bankA[fp.bankA.size() / 2] + fp.bankB[fp.bankB.size() / 2]);
        const double requested = hClamped(mid),
                     hMid = requested > 0 ? requested : std::max(hMin, fp.width);
        double hBank = std::max(std::min(minSizeOn(fp.bankA), minSizeOn(fp.bankB)), 1e-12);
        hBank = std::min(hBank,
                         std::max(hMin, std::min(clearance(fp.bankA, hBank, fp.lineA, fp.lineB),
                                                 clearance(fp.bankB, hBank, fp.lineA, fp.lineB))));
        // The end caps run across the street: their pieces must fit the size there too (either
        // pairing of the bank ends).
        double hEnds = std::numeric_limits<double>::infinity();
        for (const auto &cap : {std::vector<Point2>{fp.bankA.front(), fp.bankB.front()},
                                std::vector<Point2>{fp.bankA.back(), fp.bankB.back()},
                                std::vector<Point2>{fp.bankA.front(), fp.bankB.back()},
                                std::vector<Point2>{fp.bankA.back(), fp.bankB.front()}}) {
            const double hc = minSizeOn(cap);
            hEnds = std::min({hEnds, hc, std::max(hMin, clearance(cap, hc, fp.lineA, fp.lineB))});
        }
        hEnds = std::max(hEnds, 1e-12);
        plan::BankPairPatch bp;
        bp.bankA = plan::Vector<Point2>(fp.bankA);
        bp.bankB = plan::Vector<Point2>(fp.bankB);
        // At least two rows, so the street's cross-fall shows; cells no more than stripAspect
        // times as long as wide either way.
        const double aspect = o.stripAspect;
        bp.across = std::max(2, int(std::lround(fp.width / hMid)));
        bp.across = std::max({bp.across, int(std::ceil(fp.width / hEnds)),
                              int(std::ceil(fp.width / (aspect * hBank)))});
        bp.along = std::min(hBank, aspect * fp.width / bp.across);
        const double requestedAlong = aspect * fp.width / bp.across;
        const bool midline = o.corridorStations == CorridorStations::Midline;
        if (midline) {
            // Midline stations: the cells are aspect times as long as the local width allows,
            // but no longer than the size beside the banks permits.
            bp.aspect = std::min(aspect, hBank * bp.across / fp.width);
            bp.along = 0;
        }
        plan::Text error;
        plan::BankPairShaping shaping;
        auto pm = plan::makeBankPairPatch(bp, &error, &shaping);
        plan::Polygon ring;
        if (error.empty())
            ring = plan::orderedPatchBoundary(pm, &error);
        std::string err = error;
        const std::vector<Point2> outline(ring.begin(), ring.end());
        if (err.empty())
            err = stripMisfit(outline, kNone, domain, checker, nodes, rings, hMin);
        if (err.empty() && leaked && leaked->count(patchKey(outline, hMin)))
            err = "ring not watertight";
        if (err.empty())
            err = plan::validate(pm);
        if (err.empty()) {
            plan::PatchLimits stripLimits = limits;
            stripLimits.lengthFactor = aspect;
            const auto assessment = plan::assessPlannedPatch(pm, stripLimits);
            if (!assessment.ok)
                err = assessment.reason;
        }
        plan::PatchDecision d;
        d.source = "terrain bank pair";
        d.region = -1;
        d.cells = err.empty() ? pm.quads.size() : 0;
        d.reason = err.empty() ? "Preferred bank pair accepted." : err;
        if (err.empty() && midline)
            d.reason = "Preferred bank pair accepted; midline stations: " +
                       std::to_string(shaping.stations) + ", cells " +
                       formatNumber(shaping.requestedAlong) + " long" +
                       (bp.aspect < aspect * (1 - 1e-9)
                            ? " (shortened from " + formatNumber(requestedAlong) +
                                  " by the size beside the banks)"
                            : std::string()) +
                       ", " + std::to_string(shaping.turnLimited) + " shortened by the bend rule, " +
                       std::to_string(shaping.deviationLimited) +
                       " by the bank deviation rule; largest turn " +
                       formatNumber(shaping.largestTurnDegrees) + " degrees.";
        else if (err.empty() && bp.along < requestedAlong * (1 - 1e-9))
            d.reason = "Preferred bank pair accepted; cells " + formatNumber(bp.along) +
                       " long, shortened from " + formatNumber(requestedAlong) +
                       " by the size beside the banks.";
        d.disposition = err.empty() ? plan::PatchDisposition::Accepted : plan::PatchDisposition::Triangles;
        decisions.push_back(d);
        if (!err.empty())
            continue;
        for (std::size_t k = 0; k < outline.size(); ++k)
            checker.add(outline[k], outline[(k + 1) % outline.size()], -3);
        rings.push_back(outline);
        // As preparePatches: the boundary stations become working points.
        std::vector<int> sources(pm.xy.size(), -1);
        for (auto edge : pm.boundarySegments)
            for (int v : {edge.first, edge.second})
                if (sources[v] < 0) {
                    sources[v] = int(planned.points.size());
                    planned.points.push_back(pm.xy[v]);
                }
        planned.cells += pm.quads.size();
        planned.boundarySources.push_back(std::move(sources));
        planned.patches.push_back(std::move(pm));
        planned.regions.push_back(-2);
        ++placed;
    }
    return placed;
}
// The caller's floor size and nodes, shared by the conduit strips and the terrain lines and kept
// for the expanded strip request, with the caller's request (its strip lines whole), which sizes
// the bank-pair strips, the lines it would keep (the desktop's previewTerrainBreaklines()) that
// PatchRouting::Unified protects, and PatchRouting::Legacy's region patches.
struct FloorSize {
    double h = 0;
    std::vector<Point2> nodes;
    const JobRequest *caller = nullptr;
    std::vector<std::vector<Point2>> preview;
    const LegacyRegions *legacy = nullptr;
};
// One pass of runJob() (see runPasses()): whether its final attempt publishes the Completed
// event, and for the Legacy pilot pass the terrain pieces that attempt kept (a loop closed) and
// the planning region of each of its patches.
struct Pass {
    bool final = true;
    std::vector<std::vector<Point2>> keptLines;
    std::vector<int> patchRegions;
};
// The lines the job would keep before strip and patch placement, as the desktop's
// previewTerrainBreaklines(): prepared against r at the minimum target (a loop closed), or all of
// them without one.
std::vector<std::vector<Point2>> previewLines(const JobRequest &r, Work &work)
{
    if (!(r.options.minimumTarget > 0))
        return r.terrainLines;
    std::vector<std::vector<Point2>> out;
    for (const auto &piece : prepareTerrainLines(r, r.fixedPatches, nodesOf(r),
                                                 r.options.minimumTarget, false, work)) {
        out.push_back(piece.points);
        if (piece.closed)
            out.back().push_back(piece.points.front());
    }
    return out;
}
void publishCompleted(EventChannel *events, const JobReport &report)
{
    if (!events)
        return;
    Event event;
    event.kind = EventKind::Completed;
    event.stage = "complete";
    event.status = report.status;
    event.code = report.code;
    event.message = report.message;
    event.counts = report.counts;
    event.percent = report.complete() ? 100 : -1;
    event.severity = report.complete() ? Severity::Info : Severity::Error;
    events->publish(std::move(event));
}
}

static JobResult runAttempt(const JobRequest &request, const Providers &supplied,
                            EventChannel *events, int attempt, int *retryRegion,
                            std::string *retryReason, int *leakedPatch = nullptr,
                            const FloorSize *inherited = nullptr,
                            std::set<PatchKey> *leakedPairs = nullptr, Pass *thisPass = nullptr)
{
    using namespace native_detail;
    Providers providers = supplied;
    JobResult result;
    auto &report = result.report;
    const auto start = std::chrono::steady_clock::now();
    report.resolvedOptions = request.options;
    auto publish = [&](EventKind kind, const char *stage, int percent,
                       const std::string &message = {}) {
        if (events) {
            Event event;
            event.kind = kind;
            event.stage = stage;
            event.percent = percent;
            event.message = message;
            event.counts = report.counts;
            events->publish(std::move(event));
        }
    };
    try {
        Work work(request.options.limits, providers.cancelled);
        auto record = detail::scopeExit([&] { report.work = work.used; });
        if (thisPass) {
            thisPass->keptLines.clear();
            thisPass->patchRegions.clear();
        }
        const auto &o = request.options;
        const auto &limits = o.limits;
        if (!request.metadata.unitsKnown)
            fail("units_required", "Declare physical unit scales before running a mesh job.");
        publish(EventKind::Stage, "preflight", 0);
        if (o.cells != CellPlan::Triangles && o.cells != CellPlan::AutomaticMixed)
            fail("unsupported_cell_plan", "Unknown cell plan.");
        if (o.patchRouting != PatchRouting::Unified && o.patchRouting != PatchRouting::Legacy)
            fail("option", "Unknown patch routing.");
        if (o.patchRouting == PatchRouting::Legacy)
            for (const auto &region : request.quadRegions)
                if (region.requireMapped)
                    fail("patch_routing", "Required mapped regions need unified patch routing.");
        if (request.points.size() < 3)
            fail("domain", "At least three source points and an outer path are required.");
        if (request.points.size() > limits.maxVertices ||
            request.points.size() > std::size_t(std::numeric_limits<int>::max() - 3))
            fail("vertex_limit", "Source vertex limit exceeded.", RunStatus::ResourceLimit);
        if (!request.pointIds.empty() && request.pointIds.size() != request.points.size())
            fail("id_count", "Source id count mismatch.");
        if (!request.pointElevations.empty() &&
            request.pointElevations.size() != request.points.size())
            fail("height_count", "Authored source height count mismatch.");
        if (!request.pointMarkers.empty() && request.pointMarkers.size() != request.points.size())
            fail("marker_count", "Source marker count mismatch.");
        requireFinite(o.minimumTarget, "minimum target");
        requireFinite(o.maximumSize, "maximum size");
        requireFinite(o.minimumEdge, "minimum edge");
        requireFinite(o.minimumAngleDegrees, "minimum angle");
        requireFinite(o.adjacentRatio, "adjacent ratio");
        requireFinite(o.terrainTolerance, "terrain tolerance");
        requireFinite(o.coarseningReferenceSize, "ordering reference size", false);
        requireFinite(o.latticeSpacing, "lattice spacing");
        requireFinite(o.stripSizeScale, "strip size scale", false);
        if (!std::isfinite(o.stripAspect) || o.stripAspect < 1 || o.stripAspect > 5)
            fail("option", "Strip aspect must be between 1 and 5.");
        if (!std::isfinite(o.slopeMatchDegrees) || o.slopeMatchDegrees < 0 ||
            o.slopeMatchDegrees > 45)
            fail("option", "Slope match must be between 0 and 45 degrees.");
        if (o.shapePasses < 0 || o.shapePasses > 10)
            fail("option", "Shape passes must be between 0 and 10.");
        requireFinite(o.minimumTerrainLineLength, "minimum terrain line length");
        if (!std::isfinite(o.flatElevation) || o.minimumAngleDegrees > 34 ||
            (o.adjacentRatio > 0 && o.adjacentRatio < 1) || o.coarsenPasses < 0 ||
            o.coarsenPasses > 10 || o.smoothingPasses < 0 || o.smoothingPasses > 10 ||
            o.sizingRepairPasses < 0 || o.sizingRepairPasses > 3 || !o.terrainPolicy.valid())
            fail("option", "Invalid job policy.");
        if (o.maximumSize > 0 && o.minimumTarget > o.maximumSize)
            fail("size_range", "Maximum size precedes the minimum target.");
        if (!(request.metadata.horizontalMetresPerUnit > 0) ||
            !(request.metadata.verticalMetresPerUnit > 0) ||
            !std::isfinite(request.metadata.horizontalMetresPerUnit) ||
            !std::isfinite(request.metadata.verticalMetresPerUnit))
            fail("units", "Invalid physical unit scales.");
        const double normalScale =
            request.metadata.verticalMetresPerUnit / request.metadata.horizontalMetresPerUnit;
        if (!(normalScale > 0) || !std::isfinite(normalScale))
            fail("units", "Physical normal scale is not representable.");
        std::uint64_t metadataBytes = 0;
        auto metadataText = [&](const std::string &text) {
            if (text.size() > limits.maxMetadataBytes - metadataBytes)
                fail("metadata_limit", "Job metadata exceeds its limit.", RunStatus::ResourceLimit);
            metadataBytes += text.size();
            if (!utf8(text))
                fail("utf8", "Job metadata must be UTF-8.");
        };
        metadataText(request.metadata.crs);
        metadataText(request.metadata.description);
        metadataText(providers.identity);
        if (request.labels.size() > limits.maxMetadataBytes / 4)
            fail("metadata_limit", "Too many job labels.", RunStatus::ResourceLimit);
        std::unordered_set<std::int32_t> labelIds;
        for (const auto &label : request.labels) {
            work.tick();
            metadataText(label.name);
            if (!labelIds.insert(label.id).second)
                fail("label", "Duplicate job label id.");
        }
        for (const auto &seed : request.regions) {
            work.tick();
            if (!finite(seed.point))
                fail("region_seed", "Region seed is nonfinite.");
        }
        const bool terrain = o.terrainTolerance > 0;
        if ((terrain &&
             (!providers.elevation || !providers.terrainWitness || !providers.terrainBound)) ||
            (!terrain && (o.requireTerrainCertification ||
                          o.terrainPolicy.mode == TerrainToleranceMode::TargetSize)))
            fail(
                "terrain_provider",
                "Terrain certification requires elevation, witness, bound and positive reference tolerance.");
        if (o.slopeMatchDegrees > 0 && (!terrain || !providers.terrainSlope))
            fail("terrain_provider", "Slope match needs a positive terrain tolerance and a slope "
                                     "provider (a terrain raster).");
        report.providerIdentity = providers.identity;
        work.memory(request.points.size() * 256ull);
        if (!limits.maxCells)
            fail("cell_limit", "The cell limit is zero.", RunStatus::ResourceLimit);
        std::int64_t highestId = 0;
        std::unordered_set<std::int64_t> ids;
        if (!request.pointIds.empty()) {
            ids.reserve(request.pointIds.size());
            for (auto id : request.pointIds) {
                work.tick();
                if (id <= 0 || !ids.insert(id).second)
                    fail("source_id", "Job source ids must be unique and positive.");
                highestId = std::max(highestId, id);
            }
        } else
            highestId = request.points.size();
        std::uint64_t sourceEdges = 0;
        bool hasOuter = false;
        for (const auto &path : request.paths) {
            work.tick();
            hasOuter |= path.kind == PathKind::Outer;
            if (int(path.kind) > int(PathKind::Terrain))
                fail("path_kind", "Unknown path kind.");
            if (path.vertices.size() < 2)
                fail("path_geometry", "Source path has fewer than two vertices.");
            for (auto index : path.vertices) {
                work.tick();
                if (index >= request.points.size())
                    fail("path_index", "Source path index is out of range.");
            }
            sourceEdges += path.vertices.size();
            if (sourceEdges > limits.maxEdges)
                fail("edge_limit", "Source path limit exceeded.", RunStatus::ResourceLimit);
        }
        if (!hasOuter)
            fail("domain", "An explicit outer path is required; no bounding box is inferred.");
        work.memory(request.points.size() * 256ull + sourceEdges * 128ull);
        // Input that looks like longitude and latitude (feedback on 0.3.3, 2026-12-20): every
        // point within 180 by 90, an extent of at most 10 units, and a requested cell size at
        // least that extent, which no projected domain asks for. A note, not a failure.
        {
            double x0 = request.points.front().x(), x1 = x0, y0 = request.points.front().y(),
                   y1 = y0;
            for (auto q : request.points) {
                x0 = std::min(x0, q.x());
                x1 = std::max(x1, q.x());
                y0 = std::min(y0, q.y());
                y1 = std::max(y1, q.y());
            }
            const double extent = std::max(x1 - x0, y1 - y0);
            const double size = o.maximumSize > 0 ? o.maximumSize : o.minimumTarget;
            if (x0 >= -180 && x1 <= 180 && y0 >= -90 && y1 <= 90 && extent <= 10 && size > 0 &&
                size >= extent) {
                report.warnings.push_back(
                    "The coordinates lie within 180 by 90 and span " + formatNumber(extent) +
                    " units while the requested cell size is " + formatNumber(size) +
                    ": the input looks like longitude and latitude in degrees. Project it to "
                    "metres or feet before meshing.");
                if (events) {
                    Event event;
                    event.kind = EventKind::Diagnostic;
                    event.severity = Severity::Warning;
                    event.stage = "input";
                    event.message = report.warnings.back();
                    events->publish(std::move(event));
                }
            }
        }
        for (std::size_t zi = 0; zi < request.sizeZones.size(); ++zi) {
            work.tick();
            const auto &zone = request.sizeZones[zi];
            const std::string name =
                zone.tag.empty() ? "Size zone " + std::to_string(zi) : "Size zone " + zone.tag;
            if (!std::isfinite(zone.maximumSize) || !(zone.maximumSize > 0))
                fail("size_zone", name + " needs a positive, finite maximum size.");
            auto checkRing = [&](const plan::Polygon &ring, const char *what) {
                if (ring.size() < 3)
                    fail("size_zone", name + ": " + what + " needs at least three points.");
                for (const auto &q : ring)
                    if (!std::isfinite(q.x()) || !std::isfinite(q.y()))
                        fail("size_zone", name + ": " + what + " has a non-finite point.");
            };
            checkRing(zone.ring, "the ring");
            for (const auto &hole : zone.holes)
                checkRing(hole, "a hole");
            if (o.minimumTarget > 0 && zone.maximumSize < o.minimumTarget * (1 - 1e-9))
                report.warnings.push_back(name + " asks for cells of " +
                                          formatNumber(zone.maximumSize) +
                                          ", below the minimum target " +
                                          formatNumber(o.minimumTarget) +
                                          ": the minimum target wins there.");
        }
        // The lines the job would keep, against the request as given (before strips): steps of
        // the size field, and protected from Unified patches.
        std::vector<std::vector<Point2>> preview;
        if (!inherited && !request.terrainLines.empty() &&
            (request.sizeField || o.patchRouting == PatchRouting::Unified))
            preview = previewLines(request, work);
        std::shared_ptr<plan::SizeField> sizeField;
        if (request.sizeField) {
            plan::Vector<plan::ConstraintSegment> lines;
            plan::Vector<plan::Vector<Point2>> holes;
            plan::Vector<plan::SteinerPoint> pins;
            Box2 extent;
            bool firstBounds = true;
            for (const auto &path : request.paths) {
                plan::Vector<Point2> line;
                for (auto index : path.vertices)
                    line.append(request.points[index]);
                if (path.closed || path.kind != PathKind::Line)
                    line.append(line.first());
                if (path.kind == PathKind::Outer) {
                    const auto b = plan::Polygon(line).boundingRect();
                    extent = firstBounds ? b : extent.united(b);
                    firstBounds = false;
                } else if (!request.sizeFieldFeatures || path.kind == PathKind::Terrain)
                    continue; // Terrain lines do not seed sizing (they are steps, below).
                else if (path.kind == PathKind::Hole)
                    holes.append(line);
                else
                    lines.append({line});
            }
            for (std::size_t i = 0; request.sizeFieldFeatures && i < request.points.size(); ++i)
                if (!request.pointMarkers.empty() && request.pointMarkers[i])
                    pins.append({request.points[i], request.pointMarkers[i]});
            sizeField = std::make_shared<plan::SizeField>();
            auto settings = *request.sizeField;
            settings.footprintBounds = true;
            // The lines the job will keep become mesh edges: the field does not refine around
            // their steps. As the desktop dialog (previewTerrainBreaklines()): the lines prepared
            // against the request as given, before strips, at the minimum target; all of them
            // without one.
            for (const auto &line : preview)
                settings.steps.append(plan::Vector<Point2>(line));
            // Size zones grade into the field at its gradation; the exact cap below still holds
            // a zone narrower than the field's grid.
            for (const auto &zone : request.sizeZones)
                settings.regions.append({zone.ring, zone.maximumSize, zone.holes});
            if (!sizeField->build(extent, lines, holes, pins, settings))
                fail("size_field", "Native size field could not be built.");
            const auto prior = providers.maximumSize;
            providers.maximumSize = [sizeField, prior](const Box2 &b) {
                const double a = sizeField->minimumSizeInBox(b), c = prior ? prior(b) : 0;
                return a > 0 && c > 0 ? std::min(a, c) : std::max(a, c);
            };
        }
        RegionLimits regionLimits(request.quadRegions, work), zoneLimits(request.sizeZones, work);
        auto maximumSize = [&](const Box2 &bounds) {
            double h = providers.maximumSize ? providers.maximumSize(bounds) : 0;
            if (!std::isfinite(h) || h < 0)
                fail("size_provider", "Invalid prescribed footprint size.");
            if (o.maximumSize > 0)
                h = h > 0 ? std::min(h, o.maximumSize) : o.maximumSize;
            const double local = regionLimits.minimum(bounds, work);
            if (local > 0)
                h = h > 0 ? std::min(h, local) : local;
            const double zone = zoneLimits.minimum(bounds, work);
            if (zone > 0)
                h = h > 0 ? std::min(h, zone) : zone;
            return h;
        };
        auto tolerance = [&](const Box2 &bounds) {
            const double v = o.terrainPolicy.tolerance(o.terrainTolerance, maximumSize(bounds));
            if (!(v > 0) || !std::isfinite(v))
                fail("terrain_policy", "Invalid resolved footprint terrain tolerance.");
            return v;
        };
        std::unordered_map<Coordinate, double, CoordinateHash> authoredHeights;
        for (std::size_t i = 0; i < request.pointElevations.size(); ++i) {
            work.tick();
            const double height = request.pointElevations[i];
            if (std::isnan(height))
                continue;
            if (!std::isfinite(height))
                fail("source_height", "Authored height is infinite.");
            auto [at, inserted] = authoredHeights.emplace(coordinate(request.points[i]), height);
            if (!inserted && at->second != height)
                fail("source_height_conflict",
                     "Coincident source vertices have conflicting authored heights.");
        }
        auto elevation = [&](double x, double y) {
            auto at = authoredHeights.find(coordinate({x, y}));
            return at != authoredHeights.end() ? at->second
                   : providers.elevation       ? providers.elevation(x, y)
                                               : o.flatElevation;
        };
        // Patches are certified against the heights their cells are delivered with: authored
        // heights first, then the provider's.
        Providers planningProviders = providers;
        planningProviders.elevation = elevation;
        const bool legacyRegions =
            o.patchRouting == PatchRouting::Legacy && !request.quadRegions.empty();
        FloorSize own;
        const FloorSize *callerFloor = inherited;
        if (!callerFloor &&
            (!request.stripWidths.empty() || !request.terrainLines.empty() || legacyRegions)) {
            own.nodes = nodesOf(request);
            own.h = floorSize(request, own.nodes, maximumSize);
            own.caller = &request;
            own.preview = std::move(preview);
            callerFloor = &own;
        }
        // Legacy quad regions come before the conduit strips, as the desktop's: placed against
        // the request as given (strip lines whole), the strips then keep clear of them.
        LegacyRegions legacy;
        if (legacyRegions && !inherited) {
            const auto limits = patchLimits(request, planningProviders, maximumSize, tolerance);
            const bool gate = terrain && o.terrainPolicy.mode == TerrainToleranceMode::TargetSize;
            legacy = placeLegacyRegions(request, maximumSize, own.nodes, own.h,
                                        gate ? &limits : nullptr, leakedPairs, work);
            own.legacy = &legacy;
        }
        if (!request.stripWidths.empty()) {
            // Conduit strips are placed once the size field, built from the whole lines as the
            // desktop's, is known; the expanded request is meshed with it (with the caller's floor
            // and nodes, for the terrain lines). A strip whose ring does not match its neighbors
            // is dropped and the job run again, as the desktop.
            const auto limits = patchLimits(request, planningProviders, maximumSize, tolerance);
            const std::vector<plan::PatchMesh> noPatches;
            std::set<std::size_t> leaked;
            for (int pass = 0;; ++pass) {
                auto placed = placeConduitStrips(
                    request, maximumSize, callerFloor->nodes, callerFloor->h, limits, leaked,
                    callerFloor->legacy ? callerFloor->legacy->patches : noPatches, work);
                placed.request.sizeField.reset();
                int leak = -1;
                auto inner = runAttempt(placed.request, providers, events, attempt, retryRegion,
                                        retryReason, &leak, callerFloor, leakedPairs, thisPass);
                if (inner.report.code == "patch_interface" && leak >= int(placed.firstPatch) &&
                    pass < 63) {
                    leaked.insert(placed.runOfPatch[leak - placed.firstPatch]);
                    continue;
                }
                if (inner.inputVertexToOutput.size() > request.points.size())
                    inner.inputVertexToOutput.resize(request.points.size());
                for (const auto &d : placed.decisions) {
                    if (d.disposition == plan::PatchDisposition::Accepted)
                        ++inner.report.stripsPlaced;
                    else
                        ++inner.report.stripsDropped;
                    if (inner.report.planning.size() < 256)
                        inner.report.planning.push_back(d);
                }
                return inner;
            }
        }
        PreparedPatches planned;
        const bool planRequested = o.cells == CellPlan::AutomaticMixed ||
                                   !request.quadRegions.empty() || !request.fixedPatches.empty();
        if (planRequested) {
            publish(EventKind::Stage, "patch_planning", 2);
            const std::vector<std::vector<Point2>> noLines;
            planned = preparePatches(
                request, planningProviders, maximumSize, tolerance, work, 0,
                callerFloor && o.patchRouting == PatchRouting::Unified ? callerFloor->preview
                                                                      : noLines,
                callerFloor ? callerFloor->legacy : nullptr);
            if (thisPass)
                thisPass->patchRegions = planned.regions;
            report.plannedPatches = planned.patches.size();
            report.sharedSides = planned.sharedSides;
            report.planning.assign(planned.decisions.begin(),
                                   planned.decisions.begin() +
                                       std::min<std::size_t>(256, planned.decisions.size()));
            if (!request.fixedPatches.empty()) {
                DomainIndex originalDomain(request.points, request.paths, work);
                for (const auto &patch : request.fixedPatches)
                    for (const auto &cell : patch.quads) {
                        work.tick();
                        Point2 center;
                        for (int k = 0; k < 4; ++k)
                            center += patch.xy[cell.vertex(k)] / 4.;
                        if (!originalDomain.contains(center))
                            fail("fixed_patch_domain",
                                 "A fixed patch cell lies outside the domain or inside a hole.");
                    }
            }
        }
        // Terrain break lines come after every patch, as the desktop's: strips, fixed and planned
        // quad patches win. The lines are cut back from the patches, three quarters of an edge
        // clear of each patch edge, runs inside a patch dropped; the kept pieces join the
        // triangulation as Terrain paths, their points after the working points.
        std::vector<Path> terrainPaths;
        if (!request.terrainLines.empty()) {
            std::size_t keptLines = 0;
            auto pieces = prepareTerrainLines(request, planned.patches, callerFloor->nodes,
                                              callerFloor->h, true, work, &keptLines);
            // Streets and ditches, as the desktop's: facing pieces with lower ground between
            // them become bank-pair strips after every other patch, and the lines are prepared
            // again so what remains of them keeps clear of the strips.
            if (o.quadsBetweenBreaklines && o.cells == CellPlan::AutomaticMixed &&
                providers.elevation && !pieces.empty()) {
                std::vector<plan::PatchDecision> decisions;
                const auto placed = placeBankPairs(
                    request, *callerFloor->caller, pieces, callerFloor->nodes, callerFloor->h,
                    maximumSize, providers.elevation,
                    patchLimits(request, providers, maximumSize, tolerance), leakedPairs, planned,
                    decisions, work);
                report.breaklineStrips = placed;
                report.breaklineStripsDropped = decisions.size() - placed;
                report.plannedPatches = planned.patches.size();
                for (auto &d : decisions)
                    if (report.planning.size() < 256)
                        report.planning.push_back(std::move(d));
                if (planned.cells > limits.maxCells || planned.points.size() > limits.maxVertices)
                    fail("planning_limit", "Planned patch/source counts exceed the job limit.",
                         RunStatus::ResourceLimit);
                if (placed)
                    pieces = prepareTerrainLines(request, planned.patches, callerFloor->nodes,
                                                 callerFloor->h, true, work, &keptLines);
            }
            if (thisPass) {
                for (const auto &piece : pieces) {
                    thisPass->keptLines.push_back(piece.points);
                    if (piece.closed)
                        thisPass->keptLines.back().push_back(piece.points.front());
                }
            }
            report.terrainLines = request.terrainLines.size();
            report.terrainLinesKept = pieces.size();
            report.terrainLinesDropped = request.terrainLines.size() - keptLines;
            if (!pieces.empty() && !planRequested)
                planned.points = request.points;
            for (const auto &piece : pieces) {
                Path path;
                path.kind = PathKind::Terrain;
                path.closed = piece.closed;
                for (auto q : piece.points) {
                    path.vertices.push_back(Index(planned.points.size()));
                    planned.points.push_back(q);
                }
                terrainPaths.push_back(std::move(path));
            }
        }
        const auto &workingPoints =
            planRequested || !terrainPaths.empty() ? planned.points : request.points;
        ConstrainedDelaunay cdt;
        ConstrainedDelaunay::Vector<int> inputMap;
        publish(EventKind::Stage, "triangulation", 5);
        work.tick(workingPoints.size());
        if (!cdt.build(workingPoints, &inputMap, providers.cancelled, [&](std::uint64_t done) {
                work.check();
                report.counts.workingVertices = request.points.size();
                publish(EventKind::Progress, "triangulation",
                        5 + int(25 * done / request.points.size()));
            })) {
            work.check();
            fail("triangulation", cdt.errorMsg());
        }
        work.check();
        std::vector<Index> first(cdt.inputVertexCount(), missingIndex);
        for (Index i = 0; i < inputMap.size(); ++i) {
            work.tick();
            if (first[inputMap[i]] == missingIndex)
                first[inputMap[i]] = i;
        }
        // Canonical identities are shared across independent paths. Consecutive
        // duplicate coordinates/closing records do not become zero-length edges.
        std::vector<Path> paths = request.paths;
        paths.insert(paths.end(), planned.extraPaths.begin(), planned.extraPaths.end());
        paths.insert(paths.end(), terrainPaths.begin(), terrainPaths.end());
        const auto deliveredPathCount = paths.size();
        for (auto &path : paths) {
            std::vector<Index> vertices;
            for (auto source : path.vertices) {
                const auto canonical = first[inputMap[source]];
                if (vertices.empty() || vertices.back() != canonical)
                    vertices.push_back(canonical);
            }
            const bool closed = closedPath(path);
            if (closed && vertices.size() > 1 && vertices.front() == vertices.back())
                vertices.pop_back();
            if (vertices.size() < (closed ? 3u : 2u))
                fail("path_geometry",
                     "Source path collapses to fewer than the required distinct vertices.");
            if (closed) {
                std::unordered_set<Index> distinct;
                for (auto v : vertices)
                    if (!distinct.insert(v).second)
                        fail(
                            "self_touching_ring",
                            "One ring repeats a vertex away from its closure; split the ring into unambiguous components.");
            }
            path.vertices = std::move(vertices);
            path.closed = closed;
        }
        for (std::size_t i = 0; i < planned.patches.size(); ++i) {
            Path cavity;
            cavity.kind = PathKind::Hole;
            cavity.closed = true;
            cavity.id = -std::int64_t(1000000 + i);
            const auto ring = plan::orderedPatchBoundary(planned.patches[i]);
            std::unordered_map<Coordinate, int, CoordinateHash> station;
            for (std::size_t v = 0; v < planned.boundarySources[i].size(); ++v)
                if (planned.boundarySources[i][v] >= 0)
                    station.emplace(coordinate(planned.patches[i].xy[v]),
                                    planned.boundarySources[i][v]);
            for (auto p : ring) {
                auto found = station.find(coordinate(p));
                if (found == station.end())
                    fail("patch_boundary", "Missing patch boundary station.");
                cavity.vertices.push_back(first[inputMap[found->second]]);
            }
            paths.push_back(std::move(cavity));
        }
        // A patch side that runs along a boundary or line segment between two of its vertices
        // has its stations interpolated along that segment, a few ulps off it on a slanted one;
        // left to the CDT they would zigzag across the segment's constraint. The segment is split
        // at those stations, so the boundary and the patch share every edge there. A station
        // exactly on the segment is left alone: the CDT splits the constraint at it already.
        {
            struct At {
                std::size_t path, position;
            };
            std::unordered_map<Index, At> onPath;
            for (std::size_t i = 0; i < deliveredPathCount; ++i) {
                const auto &path = paths[i];
                if (path.kind != PathKind::Outer && path.kind != PathKind::Hole &&
                    path.kind != PathKind::Line)
                    continue;
                for (std::size_t k = 0; k < path.vertices.size(); ++k)
                    onPath.emplace(path.vertices[k], At{i, k});
            }
            struct Split {
                std::size_t path, segment;
                double t;
                Index vertex;
            };
            std::vector<Split> splits;
            for (std::size_t i = 0; i < planned.patches.size() && !onPath.empty(); ++i) {
                const auto &ring = paths[deliveredPathCount + i].vertices;
                const std::size_t n = ring.size();
                std::size_t firstMarked = n;
                for (std::size_t k = 0; k < n && firstMarked == n; ++k)
                    if (onPath.count(ring[k]))
                        firstMarked = k;
                if (firstMarked == n)
                    continue;
                for (std::size_t start = firstMarked, steps = 0; steps < n;) {
                    std::size_t end = (start + 1) % n, run = 1;
                    while (!onPath.count(ring[end])) {
                        end = (end + 1) % n;
                        ++run;
                    }
                    steps += run;
                    const At &m1 = onPath.at(ring[start]), &m2 = onPath.at(ring[end]);
                    const auto &path = paths[m1.path];
                    const std::size_t count = path.vertices.size();
                    const bool adjacent =
                        run > 1 && m1.path == m2.path &&
                        ((m1.position + 1) % count == m2.position ||
                         (m2.position + 1) % count == m1.position) &&
                        (path.closed || std::max(m1.position, m2.position) == std::min(m1.position, m2.position) + 1);
                    if (adjacent) {
                        const bool forward = (m1.position + 1) % count == m2.position;
                        const std::size_t segment = forward ? m1.position : m2.position;
                        const Point2 a = workingPoints[ring[start]], b = workingPoints[ring[end]],
                                     d = b - a;
                        const double len2 = Point2::dotProduct(d, d);
                        double scale = 1;
                        for (auto q : {a, b})
                            scale = std::max({scale, std::abs(q.x()), std::abs(q.y())});
                        for (std::size_t k = (start + 1) % n; k != end; k = (k + 1) % n) {
                            work.tick();
                            const Point2 p = workingPoints[ring[k]];
                            const double t = len2 > 0 ? Point2::dotProduct(p - a, d) / len2 : -1;
                            if (!(t > 0 && t < 1))
                                break;
                            const Point2 foot = a + d * t;
                            if (std::hypot(foot.x() - p.x(), foot.y() - p.y()) > 1e-9 * scale)
                                break;
                            if (ConstrainedDelaunay::orientExact(a, b, p) != 0)
                                splits.push_back({m1.path, segment, forward ? t : 1 - t, ring[k]});
                        }
                    }
                    start = end;
                }
            }
            std::sort(splits.begin(), splits.end(), [](const Split &a, const Split &b) {
                return a.path != b.path         ? a.path < b.path
                       : a.segment != b.segment ? a.segment > b.segment
                                                : a.t < b.t;
            });
            for (std::size_t i = 0; i < splits.size();) {
                std::size_t j = i;
                std::vector<Index> inserted;
                while (j < splits.size() && splits[j].path == splits[i].path &&
                       splits[j].segment == splits[i].segment)
                    inserted.push_back(splits[j++].vertex);
                auto &vertices = paths[splits[i].path].vertices;
                vertices.insert(vertices.begin() + splits[i].segment + 1, inserted.begin(),
                                inserted.end());
                i = j;
            }
        }
        DomainIndex domain(workingPoints, paths, work);
        publish(EventKind::Stage, "constraints", 32);
        for (const auto &path : paths) {
            const std::size_t count = path.vertices.size() - (path.closed ? 0 : 1);
            for (std::size_t k = 0; k < count; ++k) {
                work.tick();
                if (!cdt.insertConstraint(inputMap[path.vertices[k]],
                                          inputMap[path.vertices[(k + 1) % path.vertices.size()]]))
                    fail("constraint", cdt.errorMsg());
            }
        }
        cdt.removeExterior();
        // Classify connected faces, not every triangle against every source
        // polygon. Region removal respects every constrained edge.
        const auto &faces = cdt.triangles();
        std::vector<std::uint8_t> visited(faces.size(), 0);
        std::vector<int> stack;
        for (int t = 0; t < faces.size(); ++t) {
            work.tick();
            if (!faces[t].alive || visited[t])
                continue;
            const auto &cell = faces[t];
            const auto a = cdt.vertices()[cell.v[0]], b = cdt.vertices()[cell.v[1]],
                       c = cdt.vertices()[cell.v[2]];
            const auto center = a + ((b - a) + (c - a)) / 3;
            if (!domain.contains(center)) {
                cdt.removeRegionAt(center);
                continue;
            }
            stack.push_back(t);
            visited[t] = 1;
            while (!stack.empty()) {
                work.tick();
                const int at = stack.back();
                stack.pop_back();
                const auto &f = faces[at];
                for (int k = 0; k < 3; ++k) {
                    const int n = f.adj[k];
                    if (!f.constrained[k] && n >= 0 && faces[n].alive && !visited[n]) {
                        visited[n] = 1;
                        stack.push_back(n);
                    }
                }
            }
        }
        visited.clear();
        visited.shrink_to_fit();
        stack.clear();
        stack.shrink_to_fit();
        if (cdt.liveTriangleCount() == 0 && planned.patches.empty())
            fail("empty_domain", "No cells remain inside the requested domain.");
        if (std::uint64_t(cdt.liveTriangleCount()) > limits.maxCells)
            fail("cell_limit", "Initial constrained triangulation exceeds the cell limit.",
                 RunStatus::ResourceLimit);
        ConstrainedDelaunay::QualityOptions quality;
        quality.hAt = [&](double x, double y) { return maximumSize({{x, y}, {x, y}}); };
        quality.maximumAreaForTriangle = [&](const Point2 *p) {
            const double h = maximumSize(box(p, 3));
            return h > 0 ? .4330127018922193 * h * h : 0.;
        };
        quality.minAngleDeg = o.minimumAngleDegrees;
        const double floor =
            o.minimumTarget > 0 ? o.minimumTarget : (o.maximumSize > 0 ? o.maximumSize / 4 : 0);
        quality.minEdge = std::max(o.minimumEdge, floor * .25);
        quality.terrainMinSpacing = floor;
        quality.maxTriangles = int(std::min<std::uint64_t>(limits.maxCells - planned.cells,
                                                           std::numeric_limits<int>::max() - 8));
        quality.maxInsertions =
            int(std::min<std::uint64_t>(limits.maxVertices, std::numeric_limits<int>::max() - 8));
        quality.smoothingPasses = o.smoothingPasses;
        quality.coarsenPasses = o.coarsenPasses;
        quality.coarseningOrder = o.coarseningOrder;
        quality.coarseningTargetSize = maximumSize;
        quality.coarseningReferenceSize = o.coarseningReferenceSize;
        quality.normalVerticalToXY = normalScale;
        quality.maximumAdjacentRatio = o.adjacentRatio;
        quality.sizingRepairPasses = o.sizingRepairPasses;
        quality.maximumSizingRepairInsertions =
            int(std::min<std::uint32_t>(o.repairInsertions, std::numeric_limits<int>::max()));
        std::unordered_map<std::uint64_t, double> fixedSizes;
        for (std::size_t pi = 0; pi < planned.patches.size(); ++pi) {
            const auto &patch = planned.patches[pi];
            const auto &sources = planned.boundarySources[pi];
            std::unordered_map<std::uint64_t, double> boundary;
            for (auto edge : patch.boundarySegments) {
                const int a = inputMap[sources[edge.first]], b = inputMap[sources[edge.second]];
                cdt.setFixedConstraint(a, b);
                boundary[edgeKey(edge.first, edge.second)] = 0;
            }
            for (const auto &cell : patch.quads) {
                Point2 p[4];
                for (int k = 0; k < 4; ++k)
                    p[k] = patch.xy[cell.vertex(k)];
                const double h = std::sqrt(plan::quadQuality(p[0], p[1], p[2], p[3]).area);
                for (int k = 0; k < 4; ++k) {
                    auto it = boundary.find(edgeKey(cell.vertex(k), cell.vertex((k + 1) % 4)));
                    if (it != boundary.end())
                        it->second = h;
                }
            }
            for (auto entry : boundary) {
                const int a = int(entry.first >> 32), b = int(std::uint32_t(entry.first));
                const auto key = edgeKey(inputMap[sources[a]], inputMap[sources[b]]);
                auto at = fixedSizes.find(key);
                if (at == fixedSizes.end())
                    fixedSizes[key] = entry.second;
                else
                    at->second = std::min(at->second, entry.second);
            }
        }
        if (!fixedSizes.empty())
            quality.fixedNeighbourSize = [&](int a, int b) {
                auto it = fixedSizes.find(edgeKey(a, b));
                return it == fixedSizes.end() ? 0 : it->second;
            };
        quality.cancelled = providers.cancelled;
        if (terrain) {
            quality.terrainTolerance = o.terrainTolerance;
            quality.terrainToleranceForFootprint = tolerance;
            quality.terrainElevationAt = elevation;
            quality.terrainError = providers.terrainWitness;
            quality.terrainErrorBound = providers.terrainBound;
            quality.terrainWorstFirst = true;
            quality.terrainFinalCheck = false;
            if (o.slopeMatchDegrees > 0) {
                quality.slopeMatchDegrees = o.slopeMatchDegrees;
                quality.terrainSlope = [&](const Point2 *xy, const double *z) {
                    const auto check =
                        providers.terrainSlope(xy, z, normalScale, o.slopeMatchDegrees, false);
                    return check.known ? check.largestDegrees
                                       : std::numeric_limits<double>::quiet_NaN();
                };
            }
        }
        quality.shapePasses = o.shapePasses;
        quality.onProgress = [&](const GenerationProgress &state) {
            work.check();
            report.counts.workingVertices = state.workingVertices;
            report.counts.triangles = state.triangles;
            report.counts.quads = 0;
            report.counts.inserted = state.inserted;
            report.counts.removed = state.removed;
            if (std::uint64_t(state.workingVertices) > limits.maxVertices)
                fail("vertex_limit", "Working vertex limit exceeded.", RunStatus::ResourceLimit);
            work.memory(std::uint64_t(state.workingVertices) * 128 +
                        std::uint64_t(state.triangles) * 176 + sourceEdges * 128);
            publish(EventKind::Progress, "refinement", 40);
        };
        if (o.latticeSpacing > 0 && cdt.liveTriangleCount()) {
            // Lattice seeding, as the desktop generator: refinement then only fills band
            // transitions and the neighborhood of constraints, so open ground stays
            // near-equilateral. Constraint pieces no longer than a grid cell and the vertices
            // are binned by midpoint; a piece within r of q has its midpoint within r + cell / 2.
            double x0 = std::numeric_limits<double>::infinity(), y0 = x0, x1 = -x0, y1 = -x0;
            for (const auto &path : paths)
                if (path.kind == PathKind::Outer)
                    for (auto v : path.vertices) {
                        x0 = std::min(x0, workingPoints[v].x());
                        x1 = std::max(x1, workingPoints[v].x());
                        y0 = std::min(y0, workingPoints[v].y());
                        y1 = std::max(y1, workingPoints[v].y());
                    }
            const double cell = std::max(4 * o.latticeSpacing, std::max(x1 - x0, y1 - y0) / 1024);
            const int nx = int((x1 - x0) / cell) + 1, ny = int((y1 - y0) / cell) + 1;
            auto column = [&](double x) { return std::clamp(int((x - x0) / cell), 0, nx - 1); };
            auto row = [&](double y) { return std::clamp(int((y - y0) / cell), 0, ny - 1); };
            struct Piece {
                int bin;
                Point2 a, b;
            };
            std::vector<Piece> pieces;
            auto add = [&](Point2 a, Point2 b) {
                const int n = 1 + int(std::hypot(b.x() - a.x(), b.y() - a.y()) / cell);
                for (int k = 0; k < n; ++k) {
                    work.tick();
                    const Point2 p = a + (b - a) * (double(k) / n),
                                 q = a + (b - a) * (double(k + 1) / n), m = (p + q) / 2.;
                    pieces.push_back({row(m.y()) * nx + column(m.x()), p, q});
                }
            };
            const auto &cells = cdt.triangles();
            std::vector<std::uint8_t> seen(cdt.vertices().size(), 0);
            for (const auto &t : cells) {
                if (!t.alive)
                    continue;
                for (int k = 0; k < 3; ++k) {
                    const int a = t.v[(k + 1) % 3], b = t.v[(k + 2) % 3], n = t.adj[k];
                    if (t.constrained[k] && (a < b || n < 0 || !cells[n].alive))
                        add(cdt.vertices()[a], cdt.vertices()[b]);
                    if (!seen[t.v[k]]) {
                        seen[t.v[k]] = 1;
                        add(cdt.vertices()[t.v[k]], cdt.vertices()[t.v[k]]);
                    }
                }
            }
            std::sort(pieces.begin(), pieces.end(),
                      [](const Piece &a, const Piece &b) { return a.bin < b.bin; });
            std::vector<std::size_t> offset(std::size_t(nx) * ny + 1, 0);
            for (const auto &piece : pieces)
                ++offset[piece.bin + 1];
            std::partial_sum(offset.begin(), offset.end(), offset.begin());
            work.memory(pieces.size() * sizeof(Piece) + offset.size() * sizeof(std::size_t) +
                        cdt.vertices().size() * 128ull + cells.size() * 176ull);
            auto clear = [&](Point2 q, double r) {
                const double reach = r + cell / 2;
                for (int j = row(q.y() - reach); j <= row(q.y() + reach); ++j)
                    for (int i = column(q.x() - reach); i <= column(q.x() + reach); ++i)
                        for (auto at = offset[j * nx + i]; at < offset[j * nx + i + 1]; ++at) {
                            work.tick();
                            const Point2 a = pieces[at].a, d = pieces[at].b - a;
                            const double l = d.x() * d.x() + d.y() * d.y(),
                                         u = l > 0 ? std::clamp(((q.x() - a.x()) * d.x() +
                                                                 (q.y() - a.y()) * d.y()) / l,
                                                                0., 1.)
                                                   : 0.;
                            if (std::hypot(a.x() + u * d.x() - q.x(), a.y() + u * d.y() - q.y()) <
                                r)
                                return false;
                        }
                return true;
            };
            const double extent = 2 * std::max(x1 - x0, y1 - y0);
            for (double s = o.latticeSpacing; s < extent; s *= 2) {
                const double dy = s * std::sqrt(3.) / 2;
                int line = 0;
                for (double y = y0 + dy / 2; y < y1; y += dy, ++line) {
                    work.check();
                    for (double x = x0 + (line & 1 ? s / 2 : 0) + s / 4; x < x1; x += s) {
                        work.tick();
                        const double bound = maximumSize({{x, y}, {x, y}});
                        if (!(bound > 0))
                            continue;
                        const double h = std::max(bound, o.latticeSpacing);
                        if (h < s || h >= 2 * s || !domain.contains({x, y}) || !clear({x, y}, s / 2))
                            continue;
                        const int before = cdt.vertices().size();
                        if (cdt.insertPoint({x, y}) >= before)
                            ++report.latticeSeeds;
                        if (std::uint64_t(cdt.vertices().size()) > limits.maxVertices)
                            fail("vertex_limit", "Working vertex limit exceeded.",
                                 RunStatus::ResourceLimit);
                    }
                }
            }
        }
        publish(EventKind::Stage, "refinement", 40);
        const auto stats = cdt.liveTriangleCount() ? cdt.refineQuality(quality)
                                                   : ConstrainedDelaunay::QualityReport{};
        report.inserted = stats.inserted;
        report.slopeRejected = std::uint64_t(stats.coarsenRejectedSlope);
        report.shapeMoves = std::uint64_t(stats.shapeMoves);
        report.removed = stats.coarsenRemoved;
        report.removalAttempts = stats.coarsenAttempts;
        report.queuePeak = stats.coarsenQueuePeak;
        if (stats.cancelled) {
            fail("cancelled", "Cancelled.", RunStatus::Cancelled);
        }
        if (stats.capped || stats.sizingRepairLimited)
            fail("refinement_limit",
                 "Refinement/repair limit reached; no partial candidate returned.",
                 RunStatus::ResourceLimit);
        if (stats.invalidPolicy)
            fail("policy", "Invalid size/terrain/coarsening provider or policy.");
        work.check();
        work.memory(cdt.vertices().size() * 128ull + cdt.triangles().size() * 176ull +
                    sourceEdges * 128ull);
        publish(EventKind::Stage, "assembly", 75);
        std::vector<Index> outMap(cdt.vertices().size(), missingIndex);
        for (const auto &cell : cdt.triangles())
            if (cell.alive)
                for (int v : cell.v)
                    outMap[v] = 0;
        for (const auto &sources : planned.boundarySources)
            for (int source : sources)
                if (source >= 0)
                    outMap[inputMap[source]] = 0;
        auto appendId = [](std::vector<std::int64_t> &values, std::int64_t id, std::size_t index) {
            if (values.empty() && id == std::int64_t(index + 1))
                return;
            if (values.empty()) {
                values.reserve(index + 1);
                for (std::size_t i = 0; i < index; ++i)
                    values.push_back(i + 1);
            }
            values.push_back(id);
        };
        auto &mesh = result.mesh;
        mesh.metadata = request.metadata;
        mesh.labels = request.labels;
        std::uint64_t nonfinite = 0;
        Point2 firstNonfinite;
        for (int v = 0; v < outMap.size(); ++v) {
            work.tick();
            if (outMap[v] == missingIndex)
                continue;
            const auto p = cdt.vertices()[v];
            const double z = elevation(p.x(), p.y());
            if (!std::isfinite(z) && !nonfinite++)
                firstNonfinite = p;
            const auto index = Index(mesh.vertices.size());
            outMap[v] = index;
            mesh.vertices.push_back({p.x(), p.y(), z});
            std::int64_t id = 0;
            std::int32_t marker = 0;
            if (v < cdt.inputVertexCount() && first[v] < request.points.size()) {
                const auto source = first[v];
                id = request.pointIds.empty() ? std::int64_t(source + 1) : request.pointIds[source];
                marker = request.pointMarkers.empty() ? 0 : request.pointMarkers[source];
            } else {
                if (highestId == std::numeric_limits<std::int64_t>::max())
                    fail("external_id_limit", "No positive id remains for a generated vertex.",
                         RunStatus::ResourceLimit);
                id = ++highestId;
            }
            appendId(mesh.vertexIds, id, index);
            if (marker || !mesh.vertexMarkers.empty()) {
                if (mesh.vertexMarkers.empty())
                    mesh.vertexMarkers.resize(index, 0);
                mesh.vertexMarkers.push_back(marker);
            }
        }
        if (nonfinite)
            fail("elevation", "Elevation provider returned a nonfinite delivered height at " +
                                  std::to_string(nonfinite) + " of " +
                                  std::to_string(mesh.vertices.size()) + " vertices, first at " +
                                  formatPoint(firstNonfinite) +
                                  ": the provider has no height there (a RasterSurface answers up "
                                  "to one node spacing beyond its node extent).");
        std::vector<Edge> availableEdges;
        std::vector<Edge> patchBoundaries;
        std::vector<int> patchBoundaryOwners;
        std::vector<Index> cellMap(cdt.triangles().size(), missingIndex);
        for (int t = 0; t < cdt.triangles().size(); ++t) {
            const auto &cell = cdt.triangles()[t];
            if (!cell.alive)
                continue;
            work.tick();
            cellMap[t] = mesh.cells.size();
            mesh.cells.push_back(
                {{outMap[cell.v[0]], outMap[cell.v[1]], outMap[cell.v[2]], 0}, 0, 3});
            for (int k = 0; k < 3; ++k)
                if (cell.constrained[k])
                    availableEdges.push_back(
                        {outMap[cell.v[(k + 1) % 3]], outMap[cell.v[(k + 2) % 3]], 0});
        }
        std::unordered_map<Coordinate, int, CoordinateHash> unusedSources;
        for (std::size_t i = 0; i < request.points.size(); ++i)
            if (outMap[inputMap[i]] == missingIndex)
                unusedSources.emplace(coordinate(request.points[i]), inputMap[i]);
        std::vector<Index> patchCellBegins;
        for (std::size_t pi = 0; pi < planned.patches.size(); ++pi) {
            work.check();
            const auto &patch = planned.patches[pi];
            const auto &sources = planned.boundarySources[pi];
            std::vector<Index> local(patch.xy.size());
            patchCellBegins.push_back(mesh.cells.size());
            for (std::size_t v = 0; v < patch.xy.size(); ++v) {
                work.tick();
                const auto point = patch.xy[v];
                int id = sources[v] >= 0 ? inputMap[sources[v]] : -1;
                auto source = unusedSources.find(coordinate(point));
                if (id < 0 && source != unusedSources.end())
                    id = source->second;
                if (id >= 0 && outMap[id] != missingIndex) {
                    local[v] = outMap[id];
                    continue;
                }
                const auto index = Index(mesh.vertices.size());
                local[v] = index;
                const double z = elevation(point.x(), point.y());
                if (!std::isfinite(z))
                    fail("elevation", "Nonfinite mapped elevation at " + formatPoint(point) + ".");
                mesh.vertices.push_back({point.x(), point.y(), z});
                std::int64_t external;
                std::int32_t marker = 0;
                if (id >= 0 && first[id] < request.points.size()) {
                    const auto i = first[id];
                    external = request.pointIds.empty() ? i + 1 : request.pointIds[i];
                    marker = request.pointMarkers.empty() ? 0 : request.pointMarkers[i];
                    outMap[id] = index;
                } else {
                    if (highestId == INT64_MAX)
                        fail("external_id_limit", "Generated identifier overflow.",
                             RunStatus::ResourceLimit);
                    external = ++highestId;
                }
                appendId(mesh.vertexIds, external, index);
                if (marker || !mesh.vertexMarkers.empty()) {
                    if (mesh.vertexMarkers.empty())
                        mesh.vertexMarkers.resize(index, 0);
                    mesh.vertexMarkers.push_back(marker);
                }
            }
            for (const auto &cell : patch.quads) {
                work.tick();
                mesh.cells.push_back(
                    {{local[cell.v0], local[cell.v1], local[cell.v2], local[cell.v3]},
                     planned.regions[pi] >= 0 &&
                             std::size_t(planned.regions[pi]) < request.quadRegions.size()
                         ? request.quadRegions[planned.regions[pi]].attribute
                         : 0,
                     4});
            }
            for (auto edge : patch.boundarySegments) {
                Edge e{local[edge.first], local[edge.second], 0};
                availableEdges.push_back(e);
                patchBoundaries.push_back(e);
                patchBoundaryOwners.push_back(int(pi));
            }
            for (const auto &line : patch.lines)
                for (std::size_t k = 1; k < line.path.size(); ++k) {
                    Edge e{local[line.path[k - 1]], local[line.path[k]], line.marker};
                    availableEdges.push_back(e);
                    mesh.edges.push_back(e);
                }
        }
        for (Index i = 0; i < request.points.size(); ++i) {
            work.tick();
            const auto output = outMap[inputMap[i]];
            if (output == missingIndex)
                fail("unused_source_point",
                     "A required source point is outside the retained domain or a hole.");
            const auto primary = first[inputMap[i]];
            if (i != primary)
                mesh.aliases.push_back(
                    {output, request.pointIds.empty() ? std::int64_t(i + 1) : request.pointIds[i],
                     request.pointMarkers.empty() ? 0 : request.pointMarkers[i]});
        }
        if (o.retainInputMapping) {
            result.inputVertexToOutput.resize(request.points.size());
            for (std::size_t i = 0; i < request.points.size(); ++i)
                result.inputVertexToOutput[i] = outMap[inputMap[i]];
        }
        std::unordered_set<std::uint64_t> outlineKeys;
        // Per mesh.edges entry (missing entries false): delivered for a Terrain path, so no
        // region barrier, as the desktop's terrain lines are not in its flood-locked edges.
        std::vector<bool> alignmentOnly;
        {
            SourceChains source(mesh, std::move(availableEdges), work);
            for (std::size_t pi = 0; pi < deliveredPathCount; ++pi) {
                const auto &path = paths[pi];
                Path delivered = path;
                delivered.vertices.clear();
                if (delivered.id == 0)
                    delivered.id = pi + 1;
                const auto count = path.vertices.size() - (path.closed ? 0 : 1);
                for (std::size_t k = 0; k < count; ++k) {
                    work.tick();
                    const auto from = outMap[inputMap[path.vertices[k]]],
                               to = outMap[inputMap[path.vertices[(k + 1) % path.vertices.size()]]];
                    // Terrain points are no source points, so unused_source_point does not
                    // check them: a missing one fails here.
                    if (from == missingIndex || to == missingIndex)
                        fail("constraint_chain", "A constraint vertex is outside the mesh.");
                    auto chain = source.chain(from, to);
                    if (chain.size() < 2)
                        fail("constraint_chain",
                             "Required source has no incident cell-edge chain.");
                    for (std::size_t j = 0; j + 1 < chain.size(); ++j) {
                        mesh.edges.push_back({chain[j], chain[j + 1], path.marker});
                        if (path.kind == PathKind::Terrain) {
                            alignmentOnly.resize(mesh.edges.size(), false);
                            alignmentOnly.back() = true;
                        }
                        delivered.vertices.push_back(chain[j]);
                        if (path.kind == PathKind::Outer || path.kind == PathKind::Hole)
                            outlineKeys.insert(edgeKey(chain[j], chain[j + 1]));
                    }
                    if (!path.closed && k + 1 == count)
                        delivered.vertices.push_back(chain.back());
                }
                mesh.paths.push_back(std::move(delivered));
            }
        }
        publish(EventKind::Stage, "validation", 85);
        const auto validation = validateMesh(mesh, limits, providers.cancelled);
        if (!validation.complete())
            fail(validation.code, validation.message, validation.status);
        struct Face {
            std::uint64_t key;
            Index cell;
            bool forward;
        };
        std::vector<Face> records;
        records.reserve(mesh.cells.size() * 3 + planned.cells);
        std::vector<double> sizes(mesh.cells.size());
        // Shape measures (plan S6) and, with slope match on, the slope over delivered triangles.
        std::vector<float> smallestAngles;
        std::uint64_t nearEquilateral = 0, quadCount = 0, nearRectangular = 0, slopeSamples = 0,
                      slopeWithin = 0;
        constexpr double kDegrees = 180 / 3.14159265358979323846;
        auto example = [&](const char *code, Index cell, double measured, double allowed) {
            if (report.examples.size() < 64)
                report.examples.push_back({code, cell, measured, allowed});
        };
        report.zones.clear();
        for (const auto &zone : request.sizeZones)
            report.zones.push_back({zone.tag, zone.maximumSize, 0, 0, 0});
        // Cells of regions and fixed patches that do not fit the terrain (fitTerrain false).
        std::vector<char> terrainExempt;
        for (std::size_t pi = 0; pi < planned.patches.size(); ++pi) {
            const int region = planned.regions[pi];
            const bool fits = region >= 0 && std::size_t(region) < request.quadRegions.size()
                                  ? request.quadRegions[region].fitTerrain
                                  : planned.patches[pi].fitTerrain;
            if (fits)
                continue;
            if (terrainExempt.empty())
                terrainExempt.assign(mesh.cells.size(), 0);
            for (std::size_t j = 0; j < planned.patches[pi].quads.size(); ++j)
                terrainExempt[patchCellBegins[pi] + j] = 1;
        }
        for (Index i = 0; i < mesh.cells.size(); ++i) {
            work.tick();
            const auto &cell = mesh.cells[i];
            Point2 p[4];
            double z[4];
            for (int k = 0; k < cell.count; ++k) {
                const auto &v = mesh.vertices[cell.vertices[k]];
                p[k] = {v.x, v.y};
                z[k] = v.z;
                records.push_back({edgeKey(cell.vertices[k], cell.vertices[(k + 1) % cell.count]),
                                   i, cell.vertices[k] < cell.vertices[(k + 1) % cell.count]});
            }
            const auto b = p[1] - p[0], c = p[2] - p[0];
            const double area = cell.count == 4 ? plan::quadQuality(p[0], p[1], p[2], p[3]).area
                                                : (b.x() * c.y() - b.y() * c.x()) * .5;
            const double h = std::sqrt(area / (cell.count == 4 ? 1. : .4330127018922193));
            sizes[i] = h;
            if (o.minimumTarget > 0 && h < o.minimumTarget * (1 - 1e-9))
                ++report.belowMinimum;
            // A quad is as fine as its width, as plan::assessPlannedPatch judges it; its length
            // is reported, not judged.
            double nominal = h, length = 0;
            if (cell.count == 4) {
                double side[4];
                for (int k = 0; k < 4; ++k) {
                    const auto e = p[(k + 1) % 4] - p[k];
                    side[k] = std::hypot(e.x(), e.y());
                }
                const double width = std::min(.5 * (side[0] + side[2]), .5 * (side[1] + side[3]));
                length = std::max(.5 * (side[0] + side[2]), .5 * (side[1] + side[3]));
                nominal = std::min(h, width);
                if (width > 0)
                    report.largestQuadAspect = std::max(report.largestQuadAspect, length / width);
            }
            const auto footprint = box(p, cell.count);
            const double cap = maximumSize(footprint);
            if (cap > 0 && nominal > cap * (1 + 1e-9)) {
                ++report.sizeConflicts;
                example("size", i, nominal, cap);
            }
            if (cap > 0 && cell.count == 4)
                report.largestQuadLengthRatio = std::max(report.largestQuadLengthRatio, length / cap);
            if (!report.zones.empty())
                zoneLimits.visit(footprint, work, [&](int zi, double) {
                    auto &zone = report.zones[zi];
                    ++zone.cells;
                    zone.largestSize = std::max(zone.largestSize, nominal);
                    if (nominal > zone.maximumSize * (1 + 1e-9))
                        ++zone.over;
                });
            for (int k = 0; k < cell.count; ++k) {
                const auto e = p[(k + 1) % cell.count] - p[k];
                const double length = std::hypot(e.x(), e.y());
                if (o.minimumEdge > 0 && length < o.minimumEdge * (1 - 1e-9)) {
                    ++report.edgeConflicts;
                    example("edge", i, length, o.minimumEdge);
                }
            }
            {
                double smallest = 180, largest = 0, corner = 0;
                for (int k = 0; k < cell.count; ++k) {
                    const auto u = p[(k + cell.count - 1) % cell.count] - p[k],
                               w = p[(k + 1) % cell.count] - p[k];
                    const double angle =
                        std::atan2(std::abs(u.x() * w.y() - u.y() * w.x()),
                                   u.x() * w.x() + u.y() * w.y()) * kDegrees;
                    smallest = std::min(smallest, angle);
                    largest = std::max(largest, angle);
                    corner = std::max(corner, std::abs(angle - 90));
                }
                if (cell.count == 3) {
                    smallestAngles.push_back(float(smallest));
                    nearEquilateral += smallest >= 45 && largest <= 75;
                } else {
                    ++quadCount;
                    nearRectangular += corner <= 10;
                    report.largestCornerDeviation = std::max(report.largestCornerDeviation, corner);
                }
            }
            if (o.slopeMatchDegrees > 0 && cell.count == 3 &&
                (terrainExempt.empty() || !terrainExempt[i])) {
                const auto check =
                    providers.terrainSlope(p, z, normalScale, o.slopeMatchDegrees, true);
                if (!check.known)
                    ++report.slopeUnknown;
                else {
                    report.largestSlopeDeviation =
                        std::max(report.largestSlopeDeviation, check.largestDegrees);
                    slopeSamples += check.samples;
                    slopeWithin += check.within;
                }
            }
            if (terrain && !terrainExempt.empty() && terrainExempt[i])
                ++report.terrainExempt;
            else if (terrain) {
                const double allowed = tolerance(box(p, cell.count));
                double error = providers.terrainBound(p, z);
                if (cell.count == 4) {
                    Point2 second[3] = {p[0], p[2], p[3]};
                    double heights[3] = {z[0], z[2], z[3]};
                    const double other = providers.terrainBound(second, heights);
                    error = (!std::isfinite(other) || other < 0) ? other : std::max(error, other);
                }
                if (!std::isfinite(error) || error < 0) {
                    ++report.terrainUnknown;
                    example("terrain_unknown", i, 0, allowed);
                } else {
                    report.largestTerrainRatio =
                        std::max(report.largestTerrainRatio, error / allowed);
                    if (error > allowed * (1 + 1e-9)) {
                        ++report.terrainConflicts;
                        example("terrain", i, error, allowed);
                    }
                }
            }
        }
        if (!smallestAngles.empty()) {
            report.nearEquilateralShare = double(nearEquilateral) / smallestAngles.size();
            auto middle = smallestAngles.begin() + smallestAngles.size() / 2;
            std::nth_element(smallestAngles.begin(), middle, smallestAngles.end());
            report.medianSmallestAngle = *middle;
        }
        if (quadCount)
            report.nearRectangularShare = double(nearRectangular) / quadCount;
        if (slopeSamples)
            report.slopeWithinShare = double(slopeWithin) / slopeSamples;
        std::sort(records.begin(), records.end(), [&](const Face &a, const Face &b) {
            work.tick();
            return a.key != b.key ? a.key < b.key : a.cell < b.cell;
        });
        for (std::size_t at = 0; at < records.size();) {
            work.tick();
            std::size_t end = at + 1;
            while (end < records.size() && records[end].key == records[at].key)
                ++end;
            if (end - at > 2)
                fail("nonmanifold", "A delivered face has more than two cells.");
            if (end - at == 2) {
                if (records[at].forward == records[at + 1].forward)
                    fail("face_orientation",
                         "Incident cells traverse a shared face in the same direction.");
                const auto a = records[at].cell, b = records[at + 1].cell;
                const double ratio = std::max(sizes[a], sizes[b]) / std::min(sizes[a], sizes[b]);
                report.largestAdjacentRatio = std::max(report.largestAdjacentRatio, ratio);
                if (o.adjacentRatio > 0 && ratio > o.adjacentRatio * (1 + 1e-9)) {
                    ++report.transitionConflicts;
                    example("transition", a, ratio, o.adjacentRatio);
                }
            }
            at = end;
        }
        for (std::size_t k = 0; k < patchBoundaries.size(); ++k) {
            work.tick();
            const auto key = edgeKey(patchBoundaries[k].a, patchBoundaries[k].b);
            auto at =
                std::lower_bound(records.begin(), records.end(), key,
                                 [](const Face &f, std::uint64_t value) { return f.key < value; });
            auto end = at;
            while (end != records.end() && end->key == key)
                ++end;
            const bool conforming = end - at == 2 || (end - at == 1 && outlineKeys.count(key));
            if (!conforming) {
                const int region = planned.regions[patchBoundaryOwners[k]];
                // A bank pair or a Legacy region patch whose ring leaked: the attempt again
                // without it (at most 64), as the desktop.
                const bool legacyPatch = o.patchRouting == PatchRouting::Legacy && region >= 0;
                if ((region == -2 || legacyPatch) && leakedPairs && leakedPairs->size() < 64) {
                    const auto ring =
                        plan::orderedPatchBoundary(planned.patches[patchBoundaryOwners[k]]);
                    leakedPairs->insert(patchKey({ring.begin(), ring.end()}, callerFloor->h));
                    throw Retry{-2, legacyPatch ? "A Legacy region patch's ring is not watertight; "
                                                  "meshing again without it."
                                                : "A bank pair's ring is not watertight; meshing "
                                                  "again without it."};
                }
                if (region == -1 && leakedPatch)
                    *leakedPatch = patchBoundaryOwners[k];
                if (region < 0 || attempt >= 3)
                    fail(
                        "patch_interface",
                        "Fixed or repeatedly repaired patch has an unmatched cell-edge interface.");
                throw Retry{region, "Mapped stations do not match delivered neighboring edges."};
            }
        }
        // Independent source geometry/side audit sees only the real domain and
        // holes, not the artificial CDT cavities used to install patches.
        // Terrain lines are left out, as the desktop audits only its accepted constraints.
        plan::Vector<plan::SimplificationFeature> sourceFeatures;
        for (std::size_t i = 0; i < deliveredPathCount; ++i) {
            const auto &path = paths[i];
            if (path.kind == PathKind::Terrain)
                continue;
            plan::SimplificationFeature f;
            f.id = std::to_string(path.id);
            f.closed = path.closed;
            f.marker = path.marker;
            f.role = path.kind == PathKind::Outer  ? plan::SimplificationFeature::Role::Domain
                     : path.kind == PathKind::Hole ? plan::SimplificationFeature::Role::Hole
                                                   : plan::SimplificationFeature::Role::Line;
            for (auto v : path.vertices)
                f.xy.append(workingPoints[v]);
            sourceFeatures.append(std::move(f));
        }
        plan::MeshResult auditMesh;
        auditMesh.ok = true;
        auditMesh.vertices.borrow(
            &mesh.vertices, mesh.vertices.size(), [](const void *p, std::size_t i) {
                const auto &v = (*static_cast<const std::vector<Point3> *>(p))[i];
                return plan::MeshVertex{{v.x, v.y}, v.z};
            });
        auditMesh.triangles.borrow(
            &mesh.cells, mesh.cells.size(), [](const void *p, std::size_t i) {
                const auto &c = (*static_cast<const std::vector<Cell> *>(p))[i];
                plan::MeshTriangle t;
                t.v0 = c.vertices[0];
                t.v1 = c.vertices[1];
                t.v2 = c.vertices[2];
                t.v3 = c.count == 4 ? int(c.vertices[3]) : -1;
                return t;
            });
        auditMesh.boundaryEdges.borrow(
            &mesh.edges, mesh.edges.size(), [](const void *p, std::size_t i) {
                const auto &e = (*static_cast<const std::vector<Edge> *>(p))[i];
                plan::MeshEdge v;
                v.v0 = e.a;
                v.v1 = e.b;
                v.marker = e.marker;
                return v;
            });
        plan::ConstraintAuditOptions auditOptions;
        auditOptions.cancelled = providers.cancelled;
        auditOptions.maximumWorkspaceBytes = limits.maxWorkspaceBytes;
        auditOptions.workBudget = limits.maxWork;
        const auto sourceAudit =
            plan::auditMeshConstraints(sourceFeatures, auditMesh, auditOptions);
        if (!sourceAudit.ok)
            fail("constraint_audit", sourceAudit.error,
                 sourceAudit.cancelled         ? RunStatus::Cancelled
                 : sourceAudit.resourceLimited ? RunStatus::ResourceLimit
                                               : RunStatus::Infeasible);
        report.constraintAuditPassed = true;
        report.constraintSegments = sourceAudit.segmentsChecked;
        // Region labels cross artificial patch seams and terrain lines, but never other
        // authored constraint edges. Union actual delivered faces instead of flooding
        // only the remaining CDT (a seed may be inside a mapped patch).
        auto barrier = [&](std::size_t edge) {
            return edge >= alignmentOnly.size() || !alignmentOnly[edge];
        };
        const bool regionTags = !request.regions.empty() ||
                                std::any_of(request.quadRegions.begin(), request.quadRegions.end(),
                                            [](const auto &r) { return r.attribute != 0; });
        if (regionTags) {
            std::vector<Index> parent(mesh.cells.size());
            std::vector<std::uint8_t> rank(mesh.cells.size(), 0);
            std::iota(parent.begin(), parent.end(), 0);
            auto root = [&](Index a) {
                while (parent[a] != a) {
                    parent[a] = parent[parent[a]];
                    a = parent[a];
                }
                return a;
            };
            std::unordered_set<std::uint64_t> barriers;
            for (std::size_t i = 0; i < mesh.edges.size(); ++i)
                if (barrier(i))
                    barriers.insert(edgeKey(mesh.edges[i].a, mesh.edges[i].b));
            for (std::size_t at = 0; at < records.size();) {
                work.tick();
                auto end = at + 1;
                while (end < records.size() && records[end].key == records[at].key)
                    ++end;
                if (end - at == 2 && !barriers.count(records[at].key)) {
                    auto a = root(records[at].cell), b = root(records[at + 1].cell);
                    if (a != b) {
                        if (rank[a] < rank[b])
                            std::swap(a, b);
                        parent[b] = a;
                        if (rank[a] == rank[b])
                            ++rank[a];
                    }
                }
                at = end;
            }
            std::unordered_map<Index, std::int32_t> labels;
            auto assign = [&](Index cell, std::int32_t region) {
                const auto owner = root(cell);
                auto at = labels.find(owner);
                if (at != labels.end() && at->second != region)
                    fail("region_conflict",
                         "Conflicting region labels in one constrained component.");
                labels[owner] = region;
            };
            for (Index i = 0; i < mesh.cells.size(); ++i)
                if (mesh.cells[i].region)
                    assign(i, mesh.cells[i].region);
            for (const auto &seed : request.regions) {
                work.tick();
                Index cell = missingIndex;
                const int located = cdt.locate(seed.point);
                if (located >= 0 && cdt.triangles()[located].alive)
                    cell = cellMap[located];
                if (cell == missingIndex)
                    for (std::size_t pi = 0; pi < planned.patches.size() && cell == missingIndex;
                         ++pi) {
                        const auto &patch = planned.patches[pi];
                        if (!plan::orderedPatchBoundary(patch).boundingRect().contains(seed.point))
                            continue;
                        for (std::size_t j = 0; j < patch.quads.size(); ++j) {
                            work.tick();
                            const auto &candidate = mesh.cells[patchCellBegins[pi] + j];
                            bool in = true;
                            for (int k = 0; k < 4; ++k) {
                                const auto &a = mesh.vertices[candidate.vertices[k]],
                                           &b = mesh.vertices[candidate.vertices[(k + 1) % 4]];
                                if (ConstrainedDelaunay::orientExact({a.x, a.y}, {b.x, b.y},
                                                                     seed.point) < 0) {
                                    in = false;
                                    break;
                                }
                            }
                            if (in) {
                                cell = patchCellBegins[pi] + j;
                                break;
                            }
                        }
                    }
                if (cell == missingIndex)
                    fail("region_seed", "Region seed is outside the delivered domain.");
                for (std::size_t i = 0; i < mesh.edges.size(); ++i) {
                    work.tick();
                    if (!barrier(i))
                        continue;
                    const auto &edge = mesh.edges[i];
                    const auto &a = mesh.vertices[edge.a], &b = mesh.vertices[edge.b];
                    if (seed.point.x() >= std::min(a.x, b.x) &&
                        seed.point.x() <= std::max(a.x, b.x) &&
                        seed.point.y() >= std::min(a.y, b.y) &&
                        seed.point.y() <= std::max(a.y, b.y) &&
                        ConstrainedDelaunay::orientExact({a.x, a.y}, {b.x, b.y}, seed.point) == 0)
                        fail("region_seed_on_constraint",
                             "Choose a region seed strictly inside its constraint component.");
                }
                assign(cell, seed.region);
            }
            for (Index i = 0; i < mesh.cells.size(); ++i) {
                work.tick();
                auto at = labels.find(root(i));
                if (at != labels.end())
                    mesh.cells[i].region = at->second;
            }
        }
        for (const auto &edge : mesh.edges) {
            work.tick();
            const auto key = edgeKey(edge.a, edge.b);
            const auto found = std::lower_bound(
                records.begin(), records.end(), key,
                [](const Face &face, std::uint64_t value) { return face.key < value; });
            if (found == records.end() || found->key != key)
                fail("unattached_constraint",
                     "A required edge is not incident to a delivered cell.");
        }
        if (o.strictSizing && report.transitionConflicts && !planned.patches.empty() &&
            attempt < 3) {
            for (const auto &e : report.examples)
                if (e.code == "transition") {
                    auto owner = [&](Index cell) {
                        for (std::size_t i = 0; i < patchCellBegins.size(); ++i)
                            if (cell >= patchCellBegins[i] &&
                                cell < patchCellBegins[i] + planned.patches[i].quads.size())
                                return planned.regions[i];
                        return -1;
                    };
                    const auto region = owner(e.cell);
                    if (region >= 0)
                        throw Retry{region,
                                    "Delivered patch transition exceeds the requested ratio."};
                    for (int region : planned.regions)
                        if (region >= 0)
                            throw Retry{region,
                                        "Delivered mixed transition exceeds the requested ratio."};
                }
        }
        if (o.strictSizing &&
            (report.sizeConflicts || report.edgeConflicts || report.transitionConflicts))
            fail("unresolved_size",
                 "Requested size/edge/transition requirements remain unresolved.");
        if (o.requireTerrainCertification && (report.terrainConflicts || report.terrainUnknown))
            fail("unverified_terrain", "Terrain tolerance or coverage could not be certified.");
        report.status =
            (report.belowMinimum || report.sizeConflicts || report.edgeConflicts ||
             report.transitionConflicts || report.terrainConflicts || report.terrainUnknown)
                ? RunStatus::CompleteWithExceptions
                : RunStatus::Complete;
        report.counts.vertices = mesh.vertices.size();
        report.counts.triangles = mesh.cells.size() - planned.cells;
        report.counts.quads = planned.cells;
        report.code = "complete";
        report.message = "Mesh job complete.";
    } catch (const Retry &e) {
        *retryRegion = e.region;
        *retryReason = e.reason;
        report.code = "patch_retry";
        report.message = e.reason;
        result.mesh = {};
        result.inputVertexToOutput.clear();
    } catch (const Stop &e) {
        report.status = e.status;
        report.code = e.code;
        report.message = e.message;
        result.mesh = {};
        result.inputVertexToOutput.clear();
    } catch (const std::bad_alloc &) {
        report.status = RunStatus::ResourceLimit;
        report.code = "allocation";
        report.message = "Insufficient memory.";
        result.mesh = {};
        result.inputVertexToOutput.clear();
    } catch (const std::exception &e) {
        report.status = RunStatus::Failed;
        report.code = "provider_exception";
        report.message = e.what();
        result.mesh = {};
        result.inputVertexToOutput.clear();
    } catch (...) {
        report.status = RunStatus::Failed;
        report.code = "exception";
        report.message = "Unknown job exception.";
        result.mesh = {};
        result.inputVertexToOutput.clear();
    }
    report.seconds = seconds(start);
    if (*retryRegion == -1 && (!thisPass || thisPass->final))
        publishCompleted(events, report);
    return result;
}
// One pass of the job: its attempts, each retry repairing or dropping the patch it blames.
// A quad region's or fixed patch's corner meant to lie on a boundary or line and computed by the
// caller as a point on that segment lands a few ulps off it on a slanted edge, and the exact
// predicates then see a crossing or a sliver ("cdt: constraint crosses another constraint" on
// 0.3.3, 2026-12-20). A corner within 1e-9 of the coordinate magnitude of an outer, hole or line
// segment is moved onto it and the segment is split there, so both constraints share the vertex;
// one that near a path vertex takes the vertex. A corner exactly on a segment is left to the CDT,
// which splits the constraint at it. Returns the adjusted request, or nothing when no corner
// moved; runPasses() trims the appended split points from inputVertexToOutput.
static std::optional<JobRequest> snapCornersToPaths(const JobRequest &r)
{
    using namespace native_detail;
    std::optional<JobRequest> out;
    struct Split {
        std::size_t path, segment;
        double t;
        Index vertex;
    };
    std::vector<Split> splits;
    std::unordered_map<Coordinate, Index, CoordinateHash> added;
    std::int64_t nextId = 0;
    for (auto id : r.pointIds)
        nextId = std::max(nextId, id);
    auto adjusted = [&]() -> JobRequest & {
        if (!out)
            out = r;
        return *out;
    };
    auto snappable = [](const Path &path) {
        return path.kind == PathKind::Outer || path.kind == PathKind::Hole ||
               path.kind == PathKind::Line;
    };
    auto tolerance = [](std::initializer_list<Point2> points) {
        double m = 1;
        for (auto p : points)
            m = std::max({m, std::abs(p.x()), std::abs(p.y())});
        return 1e-9 * m;
    };
    auto distance = [](Point2 a, Point2 b) { return std::hypot(a.x() - b.x(), a.y() - b.y()); };
    auto snap = [&](Point2 p, Point2 *q) {
        for (const auto &path : r.paths) {
            if (!snappable(path))
                continue;
            for (auto v : path.vertices) {
                const Point2 a = r.points[v];
                if (a.x() == p.x() && a.y() == p.y())
                    return false;
                if (distance(a, p) <= tolerance({a, p})) {
                    *q = a;
                    return true;
                }
            }
        }
        for (std::size_t i = 0; i < r.paths.size(); ++i) {
            const auto &path = r.paths[i];
            if (!snappable(path))
                continue;
            const std::size_t n = path.vertices.size(), segments = closedPath(path) ? n : n - 1;
            for (std::size_t k = 0; k < segments; ++k) {
                const Point2 a = r.points[path.vertices[k]],
                             b = r.points[path.vertices[(k + 1) % n]], d = b - a;
                const double len2 = Point2::dotProduct(d, d);
                if (!(len2 > 0))
                    continue;
                const double t = Point2::dotProduct(p - a, d) / len2;
                if (!(t > 0 && t < 1))
                    continue;
                const Point2 foot = a + d * t;
                if (distance(foot, p) > tolerance({a, b, p}))
                    continue;
                if (ConstrainedDelaunay::orientExact(a, b, p) == 0)
                    return false;
                Index vertex;
                auto found = added.find(coordinate(foot));
                if (found != added.end())
                    vertex = found->second;
                else {
                    auto &w = adjusted();
                    vertex = Index(w.points.size());
                    w.points.push_back(foot);
                    if (!w.pointIds.empty())
                        w.pointIds.push_back(++nextId);
                    if (!w.pointMarkers.empty())
                        w.pointMarkers.push_back(0);
                    if (!w.pointElevations.empty())
                        w.pointElevations.push_back(std::numeric_limits<double>::quiet_NaN());
                    added.emplace(coordinate(foot), vertex);
                    splits.push_back({i, k, t, vertex});
                }
                *q = foot;
                return true;
            }
        }
        return false;
    };
    for (std::size_t ri = 0; ri < r.quadRegions.size(); ++ri) {
        const auto &region = r.quadRegions[ri];
        if (region.isBackground || region.automaticCandidate)
            continue;
        for (int k = 0; k < region.ring.size(); ++k) {
            Point2 q;
            if (snap(region.ring[k], &q))
                adjusted().quadRegions[ri].ring[k] = q;
        }
    }
    for (std::size_t pi = 0; pi < r.fixedPatches.size(); ++pi) {
        const auto &patch = r.fixedPatches[pi];
        std::vector<char> seen(patch.xy.size(), 0);
        for (auto edge : patch.boundarySegments)
            for (int v : {edge.first, edge.second}) {
                if (v < 0 || v >= patch.xy.size() || seen[v])
                    continue;
                seen[v] = 1;
                Point2 q;
                if (snap(patch.xy[v], &q))
                    adjusted().fixedPatches[pi].xy[v] = q;
            }
    }
    if (!out)
        return out;
    // Per path, later segments first so earlier insertions keep their positions; along one
    // segment in order.
    std::sort(splits.begin(), splits.end(), [](const Split &a, const Split &b) {
        return a.path != b.path         ? a.path < b.path
               : a.segment != b.segment ? a.segment > b.segment
                                        : a.t < b.t;
    });
    for (std::size_t i = 0; i < splits.size();) {
        std::size_t j = i;
        std::vector<Index> inserted;
        while (j < splits.size() && splits[j].path == splits[i].path &&
               splits[j].segment == splits[i].segment)
            inserted.push_back(splits[j++].vertex);
        auto &vertices = out->paths[splits[i].path].vertices;
        vertices.insert(vertices.begin() + splits[i].segment + 1, inserted.begin(), inserted.end());
        i = j;
    }
    return out;
}
static JobResult runPasses(const JobRequest &original, const Providers &providers,
                           EventChannel *events, Pass *thisPass)
{
    const auto snapped = snapCornersToPaths(original);
    const JobRequest *request = snapped ? &*snapped : &original;
    std::optional<JobRequest> repaired;
    std::vector<plan::PatchDecision> history;
    std::set<PatchKey> leakedPairs;
    auto diagnostic = [&](const std::string &reason) {
        if (events) {
            Event event;
            event.kind = EventKind::Diagnostic;
            event.stage = "patch_retry";
            event.message = reason;
            events->publish(std::move(event));
        }
    };
    for (int attempt = 0; attempt <= 3; ++attempt) {
        int region = -1;
        std::string reason;
        auto result = runAttempt(*request, providers, events, attempt, &region, &reason, nullptr,
                                 nullptr, &leakedPairs, thisPass);
        result.report.planningRetries = attempt;
        if (region == -1) {
            for (auto &d : history)
                if (result.report.planning.size() < 256)
                    result.report.planning.push_back(std::move(d));
            if (result.inputVertexToOutput.size() > original.points.size())
                result.inputVertexToOutput.resize(original.points.size());
            return result;
        }
        if (region == -2) {
            // A bank pair's or Legacy region patch's ring leaked (runAttempt recorded it): the
            // same attempt without it.
            diagnostic(reason);
            --attempt;
            continue;
        }
        if (!repaired)
            repaired = *request;
        plan::PatchDecision decision;
        decision.region = region;
        decision.reason = reason;
        decision.repairRounds = attempt + 1;
        if (std::size_t(region) < repaired->quadRegions.size()) {
            auto &r = repaired->quadRegions[region];
            decision.source = r.tag;
            // Legacy regions are never required: their patches fall back to triangles.
            decision.required = original.options.patchRouting == PatchRouting::Unified &&
                                (r.requireMapped || r.directionalSpacing);
            if (decision.required) {
                const double size = r.spacing > 0 ? r.spacing : repaired->options.maximumSize;
                r.spacing = size * .5;
                if (r.directionalSpacing) {
                    r.hAlong *= .5;
                    r.hAcross *= .5;
                }
                decision.disposition = plan::PatchDisposition::Repaired;
            } else {
                r.mode = plan::QuadRegionMode::TrianglesOnly;
                decision.disposition = plan::PatchDisposition::Triangles;
            }
        } else {
            repaired->options.automaticBlocks = false;
            decision.source = "automatic blocks";
            decision.disposition = plan::PatchDisposition::Triangles;
        }
        history.push_back(decision);
        request = &*repaired;
        diagnostic(reason);
    }
    JobResult result;
    result.report.status = RunStatus::Infeasible;
    result.report.code = "patch_retry_limit";
    result.report.message = "Mixed interface retries exhausted.";
    return result;
}
// JobOptions::hilbertOrder: deliver a complete mesh in Hilbert order and carry the result's vertex
// and cell indices along.
static void deliverHilbertOrder(JobResult &result, const JobOptions &o)
{
    if (!o.hilbertOrder || !result.report.complete())
        return;
    std::vector<Index> vertexMap, cellMap;
    reorderHilbert(result.mesh, &vertexMap, &cellMap);
    for (auto &v : result.inputVertexToOutput)
        if (v != missingIndex)
            v = vertexMap[v];
    for (auto &e : result.report.examples)
        if (e.cell != missingIndex)
            e.cell = cellMap[e.cell];
}
JobResult runJob(const JobRequest &original, const Providers &providers, EventChannel *events)
{
    const auto &o = original.options;
    if (!o.automaticBlocks || o.patchRouting != PatchRouting::Legacy ||
        o.cells != CellPlan::AutomaticMixed) {
        auto result = runPasses(original, providers, events, nullptr);
        deliverHilbertOrder(result, o);
        return result;
    }
    // Legacy automatic blocks, as the desktop dialog's pilot pass (meshgenerationdialog.cpp
    // 2537-2602): mesh without blocks, place blocks where that mesh is nearly uniform and no
    // feature runs, and mesh again with them as quad regions; keep the first mesh when the second
    // pass fails.
    JobRequest request = original;
    request.options.automaticBlocks = false;
    Pass pilot;
    pilot.final = false;
    auto result = runPasses(request, providers, events, &pilot);
    if (result.report.complete()) {
        plan::Vector<plan::Vector<Point2>> blockers;
        Box2 extent;
        bool first = true;
        for (const auto &path : request.paths) {
            plan::Vector<Point2> line;
            for (auto v : path.vertices)
                line.append(request.points[v]);
            if (closedPath(path) && !line.empty())
                line.append(line.first());
            if (path.kind == PathKind::Outer) {
                const auto box = plan::Polygon(line).boundingRect();
                extent = first ? box : extent.united(box);
                first = false;
            }
            blockers.append(std::move(line));
        }
        for (const auto &line : pilot.keptLines)
            blockers.append(plan::Vector<Point2>(line));
        for (auto q : nodesOf(request))
            blockers.append(plan::Vector<Point2>{q, q});
        const double minCell = o.minimumTarget > 0 ? o.minimumTarget
                                                   : .25 * o.maximumSize / o.stripSizeScale;
        const double pitch =
            std::max(4 * minCell, std::max(extent.width(), extent.height()) / 3000);
        const auto &mesh = result.mesh;
        plan::MeshResult pilotMesh;
        pilotMesh.ok = true;
        pilotMesh.vertices.borrow(
            &mesh.vertices, mesh.vertices.size(), [](const void *p, std::size_t i) {
                const auto &v = (*static_cast<const std::vector<Point3> *>(p))[i];
                return plan::MeshVertex{{v.x, v.y}, v.z};
            });
        pilotMesh.triangles.borrow(
            &mesh.cells, mesh.cells.size(), [](const void *p, std::size_t i) {
                const auto &c = (*static_cast<const std::vector<Cell> *>(p))[i];
                plan::MeshTriangle t;
                t.v0 = c.vertices[0];
                t.v1 = c.vertices[1];
                t.v2 = c.vertices[2];
                t.v3 = c.count == 4 ? int(c.vertices[3]) : -1;
                return t;
            });
        plan::QuadBlockOptions options;
        options.minSpacing = 2 * minCell;
        options.maxBlocks = o.maximumAutomaticBlocks;
        const auto blocks =
            plan::placeQuadBlocks(plan::quadBlockGridFromMesh(pilotMesh, pitch, blockers), options);
        if (!blocks.empty()) {
            const auto callerRegions = request.quadRegions.size();
            request.quadRegions.insert(request.quadRegions.end(), blocks.begin(), blocks.end());
            auto second = runPasses(request, providers, events, &pilot);
            if (second.report.complete() || second.report.status == RunStatus::Cancelled) {
                const auto quadsBefore = result.report.counts.quads;
                result = std::move(second);
                if (result.report.complete()) {
                    result.report.openBlocksEmbedded = std::count_if(
                        pilot.patchRegions.begin(), pilot.patchRegions.end(),
                        [&](int region) { return region >= int(callerRegions); });
                    result.report.openBlockQuads = result.report.counts.quads - quadsBefore;
                }
            } else if (result.report.planning.size() < 256) {
                plan::PatchDecision d;
                d.source = "automatic blocks";
                d.reason = "Open blocks dropped: " + second.report.message;
                result.report.planning.push_back(d);
            }
        }
        result.report.openBlocksPlaced = blocks.size();
    }
    result.report.resolvedOptions.automaticBlocks = o.automaticBlocks;
    deliverHilbertOrder(result, o);
    publishCompleted(events, result.report);
    return result;
}

}
