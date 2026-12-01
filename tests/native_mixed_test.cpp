// SPDX-License-Identifier: Apache-2.0
#include "meshkit/job.hpp"
#include "meshkit/blocks.hpp"
#include "meshkit/constraints.hpp"
#include "meshkit/constraintaudit.hpp"
#include <iostream>
#include <stdexcept>
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x))                                                                                  \
            throw std::runtime_error(std::string(#x) + ":" + std::to_string(__LINE__));            \
    } while (false)
using namespace meshkit;
JobRequest request()
{
    JobRequest r;
    r.points = {{0, 0}, {20, 0}, {20, 20}, {0, 20}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer, 10, 1, true}};
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.maximumSize = 4;
    r.options.minimumTarget = .5;
    r.options.minimumAngleDegrees = 20;
    r.options.adjacentRatio = 3;
    return r;
}
plan::QuadRegion region(double x0, double y0, double x1, double y1, double h = 2)
{
    plan::QuadRegion r;
    r.ring = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
    r.spacing = h;
    r.requireMapped = true;
    return r;
}
void complete(const JobResult &r)
{
    if (!r.report.complete())
        throw std::runtime_error(r.report.code + ": " + r.report.message);
    CHECK(validateMesh(r.mesh).complete());
    double area = 0;
    for (auto c : r.mesh.cells) {
        auto p = r.mesh.vertices[c.vertices[0]];
        for (int k = 1; k + 1 < c.count; ++k) {
            auto a = r.mesh.vertices[c.vertices[k]], b = r.mesh.vertices[c.vertices[k + 1]];
            area += ((a.x - p.x) * (b.y - p.y) - (a.y - p.y) * (b.x - p.x)) * .5;
        }
    }
    CHECK(std::abs(area - 400) < 1e-7);
}
void fieldGridBounds()
{
    int samples = 0;
    const auto size = [&](const Box2 &box) {
        ++samples;
        return 2. + box.left() + 10. * box.top();
    };
    const auto grid = plan::quadBlockGridFromField({0, 0, 3, 2}, 1, size, {}, {}, 6);
    CHECK(grid.isValid() && grid.cols == 3 && grid.rows == 2 && samples == 6);
    CHECK(std::abs(grid.h[5] - .9 * 14.) < 1e-5);
    samples = 0;
    CHECK(!plan::quadBlockGridFromField({0, 0, 3, 2}, 1, size, {}, {}, 5).isValid());
    CHECK(samples == 0);
    // Above 2^53, floating-point multiplication rounds this odd cell count down
    // to the requested limit. Reject exactly before attempting any allocation.
    constexpr std::int64_t side = 95'000'001;
    CHECK(!plan::quadBlockGridFromField({0, 0, double(side), double(side)}, 1, size,
                                      {}, {}, side * side - 1).isValid());
    CHECK(samples == 0);
    const auto blocked = plan::quadBlockGridFromField(
        {0, 0, 6, 6}, 1, size, {{{3, 0}, {3, 6}}});
    CHECK(blocked.isValid());
    for (int row = 0; row < blocked.rows; ++row) {
        CHECK(std::isfinite(blocked.h[std::ptrdiff_t(row) * blocked.cols]));
        CHECK(!std::isfinite(blocked.h[std::ptrdiff_t(row) * blocked.cols + 3]));
    }
    samples = 0;
    CHECK(!plan::quadBlockGridFromField({0, 0, 3, 2}, 1, size, {}, [] { return true; }).isValid());
    CHECK(samples == 0);
}

// The desktop's lattice seeding test (test_meshgenerator_v2.cpp,
// latticeSeedingMakesTrianglesNearEquilateral) with Legacy sizing: a minimum of 8 and a target of
// 40, both times 1.22, around a building hole, a marked line and a node 7 from a lattice point.
JobResult latticeMesh(double spacing, double maximum, int smoothing)
{
    JobRequest r;
    r.points = {{0, 0},     {1000, 0},  {1000, 800}, {0, 800},  {300, 300},  {420, 300},
                {420, 380}, {300, 380}, {50, 650},   {950, 600}, {700, 186}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer},
               {{4, 5, 6, 7}, PathKind::Hole},
               {{8, 9}, PathKind::Line, 7}};
    r.options.minimumTarget = 8;
    r.options.maximumSize = maximum;
    r.options.latticeSpacing = spacing;
    r.options.smoothingPasses = smoothing;
    r.options.strictSizing = false;
    auto result = runJob(r);
    if (!result.report.complete())
        throw std::runtime_error(result.report.code + ": " + result.report.message);
    CHECK(validateMesh(result.mesh).complete());
    CHECK(result.report.constraintAuditPassed);
    return result;
}
struct Shapes {
    double nearEquilateral = 0, meanMinimum = 0, worst = 180;
};
Shapes shapes(const Mesh &m)
{
    Shapes s;
    int good = 0;
    for (const auto &c : m.cells) {
        double low = 180, high = 0;
        for (int k = 0; k < 3; ++k) {
            const auto p = m.vertices[c.vertices[k]], a = m.vertices[c.vertices[(k + 1) % 3]],
                       b = m.vertices[c.vertices[(k + 2) % 3]];
            const double ux = a.x - p.x, uy = a.y - p.y, vx = b.x - p.x, vy = b.y - p.y;
            const double angle = std::acos(std::clamp((ux * vx + uy * vy) /
                                                          (std::hypot(ux, uy) * std::hypot(vx, vy)),
                                                      -1., 1.)) *
                                 180 / 3.141592653589793;
            low = std::min(low, angle);
            high = std::max(high, angle);
        }
        s.meanMinimum += low;
        s.worst = std::min(s.worst, low);
        if (low >= 45 && high <= 75)
            ++good;
    }
    s.nearEquilateral = double(good) / m.cells.size();
    s.meanMinimum /= m.cells.size();
    return s;
}
void onLattice(const JobResult &result, double spacing)
{
    const double dy = spacing * std::sqrt(3.) / 2;
    const double segments[10][4] = {
        {0, 0, 1000, 0},       {1000, 0, 1000, 800},  {1000, 800, 0, 800}, {0, 800, 0, 0},
        {300, 300, 420, 300},  {420, 300, 420, 380},  {420, 380, 300, 380}, {300, 380, 300, 300},
        {50, 650, 950, 600},   {700, 186, 700, 186}};
    std::set<std::pair<double, double>> lattice;
    int line = 0;
    for (double y = dy / 2; y < 800; y += dy, ++line)
        for (double x = (line & 1 ? spacing / 2 : 0) + spacing / 4; x < 1000; x += spacing)
            lattice.insert({x, y});
    std::uint64_t seeds = 0;
    for (const auto &v : result.mesh.vertices) {
        if (!lattice.count({v.x, v.y}))
            continue;
        ++seeds;
        for (const auto &g : segments) {
            const double dx = g[2] - g[0], dz = g[3] - g[1], l = dx * dx + dz * dz,
                         u = l > 0 ? std::clamp(((v.x - g[0]) * dx + (v.y - g[1]) * dz) / l, 0., 1.)
                                   : 0.;
            CHECK(std::hypot(g[0] + u * dx - v.x, g[1] + u * dz - v.y) >= spacing / 2);
        }
    }
    CHECK(seeds > 0 && seeds == result.report.latticeSeeds);
}
void latticeSeeding()
{
    const auto off = latticeMesh(0, 1.22 * 40, 0), on = latticeMesh(1.22 * 8, 1.22 * 40, 0),
               smooth = latticeMesh(1.22 * 8, 1.22 * 40, 3);
    CHECK(off.report.latticeSeeds == 0 && on.report.latticeSeeds > 0);
    const auto a = shapes(off.mesh), b = shapes(on.mesh), c = shapes(smooth.mesh);
    std::cout << "near-equilateral off " << 100 * a.nearEquilateral << "% / on "
              << 100 * b.nearEquilateral << "% / smoothed " << 100 * c.nearEquilateral
              << "%; mean minimum angle " << a.meanMinimum << " / " << b.meanMinimum << " / "
              << c.meanMinimum << "; worst " << a.worst << " / " << b.worst << " / " << c.worst
              << "; cells " << off.mesh.cells.size() << " / " << on.mesh.cells.size() << " / "
              << smooth.mesh.cells.size() << "; seeds " << on.report.latticeSeeds << '\n';
    CHECK(b.nearEquilateral > a.nearEquilateral);
    CHECK(b.meanMinimum > a.meanMinimum);
    CHECK(b.worst >= 29);
    CHECK(c.nearEquilateral >= b.nearEquilateral);
    CHECK(c.worst >= b.worst - 1e-9);
    // Without smoothing the seeds stay where they were inserted: with a uniform bound, every one is
    // a point of the one band's lattice at least half a spacing from every constraint and node.
    // 48.8 falls in [39.04, 78.08); 14.64 in the first band, [9.76, 19.52), along the whole line.
    onLattice(on, 4 * 1.22 * 8);
    onLattice(latticeMesh(1.22 * 8, 1.22 * 12, 0), 1.22 * 8);
    // No size bound anywhere: nothing is seeded, as the desktop.
    CHECK(latticeMesh(1.22 * 8, 0, 0).report.latticeSeeds == 0);
}

// The desktop's conduit strips (meshgenerator.cpp 2622-2720) on a 200 by 100 domain with a conduit
// from (20, 50) to (180, 50) between two nodes: width 6, a target of 10 (12.2 under Legacy sizing,
// scale 1.22), minimum 2. By the desktop's rules the strip stops one width short of each end and has
// two quads across; the end nodes, 6 from the strip's ends, leave room 3 beside it, so stations
// come every 148 / 50 along: 100 quads, the conduit on the middle row.
JobRequest stripRequest(std::vector<Point2> extra = {}, std::vector<Path> extraPaths = {})
{
    JobRequest r;
    r.points = {{0, 0}, {200, 0}, {200, 100}, {0, 100}, {20, 50}, {180, 50}};
    r.points.insert(r.points.end(), extra.begin(), extra.end());
    r.pointMarkers.assign(r.points.size(), 0);
    r.pointMarkers[4] = r.pointMarkers[5] = 1;
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer}, {{4, 5}, PathKind::Line, 7, 3}};
    r.paths.insert(r.paths.end(), extraPaths.begin(), extraPaths.end());
    r.stripWidths.assign(r.paths.size(), 0);
    r.stripWidths[1] = 6;
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.maximumSize = 12.2;
    r.options.minimumTarget = 2;
    r.options.stripSizeScale = 1.22;
    r.options.strictSizing = false;
    return r;
}
const plan::PatchDecision *decision(const JobResult &r, const std::string &source)
{
    for (const auto &d : r.report.planning)
        if (d.source == source)
            return &d;
    return nullptr;
}
void conduitStrips()
{
    auto result = runJob(stripRequest());
    if (!result.report.complete())
        throw std::runtime_error(result.report.code + ": " + result.report.message);
    CHECK(validateMesh(result.mesh).complete() && result.report.constraintAuditPassed);
    const auto *d = decision(result, "conduit:3");
    CHECK(d && d->disposition == plan::PatchDisposition::Accepted && d->cells == 100);
    CHECK(result.report.stripsPlaced == 1 && result.report.stripsDropped == 0);
    CHECK(result.report.counts.quads == 100 && result.inputVertexToOutput.size() == 6);
    // The conduit stays whole as marker-7 edges: the middle row and both plain ends, 160 long.
    double length = 0;
    for (const auto &e : result.mesh.edges)
        if (e.marker == 7) {
            const auto a = result.mesh.vertices[e.a], b = result.mesh.vertices[e.b];
            CHECK(std::abs(a.y - 50) < 1e-9 && std::abs(b.y - 50) < 1e-9);
            length += std::hypot(b.x - a.x, b.y - a.y);
        }
    CHECK(std::abs(length - 160) < 1e-9);
    // The quads span x 26..174 and y 47..53.
    for (const auto &c : result.mesh.cells)
        if (c.count == 4)
            for (int k = 0; k < 4; ++k) {
                const auto v = result.mesh.vertices[c.vertices[k]];
                CHECK(v.x > 26 - 1e-9 && v.x < 174 + 1e-9 && std::abs(v.y - 50) < 3 + 1e-9);
            }
    // Refusals keep the conduit a plain line: a line 2 away crowds it, a node inside, too short.
    auto crowded = runJob(stripRequest({{40, 52}, {160, 52}}, {{{6, 7}, PathKind::Line}}));
    CHECK(crowded.report.complete() && crowded.report.counts.quads == 0);
    CHECK(decision(crowded, "conduit:3")->reason.find("crowds another constraint") != std::string::npos);
    auto node = runJob(stripRequest({{100, 51}}));
    CHECK(node.report.complete() && node.report.counts.quads == 0 && node.report.stripsDropped == 1);
    CHECK(decision(node, "conduit:3")->reason == "a node lies inside it");
    auto inside = runJob(stripRequest({{90, 49.5}, {110, 49.5}}, {{{6, 7}, PathKind::Line}}));
    CHECK(inside.report.complete() && decision(inside, "conduit:3")->reason == "another constraint lies inside it");
    // Width 30, cut back 30: the target 10 (not the scaled 12.2) gives four quads across, and the
    // room left by the end nodes 10 along: 40 quads.
    auto wide = stripRequest();
    wide.stripWidths[1] = 30;
    auto wider = runJob(wide);
    CHECK(wider.report.complete() && decision(wider, "conduit:3")->cells == 40);
    auto shortLine = stripRequest();
    shortLine.points[5] = {35, 50};
    auto short_ = runJob(shortLine);
    CHECK(short_.report.complete() && decision(short_, "conduit:3")->reason == "it is shorter than three widths");
    // A turn of more than 45 degrees cuts the conduit into two runs, each with its own strip.
    auto bent = stripRequest({{100, 50}});
    bent.points[5] = {100, 95};
    bent.points[4] = {20, 20};
    bent.paths[1].vertices = {4, 6, 5};
    bent.pointMarkers[6] = 0;
    auto turned = runJob(bent);
    CHECK(turned.report.complete());
    int strips = 0;
    for (const auto &e : turned.report.planning)
        strips += e.source == "conduit:3";
    CHECK(strips == 2 && turned.report.stripsPlaced + turned.report.stripsDropped == 2);
    // Widths: one per path, only on open lines, and quads allowed.
    auto bad = stripRequest();
    bad.stripWidths[0] = 6;
    CHECK(runJob(bad).report.code == "strip_width");
    bad = stripRequest();
    bad.stripWidths.pop_back();
    CHECK(runJob(bad).report.code == "strip_width");
    bad = stripRequest();
    bad.options.cells = CellPlan::Triangles;
    CHECK(runJob(bad).report.code == "strip_width");
}

// The desktop's two patch routings (meshgenerator.cpp 2527-2621) on a 200 by 100 domain, size 10,
// floor (minimum target) 2. Legacy maps each four-sided region on its own at its spacing: the
// square (80, 30)-(120, 70) at 10 is 4 by 4 quads of side 10; without a spacing the smallest size
// along its ring, 12.2 / 1.22 = 10, gives the same. A parallelogram whose corners turn 63.4 and
// 116.6 degrees is not four-sided by classifyQuadRegion (90 +- 25), so triangles, but the joint
// planner (four turns over 30 degrees) maps it. Two squares sharing the side x = 80 crowd each
// other's ring (0 < 2 apart): Legacy refuses both, the planner shares the side.
JobRequest routingRequest(PatchRouting routing, std::vector<std::vector<Point2>> rings,
                          double h = 10)
{
    JobRequest r;
    r.points = {{0, 0}, {200, 0}, {200, 100}, {0, 100}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer}};
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.maximumSize = 10;
    r.options.minimumTarget = 2;
    r.options.strictSizing = false;
    r.options.patchRouting = routing;
    for (const auto &ring : rings) {
        plan::QuadRegion q;
        q.ring = plan::Polygon(ring);
        q.spacing = h;
        r.quadRegions.push_back(q);
    }
    return r;
}
JobResult completed(const JobRequest &r)
{
    auto result = runJob(r);
    if (!result.report.complete())
        throw std::runtime_error(result.report.code + ": " + result.report.message);
    CHECK(validateMesh(result.mesh).complete() && result.report.constraintAuditPassed);
    return result;
}
void patchRouting()
{
    const std::vector<Point2> square = {{80, 30}, {120, 30}, {120, 70}, {80, 70}};
    auto result = completed(routingRequest(PatchRouting::Legacy, {square}));
    CHECK(result.report.counts.quads == 16 && result.report.plannedPatches == 1);
    const auto *d = decision(result, "region:0");
    CHECK(d && d->disposition == plan::PatchDisposition::Accepted && d->cells == 16 &&
          d->reason == "Legacy mapped patch accepted.");
    for (const auto &c : result.mesh.cells)
        if (c.count == 4)
            for (int k = 0; k < 4; ++k) {
                const auto v = result.mesh.vertices[c.vertices[k]];
                CHECK(v.x == 80 + 10 * std::round((v.x - 80) / 10) && v.x >= 80 && v.x <= 120);
                CHECK(v.y == 30 + 10 * std::round((v.y - 30) / 10) && v.y >= 30 && v.y <= 70);
            }
    // The patch's boundary is the region's outline: one Region path of its 16 stations.
    int outlines = 0;
    for (const auto &p : result.mesh.paths)
        if (p.kind == PathKind::Region) {
            ++outlines;
            CHECK(p.closed && p.vertices.size() == 16);
        }
    CHECK(outlines == 1);
    auto derived = routingRequest(PatchRouting::Legacy, {square}, 0);
    derived.options.maximumSize = 12.2;
    derived.options.stripSizeScale = 1.22;
    CHECK(completed(derived).report.counts.quads == 16);
    // The ring's size is at least the floor: 2.44 / 1.22 = 2 is raised to the minimum target 2.4,
    // round(40 / 2.4) = 17 quads a side.
    derived.options.maximumSize = 2.44;
    derived.options.minimumTarget = 2.4;
    CHECK(completed(derived).report.counts.quads == 17 * 17);
    const std::vector<Point2> skewed = {{60, 30}, {120, 30}, {140, 70}, {80, 70}};
    result = completed(routingRequest(PatchRouting::Legacy, {skewed}));
    CHECK(result.report.counts.quads == 0);
    CHECK(decision(result, "region:0")->reason ==
          "not four-sided, so triangles inside (split it into four-sided pieces for quads)");
    result = completed(routingRequest(PatchRouting::Unified, {skewed}));
    CHECK(result.report.counts.quads > 0 &&
          decision(result, "region:0")->disposition == plan::PatchDisposition::Accepted);
    const std::vector<Point2> left = {{40, 30}, {80, 30}, {80, 70}, {40, 70}};
    result = completed(routingRequest(PatchRouting::Legacy, {left, square}));
    CHECK(result.report.counts.quads == 0);
    for (const char *source : {"region:0", "region:1"})
        CHECK(decision(result, source)->reason ==
              "no quads: it crosses or crowds another constraint or strip (keep a minimum cell "
              "size apart)");
    result = completed(routingRequest(PatchRouting::Unified, {left, square}));
    CHECK(result.report.counts.quads == 32 && result.report.sharedSides >= 1);
    // A node inside, triangles requested or triangles only; a required region needs Unified.
    auto node = routingRequest(PatchRouting::Legacy, {square});
    node.points.push_back({100, 50});
    CHECK(decision(completed(node), "region:0")->reason == "no quads: a node lies inside it");
    auto local = routingRequest(PatchRouting::Legacy, {square});
    local.quadRegions[0].mode = plan::QuadRegionMode::TrianglesOnly;
    CHECK(decision(completed(local), "region:0")->reason == "triangles requested");
    local.quadRegions[0].mode = plan::QuadRegionMode::Auto;
    local.options.cells = CellPlan::Triangles;
    result = completed(local);
    CHECK(result.report.counts.quads == 0 &&
          decision(result, "region:0")->reason == "global triangles-only mode");
    // The patch gate (limits and triangles-only masks) applies only with a footprint-scaled terrain
    // tolerance, as the desktop's Legacy with terrainToleranceForFootprint: a terrain bound of 1
    // over a tolerance of 0.1 refuses the patch then, and not with the constant tolerance.
    auto gated = routingRequest(PatchRouting::Legacy, {square});
    gated.options.terrainTolerance = .1;
    Providers rough;
    rough.elevation = [](double, double) { return 0.; };
    rough.terrainWitness = [](const Point2 *, const double *, Point2 *) { return 0.; };
    rough.terrainBound = [](const Point2 *, const double *) { return 1.; };
    result = runJob(gated, rough);
    CHECK(result.report.complete() && result.report.counts.quads == 16);
    gated.options.terrainPolicy.mode = TerrainToleranceMode::TargetSize;
    result = runJob(gated, rough);
    CHECK(result.report.complete() && result.report.counts.quads == 0);
    CHECK(decision(result, "region:0")->reason ==
          "no quads: Mapped cell exceeds the terrain error tolerance.");
    // A transition retry blaming a Legacy region drops it to triangles, directional or not: with a
    // ratio of 1.5 the 10-unit quads beside the triangles exceed it.
    auto directional = routingRequest(PatchRouting::Legacy, {square});
    directional.quadRegions[0].directionalSpacing = true;
    directional.quadRegions[0].hAlong = directional.quadRegions[0].hAcross = 10;
    directional.options.strictSizing = true;
    directional.options.adjacentRatio = 1.5;
    result = runJob(directional);
    bool retried = false;
    for (const auto &d : result.report.planning)
        if (d.region == 0 && d.repairRounds == 1)
            retried = d.disposition == plan::PatchDisposition::Triangles && !d.required;
    CHECK(result.report.complete() && retried && result.report.planningRetries == 1 &&
          result.report.counts.quads == 0);
    auto required = routingRequest(PatchRouting::Legacy, {square});
    required.quadRegions[0].requireMapped = true;
    CHECK(runJob(required).report.code == "patch_routing");
    required.options.patchRouting = PatchRouting(7);
    CHECK(runJob(required).report.code == "option");
}
// Unified regions with skewed or bent sides, whose stations are interpolated off the ring's
// segments: as the desktop, a planned region is outlined by its patch's boundary (its ring
// dropped), so the job meshes them (it used to fail, the ring crossing the patch's edges). The
// browser's case: (20, 20), (60, 25), (65, 70), (15, 60) at spacing 5 in a 100 by 100 square, size
// 8, floor 2, attribute 7: its quads carry 7, the cells outside keep 0, and its delivered outline
// is the patch boundary (every vertex a quad corner). As triangles only, the ring is still delivered,
// on the ring. Two such regions sharing the side (60, 25)-(65, 70) share its stations: each edge of
// it is a side of one quad of each.
std::vector<Point3> regionOutline(const JobResult &r, std::int64_t id)
{
    for (const auto &p : r.mesh.paths)
        if (p.kind == PathKind::Region && p.id == id) {
            CHECK(p.closed);
            std::vector<Point3> out;
            for (auto v : p.vertices)
                out.push_back(r.mesh.vertices[v]);
            return out;
        }
    throw std::runtime_error("no outline " + std::to_string(id));
}
void unifiedOutlines()
{
    JobRequest r;
    r.points = {{0, 0}, {100, 0}, {100, 100}, {0, 100}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer}};
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.maximumSize = 8;
    r.options.minimumTarget = 2;
    r.options.strictSizing = false;
    plan::QuadRegion a;
    a.ring = {{20, 20}, {60, 25}, {65, 70}, {15, 60}};
    a.spacing = 5;
    a.attribute = 7;
    r.quadRegions = {a};
    auto result = completed(r);
    const auto *d = decision(result, "region:0");
    CHECK(d && d->disposition == plan::PatchDisposition::Accepted &&
          result.report.counts.quads == d->cells && d->cells > 0);
    std::set<std::pair<double, double>> corners;
    for (const auto &c : result.mesh.cells) {
        CHECK(c.region == (c.count == 4 ? 7 : 0));
        if (c.count == 4)
            for (int k = 0; k < 4; ++k)
                corners.insert({result.mesh.vertices[c.vertices[k]].x,
                                result.mesh.vertices[c.vertices[k]].y});
    }
    const auto outline = regionOutline(result, -1);
    CHECK(outline.size() >= 4);
    for (const auto &v : outline)
        CHECK(corners.count({v.x, v.y}));
    // Triangles only: the ring is the outline, every vertex on one of its four sides.
    auto local = r;
    local.quadRegions[0].mode = plan::QuadRegionMode::TrianglesOnly;
    result = completed(local);
    CHECK(result.report.counts.quads == 0);
    const auto &ring = local.quadRegions[0].ring;
    for (const auto &v : regionOutline(result, -1)) {
        bool on = false;
        for (int k = 0; k < 4; ++k) {
            const Point2 p = ring[k], q = ring[(k + 1) % 4];
            on |= std::abs((q.x() - p.x()) * (v.y - p.y()) - (q.y() - p.y()) * (v.x - p.x())) <
                      1e-9 * std::hypot(q.x() - p.x(), q.y() - p.y()) &&
                  v.x >= std::min(p.x(), q.x()) - 1e-9 && v.x <= std::max(p.x(), q.x()) + 1e-9;
        }
        CHECK(on);
    }
    // A bent side (a vertex turning 17 degrees, off the stations), planned after a repair round.
    JobRequest bent;
    bent.points = {{0, 0}, {200, 0}, {200, 100}, {0, 100}};
    bent.paths = {{{0, 1, 2, 3}, PathKind::Outer}};
    bent.options.cells = CellPlan::AutomaticMixed;
    bent.options.minimumTarget = 1;
    bent.options.strictSizing = false;
    plan::QuadRegion side;
    side.ring = {{130, 60}, {145, 57}, {170, 60}, {170, 90}, {130, 90}};
    side.spacing = 5;
    bent.quadRegions = {side};
    result = completed(bent);
    CHECK(result.report.counts.quads == decision(result, "region:0")->cells &&
          decision(result, "region:0")->disposition == plan::PatchDisposition::Repaired);
    for (const auto &v : regionOutline(result, -1))
        CHECK(v.x >= 130 && v.x <= 170 && v.y >= 57 && v.y <= 90);
    // Two skewed regions sharing a side, attributes 7 and 8.
    auto pair = r;
    plan::QuadRegion b;
    b.ring = {{60, 25}, {90, 30}, {95, 75}, {65, 70}};
    b.spacing = 5;
    b.attribute = 8;
    pair.quadRegions = {a, b};
    result = completed(pair);
    CHECK(result.report.sharedSides >= 1 && result.report.plannedPatches == 2);
    CHECK(result.report.counts.quads == decision(result, "region:0")->cells +
                                           decision(result, "region:1")->cells);
    std::map<std::pair<Index, Index>, std::vector<std::int32_t>> sides;
    std::map<std::int32_t, std::set<std::pair<double, double>>> regionCorners;
    for (const auto &c : result.mesh.cells) {
        CHECK(c.count == 4 ? c.region == 7 || c.region == 8 : c.region == 0);
        if (c.count == 4)
            for (int k = 0; k < 4; ++k) {
                const auto u = c.vertices[k], w = c.vertices[(k + 1) % 4];
                sides[{std::min(u, w), std::max(u, w)}].push_back(c.region);
                regionCorners[c.region].insert(
                    {result.mesh.vertices[u].x, result.mesh.vertices[u].y});
            }
    }
    // Each region's outline is its own patch's boundary.
    for (const auto &[id, attribute] : {std::pair<std::int64_t, std::int32_t>{-1, 7}, {-2, 8}})
        for (const auto &v : regionOutline(result, id))
            CHECK(regionCorners[attribute].count({v.x, v.y}));
    int shared = 0;
    for (const auto &[edge, owners] : sides) {
        const auto p = result.mesh.vertices[edge.first], q = result.mesh.vertices[edge.second];
        auto onSide = [](const Point3 &v) {
            return std::abs(45 * (v.x - 60) - 5 * (v.y - 25)) < 1e-9 * 45 && v.y >= 25 - 1e-9 &&
                   v.y <= 70 + 1e-9;
        };
        if (onSide(p) && onSide(q)) {
            CHECK(owners.size() == 2 && owners[0] != owners[1]);
            ++shared;
        }
    }
    CHECK(shared > 0);
}

// Strips and region patches (the conduit test's strip: width 6 along y = 50, ring y 47 to 53).
// Legacy places the region first, as the desktop, against the whole strip line; the strip then
// keeps a floor size (2) from it. A region from y = 55 (40 by 30 at 5: 8 by 6 quads) leaves the
// strip 2 clear: both placed in both routings. From y = 54 (31 high: 8 by round(6.2) = 6) it
// crowds the strip ring (1 apart): the strip is refused, the region kept. Around a short strip
// line (70 to 130) with its end nodes, Legacy refuses the region (a node inside) before the strip,
// which is placed; Unified places the strip and the planner then refuses the region.
void stripsAndRegions()
{
    for (auto routing : {PatchRouting::Legacy, PatchRouting::Unified}) {
        auto r = stripRequest();
        r.options.patchRouting = routing;
        plan::QuadRegion region;
        region.ring = {{60, 55}, {100, 55}, {100, 85}, {60, 85}};
        region.spacing = 5;
        r.quadRegions = {region};
        auto result = completed(r);
        CHECK(decision(result, "region:0")->cells == 48 && result.report.stripsPlaced == 1);
        r.quadRegions[0].ring = {{60, 54}, {100, 54}, {100, 85}, {60, 85}};
        result = completed(r);
        CHECK(result.report.stripsPlaced == 0 &&
              decision(result, "conduit:3")->reason.find("crowds another constraint") !=
                  std::string::npos);
        CHECK(decision(result, "region:0")->disposition == plan::PatchDisposition::Accepted);
        if (routing == PatchRouting::Legacy)
            CHECK(decision(result, "region:0")->cells == 48 && result.report.counts.quads == 48);
        auto inside = r;
        inside.points[4] = {70, 50};
        inside.points[5] = {130, 50};
        inside.quadRegions[0].ring = {{50, 35}, {150, 35}, {150, 65}, {50, 65}};
        result = completed(inside);
        CHECK(result.report.stripsPlaced == 1 &&
              decision(result, "region:0")->disposition == plan::PatchDisposition::Triangles);
        if (routing == PatchRouting::Legacy)
            CHECK(decision(result, "region:0")->reason == "no quads: a node lies inside it");
    }
}
// Legacy automatic blocks, as the desktop dialog's pilot pass: a 400 by 400 square at size 10
// meshed without blocks, blocks placed on that mesh's grid (pitch max(4 * 2.5, 400 / 3000) = 10,
// minimum spacing 5) and meshed again as quad regions. The same steps through the public API give
// the same mesh. Block spacings are size bands (1.3^9 = 10.6 here), so with strict sizing the
// second pass is refused and the first mesh kept. A line through the middle blocks its grid cells
// and their neighbors: no quad comes within 10 of it.
void pilotPass()
{
    JobRequest r;
    r.points = {{0, 0}, {400, 0}, {400, 400}, {0, 400}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer}};
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.automaticBlocks = true;
    r.options.patchRouting = PatchRouting::Legacy;
    r.options.maximumSize = 10;
    r.options.strictSizing = false;
    const auto result = completed(r);
    const auto &report = result.report;
    CHECK(report.openBlocksPlaced > 0 && report.openBlocksEmbedded == report.openBlocksPlaced);
    CHECK(report.openBlockQuads == report.counts.quads && report.counts.quads > 0);
    CHECK(report.resolvedOptions.automaticBlocks);
    // The dialog's steps through the public API: pitch max(4m, 400 / 3000), minimum spacing 2m,
    // m the minimum target or a quarter of maximumSize / stripSizeScale: 2.5 (pitch 10) for
    // 10 / 1 and 12.2 / 1.22, 0.25 (pitch 1) for a minimum target of 0.25.
    auto oracle = [&](JobRequest pilot, double pitch, double minSpacing) {
        const auto viaJob = completed(pilot);
        auto plain = pilot;
        plain.options.automaticBlocks = false;
        const auto first = completed(plain);
        CHECK(first.report.counts.quads == 0 && first.report.openBlocksPlaced == 0);
        plan::MeshResult mesh;
        mesh.vertices.borrow(&first.mesh.vertices, first.mesh.vertices.size(),
                             [](const void *p, std::size_t i) {
                                 const auto &v = (*static_cast<const std::vector<Point3> *>(p))[i];
                                 return plan::MeshVertex{{v.x, v.y}, v.z};
                             });
        mesh.triangles.borrow(&first.mesh.cells, first.mesh.cells.size(),
                              [](const void *p, std::size_t i) {
                                  const auto &c = (*static_cast<const std::vector<Cell> *>(p))[i];
                                  plan::MeshTriangle t;
                                  t.v0 = c.vertices[0];
                                  t.v1 = c.vertices[1];
                                  t.v2 = c.vertices[2];
                                  return t;
                              });
        plan::QuadBlockOptions options;
        options.minSpacing = minSpacing;
        options.maxBlocks = 4096;
        const auto blocks = plan::placeQuadBlocks(
            plan::quadBlockGridFromMesh(mesh, pitch,
                                        {{{0, 0}, {400, 0}, {400, 400}, {0, 400}, {0, 0}}}),
            options);
        CHECK(blocks.size() == std::ptrdiff_t(viaJob.report.openBlocksPlaced) && !blocks.empty());
        auto second = plain;
        second.quadRegions.assign(blocks.begin(), blocks.end());
        const auto manual = completed(second);
        CHECK(manual.report.counts.quads == viaJob.report.counts.quads &&
              manual.mesh.vertices.size() == viaJob.mesh.vertices.size());
        return first;
    };
    const auto first = oracle(r, 10, 5);
    auto scaled = r;
    scaled.options.maximumSize = 12.2;
    scaled.options.stripSizeScale = 1.22;
    oracle(scaled, 10, 5);
    auto fine = r;
    fine.options.minimumTarget = .25;
    oracle(fine, 1, .5);
    auto strict = r;
    strict.options.strictSizing = true;
    const auto kept = completed(strict);
    CHECK(kept.report.counts.quads == 0 && kept.report.openBlocksPlaced == report.openBlocksPlaced);
    CHECK(kept.report.openBlocksEmbedded == 0 && kept.report.openBlockQuads == 0);
    CHECK(kept.mesh.cells.size() == first.mesh.cells.size());
    CHECK(decision(kept, "automatic blocks")->reason.find("Open blocks dropped") == 0);
    auto crossed = r;
    crossed.points.insert(crossed.points.end(), {{20, 200}, {380, 200}});
    crossed.paths.push_back({{4, 5}, PathKind::Line});
    const auto avoided = completed(crossed);
    CHECK(avoided.report.openBlocksEmbedded > 0);
    for (const auto &c : avoided.mesh.cells)
        if (c.count == 4)
            for (int k = 0; k < 4; ++k)
                CHECK(std::abs(avoided.mesh.vertices[c.vertices[k]].y - 200) >= 10);
    // Unified ignores the pilot pass: its blocks are planned tiles.
    auto unified = r;
    unified.options.patchRouting = PatchRouting::Unified;
    CHECK(completed(unified).report.openBlocksPlaced == 0);
}

int main()
{
    try {
        fieldGridBounds();
        latticeSeeding();
        conduitStrips();
        patchRouting();
        unifiedOutlines();
        stripsAndRegions();
        pilotPass();
        auto r = request();
        r.quadRegions = {region(4, 4, 16, 16, 3)};
        auto result = runJob(r);
        complete(result);
        CHECK(result.report.counts.quads > 0 && result.report.counts.triangles > 0);
        r = request();
        r.quadRegions = {region(0, 0, 20, 20)};
        result = runJob(r);
        complete(result);
        CHECK(result.report.counts.quads == 100 && result.report.counts.triangles == 0);
        CHECK(result.mesh.vertices.size() == 121);
        r = request();
        r.quadRegions = {region(0, 0, 10, 20), region(10, 0, 20, 20)};
        result = runJob(r);
        complete(result);
        CHECK(result.report.counts.quads == 100);
        CHECK(result.report.sharedSides >= 1);
        r = request();
        r.quadRegions = {region(0, 0, 20, 20)};
        r.points.insert(r.points.end(), {{0, 0}, {10, 10}});
        r.pointMarkers = {1, 0, 0, 0, 20, 30};
        result = runJob(r);
        complete(result);
        CHECK(result.inputVertexToOutput[0] == result.inputVertexToOutput[4]);
        CHECK(result.mesh.aliases.size() == 1);
        r = request();
        r.quadRegions = {region(4, 4, 16, 16)};
        r.points.insert(r.points.end(), {{8, 8}, {12, 8}, {12, 12}, {8, 12}});
        r.paths.push_back({{4, 5, 6, 7}, PathKind::Hole, 20, 2, true});
        result = runJob(r);
        CHECK(!result.report.complete() && result.mesh.vertices.empty());
        r.quadRegions[0].requireMapped = false;
        result = runJob(r);
        CHECK(result.report.complete());
        CHECK(result.report.counts.quads == 0);
        r = request();
        r.quadRegions = {region(0, 0, 20, 20)};
        r.options.maximumPatchCells = 10;
        result = runJob(r);
        CHECK(result.report.status == RunStatus::ResourceLimit && result.mesh.cells.empty());
        r = request();
        r.options.automaticBlocks = true;
        r.options.maximumSize = 1;
        result = runJob(r);
        complete(result);
        CHECK(result.report.counts.quads > 0);
        r = request();
        r.quadRegions = {region(0, 0, 20, 20)};
        r.options.terrainTolerance = .01;
        r.options.requireTerrainCertification = true;
        Providers p;
        p.elevation = [](double x, double y) { return .01 * x + .02 * y; };
        p.terrainWitness = [](const Point2 *, const double *, Point2 *) { return 0.; };
        p.terrainBound = [](const Point2 *, const double *) { return 0.; };
        result = runJob(r, p);
        complete(result);
        CHECK(!result.report.terrainConflicts && !result.report.terrainUnknown);
        r = request();
        r.quadRegions = {region(0, 0, 20, 20)};
        r.regions = {{{10, 10}, 99}};
        result = runJob(r);
        complete(result);
        for (auto cell : result.mesh.cells)
            CHECK(cell.region == 99);
        plan::SimplificationFeature f;
        f.id = "bank";
        f.xy = {{0, 0}, {5, 0}, {10, 0}};
        f.policy.mode = plan::ConstraintSimplificationPolicy::Mode::Simplify;
        auto simplified = plan::simplifyConstraints({f});
        CHECK(simplified.ok && simplified.features[0].xy.size() == 2);
        CHECK(plan::auditConstraintSimplification({f}, simplified).ok);
        r = request();
        auto fixed = plan::makeTransfinitePatch(
            plan::StructuredPatch{{{30, 30}, {40, 30}, {40, 40}, {30, 40}}, 4, 4, "outside"});
        r.fixedPatches = {fixed};
        result = runJob(r);
        CHECK(!result.report.complete() && result.report.code == "fixed_patch_domain");
        fixed.lines = {{{0, 8}, 17, "diagonal"}};
        CHECK(!plan::validate(fixed).empty());
        fixed.lines = {{{0, 999}, 17, "invalid"}};
        CHECK(!plan::validate(fixed).empty());
        r = request();
        auto local = region(4, 4, 16, 16, 1);
        local.requireMapped = false;
        local.mode = plan::QuadRegionMode::TrianglesOnly;
        r.quadRegions = {local};
        result = runJob(r);
        complete(result);
        CHECK(result.report.sizeConflicts == 0 && result.report.counts.triangles > 400);
        std::cout << "native mixed jobs passed\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
