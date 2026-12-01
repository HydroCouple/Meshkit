// SPDX-License-Identifier: Apache-2.0
#include "meshkit/job.hpp"
#include "meshkit/blocks.hpp"
#include "meshkit/constraints.hpp"
#include "meshkit/constraintaudit.hpp"
#include <iostream>
#include <stdexcept>
#include <algorithm>
#include <cmath>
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

int main()
{
    try {
        fieldGridBounds();
        latticeSeeding();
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
