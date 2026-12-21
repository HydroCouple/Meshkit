// SPDX-License-Identifier: Apache-2.0
// Slope match in coarsening (JobOptions::slopeMatchDegrees), the final shape pass
// (JobOptions::shapePasses), RasterSurface::slope() and the shape measures of the job report.
#include "meshkit/job.hpp"
#include "meshkit/raster.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x))                                                                                  \
            throw std::runtime_error(std::string(#x) + ":" + std::to_string(__LINE__));            \
    } while (false)
using namespace meshkit;

// A swale 0.1 deep and about 4 wide along x = 50 on ground that rises 0.2 per 100, sampled every
// half unit over 100 by 40. Its steepest side is 2.46 degrees steeper than the ground.
static double ground(double x, double y)
{
    return .002 * x + .001 * y - .1 * std::exp(-std::pow((x - 50) / 2, 2));
}
static RasterData swaleRaster(double zScale = 1)
{
    RasterData d;
    d.columns = 201;
    d.rows = 81;
    d.xSpacing = d.ySpacing = .5;
    d.heights.resize(std::size_t(d.columns) * d.rows);
    for (std::uint32_t j = 0; j < d.rows; ++j)
        for (std::uint32_t i = 0; i < d.columns; ++i)
            d.heights[std::size_t(j) * d.columns + i] = zScale * ground(i * .5, j * .5);
    return d;
}
// Triangles, size 10, floor 1, three coarsening passes, terrain tolerance 0.03 (below the depth,
// so refinement follows the swale and thinning then removes what the tolerance allows).
static JobRequest swaleJob(double zScale = 1)
{
    JobRequest r;
    r.points = {{0, 0}, {100, 0}, {100, 40}, {0, 40}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer}};
    r.options.maximumSize = 10;
    r.options.minimumTarget = 1;
    r.options.strictSizing = false;
    r.options.coarsenPasses = 3;
    r.options.terrainTolerance = zScale * .03;
    r.metadata.verticalMetresPerUnit = 1 / zScale;
    return r;
}
static JobResult run(const JobRequest &r, const RasterSurface &surface)
{
    auto result = runJob(r, surface.providers("swale"));
    if (!result.report.complete())
        throw std::runtime_error(result.report.code + ": " + result.report.message);
    CHECK(validateMesh(result.mesh).complete() && result.report.constraintAuditPassed);
    return result;
}
// Exact slope comparison of every delivered triangle against `limit`: share of covered nodes
// within it and the largest deviation.
static void measureSlope(const JobResult &r, const RasterSurface &surface, double limit,
                         double &within, double &largest)
{
    std::uint64_t samples = 0, in = 0;
    largest = 0;
    for (const auto &cell : r.mesh.cells) {
        CHECK(cell.count == 3);
        Point2 p[3];
        double z[3];
        for (int k = 0; k < 3; ++k) {
            const auto &v = r.mesh.vertices[cell.vertices[k]];
            p[k] = {v.x, v.y};
            z[k] = v.z;
        }
        const auto check = surface.slope(p, z, 1, limit, true);
        CHECK(check.known);
        samples += check.samples;
        in += check.within;
        largest = std::max(largest, check.largestDegrees);
    }
    within = samples ? double(in) / samples : 0;
}

static void rasterSlopeQuery()
{
    // A plane: any triangle lying in it matches everywhere, certified by the bound alone.
    RasterData d;
    d.columns = d.rows = 6;
    d.heights.resize(36);
    for (int j = 0; j < 6; ++j)
        for (int i = 0; i < 6; ++i)
            d.heights[j * 6 + i] = 2 * i + 3 * j;
    const RasterSurface plane(d);
    const Point2 tri[3] = {{.2, .3}, {4.6, .7}, {.5, 4.8}};
    double h[3];
    for (int k = 0; k < 3; ++k)
        h[k] = plane.elevation(tri[k].x(), tri[k].y());
    auto bounded = plane.slope(tri, h, 1, 1);
    CHECK(bounded.known && bounded.certified && bounded.largestDegrees < 1e-6);
    auto exact = plane.slope(tri, h, 1, 1, true);
    CHECK(exact.known && !exact.certified && exact.samples > 5 && exact.within == exact.samples);
    CHECK(exact.largestDegrees < 1e-6);
    // Tilted by one unit across the triangle: about 11 degrees off where z = 2x + 3y has normal
    // (-2, -3, 1).
    const double tilted[3] = {h[0], h[1] + 1, h[2]};
    exact = plane.slope(tri, tilted, 1, 1, true);
    CHECK(exact.known && exact.within == 0 && exact.largestDegrees > 1);
    CHECK(plane.slope(tri, tilted, 1, 1).largestDegrees == exact.largestDegrees);
    // A triangle inside one cell covers no node.
    const Point2 small[3] = {{2.1, 2.1}, {2.6, 2.2}, {2.2, 2.7}};
    const double flat[3] = {0, 0, 0};
    exact = plane.slope(small, flat, 1, 1, true);
    CHECK(exact.known && exact.samples == 0 && exact.largestDegrees == 0);
    // Nodes on an edge count: the node at (1, 1) is a corner.
    const Point2 corner[3] = {{1, 1}, {1.8, 1.1}, {1.1, 1.9}};
    double ch[3];
    for (int k = 0; k < 3; ++k)
        ch[k] = plane.elevation(corner[k].x(), corner[k].y());
    CHECK(plane.slope(corner, ch, 1, 1, true).samples == 1);
    // A NaN beside a covered node makes its normal unknown, though the triangle's own cells (all
    // right of x = 1) are valid for the elevation bound.
    d.heights[2 * 6 + 0] = std::numeric_limits<double>::quiet_NaN();
    const RasterSurface holed(d);
    const Point2 right[3] = {{1, 1}, {2.5, 2}, {1, 3}}; // node (1, 2) on its left edge
    double rh[3];
    for (int k = 0; k < 3; ++k)
        rh[k] = holed.elevation(right[k].x(), right[k].y());
    CHECK(holed.query(right, rh).valid);
    CHECK(!holed.slope(right, rh, 1, 1, true).known);
    CHECK(!holed.slope(right, rh, 1, 1).known);
    CHECK(std::isnan(holed.slope(right, rh, 1, 1).largestDegrees));
    // Off the node extent (more than one spacing out) is unknown.
    const Point2 outside[3] = {{-1.5, 1}, {1, 1}, {0, 2}};
    CHECK(!plane.slope(outside, flat, 1, 1).known);
    // The work limit stops a scan, as query() does.
    d.heights[2 * 6 + 0] = 4;
    d.maximumCellsPerQuery = 2;
    bool stopped = false;
    try {
        RasterSurface(d).slope(tri, tilted, 1, 1, true);
    } catch (...) {
        stopped = true;
    }
    CHECK(stopped);
    // Bound and scan agree on a curved surface: a certified answer is never contradicted by the
    // scan, and an uncertified one is the scan's.
    const RasterSurface swale(swaleRaster());
    std::uint32_t seed = 7;
    auto next = [&] {
        seed = seed * 1664525u + 1013904223u;
        return double(seed >> 8) / double(1u << 24);
    };
    int certified = 0, scanned = 0;
    for (int n = 0; n < 2000; ++n) {
        const double cx = 1 + 98 * next(), cy = 1 + 38 * next(), size = .3 + 6 * next();
        Point2 p[3];
        double z[3];
        for (int k = 0; k < 3; ++k) {
            const double a = 2.0944 * k + next();
            p[k] = {std::clamp(cx + size * std::cos(a), 0., 100.),
                    std::clamp(cy + size * std::sin(a), 0., 40.)};
            z[k] = swale.elevation(p[k].x(), p[k].y());
        }
        const double limit = .25 + 2 * next();
        const auto fast = swale.slope(p, z, 1, limit), full = swale.slope(p, z, 1, limit, true);
        if (!full.known)
            continue; // degenerate after clamping
        CHECK(fast.known && full.within <= full.samples);
        if (fast.certified) {
            ++certified;
            CHECK(full.largestDegrees <= limit + 1e-9 && fast.largestDegrees <= limit);
            CHECK(full.largestDegrees <= fast.largestDegrees + 1e-9);
        } else {
            ++scanned;
            CHECK(fast.largestDegrees == full.largestDegrees && fast.samples == full.samples);
        }
    }
    std::cout << "slope query: " << certified << " certified by the bound, " << scanned
              << " scanned\n";
    CHECK(certified > 100 && scanned > 100);
}

static void slopeMatchThinsLessAndFollowsTheSwale()
{
    const RasterSurface surface(swaleRaster());
    const auto off = run(swaleJob(), surface);
    auto request = swaleJob();
    request.options.slopeMatchDegrees = 1;
    const auto on = run(request, surface);
    double withinOff, largestOff, withinOn, largestOn;
    measureSlope(off, surface, 1, withinOff, largestOff);
    measureSlope(on, surface, 1, withinOn, largestOn);
    std::cout << "swale job: off removed " << off.report.removed << " of " << off.report.inserted
              << ", within 1 deg " << withinOff << ", largest " << largestOff
              << "; on removed " << on.report.removed << " (slope rejected "
              << on.report.slopeRejected << "), within " << withinOn << ", largest " << largestOn
              << ", reported " << on.report.largestSlopeDeviation << " / "
              << on.report.slopeWithinShare << "\n";
    CHECK(off.report.slopeRejected == 0 && off.report.largestSlopeDeviation == 0 &&
          off.report.slopeWithinShare == 0 && off.report.slopeUnknown == 0);
    CHECK(off.report.removed > 0);
    CHECK(on.report.slopeRejected > 0 && on.report.removed < off.report.removed);
    CHECK(on.report.slopeUnknown == 0);
    CHECK(withinOn > withinOff && largestOn <= largestOff);
    // The report measures the same thing as the exact query.
    CHECK(std::abs(on.report.largestSlopeDeviation - largestOn) < 1e-9);
    CHECK(std::abs(on.report.slopeWithinShare - withinOn) < 1e-12);
    CHECK(on.report.terrainConflicts == 0 && off.report.terrainConflicts == 0);
    // Off is the 0.4.0 job: the same mesh as when the option is left alone.
    request.options.slopeMatchDegrees = 0;
    const auto again = run(request, surface);
    CHECK(again.mesh.vertices.size() == off.mesh.vertices.size() &&
          again.mesh.cells.size() == off.mesh.cells.size());
}

static void slopeMatchIsInvariantToVerticalUnits()
{
    // Heights in half metres (each value doubled), tolerance doubled: the same mesh, because the
    // vertical scale turns both back into metres.
    const RasterSurface metres(swaleRaster()), halves(swaleRaster(2));
    auto a = swaleJob(), b = swaleJob(2);
    a.options.slopeMatchDegrees = b.options.slopeMatchDegrees = 1;
    a.options.shapePasses = b.options.shapePasses = 2;
    const auto ra = run(a, metres), rb = run(b, halves);
    CHECK(ra.mesh.vertices.size() == rb.mesh.vertices.size());
    CHECK(ra.mesh.cells.size() == rb.mesh.cells.size());
    for (std::size_t k = 0; k < ra.mesh.vertices.size(); ++k) {
        CHECK(ra.mesh.vertices[k].x == rb.mesh.vertices[k].x);
        CHECK(ra.mesh.vertices[k].y == rb.mesh.vertices[k].y);
        CHECK(std::abs(2 * ra.mesh.vertices[k].z - rb.mesh.vertices[k].z) < 1e-12);
    }
    for (std::size_t k = 0; k < ra.mesh.cells.size(); ++k)
        for (int i = 0; i < 3; ++i)
            CHECK(ra.mesh.cells[k].vertices[i] == rb.mesh.cells[k].vertices[i]);
    CHECK(ra.report.slopeRejected == rb.report.slopeRejected);
    CHECK(ra.report.shapeMoves == rb.report.shapeMoves);
    CHECK(ra.report.largestSlopeDeviation == rb.report.largestSlopeDeviation);
}

static void shapePassImprovesShapeWithinTerrain()
{
    const RasterSurface surface(swaleRaster());
    auto request = swaleJob();
    const auto before = run(request, surface);
    request.options.shapePasses = 3;
    const auto after = run(request, surface);
    std::cout << "shape pass: moves " << after.report.shapeMoves << ", near-equilateral "
              << before.report.nearEquilateralShare << " -> " << after.report.nearEquilateralShare
              << ", median smallest angle " << before.report.medianSmallestAngle << " -> "
              << after.report.medianSmallestAngle << ", terrain conflicts "
              << before.report.terrainConflicts << " -> " << after.report.terrainConflicts
              << ", largest terrain ratio " << before.report.largestTerrainRatio << " -> "
              << after.report.largestTerrainRatio << "\n";
    CHECK(before.report.shapeMoves == 0 && after.report.shapeMoves > 0);
    CHECK(after.report.nearEquilateralShare > before.report.nearEquilateralShare);
    CHECK(after.report.medianSmallestAngle >= before.report.medianSmallestAngle);
    CHECK(after.report.terrainConflicts <= before.report.terrainConflicts);
    CHECK(after.report.largestTerrainRatio <= 1 + 1e-9);
    CHECK(after.report.sizeConflicts <= before.report.sizeConflicts);
    // Input vertices stay where they were.
    for (std::size_t k = 0; k < request.points.size(); ++k) {
        const auto &v = after.mesh.vertices[after.inputVertexToOutput[k]];
        CHECK(v.x == request.points[k].x() && v.y == request.points[k].y());
    }
    // Moved vertices carry the ground's height at their new place.
    for (const auto &v : after.mesh.vertices)
        CHECK(std::abs(v.z - surface.elevation(v.x, v.y)) < 1e-12);
    // With slope match as well, the pass keeps it.
    request.options.slopeMatchDegrees = 1;
    const auto both = run(request, surface);
    double within, largest;
    measureSlope(both, surface, 1, within, largest);
    request.options.shapePasses = 0;
    const auto slopeOnly = run(request, surface);
    double withinSlope, largestSlope;
    measureSlope(slopeOnly, surface, 1, withinSlope, largestSlope);
    std::cout << "shape pass with slope match: near-equilateral "
              << slopeOnly.report.nearEquilateralShare << " -> "
              << both.report.nearEquilateralShare << ", largest slope " << largestSlope << " -> "
              << largest << "\n";
    CHECK(both.report.shapeMoves > 0);
    CHECK(both.report.nearEquilateralShare > slopeOnly.report.nearEquilateralShare);
    CHECK(largest <= largestSlope + 1e-9);
}

static void quadShapeMeasures()
{
    JobRequest r;
    r.points = {{0, 0}, {200, 0}, {200, 100}, {0, 100}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer}};
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.maximumSize = 10;
    r.options.minimumTarget = 2;
    r.options.strictSizing = false;
    plan::QuadRegion q;
    q.ring = plan::Polygon({{60, 30}, {140, 30}, {140, 70}, {60, 70}});
    q.spacing = 10;
    r.quadRegions.push_back(q);
    const auto result = runJob(r);
    CHECK(result.report.complete());
    CHECK(std::count_if(result.mesh.cells.begin(), result.mesh.cells.end(),
                        [](const auto &c) { return c.count == 4; }) > 0);
    CHECK(result.report.nearRectangularShare == 1);
    CHECK(result.report.largestCornerDeviation < 1e-6);
    CHECK(result.report.nearEquilateralShare > 0 && result.report.medianSmallestAngle > 30);
}

static void invalidOptionsAreRefused()
{
    const RasterSurface surface(swaleRaster());
    auto request = swaleJob();
    request.options.slopeMatchDegrees = 46;
    auto result = runJob(request, surface.providers());
    CHECK(!result.report.complete() && result.report.code == "option");
    request.options.slopeMatchDegrees = std::numeric_limits<double>::quiet_NaN();
    CHECK(runJob(request, surface.providers()).report.code == "option");
    request.options.slopeMatchDegrees = 1;
    request.options.terrainTolerance = 0;
    CHECK(runJob(request, surface.providers()).report.code == "terrain_provider");
    request.options.terrainTolerance = .03;
    auto providers = surface.providers();
    providers.terrainSlope = nullptr;
    CHECK(runJob(request, providers).report.code == "terrain_provider");
    request.options.slopeMatchDegrees = 0;
    request.options.shapePasses = 11;
    CHECK(runJob(request, surface.providers()).report.code == "option");
    // The shape pass alone needs no terrain.
    request.options.shapePasses = 2;
    request.options.terrainTolerance = 0;
    CHECK(runJob(request).report.complete());
}

int main()
{
    try {
        rasterSlopeQuery();
        slopeMatchThinsLessAndFollowsTheSwale();
        slopeMatchIsInvariantToVerticalUnits();
        shapePassImprovesShapeWithinTerrain();
        quadShapeMeasures();
        invalidOptionsAreRefused();
    } catch (const std::exception &e) {
        std::cerr << "FAILED " << e.what() << "\n";
        return 1;
    }
    std::cout << "slope and shape tests passed\n";
    return 0;
}
