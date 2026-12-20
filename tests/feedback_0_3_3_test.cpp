// SPDX-License-Identifier: Apache-2.0
// The four situations a downstream user reported against MeshKit 0.3.3 (2026-12-20), each
// reproduced on 0.3.3 and fixed since, plus the longitude/latitude warning they asked for:
//  (a) a quad region whose end corners are computed as points on a slanted boundary edge, and so
//      lie a few ulps off it, failed with "cdt: constraint crosses another constraint";
//  (b) a fixed patch of 3:1 cells was refused ("Mapped cell exceeds its footprint size limit")
//      once a line's graded size reached it, because the cell was judged by its equal-area side;
//  (c) a mesh area reaching the extent a raster's pixels cover failed with "Elevation provider
//      returned a nonfinite delivered height", the native raster stopping at its node centres;
//  (d) a terrain tolerance over a hydro-flattened channel refined and repaired the channel's quads
//      64-fold, with no way to exempt the channel.
#include "meshkit/job.hpp"
#include "meshkit/patch.hpp"
#include "meshkit/raster.hpp"
#include "meshkit/sizefield.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x))                                                                                  \
            throw std::runtime_error(std::string(#x) + ":" + std::to_string(__LINE__));            \
    } while (false)
using namespace meshkit;

static std::string text(const plan::Text &t) { return std::string(t.begin(), t.end()); }
static void complete(const JobResult &r)
{
    if (!r.report.complete())
        throw std::runtime_error(r.report.code + ": " + r.report.message);
    CHECK(validateMesh(r.mesh).complete());
}
static bool contains(const std::string &s, const char *part) { return s.find(part) != std::string::npos; }

// (a) A channel region ending on an edge of the mesh area; its end corners are A + t (B - A).
static JobRequest channelOnEdge(double ox, double oy, bool slanted, bool required)
{
    const Point2 a(ox + 900, oy), b(ox + (slanted ? 1100 : 900), oy + 700);
    auto on = [&](double t) { return Point2(a.x() + t * (b.x() - a.x()), a.y() + t * (b.y() - a.y())); };
    const Point2 q1 = on(260. / 700), q2 = on(340. / 700);
    JobRequest r;
    r.points = {{ox, oy}, a, b, {ox, oy + 700}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer, 0, 1, true}};
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.maximumSize = 60;
    r.options.minimumTarget = 5;
    r.options.strictSizing = false;
    plan::QuadRegion region;
    region.ring = {{ox + 300, q1.y()}, q1, q2, {ox + 300, q2.y()}};
    region.spacing = 20;
    region.requireMapped = required;
    r.quadRegions = {region};
    return r;
}
static void cornersOffASlantedEdge()
{
    const double sx = 2650000, sy = 310000; // state-plane-sized offsets, feet
    for (bool required : {false, true})
        for (bool slanted : {false, true})
            for (auto origin : {Point2(0, 0), Point2(sx, sy)}) {
                const auto request = channelOnEdge(origin.x(), origin.y(), slanted, required);
                const auto result = runJob(request);
                complete(result);
                CHECK(result.report.counts.quads > 0);
                // The caller's points keep their mapping; the split points are not reported.
                CHECK(result.inputVertexToOutput.size() == request.points.size());
                // The region's end corners are mesh vertices on the boundary.
                for (int k : {1, 2}) {
                    const auto q = request.quadRegions[0].ring[k];
                    bool found = false;
                    for (const auto &v : result.mesh.vertices)
                        found = found || std::hypot(v.x - q.x(), v.y - q.y()) <= 1e-9 * (1 + std::abs(q.x()));
                    CHECK(found);
                }
            }
    // A true crossing still fails, and the message says where: two lines forming an X.
    JobRequest r;
    r.points = {{0, 0}, {100, 0}, {100, 100}, {0, 100}, {20, 20}, {80, 80}, {20, 80}, {80, 20}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer, 0, 1, true},
               {{4, 5}, PathKind::Line, 1},
               {{6, 7}, PathKind::Line, 2}};
    r.options.maximumSize = 20;
    const auto crossed = runJob(r);
    CHECK(!crossed.report.complete());
    CHECK(contains(crossed.report.message, "crosses"));
    CHECK(contains(crossed.report.message, "(20, 20)") || contains(crossed.report.message, "(50, 50)"));
}

// (b) A fixed bank-pair patch 20 wide, 2 cells across, cells `along` long, in a size field with
// nearSize at the features; a break line may run across the area beyond the patch's end.
static JobResult fixedPatch(double along, double nearSize, double lineX = 0)
{
    JobRequest r;
    r.points = {{0, 0}, {400, 0}, {400, 200}, {0, 200}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer, 0, 1, true}};
    if (lineX > 0) {
        r.points.push_back({lineX, 20});
        r.points.push_back({lineX, 180});
        r.paths.push_back({{4, 5}, PathKind::Line, 7});
    }
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.maximumSize = 40;
    r.options.minimumTarget = 2;
    r.options.strictSizing = false;
    plan::SizeFieldOptions field;
    field.nearSize = nearSize;
    field.gradation = .25;
    field.maxSize = 40;
    r.sizeField = field;
    plan::BankPairPatch bp;
    bp.bankA = {{50, 90}, {350, 90}};
    bp.bankB = {{50, 110}, {350, 110}};
    bp.across = 2;
    bp.along = along;
    plan::Text error;
    r.fixedPatches = {plan::makeBankPairPatch(bp, &error)};
    CHECK(error.empty());
    return runJob(r);
}
static void rectangularFixedCells()
{
    // Rectangular cells beside a line whose graded size undercuts their equal-area side: accepted
    // by their width, the cells kept as given.
    auto result = fixedPatch(30, 10, 365);
    complete(result);
    CHECK(result.report.counts.quads == 20);
    CHECK(result.report.sizeConflicts == 0);
    // A cell wider than the limit is still refused, and the message names the values.
    result = fixedPatch(30, 4, 365);
    CHECK(!result.report.complete());
    CHECK(result.report.code == "fixed_patch");
    CHECK(contains(result.report.message, "exceeds its footprint size limit"));
    CHECK(contains(result.report.message, "width 10"));
    CHECK(contains(result.report.message, "limit"));
}

// A raster of pixel-centre nodes: n pixels of size `pixel` cover [0, n * pixel], the nodes half a
// pixel inside that extent, as a GeoTIFF read gives them.
static RasterSurface pixelRaster(int nx, int ny, double pixel, double (*z)(double, double))
{
    RasterData d;
    d.columns = nx;
    d.rows = ny;
    d.origin = {pixel / 2, pixel / 2};
    d.xSpacing = d.ySpacing = pixel;
    d.heights.resize(std::size_t(nx) * ny);
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i)
            d.heights[std::size_t(j) * nx + i] = z((i + .5) * pixel, (j + .5) * pixel);
    return RasterSurface(std::move(d));
}
static JobResult rasterRim(double inset, double tolerance = 0)
{
    JobRequest r;
    r.points = {{inset, inset}, {100 - inset, inset}, {100 - inset, 100 - inset}, {inset, 100 - inset}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer, 0, 1, true}};
    r.options.maximumSize = 20;
    r.options.minimumTarget = 2;
    r.options.terrainTolerance = tolerance;
    r.options.strictSizing = false;
    const auto surface = pixelRaster(10, 10, 10, [](double x, double y) { return .01 * x + .02 * y; });
    return runJob(r, surface.providers("rim"));
}
static void rasterEdge()
{
    // The pixel extent, and half a pixel beyond it, are covered; the edge value is held there.
    complete(rasterRim(0));
    complete(rasterRim(-5));
    complete(rasterRim(0, .5)); // and certified against the held edge
    const auto out = rasterRim(-6);
    CHECK(!out.report.complete());
    CHECK(out.report.code == "elevation");
    CHECK(contains(out.report.message, "nonfinite delivered height at"));
    CHECK(contains(out.report.message, "first at ("));
}

// (d) Hydro-flattened lidar: floodplain at 10, water surface at 8 between y = 80 and y = 120, the
// step one 2-unit pixel wide; a quad region covers the channel exactly.
static JobResult flattenedChannel(double tolerance, bool fitTerrain, bool legacy = false)
{
    JobRequest r;
    if (legacy)
        r.options.patchRouting = PatchRouting::Legacy; // maps preferred regions before the strips
    r.points = {{20, 20}, {380, 20}, {380, 180}, {20, 180}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer, 0, 1, true}};
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.maximumSize = 20;
    r.options.minimumTarget = 2.5;
    r.options.terrainTolerance = tolerance;
    r.options.strictSizing = false;
    plan::QuadRegion region;
    region.ring = {{60, 80}, {340, 80}, {340, 120}, {60, 120}};
    region.spacing = 10;
    region.requireMapped = !legacy;
    region.fitTerrain = fitTerrain;
    r.quadRegions = {region};
    const auto surface =
        pixelRaster(200, 100, 2, [](double, double y) { return std::abs(y - 100) < 20 ? 8. : 10.; });
    return runJob(r, surface.providers("flattened"));
}
static void channelExemptFromTerrain()
{
    const auto plain = flattenedChannel(0, true);
    complete(plain);
    const auto fitted = flattenedChannel(.25, true);
    complete(fitted);
    CHECK(fitted.report.counts.quads > 4 * plain.report.counts.quads); // as 0.3.3 behaved
    const auto exempt = flattenedChannel(.25, false);
    complete(exempt);
    CHECK(exempt.report.counts.quads == plain.report.counts.quads);
    CHECK(exempt.report.terrainExempt == plain.report.counts.quads);
    // The step at the banks still leaves triangles over the tolerance (the smallest cell is wider
    // than the step); no exempt quad is among the recorded conflicts.
    for (const auto &e : exempt.report.examples)
        if (e.code == "terrain")
            CHECK(exempt.mesh.cells[e.cell].count == 3);
    for (const auto &d : exempt.report.planning)
        CHECK(d.repairRounds == 0);
    // The desktop's legacy routing maps the region before the strips: exempt there too.
    const auto legacy = flattenedChannel(.25, false, true);
    complete(legacy);
    CHECK(legacy.report.counts.quads == plain.report.counts.quads);
    CHECK(legacy.report.terrainExempt == plain.report.counts.quads);
}

static void longitudeLatitudeWarning()
{
    JobRequest r;
    r.points = {{-75.7, 40.0}, {-75.68, 40.0}, {-75.68, 40.01}, {-75.7, 40.01}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer, 0, 1, true}};
    r.options.maximumSize = 10;
    const auto degrees = runJob(r);
    complete(degrees);
    CHECK(degrees.report.warnings.size() == 1);
    CHECK(contains(degrees.report.warnings[0], "longitude and latitude"));
    r.options.maximumSize = .002;
    CHECK(runJob(r).report.warnings.empty()); // sizes in the same units: no note
    r.points = {{0, 0}, {20, 0}, {20, 20}, {0, 20}};
    r.options.maximumSize = 4;
    CHECK(runJob(r).report.warnings.empty()); // a small metric domain
}

int main()
{
    try {
        cornersOffASlantedEdge();
        rectangularFixedCells();
        rasterEdge();
        channelExemptFromTerrain();
        longitudeLatitudeWarning();
        std::cout << "0.3.3 feedback regression checks passed\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
