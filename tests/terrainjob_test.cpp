// SPDX-License-Identifier: Apache-2.0
// Terrain break lines in the native job, as the desktop generator's (meshgenerator.cpp
// prepareTerrainLines and its "Terrain break lines (Phase 6b)" block). Expectations are worked by
// hand from its rules: with floor h and a line's spacing s, dev = max(h / 4, 0.75 s), the cut-back
// D = h + 2s + 2dev, pieces shorter than 4h dropped, h / 4 clearance, three quarters of an edge
// from each strip edge.
#include "meshkit/job.hpp"
#include "meshkit/patch.hpp"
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
using Line = std::vector<Point2>;
// Points every `step` from a to b, both ends included.
Line dense(Point2 a, Point2 b, double step)
{
    const int n = int(std::lround(std::hypot(b.x() - a.x(), b.y() - a.y()) / step));
    Line out;
    for (int k = 0; k <= n; ++k)
        out.push_back(a + (b - a) * (double(k) / n));
    return out;
}
// A 200 by 100 domain, triangles, size 10, floor (minimum target) 2.
JobRequest domain()
{
    JobRequest r;
    r.points = {{0, 0}, {200, 0}, {200, 100}, {0, 100}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer}};
    r.options.maximumSize = 10;
    r.options.minimumTarget = 2;
    r.options.strictSizing = false;
    return r;
}
JobResult run(const JobRequest &r)
{
    auto result = runJob(r);
    if (!result.report.complete())
        throw std::runtime_error(result.report.code + ": " + result.report.message);
    CHECK(validateMesh(result.mesh).complete() && result.report.constraintAuditPassed);
    CHECK(result.inputVertexToOutput.size() == r.points.size());
    return result;
}
// Total length of the delivered edges whose ends both satisfy `on`.
template <class F> double edgeLength(const JobResult &r, F on)
{
    double length = 0;
    for (const auto &e : r.mesh.edges) {
        const auto a = r.mesh.vertices[e.a], b = r.mesh.vertices[e.b];
        if (on(a.x, a.y) && on(b.x, b.y))
            length += std::hypot(b.x - a.x, b.y - a.y);
    }
    return length;
}
std::size_t terrainPaths(const JobResult &r)
{
    std::size_t n = 0;
    for (const auto &p : r.mesh.paths)
        n += p.kind == PathKind::Terrain;
    return n;
}
// A closed square loop (80, 30)-(120, 70), points every 1: 40 or more from everything, it is kept
// whole, simplified to its four corners. It is no region barrier: a seed outside tags the cells
// inside too, while the same loop as a closed Line keeps them out. Its edges are delivered.
void nonBarrierLoop()
{
    Line loop = dense({80, 30}, {120, 30}, 1);
    for (auto side : {dense({120, 30}, {120, 70}, 1), dense({120, 70}, {80, 70}, 1),
                      dense({80, 70}, {80, 30}, 1)})
        loop.insert(loop.end(), side.begin() + 1, side.end());
    auto r = domain();
    r.terrainLines = {loop};
    r.regions = {{{20, 20}, 5}};
    const auto result = run(r);
    CHECK(result.report.terrainLines == 1 && result.report.terrainLinesKept == 1 &&
          result.report.terrainLinesDropped == 0);
    CHECK(terrainPaths(result) == 1);
    for (const auto &p : result.mesh.paths)
        if (p.kind == PathKind::Terrain)
            CHECK(p.closed && p.marker == 0);
    int inside = 0;
    for (const auto &c : result.mesh.cells) {
        CHECK(c.region == 5);
        const auto a = result.mesh.vertices[c.vertices[0]], b = result.mesh.vertices[c.vertices[1]],
                   d = result.mesh.vertices[c.vertices[2]];
        const double x = (a.x + b.x + d.x) / 3, y = (a.y + b.y + d.y) / 3;
        inside += x > 80 && x < 120 && y > 30 && y < 70;
    }
    CHECK(inside > 0);
    auto onLoop = [](double x, double y) {
        return ((std::abs(y - 30) < 1e-9 || std::abs(y - 70) < 1e-9) && x > 80 - 1e-9 &&
                x < 120 + 1e-9) ||
               ((std::abs(x - 80) < 1e-9 || std::abs(x - 120) < 1e-9) && y > 30 - 1e-9 &&
                y < 70 + 1e-9);
    };
    CHECK(std::abs(edgeLength(result, onLoop) - 160) < 1e-9);
    // The same loop as a closed Line: a barrier, the inside keeps region 0.
    auto barrier = domain();
    for (int k = 0; k + 1 < int(loop.size()); k += 40)
        barrier.points.push_back(loop[k]);
    barrier.paths.push_back({{4, 5, 6, 7}, PathKind::Line, 0, 0, true});
    barrier.regions = {{{20, 20}, 5}};
    int untagged = 0;
    for (const auto &c : run(barrier).mesh.cells)
        untagged += c.region == 0;
    CHECK(untagged > 0);
    // A seed on a terrain edge is not on a barrier: accepted.
    r.regions = {{{100, 30}, 5}};
    CHECK(run(r).report.terrainLinesKept == 1);
}
// h = 2, s = 1: dev 0.75, D = 5.5, shortest piece 8. A line from (60, 50) to (140, 50) crossing a
// constrained line at x = 100 loses the points within 5.5 of it (x = 95 to 105) and keeps two
// pieces, 60-94 and 106-140, 68 long in all. A line 6 long is dropped, unless the minimum length
// is 5. A hairpin splits at its fold: the first leg is kept, the returning one (which touches it)
// dropped.
void cutBackAndLength()
{
    auto r = domain();
    r.points.insert(r.points.end(), {{100, 20}, {100, 80}});
    r.paths.push_back({{4, 5}, PathKind::Line, 3});
    r.terrainLines = {dense({60, 50}, {140, 50}, 1)};
    auto result = run(r);
    CHECK(result.report.terrainLines == 1 && result.report.terrainLinesKept == 2 &&
          result.report.terrainLinesDropped == 0);
    CHECK(terrainPaths(result) == 2);
    auto onLine = [](double x, double y) { return std::abs(y - 50) < 1e-9; };
    CHECK(std::abs(edgeLength(result, onLine) - 68) < 1e-9);
    for (const auto &e : result.mesh.edges) {
        const auto a = result.mesh.vertices[e.a], b = result.mesh.vertices[e.b];
        if (onLine(a.x, a.y) && onLine(b.x, b.y))
            for (double x : {a.x, b.x})
                CHECK((x > 60 - 1e-9 && x < 94 + 1e-9) || (x > 106 - 1e-9 && x < 140 + 1e-9));
    }
    auto shortLine = domain();
    shortLine.terrainLines = {dense({30, 80}, {36, 80}, 1)};
    result = run(shortLine);
    CHECK(result.report.terrainLinesKept == 0 && result.report.terrainLinesDropped == 1);
    CHECK(terrainPaths(result) == 0);
    shortLine.options.minimumTerrainLineLength = 5;
    CHECK(run(shortLine).report.terrainLinesKept == 1);
    shortLine.options.minimumTerrainLineLength = -1;
    CHECK(runJob(shortLine).report.code == "option");
    auto hairpin = domain();
    Line there = dense({20, 20}, {60, 20}, 1), back = dense({60, 20}, {20, 24}, 1);
    there.insert(there.end(), back.begin() + 1, back.end());
    hairpin.terrainLines = {there};
    result = run(hairpin);
    CHECK(result.report.terrainLinesKept == 1 && terrainPaths(result) == 1);
    CHECK(std::abs(edgeLength(result, [](double, double y) { return std::abs(y - 20) < 1e-9; }) -
                   40) < 1e-9);
    auto returning = [](double x, double y) {
        return x > 20 - 1e-9 && x < 60 - 1e-9 && std::abs(y - (20 + (60 - x) / 10)) < 1e-9;
    };
    CHECK(edgeLength(result, returning) == 0);
}
// The native test's conduit strip (100 quads, 26 to 174 along y 47 to 53, edges 2.96 along and 3
// across), with the minimum target 0.5 so the cut-back D = 1.375 for lines every 0.25. A line 2
// from the strip's side is within three quarters of its edges (2.22) and dropped; one 3 away is
// kept. Without the strip the conduit is 5 and 6 away: the first line is kept and the second,
// 1 from it, cut back to nothing.
void besideStrip()
{
    JobRequest r;
    r.points = {{0, 0}, {200, 0}, {200, 100}, {0, 100}, {20, 50}, {180, 50}};
    r.pointMarkers = {0, 0, 0, 0, 1, 1};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer}, {{4, 5}, PathKind::Line, 7, 3}};
    r.stripWidths = {0, 6};
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.maximumSize = 12.2;
    r.options.minimumTarget = .5;
    r.options.stripSizeScale = 1.22;
    r.options.strictSizing = false;
    r.terrainLines = {dense({40, 55}, {160, 55}, .25), dense({40, 56}, {160, 56}, .25)};
    auto at = [](double level) {
        return [level](double x, double y) { return std::abs(y - level) < 1e-9 && x > 39; };
    };
    auto result = run(r);
    CHECK(result.report.stripsPlaced == 1 && result.report.counts.quads == 100);
    CHECK(result.report.terrainLines == 2 && result.report.terrainLinesKept == 1 &&
          result.report.terrainLinesDropped == 1);
    CHECK(edgeLength(result, at(55)) == 0 && std::abs(edgeLength(result, at(56)) - 120) < 1e-9);
    r.stripWidths = {0, 0};
    result = run(r);
    CHECK(result.report.terrainLinesKept == 1 && result.report.terrainLinesDropped == 1);
    CHECK(std::abs(edgeLength(result, at(55)) - 120) < 1e-9 && edgeLength(result, at(56)) == 0);
}
// A terrain term fine around x = 100 (size max(1, |x - 100|)): a terrain line along it (100, 20 to
// 80) becomes a step of the size field, which then leaves the term out in its cone, so the band
// beside the line stays coarse. The same line as a plain Line (no step) is refined there.
void sizeFieldSteps()
{
    auto r = domain();
    r.options.minimumTarget = 1;
    plan::SizeFieldOptions field;
    field.nearSize = 2;
    field.gradation = .5;
    field.maxSize = 10;
    field.terrainSizeAt = [](double x, double) { return std::max(1., std::abs(x - 100)); };
    r.sizeField = field;
    r.sizeFieldFeatures = false;
    auto withLine = r;
    withLine.terrainLines = {dense({100, 20}, {100, 80}, 1)};
    auto plainLine = r;
    plainLine.points.insert(plainLine.points.end(), {{100, 20}, {100, 80}});
    plainLine.paths.push_back({{4, 5}, PathKind::Line});
    auto near = [](const JobResult &result) {
        int n = 0;
        for (const auto &v : result.mesh.vertices)
            n += std::abs(v.x - 100) < 5 && v.y > 30 && v.y < 70;
        return n;
    };
    const auto steps = run(withLine), plain = run(plainLine);
    CHECK(steps.report.terrainLinesKept == 1);
    CHECK(near(plain) > 4 * near(steps));
    // A line the job drops (a constraint 1 away, inside D = 4.5) is no step, as the desktop's
    // preview: the mesh is the one without it.
    auto crowded = r;
    crowded.points.insert(crowded.points.end(), {{101, 20}, {101, 80}});
    crowded.paths.push_back({{4, 5}, PathKind::Line});
    auto dropped = crowded;
    dropped.terrainLines = {dense({100, 20}, {100, 80}, 1)};
    const auto without = run(crowded), with = run(dropped);
    CHECK(with.report.terrainLinesDropped == 1);
    CHECK(with.mesh.vertices.size() == without.mesh.vertices.size() &&
          with.mesh.cells.size() == without.mesh.cells.size());
}
// h = 2: a spiral with arms 0.4 apart (points about 0.25 apart, so dev 0.5) crowds itself within
// h / 4 and is dropped. A run 16 or more from the sides of a fixed 2 x 2 patch with 20-unit edges
// (clearance 15) is unblocked but starts inside the patch: dropped.
void selfAndPatch()
{
    auto r = domain();
    Line spiral;
    const double pi = 3.141592653589793;
    for (double t = 0; t < 10 * pi; t += .25 / 6)
        spiral.push_back({100 + (5 + .4 * t / (2 * pi)) * std::cos(t),
                          50 + (5 + .4 * t / (2 * pi)) * std::sin(t)});
    r.terrainLines = {spiral};
    auto result = run(r);
    CHECK(result.report.terrainLinesKept == 0 && result.report.terrainLinesDropped == 1);
    auto patch = domain();
    patch.options.cells = CellPlan::AutomaticMixed;
    patch.options.maximumSize = 25;
    patch.fixedPatches = {
        plan::makeTransfinitePatch({{{80, 30}, {120, 30}, {120, 70}, {80, 70}}, 2, 2, "pad"})};
    patch.terrainLines = {dense({96, 46}, {104, 46}, 1)};
    result = run(patch);
    CHECK(result.report.counts.quads == 4);
    CHECK(result.report.terrainLinesKept == 0 && result.report.terrainLinesDropped == 1);
}
// A mapped region (80, 30)-(120, 70) at spacing 10 crossed by a line along y = 50, under the
// desktop's two routings. Legacy places the patch before the lines: it keeps its 16 quads, and the
// line keeps three quarters of an edge (7.5) from the patch's edges, more than D = 5.5: pieces
// 20-72 and 128-180 (104 long); the run 88-112, clear of the edges, starts inside the patch:
// dropped. Unified gives the planner the line the job would keep before the patches (cut back D
// from the region's ring: 20-74, 86-114 and 126-180); its middle piece crosses the region, which
// falls back to triangles, and the three pieces are kept (136 long). Automatic open blocks keep off
// a line in both: Unified's planner masks the line it protects, Legacy's pilot pass the line its
// first mesh kept.
double terrainLength(const JobResult &result, double y0, std::initializer_list<double> runs)
{
    double length = 0;
    for (const auto &p : result.mesh.paths)
        if (p.kind == PathKind::Terrain)
            for (std::size_t k = 0; k + 1 < p.vertices.size(); ++k) {
                const auto a = result.mesh.vertices[p.vertices[k]],
                           b = result.mesh.vertices[p.vertices[k + 1]];
                CHECK(std::abs(a.y - y0) < 1e-9 && std::abs(b.y - y0) < 1e-9);
                for (double x : {a.x, b.x}) {
                    bool in = false;
                    for (auto run = runs.begin(); run != runs.end(); run += 2)
                        in |= x > *run - 1e-9 && x < *(run + 1) + 1e-9;
                    CHECK(in);
                }
                length += std::hypot(b.x - a.x, b.y - a.y);
            }
    return length;
}
void patchesFirst()
{
    auto r = domain();
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.patchRouting = PatchRouting::Legacy;
    plan::QuadRegion region;
    region.ring = {{80, 30}, {120, 30}, {120, 70}, {80, 70}};
    region.spacing = 10;
    r.quadRegions = {region};
    r.terrainLines = {dense({20, 50}, {180, 50}, 1)};
    auto result = run(r);
    CHECK(result.report.counts.quads == 16);
    CHECK(result.report.terrainLines == 1 && result.report.terrainLinesKept == 2 &&
          result.report.terrainLinesDropped == 0);
    CHECK(std::abs(terrainLength(result, 50, {20, 72, 128, 180}) - 104) < 1e-9);
    r.options.patchRouting = PatchRouting::Unified;
    result = run(r);
    CHECK(result.report.counts.quads == 0 && result.report.planning.size() == 1 &&
          result.report.planning[0].disposition == plan::PatchDisposition::Triangles);
    CHECK(result.report.terrainLinesKept == 3);
    CHECK(std::abs(terrainLength(result, 50, {20, 74, 86, 114, 126, 180}) - 136) < 1e-9);
    JobRequest open;
    open.points = {{0, 0}, {400, 0}, {400, 400}, {0, 400}};
    open.paths = {{{0, 1, 2, 3}, PathKind::Outer}};
    open.options.cells = CellPlan::AutomaticMixed;
    open.options.automaticBlocks = true;
    open.options.maximumSize = 10;
    open.options.strictSizing = false;
    for (auto routing : {PatchRouting::Unified, PatchRouting::Legacy}) {
        open.options.patchRouting = routing;
        auto crossed = open;
        crossed.terrainLines = {dense({20, 200}, {380, 200}, 1)};
        const auto blocks = run(open), withLine = run(crossed);
        auto nearest = [](const JobResult &result) {
            double d = std::numeric_limits<double>::infinity();
            for (const auto &c : result.mesh.cells)
                if (c.count == 4)
                    for (int k = 0; k < 4; ++k)
                        d = std::min(d, std::abs(result.mesh.vertices[c.vertices[k]].y - 200));
            return d;
        };
        CHECK(withLine.report.counts.quads > 0 && nearest(blocks) < 10 && nearest(withLine) >= 10);
        CHECK(withLine.report.terrainLines == 1 && withLine.report.terrainLinesKept >= 1);
    }
}
// Streets and ditches (JobOptions::quadsBetweenBreaklines), as the desktop generator's facing
// break-line pairs. A street: curbs along y = 44 and y = 52 from x = 30 to 170, points every 1
// (kept and simplified to their ends), ground lowest midway (z = min(|y - 48|, 6)). h = 2, size 10:
// the curbs are 8 apart (2h to max(10 * 10, 8h) = 100), stations every 2 from s = 1 to 139, one
// station given up at each end (a quarter of 8 over 2): banks 33 to 167. Two rows (8 / 10 rounds to
// 1), along min(10, 2 * 8 / 2) = 8, so 17 stations of 134 / 17: 34 quads. The curbs, under the
// strip and within D = 5.5 of its ends, are then dropped.
JobRequest street()
{
    auto r = domain();
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.quadsBetweenBreaklines = true;
    r.terrainLines = {dense({30, 44}, {170, 44}, 1), dense({30, 52}, {170, 52}, 1)};
    return r;
}
Providers ground(std::function<double(double, double)> z)
{
    Providers p;
    p.elevation = std::move(z);
    return p;
}
JobResult run(const JobRequest &r, const Providers &p)
{
    auto result = runJob(r, p);
    if (!result.report.complete())
        throw std::runtime_error(result.report.code + ": " + result.report.message);
    CHECK(validateMesh(result.mesh).complete() && result.report.constraintAuditPassed);
    return result;
}
const auto trough = [](double, double y) { return std::min(std::abs(y - 48), 6.); };
void streetBetweenCurbs()
{
    auto result = run(street(), ground(trough));
    CHECK(result.report.breaklineStrips == 1 && result.report.breaklineStripsDropped == 0);
    CHECK(result.report.counts.quads == 34);
    CHECK(result.report.terrainLines == 2 && result.report.terrainLinesKept == 0 &&
          result.report.terrainLinesDropped == 2 && terrainPaths(result) == 0);
    bool recorded = false;
    for (const auto &d : result.report.planning)
        recorded |= d.source == "terrain bank pair" &&
                    d.disposition == plan::PatchDisposition::Accepted && d.cells == 34;
    CHECK(recorded);
    // Every quad corner on a bank or the middle row, between the trimmed ends; the banks' quad
    // sides add up to 134 on each curb.
    double banks = 0;
    for (const auto &c : result.mesh.cells)
        if (c.count == 4)
            for (int k = 0; k < 4; ++k) {
                const auto a = result.mesh.vertices[c.vertices[k]],
                           b = result.mesh.vertices[c.vertices[(k + 1) % 4]];
                CHECK(a.x > 33 - 1e-9 && a.x < 167 + 1e-9);
                CHECK(std::abs(a.y - 44) < 1e-9 || std::abs(a.y - 48) < 1e-9 ||
                      std::abs(a.y - 52) < 1e-9);
                if ((std::abs(a.y - 44) < 1e-9 && std::abs(b.y - 44) < 1e-9) ||
                    (std::abs(a.y - 52) < 1e-9 && std::abs(b.y - 52) < 1e-9))
                    banks += std::hypot(b.x - a.x, b.y - a.y);
            }
    CHECK(std::abs(banks - 268) < 1e-9);
    // Without the flag, with triangles only or without an elevation provider: triangles, and the
    // curbs stay terrain lines.
    for (int variant = 0; variant < 3; ++variant) {
        auto r = street();
        Providers p = ground(trough);
        if (variant == 0)
            r.options.quadsBetweenBreaklines = false;
        else if (variant == 1)
            r.options.cells = CellPlan::Triangles;
        else
            p = {};
        result = run(r, p);
        CHECK(result.report.counts.quads == 0 && result.report.breaklineStrips == 0);
        CHECK(result.report.terrainLinesKept == 2 && terrainPaths(result) == 2);
    }
}
// The trough rule: the ground between the curbs must be lower than outside both, summed over the
// stations with all three samples finite, at least half of them. A ridge or flat ground gives no
// strip. With the ground unknown on y = 40 (where the stations sample beside the lower curb) past
// x = 60, 14 of the 68 stations are sampled: no strip; past x = 120, 44 are: a strip.
void elevationRule()
{
    auto none = [](const JobResult &result) {
        return result.report.breaklineStrips == 0 && result.report.breaklineStripsDropped == 0 &&
               result.report.counts.quads == 0 && result.report.terrainLinesKept == 2;
    };
    CHECK(none(run(street(), ground([](double x, double y) { return -trough(x, y); }))));
    CHECK(none(run(street(), ground([](double, double) { return 3.; }))));
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(none(run(street(), ground([&](double x, double y) {
        return y == 40 && x > 60 ? nan : trough(x, y);
    }))));
    const auto part = run(street(), ground([&](double x, double y) {
        return y == 40 && x > 120 ? nan : trough(x, y);
    }));
    CHECK(part.report.breaklineStrips == 1 && part.report.counts.quads == 34);
}
// Pairs that do not face or are too far apart are not joined. With size 4 the reach is
// max(10 * 4, 8h) = 40: curbs 30 apart become a strip (four stations given up at each end, banks
// 39 to 161; round(30 / 4) = 8 rows, ceil(122 / 4) = 31 stations: 248 quads), curbs 44 apart do
// not; with the size bound doubled and a strip size scale of 2 the strip is the same. Lines 25
// degrees apart, more than 20, or side by side without overlapping do not face.
void notFacing()
{
    auto wide = [](double y0, double y1) {
        auto r = street();
        r.options.maximumSize = 4;
        r.terrainLines = {dense({30, y0}, {170, y0}, 1), dense({30, y1}, {170, y1}, 1)};
        return r;
    };
    const auto valley = ground([](double, double y) { return std::min(std::abs(y - 50), 30.); });
    auto result = run(wide(35, 65), valley);
    CHECK(result.report.breaklineStrips == 1 && result.report.counts.quads == 248);
    auto scaled = wide(35, 65);
    scaled.options.maximumSize = 8;
    scaled.options.stripSizeScale = 2;
    CHECK(run(scaled, valley).report.counts.quads == 248);
    result = run(wide(28, 72), valley);
    CHECK(result.report.breaklineStrips == 0 && result.report.counts.quads == 0 &&
          result.report.terrainLinesKept == 2);
    const double slope = std::tan(25 * 3.141592653589793 / 180);
    auto angled = street();
    angled.terrainLines = {dense({40, 42}, {140, 42}, 1),
                           dense({40, 50}, {140, 50 + 100 * slope}, 1)};
    result = run(angled, ground(trough));
    CHECK(result.report.breaklineStrips == 0 && result.report.counts.quads == 0 &&
          result.report.terrainLinesKept == 2);
    auto apart = street();
    apart.terrainLines = {dense({20, 44}, {80, 44}, 1), dense({120, 52}, {180, 52}, 1)};
    result = run(apart, ground(trough));
    CHECK(result.report.breaklineStrips == 0 && result.report.terrainLinesKept == 2);
    // Lines every 0.25 are cut back only D = 2 + 0.5 + 1 = 3.5 from each other, so curbs 3.6
    // apart are both kept, but closer than 2h = 4: no strip; 4.4 apart: a strip.
    auto close = [&](double gap) {
        auto r = street();
        r.terrainLines = {dense({30, 48 - gap / 2}, {170, 48 - gap / 2}, .25),
                          dense({30, 48 + gap / 2}, {170, 48 + gap / 2}, .25)};
        return run(r, ground(trough));
    };
    result = close(3.6);
    CHECK(result.report.breaklineStrips == 0 && result.report.terrainLinesKept == 2);
    CHECK(close(4.4).report.breaklineStrips == 1);
    // A curb that jogs out by 3 at x = 100 (8 then 11 from the other): the separation changes by
    // more than a quarter between two stations, so the street is two strips, one each side of the
    // jog, not one across it.
    auto jog = street();
    Line upper = dense({30, 52}, {100, 52}, 1);
    for (const auto &part : {dense({100, 52}, {100, 55}, 1), dense({100, 55}, {170, 55}, 1)})
        upper.insert(upper.end(), part.begin() + 1, part.end());
    jog.terrainLines = {dense({30, 44}, {170, 44}, 1), upper};
    CHECK(run(jog, ground(trough)).report.breaklineStrips == 2);
    // A manhole midway in the street splits it: the curbs are cut back around the node (x = 97
    // to 103) and its cross blocks the rays beside it, so each side gets its own strip clear of
    // the node, banks 33 to 93 and 107 to 167 (8 stations, 16 quads each).
    auto manhole = street();
    manhole.points.push_back({100, 48});
    result = run(manhole, ground(trough));
    CHECK(result.report.breaklineStrips == 2 && result.report.counts.quads == 32);
    for (const auto &c : result.mesh.cells)
        if (c.count == 4)
            for (int k = 0; k < 4; ++k)
                CHECK(std::abs(result.mesh.vertices[c.vertices[k]].x - 100) > 2);
}
// A pair whose strip does not fit is dropped and its curbs stay terrain lines. Curbs 16 apart (y =
// 40 and 56) with a short line across the middle (x = 100, y = 47 to 49): parallel to the rays it
// does not block them, and 7 from the curbs (more than D = 5.5) it does not cut them, but it lies
// inside the strip. Without it, a minimum edge of 9 refuses the strip's 8-long cells. A node
// midway (x = 100, y = 48), 8 from the curbs, does not cut them, but its cross blocks the rays at
// x = 99 and 101: two strips beside it (banks 35 to 93 and 107 to 165), none over it.
void dropped()
{
    auto r = street();
    r.terrainLines = {dense({30, 40}, {170, 40}, 1), dense({30, 56}, {170, 56}, 1)};
    const auto wide = ground([](double, double y) { return std::min(std::abs(y - 48), 10.); });
    auto check = [&](const JobRequest &request, const std::string &reason) {
        const auto result = run(request, wide);
        CHECK(result.report.breaklineStrips == 0 && result.report.breaklineStripsDropped == 1);
        CHECK(result.report.counts.quads == 0 && result.report.terrainLinesKept == 2);
        bool recorded = false;
        for (const auto &d : result.report.planning)
            recorded |= d.source == "terrain bank pair" &&
                        d.disposition == plan::PatchDisposition::Triangles && d.cells == 0 &&
                        std::string(d.reason).find(reason) != std::string::npos;
        CHECK(recorded);
    };
    CHECK(run(r, wide).report.breaklineStrips == 1);
    auto across = r;
    across.points.insert(across.points.end(), {{100, 47}, {100, 49}});
    across.paths.push_back({{4, 5}, PathKind::Line});
    check(across, "another constraint lies inside it");
    auto shortEdges = r;
    shortEdges.options.minimumEdge = 9;
    check(shortEdges, "shorter than the required minimum edge");
    auto node = r;
    node.points.push_back({100, 48});
    const auto split = run(node, wide);
    CHECK(split.report.breaklineStrips == 2 && split.report.breaklineStripsDropped == 0);
}
// With a conduit strip across the street (x = 100, width 4; 72 quads along y = 14 to 86): the
// conduit strip is placed first, the curbs are cut back from it (to x = 92 and from 108), and each
// side of the street becomes a bank-pair strip clear of it (banks 33 to 89 and 111 to 167, 14
// quads each). Without the flag only the conduit strip has quads.
void withConduitStrip()
{
    auto r = street();
    r.points.insert(r.points.end(), {{100, 10}, {100, 90}});
    r.pointMarkers = {0, 0, 0, 0, 1, 1};
    r.paths.push_back({{4, 5}, PathKind::Line, 7, 3});
    r.stripWidths = {0, 4};
    auto result = run(r, ground(trough));
    CHECK(result.report.stripsPlaced == 1 && result.report.breaklineStrips == 2);
    std::size_t bankPairs = 0, conduits = 0;
    for (const auto &d : result.report.planning) {
        bankPairs += d.source == "terrain bank pair" &&
                     d.disposition == plan::PatchDisposition::Accepted;
        conduits += d.source.rfind("conduit:", 0) == 0;
    }
    CHECK(bankPairs == 2 && conduits == 1);
    std::size_t conduitQuads = 0, streetQuads = 0;
    for (const auto &c : result.mesh.cells)
        if (c.count == 4) {
            double x = 0;
            for (int k = 0; k < 4; ++k)
                x += result.mesh.vertices[c.vertices[k]].x / 4;
            (std::abs(x - 100) < 2 ? conduitQuads : streetQuads)++;
        }
    r.options.quadsBetweenBreaklines = false;
    const auto plain = run(r, ground(trough));
    CHECK(plain.report.stripsPlaced == 1 && plain.report.breaklineStrips == 0);
    CHECK(conduitQuads == 72 && plain.report.counts.quads == 72 && streetQuads == 28);
    CHECK(plain.report.terrainLinesKept == 4 && result.report.terrainLinesKept == 0);
    // An 8-wide conduit strip across the street with h = 1 (D = 4.5): the curbs end at x = 91
    // and from 109, the caps 7.5 from its sides but 11.5 from its line. As the desktop, the
    // street's strips are sized by the caller's line, not the conduit strip's side: cells 8 long,
    // ceil(56 / 8) = 7 stations, 14 quads each.
    auto wider = r;
    wider.options.quadsBetweenBreaklines = true;
    wider.options.minimumTarget = 1;
    wider.stripWidths = {0, 8};
    result = run(wider, ground(trough));
    CHECK(result.report.stripsPlaced == 1 && result.report.breaklineStrips == 2);
    streetQuads = 0;
    for (const auto &c : result.mesh.cells)
        if (c.count == 4) {
            double x = 0;
            for (int k = 0; k < 4; ++k)
                x += result.mesh.vertices[c.vertices[k]].x / 4;
            streetQuads += std::abs(x - 100) > 4;
        }
    CHECK(streetQuads == 28);
    // A conduit strip along the middle of a 30-wide street (y = 50, width 4), 13 from each curb:
    // the curbs are kept, and the strip blocks the rays between them, so no pair is found.
    auto middle = r;
    middle.options.quadsBetweenBreaklines = true;
    middle.options.maximumSize = 4;
    middle.points[4] = {40, 50};
    middle.points[5] = {160, 50};
    middle.terrainLines = {dense({30, 35}, {170, 35}, 1), dense({30, 65}, {170, 65}, 1)};
    result = run(middle, ground([](double, double y) { return std::min(std::abs(y - 50), 30.); }));
    CHECK(result.report.stripsPlaced == 1 && result.report.terrainLinesKept == 2);
    CHECK(result.report.breaklineStrips == 0 && result.report.breaklineStripsDropped == 0);
}
// Midline stations through the job (JobOptions::corridorStations): the street's strip is accepted,
// the decision records the shaping, and the cells keep the strip aspect; a larger aspect makes them
// longer (the size beside the banks, 10, still caps them).
void streetMidlineStations()
{
    auto r = street();
    r.options.corridorStations = CorridorStations::Midline;
    auto result = run(r, ground(trough));
    CHECK(result.report.breaklineStrips == 1 && result.report.counts.quads > 0);
    bool said = false;
    for (const auto &d : result.report.planning)
        said = said || std::string(d.reason).find("midline stations") != std::string::npos;
    CHECK(said);
    CHECK(result.report.largestQuadAspect <= r.options.stripAspect * 1.01);
    r.options.stripAspect = 3;
    auto longer = run(r, ground(trough));
    CHECK(longer.report.largestQuadAspect > result.report.largestQuadAspect * 1.1);
    CHECK(longer.report.largestQuadAspect <= 3.01);
}
int main()
{
    try {
        nonBarrierLoop();
        cutBackAndLength();
        besideStrip();
        sizeFieldSteps();
        selfAndPatch();
        patchesFirst();
        streetBetweenCurbs();
        streetMidlineStations();
        elevationRule();
        notFacing();
        dropped();
        withConduitStrip();
        std::cout << "terrain line jobs passed\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
