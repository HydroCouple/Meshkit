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
// Quad patches win over terrain lines, as the desktop places them first. A mapped region
// (80, 30)-(120, 70) at spacing 10 crossed by a line along y = 50 keeps its 16 quads; the line
// keeps three quarters of an edge (7.5) from the patch's edges, more than D = 5.5: pieces 20-72
// and 128-180 (104 long); the run 88-112, clear of the edges, starts inside the patch: dropped.
// Automatic open blocks crossed by a line are planned as without it, the line kept off them.
void patchesFirst()
{
    auto r = domain();
    r.options.cells = CellPlan::AutomaticMixed;
    plan::QuadRegion region;
    region.ring = {{80, 30}, {120, 30}, {120, 70}, {80, 70}};
    region.spacing = 10;
    r.quadRegions = {region};
    r.terrainLines = {dense({20, 50}, {180, 50}, 1)};
    auto result = run(r);
    CHECK(result.report.counts.quads == 16);
    CHECK(result.report.terrainLines == 1 && result.report.terrainLinesKept == 2 &&
          result.report.terrainLinesDropped == 0);
    auto onLine = [](double x, double y) { return std::abs(y - 50) < 1e-9 && x > 1 && x < 199; };
    double length = 0;
    for (const auto &p : result.mesh.paths)
        if (p.kind == PathKind::Terrain)
            for (std::size_t k = 0; k + 1 < p.vertices.size(); ++k) {
                const auto a = result.mesh.vertices[p.vertices[k]],
                           b = result.mesh.vertices[p.vertices[k + 1]];
                CHECK(onLine(a.x, a.y) && onLine(b.x, b.y));
                for (double x : {a.x, b.x})
                    CHECK((x > 20 - 1e-9 && x < 72 + 1e-9) || (x > 128 - 1e-9 && x < 180 + 1e-9));
                length += std::hypot(b.x - a.x, b.y - a.y);
            }
    CHECK(std::abs(length - 104) < 1e-9);
    JobRequest open;
    open.points = {{0, 0}, {400, 0}, {400, 400}, {0, 400}};
    open.paths = {{{0, 1, 2, 3}, PathKind::Outer}};
    open.options.cells = CellPlan::AutomaticMixed;
    open.options.automaticBlocks = true;
    open.options.maximumSize = 10;
    open.options.strictSizing = false;
    auto crossed = open;
    crossed.terrainLines = {dense({20, 200}, {380, 200}, 1)};
    const auto blocks = run(open), withLine = run(crossed);
    CHECK(blocks.report.counts.quads > 0 &&
          withLine.report.counts.quads == blocks.report.counts.quads);
    CHECK(withLine.report.terrainLines == 1);
    std::vector<char> onQuad(withLine.mesh.vertices.size(), 0);
    for (const auto &c : withLine.mesh.cells)
        if (c.count == 4)
            for (int k = 0; k < 4; ++k)
                onQuad[c.vertices[k]] = 1;
    for (const auto &p : withLine.mesh.paths)
        if (p.kind == PathKind::Terrain)
            for (auto v : p.vertices) {
                CHECK(!onQuad[v]);
                const auto q = withLine.mesh.vertices[v];
                for (const auto &c : withLine.mesh.cells) {
                    if (c.count != 4)
                        continue;
                    bool inside = true;
                    for (int k = 0; k < 4 && inside; ++k) {
                        const auto a = withLine.mesh.vertices[c.vertices[k]],
                                   b = withLine.mesh.vertices[c.vertices[(k + 1) % 4]];
                        inside = (b.x - a.x) * (q.y - a.y) - (b.y - a.y) * (q.x - a.x) >= 0;
                    }
                    CHECK(!inside);
                }
            }
    CHECK(withLine.report.terrainLinesKept >= 1);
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
        std::cout << "terrain line jobs passed\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
