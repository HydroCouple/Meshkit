// SPDX-License-Identifier: Apache-2.0
// The desktop's terrain break-line detector and ranking (terrainbreaklines.cpp), natively.
#include "meshkit/terrainlines.hpp"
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
using Lines = std::vector<std::vector<Point2>>;
// Nodes every 2 units from (100, 200); f(column, row from the top) gives the height.
template <class F> RasterData grid(int columns, int rows, F f)
{
    RasterData d;
    d.columns = columns;
    d.rows = rows;
    d.origin = {100, 200};
    d.xSpacing = d.ySpacing = 2;
    d.heights.resize(std::size_t(columns) * rows);
    for (int j = 0; j < rows; ++j)
        for (int i = 0; i < columns; ++i)
            d.heights[std::size_t(j) * columns + i] = f(i, rows - 1 - j);
    return d;
}
// XY of node (column, row from the top).
double xOf(int column) { return 100 + 2 * column; }
double yOf(const RasterData &d, double row) { return 200 + 2 * (int(d.rows) - 1 - row); }
TerrainLineOptions tolerance(double t, double lowRatio = .7)
{
    TerrainLineOptions o;
    o.tolerance = t;
    o.lowRatio = lowRatio;
    return o;
}
// A straight line of nodes: every point on column x or row y, consecutive points one node apart.
bool straight(const std::vector<Point2> &l, double x0, double y0, double x1, double y1)
{
    const std::size_t n = l.size();
    if (n < 2 || l.front() != Point2(x0, y0) || l.back() != Point2(x1, y1))
        return false;
    for (std::size_t k = 0; k < n; ++k)
        if (l[k] != Point2(x0 + (x1 - x0) * double(k) / (n - 1), y0 + (y1 - y0) * double(k) / (n - 1)))
            return false;
    return true;
}
int main()
{
    try {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        Lines lines;
        // A ridge along column 20: the slope changes by 2 per node, |λ| = 2. Curvature rows 0 and
        // 29 are zero, so the line runs from row 1 down to row 28, on the nodes.
        auto ridge = grid(41, 30, [](int c, int) { return -std::abs(c - 20.); });
        CHECK(extractTerrainLines(ridge, tolerance(2), lines) && lines.size() == 1);
        CHECK(lines[0].size() == 28 && straight(lines[0], xOf(20), yOf(ridge, 1), xOf(20), yOf(ridge, 28)));
        // Below the tolerance it is weak everywhere: no seed, no line.
        CHECK(extractTerrainLines(ridge, tolerance(2.5), lines) && lines.empty());
        // A valley along row 10, traced west to east over columns 1 to 39.
        auto valley = grid(41, 30, [](int, int r) { return std::abs(r - 10.); });
        CHECK(extractTerrainLines(valley, tolerance(2), lines) && lines.size() == 1);
        CHECK(lines[0].size() == 39 && straight(lines[0], xOf(1), yOf(valley, 10), xOf(39), yOf(valley, 10)));
        // A plane bends nowhere.
        auto plane = grid(41, 30, [](int c, int r) { return 2. * c + 3. * r; });
        CHECK(extractTerrainLines(plane, tolerance(1e-3), lines) && lines.empty());
        // Unknown cells: the edge of the data is not a wall...
        auto edge = grid(41, 30, [&](int c, int r) { return c < 10 ? nan : 2. * c + 3. * r; });
        CHECK(extractTerrainLines(edge, tolerance(1e-3), lines) && lines.empty());
        // ...and an unknown node on the ridge clears the curvature of its 3 by 3 neighborhood,
        // splitting the line in two: rows 1 to 13 and 17 to 28.
        auto broken = ridge;
        broken.heights[std::size_t(30 - 1 - 15) * 41 + 20] = nan;
        CHECK(extractTerrainLines(broken, tolerance(2), lines) && lines.size() == 2);
        CHECK(straight(lines[0], xOf(20), yOf(ridge, 1), xOf(20), yOf(ridge, 13)));
        CHECK(straight(lines[1], xOf(20), yOf(ridge, 17), xOf(20), yOf(ridge, 28)));
        // A building of height 1 on nodes 10 to 19: a step between two nodes lands halfway between
        // them, and the outline comes back closed (first point repeated at the end).
        auto building = grid(30, 30, [](int c, int r) {
            return c >= 10 && c <= 19 && r >= 10 && r <= 19 ? 1. : 0.;
        });
        CHECK(extractTerrainLines(building, tolerance(.5), lines) && lines.size() == 1);
        CHECK(lines[0].size() >= 9 && lines[0].front() == lines[0].back());
        for (const Point2 &p : lines[0]) {
            const double u = (p.x() - 100) / 2, v = int(building.rows) - 1 - (p.y() - 200) / 2;
            CHECK(u >= 9.5 && u <= 19.5 && v >= 9.5 && v <= 19.5);
            CHECK(u == 9.5 || u == 19.5 || v == 9.5 || v == 19.5 ||
                  std::min({u - 9.5, 19.5 - u, v - 9.5, 19.5 - v}) <= 1);
        }
        // A 45 degree step (z = 1 east of the diagonal): diagonals c - r = -1 and 0 survive
        // suppression as a staircase; the walk follows the first and absorbs the corners of the
        // second, so one line of 29 points, halfway between the diagonals (u = v = k + .5) except
        // at the ends, nodes (1, 1) and (28, 28), whose across-line neighbors lie on the zero
        // border rows and give no offset.
        auto diagonal = grid(30, 30, [](int c, int r) { return c > r ? 1. : 0.; });
        CHECK(extractTerrainLines(diagonal, tolerance(.5), lines) && lines.size() == 1 && lines[0].size() == 29);
        CHECK(lines[0].front() == Point2(xOf(1), yOf(diagonal, 1)) && lines[0].back() == Point2(xOf(28), yOf(diagonal, 28)));
        for (std::size_t k = 1; k + 1 < lines[0].size(); ++k)
            CHECK(lines[0][k] == Point2(xOf(int(k)) + 1, yOf(diagonal, k + .5)));
        // Hysteresis: a ridge strengthening downward, |λ| = 1.21 + .04 r at row r. Seeds from row
        // 20 (2.01) grow up through |λ| >= lowRatio * tolerance: row 5 (1.41) at .7, row 15 (1.81)
        // at .9. Above the strongest node (2.33 at row 28) there is no seed.
        auto graded = grid(41, 30, [](int c, int r) { return -(.605 + .02 * r) * std::abs(c - 20.); });
        CHECK(extractTerrainLines(graded, tolerance(2), lines) && lines.size() == 1);
        CHECK(lines[0].size() == 24 && straight(lines[0], xOf(20), yOf(graded, 5), xOf(20), yOf(graded, 28)));
        CHECK(extractTerrainLines(graded, tolerance(2, .9), lines) && lines.size() == 1);
        CHECK(lines[0].size() == 14 && straight(lines[0], xOf(20), yOf(graded, 15), xOf(20), yOf(graded, 28)));
        CHECK(extractTerrainLines(graded, tolerance(2.4), lines) && lines.empty());
        // minPixels: the 14-point line stays at 14 and goes at 15.
        auto o = tolerance(2, .9);
        o.minPixels = 14;
        CHECK(extractTerrainLines(graded, o, lines) && lines.size() == 1);
        o.minPixels = 15;
        CHECK(extractTerrainLines(graded, o, lines) && lines.empty());
        // The bridge: a ridge flattened 4 % at row 15 gives |λ| 1.96 there and 1.98 on rows 14
        // and 16; with the floor at 1.97 the mask has a one-node gap, which the line end at row 14
        // fills (no offset), so the ridge stays one line of 28 points.
        auto dip = grid(41, 30, [](int c, int r) { return -(r == 15 ? .96 : 1.) * std::abs(c - 20.); });
        CHECK(extractTerrainLines(dip, tolerance(2, .985), lines) && lines.size() == 1);
        CHECK(lines[0].size() == 28 && straight(lines[0], xOf(20), yOf(dip, 1), xOf(20), yOf(dip, 28)));
        // Refusals leave no lines; a grid under 3 by 3 nodes simply has none.
        lines.assign(1, {Point2(1, 1)});
        CHECK(!extractTerrainLines(ridge, tolerance(0), lines) && lines.empty());
        CHECK(!extractTerrainLines(ridge, tolerance(nan), lines));
        CHECK(!extractTerrainLines(ridge, tolerance(2, nan), lines));
        o = tolerance(2);
        o.maxPixels = 41 * 30 - 1;
        CHECK(!extractTerrainLines(ridge, o, lines));
        o.maxPixels = 41 * 30;
        CHECK(extractTerrainLines(ridge, o, lines) && lines.size() == 1);
        o.cancelled = [] { return true; };
        CHECK(!extractTerrainLines(ridge, o, lines) && lines.empty());
        auto short_ = ridge;
        short_.heights.pop_back();
        CHECK(!extractTerrainLines(short_, tolerance(2), lines));
        auto bad = ridge;
        bad.xSpacing = 0;
        CHECK(!extractTerrainLines(bad, tolerance(2), lines));
        CHECK(extractTerrainLines(grid(2, 30, [](int c, int) { return 5. * c; }), tolerance(2), lines) && lines.empty());

        // Ranking: z jumps by 1, 3, 2 and 100 between node rows 9|10, 19|20, 29|30 and 49|50 of a
        // unit grid; lines on the jumps (and one on flat ground), sampled 2 units to either side.
        RasterData steps;
        steps.columns = steps.rows = 64;
        steps.heights.resize(64 * 64);
        for (int j = 0; j < 64; ++j)
            for (int i = 0; i < 64; ++i)
                steps.heights[std::size_t(j) * 64 + i] = (j >= 10) + 3. * (j >= 20) + 2. * (j >= 30) + 100. * (j >= 50);
        const RasterSurface surface(steps);
        const auto z = [&](double x, double y) { return surface.elevation(x, y); };
        const Lines input{{{5, 9.5}, {25, 9.5}, {45, 9.5}}, // Length 40, step 1: 40.
                          {{5, 19.5}, {45, 19.5}},          // 40 x 3 = 120.
                          {{5, 29.5}, {45, 29.5}},          // 80.
                          {{5, 39.5}, {45, 39.5}},          // Flat: 0.
                          {{5, 49.5}, {9, 49.5}}};          // Short and high: 4 x 100 = 400.
        TerrainLineRanking r;
        // maxKeep 1: only the 4 longest lines are measured, so the short high one is not.
        auto kept = rankTerrainLines(input, z, 2, 1, &r);
        CHECK(kept.size() == 1 && kept[0] == input[1] && r.lines == 5 && r.kept == 1 && r.smallestStep == 120);
        // maxKeep 2: all measured; the top two come back in input order.
        kept = rankTerrainLines(input, z, 2, 2, &r);
        CHECK(kept.size() == 2 && kept[0] == input[1] && kept[1] == input[4] && r.smallestStep == 120);
        // maxKeep 4: the flat line scores 0 and is dropped even under the cap.
        kept = rankTerrainLines(input, z, 2, 4, &r);
        CHECK(kept.size() == 4 && kept[0] == input[0] && kept[2] == input[2] && kept[3] == input[4]);
        CHECK(r.kept == 4 && r.smallestStep == 40);
        // No more lines than the cap, no offset or no sampler: the input as it is.
        CHECK(rankTerrainLines(input, z, 2, 5, &r) == input && r.lines == 5 && r.kept == 5 && r.smallestStep == 0);
        CHECK(rankTerrainLines(input, z, 0, 1) == input && rankTerrainLines(input, {}, 2, 1) == input);
        CHECK(rankTerrainLines(input, z, 2, 0) == input);
        // Extracted then ranked: terraces stepping down 1, 3 and 2 at rows 15, 30 and 45 give three
        // lines halfway between the node rows, top first; the two highest steps are kept.
        auto terraces = grid(40, 60, [](int, int r) { return -((r >= 15) + 3. * (r >= 30) + 2. * (r >= 45)); });
        CHECK(extractTerrainLines(terraces, tolerance(.5), lines) && lines.size() == 3);
        CHECK(straight(lines[0], xOf(1), yOf(terraces, 14.5), xOf(38), yOf(terraces, 14.5)));
        CHECK(straight(lines[1], xOf(1), yOf(terraces, 29.5), xOf(38), yOf(terraces, 29.5)));
        CHECK(straight(lines[2], xOf(1), yOf(terraces, 44.5), xOf(38), yOf(terraces, 44.5)));
        const RasterSurface terrain(terraces);
        kept = rankTerrainLines(lines, [&](double x, double y) { return terrain.elevation(x, y); }, 4, 2, &r);
        CHECK(kept.size() == 2 && kept[0] == lines[1] && kept[1] == lines[2] && r.smallestStep == 2 * 74);
        std::cout << "terrain lines passed\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
