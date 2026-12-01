// SPDX-License-Identifier: Apache-2.0
// The desktop's Legacy terrain block sizing (TerrainSizeField::buildFromGrid), natively.
#include "meshkit/terrainblocks.hpp"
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
// Size at node (column, row from the top), in nodes.
double nodes(const TerrainBlockSizes &t, const RasterData &d, int column, int row)
{
    return t.sizeAt(100 + 2 * column, 200 + 2 * (int(d.rows) - 1 - row)) / 2;
}
int main()
{
    try {
        TerrainBlockOptions o;
        o.tolerance = .1;
        o.maximumLevel = 5;
        TerrainBlockSizes t;
        // A plane fits every block: the largest everywhere, on a grid of 16 by 16 output cells.
        auto plane = grid(64, 64, [](int c, int r) { return 2. * c + 3. * r; });
        CHECK(t.build(plane, o) && t.columns() == 16 && t.rows() == 16);
        for (int r = 0; r < 64; r += 7)
            for (int c = 0; c < 64; c += 5)
                CHECK(nodes(t, plane, c, r) == 32);
        CHECK(t.sizeAt(98.9, 300) == 0 && t.sizeAt(99.1, 300) == 64 && t.sizeAt(300, 300) == 0 && t.sizeAt(150, 199) == 0);
        // A step after column 32: one node at the step and, by the 3 by 3 minimum, in the next
        // output cells; 32 on the left beyond them; on the right the largest blocks that miss it.
        auto step = grid(64, 64, [](int c, int) { return c >= 33 ? 1. : 0.; });
        CHECK(t.build(step, o));
        CHECK(nodes(t, step, 33, 10) == 1 && nodes(t, step, 29, 10) == 1 && nodes(t, step, 37, 10) == 1);
        CHECK(nodes(t, step, 25, 10) == 32 && nodes(t, step, 5, 10) == 32);
        CHECK(nodes(t, step, 60, 10) == 16);
        // Blocks align to the top row, as the desktop's image window, in bands of 32 rows: rows 48
        // to 63 resolve to 16 (aligned from the bottom they would lie in a flat band of 32).
        auto ledge = grid(16, 70, [](int, int r) { return r >= 33 ? 1. : 0.; });
        CHECK(t.build(ledge, o) && t.rows() == 18);
        CHECK(nodes(t, ledge, 8, 2) == 32 && nodes(t, ledge, 8, 33) == 1);
        CHECK(nodes(t, ledge, 8, 56) == 16 && nodes(t, ledge, 8, 65) == 16 && nodes(t, ledge, 8, 69) == 32);
        // A block's far corners are clamped to its band, as the desktop: a step exactly on a band
        // boundary is seen by no block.
        auto boundary = grid(16, 70, [](int, int r) { return r >= 32 ? 1. : 0.; });
        CHECK(t.build(boundary, o) && nodes(t, boundary, 8, 2) == 32 && nodes(t, boundary, 8, 40) == 32);
        // An unknown sample is skipped inside a block but fails every block it is a corner of.
        auto inside = plane, corner = plane;
        inside.heights[std::size_t(64 - 1 - 5) * 64 + 5] = std::numeric_limits<double>::quiet_NaN();
        corner.heights[std::size_t(64 - 1 - 4) * 64 + 4] = std::numeric_limits<double>::quiet_NaN();
        CHECK(t.build(inside, o) && nodes(t, inside, 5, 5) == 32);
        // Its ancestors never pass either: the rest of the 32-node block it lies in stops at 16.
        CHECK(t.build(corner, o) && nodes(t, corner, 5, 5) == 1 && nodes(t, corner, 20, 20) == 16);
        CHECK(nodes(t, corner, 40, 40) == 32);
        // Refusals leave no sizes.
        auto bad = o;
        bad.tolerance = 0;
        CHECK(!t.build(plane, bad) && t.sizeAt(150, 250) == 0);
        bad = o;
        bad.maximumLevel = 25;
        CHECK(!t.build(plane, bad));
        auto short_ = plane;
        short_.heights.pop_back();
        CHECK(!t.build(short_, o));
        std::cout << "terrain block sizes passed\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
