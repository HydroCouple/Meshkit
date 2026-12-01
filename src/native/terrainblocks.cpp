// SPDX-License-Identifier: Apache-2.0
// Port of the desktop's TerrainSizeField::buildFromGrid (Legacy terrain block sizing).
#include "meshkit/terrainblocks.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
namespace meshkit
{
namespace
{
// A horizontal band of the grid; rows count down from the band's top row.
struct Band {
    const RasterData &grid;
    int row0, rows, cols;
    double at(int c, int r) const
    {
        return grid.heights[std::size_t(int(grid.rows) - 1 - (row0 + r)) * cols + c];
    }
};
// Max |z - surface| over the block with origin (c0, r0) and side n; the surface is bilinear
// through the four corner nodes (the far corners are shared with the next blocks, clamped to
// the band's edge). False as soon as a residual exceeds the tolerance or a corner is unknown.
bool blockPasses(const Band &z, int c0, int r0, int n, double tolerance)
{
    const int c1 = std::min(c0 + n, z.cols - 1), r1 = std::min(r0 + n, z.rows - 1);
    const double z00 = z.at(c0, r0), z10 = z.at(c1, r0), z01 = z.at(c0, r1), z11 = z.at(c1, r1);
    if (std::isnan(z00) || std::isnan(z10) || std::isnan(z01) || std::isnan(z11))
        return false;
    const int du = c1 - c0, dv = r1 - r0;
    const double iu = du > 0 ? 1.0 / du : 0.0, iv = dv > 0 ? 1.0 / dv : 0.0;
    const int cEnd = std::min(c0 + n, z.cols), rEnd = std::min(r0 + n, z.rows);
    for (int r = r0; r < rEnd; ++r) {
        const double v = (r - r0) * iv;
        const double left = (1.0 - v) * z00 + v * z01, right = (1.0 - v) * z10 + v * z11;
        for (int c = c0; c < cEnd; ++c) {
            const double zz = z.at(c, r);
            if (std::isnan(zz))
                continue;
            const double u = (c - c0) * iu;
            if (std::abs(zz - ((1.0 - u) * left + u * right)) > tolerance)
                return false;
        }
    }
    return true;
}
} // namespace

bool TerrainBlockSizes::build(const RasterData &grid, const TerrainBlockOptions &options)
{
    sizes.clear();
    outColumns = outRows = 0;
    const int out = std::max(1, options.outputLevel),
              maximum = std::max(out, options.maximumLevel);
    if (!grid.columns || !grid.rows || grid.columns > (1u << 26) || grid.rows > (1u << 26) ||
        grid.heights.size() != std::size_t(grid.columns) * grid.rows ||
        !(options.tolerance > 0) || !std::isfinite(options.tolerance) || maximum > 24 ||
        !(grid.xSpacing > 0) || !std::isfinite(grid.xSpacing) || !(grid.ySpacing > 0) ||
        !std::isfinite(grid.ySpacing) || !std::isfinite(grid.origin.x()) ||
        !std::isfinite(grid.origin.y()))
        return false;
    const int cols = int(grid.columns), rows = int(grid.rows), no = 1 << out;
    outputLevel = out;
    outColumns = std::uint32_t((cols + no - 1) / no);
    outRows = std::uint32_t((rows + no - 1) / no);
    sizes.assign(std::size_t(outColumns) * outRows, 0.f);
    left = grid.origin.x();
    top = grid.origin.y() + (rows - 1) * grid.ySpacing;
    xSpacing = grid.xSpacing;
    ySpacing = grid.ySpacing;
    // Bands of 2^maximum rows: every block of every level lies in exactly one band.
    for (int row0 = 0; row0 < rows; row0 += std::min(rows - row0, 1 << maximum)) {
        const Band z{grid, row0, std::min(1 << maximum, rows - row0), cols};
        // Resolved level per level-1 block (0 = one node).
        const int b1c = (cols + 1) / 2, b1r = (z.rows + 1) / 2;
        std::vector<std::uint8_t> level(std::size_t(b1c) * b1r, 0), previous, current;
        int previousC = 0, previousR = 0;
        for (int k = 1; k <= maximum; ++k) {
            const int n = 1 << k, bc = (cols + n - 1) / n, br = (z.rows + n - 1) / n;
            current.assign(std::size_t(bc) * br, 0);
            bool any = false;
            for (int rb = 0; rb < br; ++rb)
                for (int cb = 0; cb < bc; ++cb) {
                    bool candidate = true;
                    // Every existing child must have passed.
                    for (int dr = 0; k > 1 && dr < 2 && candidate; ++dr)
                        for (int dc = 0; dc < 2; ++dc) {
                            const int cc = 2 * cb + dc, cr = 2 * rb + dr;
                            if (cc < previousC && cr < previousR &&
                                !previous[std::size_t(cr) * previousC + cc]) {
                                candidate = false;
                                break;
                            }
                        }
                    if (!candidate || !blockPasses(z, cb * n, rb * n, n, options.tolerance))
                        continue;
                    current[std::size_t(rb) * bc + cb] = 1;
                    any = true;
                    // Every level-1 block inside resolves to at least k.
                    const int half = n / 2, c1 = cb * half, r1 = rb * half;
                    for (int r = r1; r < std::min(r1 + half, b1r); ++r)
                        for (int c = c1; c < std::min(c1 + half, b1c); ++c)
                            level[std::size_t(r) * b1c + c] = std::uint8_t(k);
                }
            previous.swap(current);
            previousC = bc;
            previousR = br;
            if (!any)
                break; // Nothing passes at a coarser level either.
        }
        // Output cells: the smallest resolved size of the level-1 blocks inside.
        const int per = no / 2, firstOut = row0 / no;
        for (int orow = 0; orow < (z.rows + no - 1) / no; ++orow)
            for (int ocol = 0; ocol < int(outColumns); ++ocol) {
                float best = std::numeric_limits<float>::max();
                for (int r = orow * per; r < std::min(orow * per + per, b1r); ++r)
                    for (int c = ocol * per; c < std::min(ocol * per + per, b1c); ++c)
                        best = std::min(best, float(1 << level[std::size_t(r) * b1c + c]));
                if (firstOut + orow < int(outRows) && best < std::numeric_limits<float>::max())
                    sizes[std::size_t(firstOut + orow) * outColumns + ocol] = best;
            }
    }
    // A step on a block boundary is seen only by the blocks whose far corner touches it: the
    // smallest size over each 3 by 3 neighborhood refines both sides.
    const auto source = sizes;
    for (int r = 0; r < int(outRows); ++r)
        for (int c = 0; c < int(outColumns); ++c) {
            float best = source[std::size_t(r) * outColumns + c];
            if (best <= 0)
                continue;
            for (int dr = -1; dr <= 1; ++dr)
                for (int dc = -1; dc <= 1; ++dc) {
                    const int cc = c + dc, rr = r + dr;
                    if (cc < 0 || rr < 0 || cc >= int(outColumns) || rr >= int(outRows))
                        continue;
                    const float v = source[std::size_t(rr) * outColumns + cc];
                    if (v > 0 && v < best)
                        best = v;
                }
            sizes[std::size_t(r) * outColumns + c] = best;
        }
    return true;
}

double TerrainBlockSizes::sizeAt(double x, double y) const
{
    if (sizes.empty())
        return 0;
    const double no = double(1 << outputLevel), fx = ((x - left) / xSpacing + .5) / no,
                 fy = ((top - y) / ySpacing + .5) / no;
    if (!(fx >= 0) || !(fy >= 0) || fx >= outColumns || fy >= outRows)
        return 0;
    return sizes[std::size_t(fy) * outColumns + std::size_t(fx)] * .5 * (xSpacing + ySpacing);
}
} // namespace meshkit
