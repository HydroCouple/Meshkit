// SPDX-License-Identifier: Apache-2.0
#include "meshkit/raster.hpp"
#include "operation.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <vector>
namespace meshkit
{
/**
 * @brief Gradient ranges of the nodes for slope(): level k holds blocks of (8 << k) nodes a
 * side, each with the smallest and largest x and y gradient of its nodes (rounded outward to
 * float) and whether any of them has no gradient. Built once, on the first slope() call.
 */
struct RasterSurface::SlopeIndex {
    /// One level of blocks, stored row by row.
    struct Level {
        std::uint32_t shift = 3;            ///< Block side is 1 << shift nodes.
        std::uint32_t columns = 0;          ///< Blocks across.
        std::uint32_t rows = 0;             ///< Blocks down.
        std::vector<float> gxLow;           ///< Smallest x gradient per block, rounded down.
        std::vector<float> gxHigh;          ///< Largest x gradient per block, rounded up.
        std::vector<float> gyLow;           ///< Smallest y gradient per block, rounded down.
        std::vector<float> gyHigh;          ///< Largest y gradient per block, rounded up.
        std::vector<std::uint8_t> unknown;  ///< 1 where a node of the block has no gradient.
    };
    std::once_flag built;      ///< Guards the one-time build.
    std::vector<Level> levels; ///< Finest level first.
};
namespace
{
// Central difference at node (i, j), one-sided on the outer rows and columns; NaN when the node or
// a value it reads is NaN.
inline void nodeGradient(const RasterData &d, std::uint32_t i, std::uint32_t j, double &gx,
                         double &gy)
{
    const double *h = d.heights.data();
    const std::uint64_t row = std::uint64_t(j) * d.columns;
    const std::uint32_t il = i ? i - 1 : 0, ir = i + 1 < d.columns ? i + 1 : i;
    const std::uint32_t jl = j ? j - 1 : 0, jr = j + 1 < d.rows ? j + 1 : j;
    gx = (h[row + ir] - h[row + il]) / ((ir - il) * d.xSpacing);
    gy = (h[std::uint64_t(jr) * d.columns + i] - h[std::uint64_t(jl) * d.columns + i]) /
         ((jr - jl) * d.ySpacing);
    if (std::isnan(h[row + i]))
        gx = gy = std::numeric_limits<double>::quiet_NaN();
}
inline float down(double v)
{
    float f = float(v);
    return double(f) > v ? std::nextafter(f, -std::numeric_limits<float>::infinity()) : f;
}
inline float up(double v)
{
    float f = float(v);
    return double(f) < v ? std::nextafter(f, std::numeric_limits<float>::infinity()) : f;
}
// Squared chord between the unit normals of (-s tx, -s ty, 1), given as n, and (-s gx, -s gy, 1):
// 4 sin^2(angle / 2), accurate for small angles (unlike a cosine) and NaN for a NaN gradient.
inline double normalChord2(const double *n, double s, double gx, double gy)
{
    const double inverse = 1 / std::sqrt(1 + s * s * (gx * gx + gy * gy));
    const double dx = n[0] + s * gx * inverse, dy = n[1] + s * gy * inverse, dz = n[2] - inverse;
    return dx * dx + dy * dy + dz * dz;
}
// The same angle in degrees, accurate for small angles.
inline double normalAngle(double s, double tx, double ty, double gx, double gy)
{
    const double ax = -s * tx, ay = -s * ty, bx = -s * gx, by = -s * gy;
    const double cx = ay - by, cy = bx - ax, cz = ax * by - ay * bx;
    return std::atan2(std::sqrt(cx * cx + cy * cy + cz * cz), ax * bx + ay * by + 1) * 180 /
           3.14159265358979323846;
}
}
RasterSurface::RasterSurface(RasterData d)
{
    if (d.columns < 2 || d.rows < 2 || d.heights.size() != std::uint64_t(d.columns) * d.rows ||
        !(d.xSpacing > 0) || !(d.ySpacing > 0) || !std::isfinite(d.xSpacing) ||
        !std::isfinite(d.ySpacing) || !native_detail::finite(d.origin) || !d.maximumCellsPerQuery)
        throw std::invalid_argument("Invalid raster dimensions, spacing, origin or storage.");
    const auto end = d.origin + Point2((d.columns - 1) * d.xSpacing, (d.rows - 1) * d.ySpacing);
    if (!native_detail::finite(end))
        throw std::invalid_argument("Raster extent is not representable.");
    data_ = std::make_shared<const RasterData>(std::move(d));
    slope_ = std::make_shared<SlopeIndex>();
}
// The edge rule shared with the desktop's TerrainErrorField::sampleAt and the WebAssembly line
// ranking sampler: within one node spacing outside the node extent the outer node's value is held
// (the surface is clamped to the edge), farther out there is no value. Node (i, j) is a pixel
// centre, so this covers the outer half pixel and half a pixel past the pixel extent.
static constexpr double kEdgeMargin = 1;
double RasterSurface::elevation(double x, double y) const
{
    const auto &d = *data_;
    const double u = (x - d.origin.x()) / d.xSpacing, v = (y - d.origin.y()) / d.ySpacing;
    if (!std::isfinite(u) || !std::isfinite(v) || u < -kEdgeMargin || v < -kEdgeMargin ||
        u > d.columns - 1 + kEdgeMargin || v > d.rows - 1 + kEdgeMargin)
        return std::numeric_limits<double>::quiet_NaN();
    const double uc = std::clamp(u, 0., double(d.columns - 1)),
                 vc = std::clamp(v, 0., double(d.rows - 1));
    const auto i = std::min(std::uint32_t(uc), d.columns - 2),
               j = std::min(std::uint32_t(vc), d.rows - 2);
    const double a = uc - i, b = vc - j;
    const auto at = std::uint64_t(j) * d.columns + i;
    const double h00 = d.heights[at], h10 = d.heights[at + 1], h01 = d.heights[at + d.columns],
                 h11 = d.heights[at + d.columns + 1];
    return (h00 * (1 - a) + h10 * a) * (1 - b) + (h01 * (1 - a) + h11 * a) * b;
}
RasterQuery RasterSurface::query(const Point2 *p, const double *z) const
{
    RasterQuery out;
    const auto &d = *data_;
    double minX = p[0].x(), maxX = minX, minY = p[0].y(), maxY = minY;
    for (int i = 0; i < 3; ++i) {
        if (!native_detail::finite(p[i]) || !std::isfinite(z[i]))
            return out;
        minX = std::min(minX, p[i].x());
        maxX = std::max(maxX, p[i].x());
        minY = std::min(minY, p[i].y());
        maxY = std::max(maxY, p[i].y());
    }
    const double x0 = (minX - d.origin.x()) / d.xSpacing, x1 = (maxX - d.origin.x()) / d.xSpacing,
                 y0 = (minY - d.origin.y()) / d.ySpacing, y1 = (maxY - d.origin.y()) / d.ySpacing;
    if (x0 < -kEdgeMargin || y0 < -kEdgeMargin || x1 > d.columns - 1 + kEdgeMargin ||
        y1 > d.rows - 1 + kEdgeMargin)
        return out;
    // Cells -1 and columns - 1 (rows - 1) are the edge margins, one spacing wide, whose outer
    // nodes repeat the inner ones: the clamped surface is their bilinear interpolant.
    const int c0 = std::max(-1, int(std::floor(x0))),
              c1 = std::min(int(std::floor(x1)), int(d.columns) - 1),
              r0 = std::max(-1, int(std::floor(y0))),
              r1 = std::min(int(std::floor(y1)), int(d.rows) - 1);
    auto node = [&](int col, int row) {
        return d.heights[std::uint64_t(std::clamp(row, 0, int(d.rows) - 1)) * d.columns +
                         std::uint64_t(std::clamp(col, 0, int(d.columns) - 1))];
    };
    if (std::uint64_t(c1 - c0 + 1) * std::uint64_t(r1 - r0 + 1) > d.maximumCellsPerQuery) {
        out.resourceLimited = true;
        return out;
    }
    const auto ab = p[1] - p[0], ac = p[2] - p[0];
    const double det = ab.x() * ac.y() - ab.y() * ac.x();
    if (!(det > 0) || !std::isfinite(det))
        return out;
    const double zx = ((z[1] - z[0]) * ac.y() - (z[2] - z[0]) * ab.y()) / det,
                 zy = (ab.x() * (z[2] - z[0]) - ac.x() * (z[1] - z[0])) / det;
    if (!std::isfinite(zx) || !std::isfinite(zy))
        return out;
    double error = 0, roundoff = 0;
    out.witness = p[0];
    for (int row = r0; row <= r1; ++row)
        for (int col = c0; col <= c1; ++col) {
            Point2 a[12], b[12];
            int count = 3;
            for (int k = 0; k < 3; ++k)
                a[k] = {(p[k].x() - d.origin.x()) / d.xSpacing - col,
                        (p[k].y() - d.origin.y()) / d.ySpacing - row};
            for (int boundary = 0; boundary < 4 && count; ++boundary) {
                const int axis = boundary / 2;
                const double limit = boundary % 2 ? 1 : 0;
                int next = 0;
                auto component = [&](Point2 q) { return axis ? q.y() : q.x(); };
                auto inside = [&](Point2 q) {
                    return boundary % 2 ? component(q) <= limit : component(q) >= limit;
                };
                for (int k = 0; k < count; ++k) {
                    auto start = a[k], end = a[(k + 1) % count];
                    const bool i = inside(start), j = inside(end);
                    if (i)
                        b[next++] = start;
                    if (i != j) {
                        const double t =
                            (limit - component(start)) / (component(end) - component(start));
                        b[next++] = start + (end - start) * t;
                    }
                }
                count = next;
                for (int k = 0; k < count; ++k)
                    a[k] = b[k];
            }
            if (count < 3)
                continue;
            double area = 0;
            for (int k = 0; k < count; ++k)
                area += a[k].x() * a[(k + 1) % count].y() - a[(k + 1) % count].x() * a[k].y();
            if (!(std::abs(area) > 0))
                continue;
            ++out.cells;
            const double h00 = node(col, row), h10 = node(col + 1, row), h01 = node(col, row + 1),
                         h11 = node(col + 1, row + 1);
            if (!std::isfinite(h00) || !std::isfinite(h10) || !std::isfinite(h01) ||
                !std::isfinite(h11))
                return out;
            const double cross = h00 - h10 + h11 - h01;
            const Point2 origin = d.origin + Point2(col * d.xSpacing, row * d.ySpacing);
            const double constant = h00 - z[0] - zx * (origin.x() - p[0].x()) -
                                    zy * (origin.y() - p[0].y()),
                         u = h10 - h00 - zx * d.xSpacing, v = h01 - h00 - zy * d.ySpacing;
            auto residual = [&](Point2 q) {
                return constant + u * q.x() + v * q.y() + cross * q.x() * q.y();
            };
            auto sample = [&](Point2 q) {
                const double value = std::abs(residual(q));
                if (value > error) {
                    error = value;
                    out.witness = origin + Point2(q.x() * d.xSpacing, q.y() * d.ySpacing);
                }
            };
            for (int k = 0; k < count; ++k) {
                sample(a[k]);
                auto delta = a[(k + 1) % count] - a[k];
                const double quadratic = cross * delta.x() * delta.y();
                const double linear = u * delta.x() + v * delta.y() +
                                      cross * (a[k].x() * delta.y() + a[k].y() * delta.x());
                if (quadratic != 0) {
                    const double t = -linear / (2 * quadratic);
                    if (t > 0 && t < 1)
                        sample(a[k] + delta * t);
                }
            }
            const double coordinateScale = std::max({1., std::abs(origin.x()), std::abs(origin.y()),
                                                     std::abs(p[0].x()), std::abs(p[0].y())});
            const double zScale =
                std::max({1., std::abs(h00), std::abs(h10), std::abs(h01), std::abs(h11),
                          std::abs(z[0]), std::abs(z[1]), std::abs(z[2])});
            const double gradient =
                std::abs(zx) + std::abs(zy) +
                std::max(std::abs(h10 - h00), std::abs(h11 - h01)) / d.xSpacing +
                std::max(std::abs(h01 - h00), std::abs(h11 - h10)) / d.ySpacing;
            roundoff = std::max(roundoff, 128 * std::numeric_limits<double>::epsilon() *
                                              (zScale + coordinateScale * gradient));
        }
    if (!out.cells)
        return out;
    out.valid = true;
    out.bound = std::nextafter(error + roundoff, std::numeric_limits<double>::infinity());
    return out;
}
SlopeCheck RasterSurface::slope(const Point2 *p, const double *z, double verticalToXY,
                                double limitDegrees, bool exact) const
{
    SlopeCheck out;
    const auto &d = *data_;
    if (!(verticalToXY > 0) || !std::isfinite(verticalToXY) || !std::isfinite(limitDegrees))
        return out;
    double minX = p[0].x(), maxX = minX, minY = p[0].y(), maxY = minY;
    for (int k = 0; k < 3; ++k) {
        if (!native_detail::finite(p[k]) || !std::isfinite(z[k]))
            return out;
        minX = std::min(minX, p[k].x());
        maxX = std::max(maxX, p[k].x());
        minY = std::min(minY, p[k].y());
        maxY = std::max(maxY, p[k].y());
    }
    const double u0 = (minX - d.origin.x()) / d.xSpacing, u1 = (maxX - d.origin.x()) / d.xSpacing,
                 v0 = (minY - d.origin.y()) / d.ySpacing, v1 = (maxY - d.origin.y()) / d.ySpacing;
    if (u0 < -kEdgeMargin || v0 < -kEdgeMargin || u1 > d.columns - 1 + kEdgeMargin ||
        v1 > d.rows - 1 + kEdgeMargin)
        return out;
    const auto ab = p[1] - p[0], ac = p[2] - p[0];
    const double det = ab.x() * ac.y() - ab.y() * ac.x();
    if (!(std::abs(det) > 0) || !std::isfinite(det))
        return out;
    const double tx = ((z[1] - z[0]) * ac.y() - (z[2] - z[0]) * ab.y()) / det,
                 ty = ((z[2] - z[0]) * ab.x() - (z[1] - z[0]) * ac.x()) / det;
    if (!std::isfinite(tx) || !std::isfinite(ty))
        return out;
    // Nodes of the bounding range; nodes exactly on an edge of the box count.
    constexpr double kOnEdge = 1e-9;
    const long long i0 = std::max(0LL, (long long)std::ceil(u0 - kOnEdge)),
                    i1 = std::min((long long)d.columns - 1, (long long)std::floor(u1 + kOnEdge)),
                    j0 = std::max(0LL, (long long)std::ceil(v0 - kOnEdge)),
                    j1 = std::min((long long)d.rows - 1, (long long)std::floor(v1 + kOnEdge));
    out.known = true;
    if (i0 > i1 || j0 > j1)
        return out;
    const double s = verticalToXY, s2 = s * s, t2 = 1 + s2 * (tx * tx + ty * ty);
    const double limit = std::clamp(limitDegrees, 0., 180.);
    const double tn = 1 / std::sqrt(t2), n[3] = {-s * tx * tn, -s * ty * tn, tn};
    if (!exact && limit > 0) {
        auto &index = *slope_;
        std::call_once(index.built, [&] {
            SlopeIndex::Level base;
            base.columns = (d.columns + 7) / 8;
            base.rows = (d.rows + 7) / 8;
            const auto blocks = std::size_t(base.columns) * base.rows;
            base.gxLow.assign(blocks, std::numeric_limits<float>::infinity());
            base.gyLow = base.gxLow;
            base.gxHigh.assign(blocks, -std::numeric_limits<float>::infinity());
            base.gyHigh = base.gxHigh;
            base.unknown.assign(blocks, 0);
            for (std::uint32_t j = 0; j < d.rows; ++j)
                for (std::uint32_t i = 0; i < d.columns; ++i) {
                    double gx, gy;
                    nodeGradient(d, i, j, gx, gy);
                    const auto b = std::size_t(j >> 3) * base.columns + (i >> 3);
                    if (!std::isfinite(gx) || !std::isfinite(gy)) {
                        base.unknown[b] = 1;
                        continue;
                    }
                    base.gxLow[b] = std::min(base.gxLow[b], down(gx));
                    base.gxHigh[b] = std::max(base.gxHigh[b], up(gx));
                    base.gyLow[b] = std::min(base.gyLow[b], down(gy));
                    base.gyHigh[b] = std::max(base.gyHigh[b], up(gy));
                }
            index.levels.push_back(std::move(base));
            while (index.levels.back().columns > 1 || index.levels.back().rows > 1) {
                const auto &below = index.levels.back();
                SlopeIndex::Level next;
                next.shift = below.shift + 1;
                next.columns = (below.columns + 1) / 2;
                next.rows = (below.rows + 1) / 2;
                const auto blocks = std::size_t(next.columns) * next.rows;
                next.gxLow.assign(blocks, std::numeric_limits<float>::infinity());
                next.gyLow = next.gxLow;
                next.gxHigh.assign(blocks, -std::numeric_limits<float>::infinity());
                next.gyHigh = next.gxHigh;
                next.unknown.assign(blocks, 0);
                for (std::uint32_t j = 0; j < below.rows; ++j)
                    for (std::uint32_t i = 0; i < below.columns; ++i) {
                        const auto a = std::size_t(j) * below.columns + i,
                                   b = std::size_t(j / 2) * next.columns + i / 2;
                        next.unknown[b] |= below.unknown[a];
                        next.gxLow[b] = std::min(next.gxLow[b], below.gxLow[a]);
                        next.gxHigh[b] = std::max(next.gxHigh[b], below.gxHigh[a]);
                        next.gyLow[b] = std::min(next.gyLow[b], below.gyLow[a]);
                        next.gyHigh[b] = std::max(next.gyHigh[b], below.gyHigh[a]);
                    }
                index.levels.push_back(std::move(next));
            }
        });
        // The finest level whose blocks cover the range two by two at most.
        std::size_t k = 0;
        while (k + 1 < index.levels.size() &&
               ((i1 >> index.levels[k].shift) - (i0 >> index.levels[k].shift) > 1 ||
                (j1 >> index.levels[k].shift) - (j0 >> index.levels[k].shift) > 1))
            ++k;
        const auto &level = index.levels[k];
        bool unknown = false;
        double gxLow = std::numeric_limits<double>::infinity(), gyLow = gxLow, gxHigh = -gxLow,
               gyHigh = -gxLow;
        for (long long bj = j0 >> level.shift; bj <= (j1 >> level.shift); ++bj)
            for (long long bi = i0 >> level.shift; bi <= (i1 >> level.shift); ++bi) {
                const auto b = std::size_t(bj) * level.columns + std::size_t(bi);
                unknown |= level.unknown[b] != 0;
                gxLow = std::min(gxLow, double(level.gxLow[b]));
                gxHigh = std::max(gxHigh, double(level.gxHigh[b]));
                gyLow = std::min(gyLow, double(level.gyLow[b]));
                gyHigh = std::max(gyHigh, double(level.gyHigh[b]));
            }
        if (!unknown && gxLow <= gxHigh && gyLow <= gyHigh) {
            // The angle to a fixed normal is quasiconvex in the gradient (its sublevel sets are
            // cone sections), so over the box of gradients it is largest at a corner.
            double bound = 0;
            for (double gx : {gxLow, gxHigh})
                for (double gy : {gyLow, gyHigh})
                    bound = std::max(bound, normalAngle(s, tx, ty, gx, gy));
            if (bound <= limit) {
                out.certified = true;
                out.largestDegrees = bound;
                return out;
            }
        }
    }
    if (std::uint64_t(i1 - i0 + 1) * std::uint64_t(j1 - j0 + 1) > d.maximumCellsPerQuery)
        native_detail::fail("raster_work_limit", "Raster slope query exceeds its work limit.",
                            RunStatus::ResourceLimit);
    const double halfLimit = std::sin(limit * 3.14159265358979323846 / 360);
    const double chordLimit2 = 4 * halfLimit * halfLimit;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    double worst = 0; // largest squared chord
    bool unknown = false;
    for (long long j = j0; j <= j1; ++j) {
        // The triangle's span on this node row, in node columns.
        const double y = d.origin.y() + j * d.ySpacing;
        double xl = std::numeric_limits<double>::infinity(), xr = -xl;
        for (int k = 0; k < 3; ++k) {
            const Point2 a = p[k], b = p[(k + 1) % 3];
            const double lo = std::min(a.y(), b.y()), hi = std::max(a.y(), b.y());
            const double tolerance = kOnEdge * d.ySpacing;
            if (y < lo - tolerance || y > hi + tolerance)
                continue;
            if (hi - lo <= tolerance) {
                xl = std::min({xl, a.x(), b.x()});
                xr = std::max({xr, a.x(), b.x()});
                continue;
            }
            const double t = std::clamp((y - a.y()) / (b.y() - a.y()), 0., 1.);
            const double x = a.x() + (b.x() - a.x()) * t;
            xl = std::min(xl, x);
            xr = std::max(xr, x);
        }
        if (!(xl <= xr))
            continue;
        const long long a = std::max(
                            i0, (long long)std::ceil((xl - d.origin.x()) / d.xSpacing - kOnEdge)),
                        b = std::min(
                            i1, (long long)std::floor((xr - d.origin.x()) / d.xSpacing + kOnEdge));
        if (a > b)
            continue;
        out.samples += std::uint64_t(b - a + 1);
        // Interior rows and columns read their two neighbours; the outer ones go through
        // nodeGradient. Branch-free over the interior run so it vectorizes.
        const bool innerRow = j > 0 && j + 1 < (long long)d.rows;
        const long long ia = innerRow ? std::max(a, 1LL) : b + 1,
                        ib = innerRow ? std::min(b, (long long)d.columns - 2) : b;
        auto visit = [&](double gx, double gy) {
            const double c = normalChord2(n, s, gx, gy);
            unknown |= !(c == c);
            worst = std::max(worst, c);
            out.within += c <= chordLimit2;
        };
        for (long long i = a; i <= std::min(b, ia - 1); ++i) {
            double gx, gy;
            nodeGradient(d, std::uint32_t(i), std::uint32_t(j), gx, gy);
            visit(gx, gy);
        }
        if (ia <= ib) {
            const double *row = d.heights.data() + std::uint64_t(j) * d.columns,
                         *below = row - d.columns, *above = row + d.columns;
            const double ix = 1 / (2 * d.xSpacing), iy = 1 / (2 * d.ySpacing);
            double rowWorst = 0;
            std::uint64_t rowWithin = 0;
            bool rowUnknown = false;
            for (long long i = ia; i <= ib; ++i) {
                const double gx = (row[i + 1] - row[i - 1]) * ix,
                             gy = (above[i] - below[i]) * iy;
                const double c = normalChord2(n, s, gx, gy) + 0 * row[i];
                rowUnknown |= !(c == c);
                rowWorst = std::max(rowWorst, c);
                rowWithin += c <= chordLimit2;
            }
            unknown |= rowUnknown;
            worst = std::max(worst, rowWorst);
            out.within += rowWithin;
        }
        for (long long i = std::max(a, ib + 1); i <= b; ++i) {
            double gx, gy;
            nodeGradient(d, std::uint32_t(i), std::uint32_t(j), gx, gy);
            visit(gx, gy);
        }
        if (unknown)
            break;
    }
    if (unknown) {
        out = SlopeCheck{};
        out.largestDegrees = nan;
        return out;
    }
    out.largestDegrees =
        2 * std::asin(std::min(1., std::sqrt(worst) / 2)) * 180 / 3.14159265358979323846;
    return out;
}
Providers RasterSurface::providers(std::string identity) const
{
    Providers p;
    p.identity = std::move(identity);
    p.elevation = [surface = *this](double x, double y) { return surface.elevation(x, y); };
    p.terrainWitness = [surface = *this](const Point2 *xy, const double *z, Point2 *point) {
        auto q = surface.query(xy, z);
        if (q.resourceLimited)
            native_detail::fail("raster_work_limit", "Raster query exceeds its work limit.",
                                RunStatus::ResourceLimit);
        if (!q.valid)
            return std::numeric_limits<double>::quiet_NaN();
        if (point)
            *point = q.witness;
        return q.bound;
    };
    p.terrainBound = [surface = *this](const Point2 *xy, const double *z) {
        auto q = surface.query(xy, z);
        if (q.resourceLimited)
            native_detail::fail("raster_work_limit", "Raster query exceeds its work limit.",
                                RunStatus::ResourceLimit);
        return q.valid ? q.bound : std::numeric_limits<double>::quiet_NaN();
    };
    p.terrainSlope = [surface = *this](const Point2 *xy, const double *z, double verticalToXY,
                                       double limitDegrees, bool exact) {
        return surface.slope(xy, z, verticalToXY, limitDegrees, exact);
    };
    return p;
}
}
