// SPDX-License-Identifier: Apache-2.0
// Port of the desktop's terrain break-line detector (TerrainBreaklineExtractor::extractFromGrid)
// and ranking (rankBreaklinesByStep). The desktop keeps its line mask in a bounded cache that
// spills to a temporary file on very large rasters; here the mask stays in memory.
#include "meshkit/terrainlines.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <utility>
namespace meshkit
{
namespace
{
// Mask byte per node: bits 0-2 the state, bits 3-4 the across-line direction, bits 5-7 the
// subpixel offset of the break along it, (q - 4) / 8 of a step.
constexpr std::uint8_t kNone = 0, kWeak = 1, kStrong = 2, kLine = 3, kTraced = 4, kState = 7;
// Quantized curvature directions (column, row) for suppression: 0, 45, 90 and 135 degrees.
constexpr int kNmsDc[4] = {1, 1, 0, -1};
constexpr int kNmsDr[4] = {0, 1, 1, 1};
// 8-neighborhood in angular order (k * 45 degrees, rows grow downward).
constexpr int kDc[8] = {1, 1, 0, -1, -1, -1, 0, 1};
constexpr int kDr[8] = {0, 1, 1, 1, 0, -1, -1, -1};

// The detector in image order: row r is the grid's node row rows - 1 - r, so row 0 is the top
// (maximum Y), as the desktop's north-up window. Points are in pixel coordinates, the center of
// node (c, r) at (c + 0.5, r + 0.5).
class Detector
{
    const RasterData &grid;
    const TerrainLineOptions &options;
    int cols, rows;
    float high, low;
    std::vector<float> z[3], mag[3];   // Heights and |λ| by row % 3.
    std::vector<std::uint8_t> dir[3];  // Quantized direction 0..3 by row % 3.
    std::vector<std::uint8_t> mask;    // Per node, see above.
    bool stopped = false;

    std::uint8_t state(std::size_t i) const { return mask[i] & kState; }
    void setState(std::size_t i, std::uint8_t s) { mask[i] = std::uint8_t((mask[i] & ~kState) | s); }
    std::size_t at(int c, int r) const { return std::size_t(r) * cols + c; }
    bool isLine(int c, int r) const
    {
        return r >= 0 && r < rows && c >= 0 && c < cols && state(at(c, r)) == kLine;
    }
    void lambdaRow(int r);
    void suppressRow(int r);
    void hysteresis();
    std::vector<std::vector<Point2>> trace();

public:
    Detector(const RasterData &g, const TerrainLineOptions &o)
        : grid(g), options(o), cols(int(g.columns)), rows(int(g.rows)), high(float(o.tolerance)),
          low(float(o.tolerance * std::clamp(o.lowRatio, 0.0, 1.0))),
          mask(std::size_t(cols) * rows, kNone)
    {
        for (int i = 0; i < 3; ++i) {
            z[i].assign(cols, 0.f);
            mag[i].assign(cols, 0.f);
            dir[i].assign(cols, 0);
        }
    }
    bool cancelled()
    {
        if (!stopped && options.cancelled && options.cancelled())
            stopped = true;
        return stopped;
    }
    // The lines in pixel coordinates; false when canceled.
    bool run(std::vector<std::vector<Point2>> &out);
};

void Detector::lambdaRow(int r)
{
    float *magRow = mag[r % 3].data();
    std::uint8_t *dirRow = dir[r % 3].data();
    std::fill(magRow, magRow + cols, 0.0f);
    std::fill(dirRow, dirRow + cols, std::uint8_t(0));
    if (r <= 0 || r >= rows - 1 || cols < 3)
        return;
    const float *a = z[(r - 1) % 3].data();
    const float *b = z[r % 3].data();
    const float *d = z[(r + 1) % 3].data();
    for (int c = 1; c + 1 < cols; ++c) {
        // Second differences with (1, 2, 1) averaging along the other axis; Dxx touches all nine
        // values, so a NaN anywhere makes it nonfinite.
        const float dxx =
            ((a[c + 1] - 2.0f * a[c] + a[c - 1]) + 2.0f * (b[c + 1] - 2.0f * b[c] + b[c - 1]) +
             (d[c + 1] - 2.0f * d[c] + d[c - 1])) *
            0.25f;
        if (!std::isfinite(dxx))
            continue;
        const float dyy =
            ((d[c - 1] - 2.0f * b[c - 1] + a[c - 1]) + 2.0f * (d[c] - 2.0f * b[c] + a[c]) +
             (d[c + 1] - 2.0f * b[c + 1] + a[c + 1])) *
            0.25f;
        const float dxy = (d[c + 1] - d[c - 1] - a[c + 1] + a[c - 1]) * 0.25f;
        // |λ| of the larger-magnitude eigenvalue = |m| + q. Most nodes sit below the hysteresis
        // floor and never need the direction.
        const float m = 0.5f * (dxx + dyy);
        const float h = 0.5f * (dxx - dyy);
        const float q2 = h * h + dxy * dxy;
        const float am = std::abs(m);
        if (am < low && (low - am) * (low - am) > q2)
            continue;
        const float q = std::sqrt(q2);
        const float v = am + q;
        if (!(v >= low))
            continue;
        // Eigenvector of m + q: (h + q, dxy) or, when that degenerates, (dxy, q - h); the m - q
        // eigenvector is its perpendicular.
        float vx = h + q, vy = dxy;
        if (vx * vx + vy * vy < dxy * dxy + (q - h) * (q - h)) {
            vx = dxy;
            vy = q - h;
        }
        if (m < 0.0f) {
            const float t = vx;
            vx = -vy;
            vy = t;
        }
        // Quantize the axis (mod 180 degrees) to 0, 45, 90 or 135 degrees without atan2.
        if (vx < 0.0f) {
            vx = -vx;
            vy = -vy;
        }
        constexpr float kTan22 = 0.41421356f;
        std::uint8_t k;
        if (std::abs(vy) <= kTan22 * vx)
            k = 0;
        else if (vx <= kTan22 * std::abs(vy))
            k = 2;
        else
            k = vy > 0.0f ? 1 : 3;
        magRow[c] = v;
        dirRow[c] = k;
    }
}

void Detector::suppressRow(int r)
{
    const auto magAt = [&](int rr, int cc) -> float {
        if (rr < 0 || rr >= rows || cc < 0 || cc >= cols)
            return 0.0f;
        return mag[rr % 3][cc];
    };
    const float *magRow = mag[r % 3].data();
    const std::uint8_t *dirRow = dir[r % 3].data();
    for (int c = 0; c < cols; ++c) {
        const float v = magRow[c];
        if (!(v > 0.0f) || v < low)
            continue;
        const int k = dirRow[c];
        const float prev = magAt(r - kNmsDr[k], c - kNmsDc[k]);
        const float next = magAt(r + kNmsDr[k], c + kNmsDc[k]);
        // Asymmetric: a step's two equal responses keep exactly one node.
        if (v >= prev && v > next) {
            // Subpixel peak of the parabola through (-1, prev), (0, v), (1, next): -0.5 for a
            // step's tie, 0 for a symmetric crease.
            const float den = prev - 2.0f * v + next;
            const float off = den < 0.0f ? 0.5f * (prev - next) / den : 0.0f;
            const int q = std::clamp(int(std::lround(off * 8.0f)) + 4, 0, 7);
            mask[at(c, r)] = std::uint8_t((v >= high ? kStrong : kWeak) | (k << 3) | (q << 5));
        }
    }
}

void Detector::hysteresis()
{
    const std::size_t n = mask.size();
    std::vector<std::size_t> stack;
    for (std::size_t i = 0; i < n; ++i) {
        if ((i & 65535) == 0 && cancelled())
            return;
        if (state(i) != kStrong)
            continue;
        setState(i, kLine);
        stack.push_back(i);
        while (!stack.empty()) {
            const std::size_t p = stack.back();
            stack.pop_back();
            if ((p & 4095) == 0 && cancelled())
                return;
            const int r = int(p / cols), c = int(p % cols);
            for (int k = 0; k < 8; ++k) {
                const int rr = r + kDr[k], cc = c + kDc[k];
                if (rr < 0 || rr >= rows || cc < 0 || cc >= cols)
                    continue;
                const std::size_t q = at(cc, rr);
                if (state(q) == kWeak || state(q) == kStrong) {
                    setState(q, kLine);
                    stack.push_back(q);
                }
            }
        }
    }
    for (std::size_t i = 0; i < n; ++i) {
        if ((i & 65535) == 0 && cancelled())
            return;
        if (state(i) != kLine)
            mask[i] = kNone;
    }
    // Bridge one-node gaps: suppression drops the corner node where a wall turns, which would
    // break a building outline into pieces. A line end (one line neighbor or none) joins the
    // first line node two steps away that is not already reachable through its own neighbor, by
    // filling the node between them.
    for (int r = 0; r < rows; ++r) {
        if (cancelled())
            return;
        for (int c = 0; c < cols; ++c) {
            if (state(at(c, r)) != kLine)
                continue;
            int nb = 0, nbc = 0, nbr = 0;
            for (int k = 0; k < 8; ++k)
                if (isLine(c + kDc[k], r + kDr[k])) {
                    ++nb;
                    nbc = c + kDc[k];
                    nbr = r + kDr[k];
                }
            if (nb > 1)
                continue;
            bool bridged = false;
            for (int dr = -2; dr <= 2 && !bridged; ++dr)
                for (int dc = -2; dc <= 2 && !bridged; ++dc) {
                    if (std::max(std::abs(dc), std::abs(dr)) != 2)
                        continue;
                    const int qc = c + dc, qr = r + dr;
                    if (!isLine(qc, qr))
                        continue;
                    if (nb == 1 && std::abs(qc - nbc) <= 1 && std::abs(qr - nbr) <= 1)
                        continue; // Own chain.
                    mask[at(c + dc / 2, r + dr / 2)] = std::uint8_t(kLine | (4 << 5)); // No offset.
                    bridged = true;
                }
        }
    }
}

std::vector<std::vector<Point2>> Detector::trace()
{
    const auto mark = [&](int c, int r) { setState(at(c, r), kTraced); };
    // Node center moved to the subpixel peak across the line.
    const auto pointAt = [&](int c, int r) {
        const std::uint8_t v = mask[at(c, r)];
        const int k = (v >> 3) & 3;
        const double off = (((v >> 5) & 7) - 4) / 8.0;
        return Point2(c + 0.5 + off * kNmsDc[k], r + 0.5 + off * kNmsDr[k]);
    };
    // Greedy walk from (c, r): straightest unvisited continuation first, axis steps before
    // diagonals; a diagonal step absorbs its corner nodes so a staircase does not leave one-node
    // stubs behind.
    const auto walk = [&](int c, int r, int prevDir, std::vector<std::pair<int, int>> &out) {
        int d = prevDir;
        for (;;) {
            if ((out.size() & 4095) == 0 && cancelled())
                return;
            int best = -1, bestScore = 1 << 20;
            for (int k = 0; k < 8; ++k) {
                if (!isLine(c + kDc[k], r + kDr[k]))
                    continue;
                int score;
                if (d < 0)
                    score = (k & 1);
                else {
                    const int t = std::abs(k - d);
                    score = 2 * std::min(t, 8 - t) + (k & 1);
                }
                if (score < bestScore) {
                    bestScore = score;
                    best = k;
                }
            }
            if (best < 0)
                return;
            if (best & 1) {
                if (isLine(c + kDc[best], r))
                    mark(c + kDc[best], r);
                if (isLine(c, r + kDr[best]))
                    mark(c, r + kDr[best]);
            }
            c += kDc[best];
            r += kDr[best];
            mark(c, r);
            out.emplace_back(c, r);
            d = best;
        }
    };

    std::vector<std::vector<Point2>> chains;
    for (int r = 0; r < rows; ++r) {
        if (cancelled())
            return {};
        for (int c = 0; c < cols; ++c) {
            if (state(at(c, r)) != kLine)
                continue;
            mark(c, r);
            std::vector<std::pair<int, int>> fwd, bwd;
            walk(c, r, -1, fwd);
            int back = -1;
            if (!fwd.empty()) {
                const int sc = fwd.front().first - c, sr = fwd.front().second - r;
                for (int k = 0; k < 8; ++k)
                    if (kDc[k] == sc && kDr[k] == sr) {
                        back = (k + 4) % 8;
                        break;
                    }
            }
            walk(c, r, back, bwd);
            if (stopped)
                return {};
            const int total = int(fwd.size() + bwd.size()) + 1;
            if (total < std::max(2, options.minPixels))
                continue;
            std::vector<Point2> chain;
            chain.reserve(std::size_t(total) + 1);
            for (auto p = bwd.rbegin(); p != bwd.rend(); ++p)
                chain.push_back(pointAt(p->first, p->second));
            chain.push_back(pointAt(c, r));
            for (const auto &p : fwd)
                chain.push_back(pointAt(p.first, p.second));
            // A loop comes back next to where it started (its end nodes are 8-neighbors): close
            // it.
            const auto first = bwd.empty() ? std::make_pair(c, r) : bwd.back();
            const auto last = fwd.empty() ? std::make_pair(c, r) : fwd.back();
            if (chain.size() >= 8 && std::abs(last.first - first.first) <= 1 &&
                std::abs(last.second - first.second) <= 1)
                chain.push_back(chain.front());
            chains.push_back(std::move(chain));
        }
    }
    return chains;
}

bool Detector::run(std::vector<std::vector<Point2>> &out)
{
    // Rows stream through a window of three, as the desktop's extractor: the curvature of row
    // r - 1 needs heights r - 2 to r, and suppressing row r - 2 needs curvatures r - 3 to r - 1.
    // The first and last curvature rows are zero.
    for (int r = 0; r <= rows; ++r) {
        if (r < rows) {
            if (cancelled())
                return false;
            const double *h = grid.heights.data() + std::size_t(rows - 1 - r) * cols;
            std::transform(h, h + cols, z[r % 3].begin(), [](double v) { return float(v); });
        }
        if (r >= 1)
            lambdaRow(r - 1);
        if (r >= 2)
            suppressRow(r - 2);
    }
    suppressRow(rows - 1);
    hysteresis();
    if (cancelled())
        return false;
    out = trace();
    return !stopped;
}
} // namespace

bool extractTerrainLines(const RasterData &grid, const TerrainLineOptions &options,
                         std::vector<std::vector<Point2>> &lines)
{
    lines.clear();
    if (!grid.columns || !grid.rows || grid.columns > (1u << 26) || grid.rows > (1u << 26) ||
        grid.heights.size() != std::size_t(grid.columns) * grid.rows ||
        !(options.tolerance > 0) || !std::isfinite(options.tolerance) ||
        std::isnan(options.lowRatio) || !(grid.xSpacing > 0) || !std::isfinite(grid.xSpacing) ||
        !(grid.ySpacing > 0) || !std::isfinite(grid.ySpacing) || !std::isfinite(grid.origin.x()) ||
        !std::isfinite(grid.origin.y()) ||
        std::int64_t(grid.columns) * grid.rows > options.maxPixels)
        return false;
    // As the desktop: too small a grid, or a tolerance under float's range, gives nothing.
    if (grid.columns < 3 || grid.rows < 3 || !(float(options.tolerance) > 0.0f))
        return true;
    Detector detector(grid, options);
    std::vector<std::vector<Point2>> pixels;
    if (!detector.run(pixels))
        return false;
    // Pixel centers are nodes: pixel (px, py) lies at column px - 0.5 and image row py - 0.5,
    // that is node row rows - 0.5 - py.
    lines.resize(pixels.size());
    for (std::size_t i = 0; i < pixels.size(); ++i) {
        lines[i].reserve(pixels[i].size());
        for (const Point2 &p : pixels[i])
            lines[i].emplace_back(grid.origin.x() + (p.x() - 0.5) * grid.xSpacing,
                                  grid.origin.y() + (grid.rows - 0.5 - p.y()) * grid.ySpacing);
    }
    return true;
}

std::vector<std::vector<Point2>>
rankTerrainLines(const std::vector<std::vector<Point2>> &lines,
                 const std::function<double(double, double)> &elevation, double offset,
                 int maxKeep, TerrainLineRanking *ranking)
{
    if (maxKeep <= 0 || lines.size() <= std::size_t(maxKeep) || !(offset > 0.0) || !elevation) {
        if (ranking)
            *ranking = {lines.size(), lines.size(), 0.0};
        return lines;
    }
    const std::size_t n = lines.size();
    // Integrated step grows with length, so a short line can rarely make the cut: measure only
    // the 4 * maxKeep longest (sampling the DEM at every line is the expensive part).
    std::vector<double> length(n, 0.0);
    for (std::size_t i = 0; i < n; ++i)
        for (std::size_t k = 1; k < lines[i].size(); ++k)
            length[i] += std::hypot(lines[i][k].x() - lines[i][k - 1].x(),
                                    lines[i][k].y() - lines[i][k - 1].y());
    std::vector<char> measure(n, 1);
    if (n > 4 * std::uint64_t(maxKeep)) {
        std::vector<std::size_t> byLength(n);
        std::iota(byLength.begin(), byLength.end(), std::size_t(0));
        std::stable_sort(byLength.begin(), byLength.end(),
                         [&](std::size_t a, std::size_t b) { return length[a] > length[b]; });
        measure.assign(n, 0);
        for (std::size_t k = 0; k < 4 * std::size_t(maxKeep); ++k)
            measure[byLength[k]] = 1;
    }
    std::vector<double> score(n, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
        if (!measure[i] || lines[i].empty())
            continue;
        const std::vector<Point2> &l = lines[i];
        double sum = 0.0;
        for (std::size_t k = 1; k < l.size(); ++k) {
            const Point2 a = l[k - 1], b = l[k];
            const double len = std::hypot(b.x() - a.x(), b.y() - a.y());
            if (!(len > 0.0))
                continue;
            const Point2 nrm(-(b.y() - a.y()) / len, (b.x() - a.x()) / len);
            const int samples = std::max(1, int(std::ceil(len / offset)));
            for (int j = 0; j < samples; ++j) {
                const Point2 c = a + (b - a) * ((j + 0.5) / samples);
                const double zl = elevation(c.x() + offset * nrm.x(), c.y() + offset * nrm.y());
                const double zr = elevation(c.x() - offset * nrm.x(), c.y() - offset * nrm.y());
                if (std::isfinite(zl) && std::isfinite(zr))
                    sum += std::abs(zl - zr) * (len / samples);
            }
        }
        score[i] = sum;
    }
    std::vector<std::size_t> order(n);
    std::iota(order.begin(), order.end(), std::size_t(0));
    std::stable_sort(order.begin(), order.end(),
                     [&](std::size_t a, std::size_t b) { return score[a] > score[b]; });
    std::vector<std::size_t> keep;
    for (std::size_t i : order) {
        if (keep.size() >= std::size_t(maxKeep) || !(score[i] > 0.0))
            break;
        keep.push_back(i);
    }
    std::sort(keep.begin(), keep.end()); // Input order, for determinism downstream.
    std::vector<std::vector<Point2>> out;
    out.reserve(keep.size());
    for (std::size_t i : keep)
        out.push_back(lines[i]);
    if (ranking) {
        double lo = 0.0;
        for (std::size_t i : keep)
            lo = (lo == 0.0) ? score[i] : std::min(lo, score[i]);
        *ranking = {n, out.size(), lo};
    }
    return out;
}
} // namespace meshkit
