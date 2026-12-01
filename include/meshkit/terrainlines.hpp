// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "raster.hpp"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <vector>
namespace meshkit
{
/** @brief Options of extractTerrainLines(), with the desktop's defaults. */
struct TerrainLineOptions {
    /// Break strength threshold in the grid's Z units: a line needs at least one node whose
    /// curvature |λ| reaches it. Must be positive and finite. The desktop's automatic value is
    /// the largest of 0.1 m, three elevation increments and the median residual of 16-pixel
    /// planes; it should sit above the DEM noise (about 3 to 4 standard deviations).
    double tolerance = 0;
    /// Hysteresis: lines grow 8-connected through nodes with |λ| >= lowRatio * tolerance;
    /// clamped to [0, 1], must not be NaN. Default 0.7.
    double lowRatio = 0.7;
    /// Lines with fewer points are dropped (never fewer than 2). Default 5. The desktop raises
    /// it to floor(minimum line length / (sqrt(2) * node spacing)), the minimum line length
    /// being 4 minimum cell sizes unless set: a point advances at most sqrt(2) spacings, so no
    /// line the generator would keep is dropped.
    int minPixels = 5;
    /// Largest node count (columns * rows) processed; a larger grid is refused. Unlimited by
    /// default.
    std::int64_t maxPixels = std::numeric_limits<std::int64_t>::max();
    /// Optional; polled between rows and during the connectivity passes. Returning true stops
    /// the extraction, which then returns false.
    std::function<bool()> cancelled;
};
/**
 * @brief The desktop's terrain break-line detector (TerrainBreaklineExtractor::extractFromGrid):
 * the lines along which a grid bends sharply (curbs, walls, channel banks), for the mesh
 * generator to lay edges on.
 *
 * At every node the smoothed Hessian of z (second differences with (1, 2, 1) averaging along the
 * other axis) gives the principal curvature of largest magnitude, |λ| = |m| + q, in Z units, and
 * its direction quantized to 0, 45, 90 or 135 degrees. An ideal step of height H between two
 * nodes gives |λ| = H on both; a crease where the slope changes by s per spacing gives s; a
 * plane gives 0. A 3 by 3 neighborhood with an unknown (NaN) sample gives 0, so the edge of the
 * data is never mistaken for a wall. Then, as the desktop:
 *  1. non-maximum suppression across the line, ties broken one way so a step's two responding
 *     nodes give one line, each kept node recording the subpixel peak of a parabola through it
 *     and its two neighbors, in eighths of a spacing;
 *  2. hysteresis: seeds with |λ| >= tolerance grow 8-connected through |λ| >= lowRatio *
 *     tolerance; a line end then joins a line node two steps away (not on its own chain) by
 *     filling the node between them, which mends the corner suppression drops where a wall
 *     turns;
 *  3. tracing: a greedy walk preferring the straightest continuation, axis steps before
 *     diagonals, absorbing the corner node of a diagonal step; a line of at least 8 points whose
 *     end nodes are neighbors is closed (its first point repeated at the end);
 *  4. lines with fewer than max(2, minPixels) points are dropped.
 *
 * The grid is processed in image order from its top row (maximum Y) down, as the desktop's
 * north-up window, so the lines match it point for point; heights are rounded to float, as the
 * desktop reads them. The desktop's mask cache, which spills to a temporary file on very large
 * rasters, is replaced by an in-memory mask of one byte per node.
 *
 * @param[in] grid Nodes are the desktop's pixel centers. Its spacing and origin must be finite,
 * the spacing positive; heights must hold columns * rows samples, NaN unknown.
 * @param[in] options Thresholds and limits; see TerrainLineOptions.
 * @param[out] lines Replaced by the lines, as XY points (a pixel center lies on its node; a step
 * between two nodes lands halfway between them); a closed loop repeats its first point at the
 * end. Lines come in the order their first node is met scanning rows from the top, columns from
 * the left.
 * @return False, leaving no lines, when the grid is empty, its height count disagrees with its
 * dimensions, a dimension exceeds 2^26, a spacing or the origin is not finite (or a spacing not
 * positive), the tolerance is not positive and finite, lowRatio is NaN, the node count exceeds
 * maxPixels, or the extraction was canceled. A grid under 3 by 3 nodes gives no lines.
 */
bool extractTerrainLines(const RasterData &grid, const TerrainLineOptions &options,
                         std::vector<std::vector<Point2>> &lines);
/** @brief Counts reported by rankTerrainLines(). */
struct TerrainLineRanking {
    std::size_t lines = 0; ///< Input lines.
    std::size_t kept = 0;  ///< Output lines.
    /// Smallest integrated step kept, Z units times XY units; 0 when nothing was ranked.
    double smallestStep = 0;
};
/**
 * @brief The desktop's break-line ranking (rankBreaklinesByStep): keep the @p maxKeep lines with
 * the largest integrated step, so long high curbs and walls outrank short faint traces.
 *
 * A line's integrated step is |z(left) - z(right)|, sampled @p offset to either side of each
 * segment at about @p offset spacing and weighted by the length each sample stands for, summed
 * along the line. Only the 4 * maxKeep longest lines are measured (ties in input order);
 * the others score 0. Lines scoring 0 (no finite pair of samples, or no step) are dropped; ties
 * keep input order. The desktop passes the minimum cell size as the offset, at most one line per
 * 200 budgeted cells as maxKeep, and samples the original DEM bilinearly between pixel centers
 * (clamped in the outer half pixel, NaN where any of the four supporting samples is unknown).
 * @param[in] lines XY polylines; only consecutive points form segments.
 * @param[in] elevation Elevation at an XY point in Z units, nonfinite where unknown; called
 * synchronously and not retained.
 * @param[in] offset Cross-line sampling distance and along-line sample spacing, in XY units.
 * @param[in] maxKeep Most lines kept.
 * @param[out] ranking Optional counts.
 * @return The kept lines in input order. The input unchanged (unmeasured lines included) when
 * maxKeep <= 0, there are no more than maxKeep lines, offset is not positive, or elevation is
 * empty.
 */
std::vector<std::vector<Point2>>
rankTerrainLines(const std::vector<std::vector<Point2>> &lines,
                 const std::function<double(double, double)> &elevation, double offset,
                 int maxKeep, TerrainLineRanking *ranking = nullptr);
} // namespace meshkit
