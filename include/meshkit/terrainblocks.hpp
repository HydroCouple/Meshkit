// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "raster.hpp"
#include <cstdint>
#include <vector>
namespace meshkit
{
/** @brief Options of TerrainBlockSizes::build(). */
struct TerrainBlockOptions {
    /// Vertical tolerance in the grid's Z units; must be positive and finite.
    double tolerance = 0;
    /// Output cell side, 2^outputLevel nodes; values below 1 count as 1. Default 2.
    int outputLevel = 2;
    /// Largest block side tested, 2^maximumLevel nodes; at least outputLevel, at most 24.
    /// Default 10.
    int maximumLevel = 10;
};
/**
 * @brief The desktop's Legacy terrain block sizing: for every place on a grid, the largest
 * square block of nodes whose samples lie within a vertical tolerance of the bilinear surface
 * through the block's four corner nodes.
 *
 * Blocks are dyadic: level k is a 2^k by 2^k node block aligned to multiples of 2^k from the
 * grid's top-left node (minimum X, maximum Y), as the desktop's image window. A level-1 block
 * resolves to level k when every ancestor up to level k passes and the level k + 1 ancestor
 * fails. Unknown (NaN) samples are skipped inside a block; an unknown corner fails it. Each
 * output cell of 2^outputLevel nodes keeps the smallest resolved size of the level-1 blocks
 * inside it, then the smallest over its 3 by 3 neighborhood, so a step on a block boundary
 * refines both sides.
 */
class TerrainBlockSizes
{
public:
    /**
     * @brief Replace the sizes by those of @p grid.
     * @return False, leaving no sizes, when the grid is empty, its height count disagrees with
     * its dimensions, a dimension exceeds 2^26, its spacing is not positive and finite, or an
     * option is out of range.
     */
    bool build(const RasterData &grid, const TerrainBlockOptions &options);
    /**
     * @brief Resolved size at an XY point: block side in nodes times the mean node spacing.
     * @return 0 outside the output grid or before a successful build().
     */
    [[nodiscard]] double sizeAt(double x, double y) const;
    [[nodiscard]] std::uint32_t columns() const { return outColumns; } ///< Output cells along X.
    [[nodiscard]] std::uint32_t rows() const { return outRows; }       ///< Output cells along Y.

private:
    std::vector<float> sizes; // Output cells from the top row down, in nodes; 0 = none.
    std::uint32_t outColumns = 0, outRows = 0;
    int outputLevel = 1;
    double left = 0, top = 0, xSpacing = 1, ySpacing = 1;
};
} // namespace meshkit
