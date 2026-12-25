// SPDX-License-Identifier: Apache-2.0
/**
 * @file      corridorjoin.hpp
 * @brief     Run the quads of side corridors into the quads of the corridor they meet.
 * @author    Scott Jeffers
 * @date      2026
 * @license   Apache-2.0
 */
#pragma once
#include "meshkit/patch.hpp"

namespace meshkit::plan
{

/*! \brief A corridor patch that ends at another corridor: a tributary, a ditch or a side street.
 *  The patch has the row layout makeSweptPatch() and makeBankPairPatch() produce:
 *  stations × (across + 1) vertices, station by station. */
struct CorridorBranch {
    PatchMesh patch; ///< The branch as built on its own; must carry no PatchMesh::lines.
    int across = 0;  ///< Quads across the branch, as given to its builder; >= 1.
};

/*! \brief Limits for joinCorridors(). Lengths are in XY units, angles in degrees. */
struct CorridorJoinOptions {
    /// How far a branch may stop short of the main corridor and still be run on to it; 0 (default)
    /// means the branch's own width there. Finite, >= 0.
    double reach = 0;
    /// Smallest corner angle of any cell the join makes or changes, in (0, 90); default 30, above
    /// the 28 degrees a job asks of mapped cells by default.
    double minimumAngleDegrees = 30;
    /// The branch opens onto the main corridor no wider than if they met at this angle, in
    /// (0, 90]; default 40. Without it a slanted branch would get a mouth several widths long.
    double widestMouthDegrees = 40;
};

/*! \brief What joinCorridors() did with one branch. */
struct CorridorJoint {
    bool joined = false;     ///< The branch's end row and the main corridor's side share vertices.
    Text reason;             ///< Why the branch was left as given; empty when #joined.
    bool bent = false;       ///< The turn was made with curved rows, not straight ones.
    double cutBack = 0;      ///< Length of the branch given up to make room for the turn, XY units.
    double extended = 0;     ///< Length by which it was run on past its own end, XY units.
    Vector<int> mainVertices; ///< Shared vertices in the joined main patch, across + 1 of them.
    /// The same points in the joined branch patch, in the same order.
    Vector<int> branchVertices;
};

/*! \brief Result of joinCorridors(). On a failure that sets its error, all members are empty. */
struct CorridorJoinResult {
    PatchMesh main;             ///< The main corridor with stations added at every joint.
    Vector<PatchMesh> branches; ///< One per input branch, in order; as given where not joined.
    Vector<CorridorJoint> joints; ///< One per input branch, in order.
};

/*! \brief Join side corridors to a main corridor so that quads meet quads.
 *
 *  The main corridor runs on unbroken. Where a branch meets one of its sides, stations are added
 *  so that the branch's across + 1 end vertices are main side vertices with the same
 *  coordinates, and the branch's last rows turn from square across it to lying along that side:
 *  straight if every corner is wide enough, else on curves that leave the way the branch runs.
 *  The end of a branch that joins is the one nearer the main corridor. A branch drawn into the
 *  main corridor is cut back to its side. Two branches of equal across
 *  count that open nearly opposite one another share one set of stations (a four-way crossing).
 *
 *  The patches returned are ordinary fixed patches (JobRequest::fixedPatches), which may share
 *  sides. For a network, join from the trunk outward: a joined branch can be the main corridor
 *  of the next call, which keeps its end rows. Main stations close to a joint are replaced by the joint's; one whose side vertices
 *  would then lie more than a tenth of the width off the new side is kept, or the branch is left
 *  out. Every other vertex keeps its coordinates.
 *
 *  A branch that can't be joined within the limits (too far, too sharp an angle, no room beside
 *  another joint or the main corridor's end) is returned as given and its joint says why; one
 *  that lies in the main corridor would then still overlap it. Branches are not checked against
 *  one another. No elevations, callbacks or cancellation.
 *  \param[in] main The corridor that runs on, in the row layout described at CorridorBranch.
 *  \param[in] across Quads across \p main; >= 1.
 *  \param[in] branches The side corridors. The wider ones are placed first.
 *  \param[in] options Limits; the defaults suit channels and streets.
 *  \param[out] err Optional; cleared, then set when an input is invalid.
 *  \return The joined patches, with the orientation, tags and terrain choice of the inputs. */
CorridorJoinResult joinCorridors(const PatchMesh &main, int across,
                                 const Vector<CorridorBranch> &branches,
                                 const CorridorJoinOptions &options = {}, Text *err = nullptr);

} // namespace meshkit::plan
