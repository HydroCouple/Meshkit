// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "meshkit/job.hpp"
#include "operation.hpp"
#include <algorithm>
namespace meshkit::native_detail
{
/**
 * @brief Bounding-volume hierarchy over the rings of quad regions (their spacing) or size zones
 * (their maximum size) that answers the smallest cap meeting a footprint.
 *
 * A footprint meets a ring when plan::regionMeetsBox() says so: inside the ring and outside its
 * holes, not merely inside the ring's bounding box (which over-refined around concave, holed
 * or diagonal regions before 0.4.0). The boxes are the prefilter. Owns copies of the rings;
 * keeps no reference to its inputs.
 */
class RegionLimits
{
    struct Entry {
        Box2 bounds;
        double h;
        plan::Polygon ring;
        plan::Vector<plan::Polygon> holes;
        int index; ///< Position in the regions or zones given.
    };
    struct Node {
        Box2 bounds;
        int begin, end, left = -1, right = -1;
    };
    std::vector<Entry> entries;
    std::vector<Node> nodes;
    int build(int begin, int end, Work &work)
    {
        Box2 bounds = entries[begin].bounds;
        for (int i = begin + 1; i < end; ++i) {
            work.tick();
            bounds = bounds.united(entries[i].bounds);
        }
        int at = int(nodes.size());
        nodes.push_back({bounds, begin, end});
        if (end - begin > 8) {
            int middle = begin + (end - begin) / 2;
            bool x = bounds.width() >= bounds.height();
            std::nth_element(entries.begin() + begin, entries.begin() + middle,
                             entries.begin() + end, [&](const Entry &a, const Entry &b) {
                                 work.tick();
                                 return x ? a.bounds.center().x() < b.bounds.center().x()
                                          : a.bounds.center().y() < b.bounds.center().y();
                             });
            nodes[at].left = build(begin, middle, work);
            nodes[at].right = build(middle, end, work);
        }
        return at;
    }

public:
    /**
     * @brief Index every region that has a positive spacing and a non-empty ring.
     * @param[in] regions Borrowed regions; each ring's bounding box is stored with its spacing.
     * @param[in,out] work Budget charged while building.
     * @throws Stop `region_size` (status Infeasible) for a nonfinite or negative spacing, or
     * from work.
     */
    RegionLimits(const std::vector<plan::QuadRegion> &regions, Work &work)
    {
        for (const auto &r : regions) {
            work.tick();
            if (!std::isfinite(r.spacing) || r.spacing < 0)
                fail("region_size", "Region spacing must be finite and nonnegative.");
            if (r.spacing > 0 && !r.ring.empty())
                entries.push_back({r.ring.boundingRect(), r.spacing, r.ring, r.holes,
                                   int(&r - regions.data())});
        }
        if (!entries.empty())
            build(0, int(entries.size()), work);
    }
    /**
     * @brief Index every size zone (JobRequest::sizeZones); the caller has validated them.
     * @param[in] zones Borrowed zones; each ring and its holes are copied with the maximum size.
     * @param[in,out] work Budget charged while building.
     */
    RegionLimits(const std::vector<SizeZone> &zones, Work &work)
    {
        for (const auto &z : zones) {
            work.tick();
            if (z.maximumSize > 0 && z.ring.size() >= 3)
                entries.push_back({z.ring.boundingRect(), z.maximumSize, z.ring, z.holes,
                                   int(&z - zones.data())});
        }
        if (!entries.empty())
            build(0, int(entries.size()), work);
    }
    /**
     * @brief Call f(index, cap) for every indexed ring the footprint meets.
     * @param[in] bounds Footprint box in XY units; touching counts, a zero-size box is a point.
     * @param[in,out] work Budget charged per visited node and exact test.
     * @param[in] f Called as f(int index, double cap) for each ring met.
     */
    template <class F> void visit(const Box2 &bounds, Work &work, F &&f) const
    {
        auto descend = [&](auto &&self, int at) -> void {
            work.tick();
            const auto &n = nodes[at];
            if (!meets(bounds, n.bounds))
                return;
            if (n.left >= 0) {
                self(self, n.left);
                self(self, n.right);
                return;
            }
            for (int i = n.begin; i < n.end; ++i) {
                work.tick();
                if (meets(bounds, entries[i].bounds) &&
                    plan::regionMeetsBox(entries[i].ring, entries[i].holes, bounds))
                    f(entries[i].index, entries[i].h);
            }
        };
        if (!nodes.empty())
            descend(descend, 0);
    }
    /**
     * @brief Smallest cap among indexed rings the footprint meets.
     * @param[in] bounds Footprint box in XY units; touching counts (see meets()).
     * @param[in,out] work Budget charged per visited node.
     * @return Cap in XY units, or 0 when no indexed ring meets bounds.
     * @throws Stop from work.
     */
    double minimum(const Box2 &bounds, Work &work) const
    {
        double h = 0;
        visit(bounds, work, [&](int, double cap) { h = h > 0 ? std::min(h, cap) : cap; });
        return h;
    }
};
}
