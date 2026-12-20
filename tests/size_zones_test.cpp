// SPDX-License-Identifier: Apache-2.0
// Size zones (JobRequest::sizeZones): a zone caps the cells that meet its ring, not its bounding
// box; overlapping zones take the smallest value; a zone narrower than any cell still binds; a
// zone with a hole leaves the hole alone; zones grade with the size field; the per-zone audit and
// the warnings; lattice seeding keeps a zone's interior near-equilateral; and a rectangular patch
// is audited by its width with its length reported (plan items A2, A4, A5, S4, B3; 2026-12-20).
#include "meshkit/job.hpp"
#include "meshkit/patch.hpp"
#include "meshkit/sizefield.hpp"
#include <cmath>
#include <cstdio>
#include <limits>
#include <iostream>
#include <stdexcept>
#include <string>
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x))                                                                                  \
            throw std::runtime_error(std::string(#x) + ":" + std::to_string(__LINE__));            \
    } while (false)
using namespace meshkit;

static void complete(const JobResult &r)
{
    if (!r.report.complete())
        throw std::runtime_error(r.report.code + ": " + r.report.message);
    CHECK(validateMesh(r.mesh).complete());
}
static JobRequest square(double side, double maximumSize)
{
    JobRequest r;
    r.points = {{0, 0}, {side, 0}, {side, side}, {0, side}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer, 0, 1, true}};
    r.options.maximumSize = maximumSize;
    r.options.minimumTarget = 1;
    return r;
}
static SizeZone zone(std::initializer_list<Point2> ring, double size, const char *tag = "")
{
    SizeZone z;
    for (auto q : ring)
        z.ring.append(q);
    z.maximumSize = size;
    z.tag = tag;
    return z;
}
struct CellInfo {
    Point2 centroid;
    double nominal, minAngle, maxAngle;
    int count;
};
static CellInfo info(const Mesh &mesh, const Cell &cell)
{
    CellInfo out{{0, 0}, 0, 180, 0, cell.count};
    Point2 p[4];
    for (int k = 0; k < cell.count; ++k) {
        const auto &v = mesh.vertices[cell.vertices[k]];
        p[k] = {v.x, v.y};
        out.centroid += p[k] / double(cell.count);
    }
    double area = 0;
    for (int k = 0; k < cell.count; ++k) {
        const auto a = p[k], b = p[(k + 1) % cell.count];
        area += .5 * (a.x() * b.y() - b.x() * a.y());
        const auto u = p[(k + cell.count - 1) % cell.count] - p[k], w = b - p[k];
        const double c = Point2::dotProduct(u, w) / (std::hypot(u.x(), u.y()) * std::hypot(w.x(), w.y()));
        const double angle = std::acos(std::max(-1., std::min(1., c))) * 180 / std::acos(-1.);
        out.minAngle = std::min(out.minAngle, angle);
        out.maxAngle = std::max(out.maxAngle, angle);
    }
    out.nominal = std::sqrt(std::abs(area) / (cell.count == 4 ? 1. : .4330127018922193));
    return out;
}
// Odd-even test on a small ring, for the tests' own classification.
static bool inside(const plan::Polygon &ring, Point2 q)
{
    bool in = false;
    for (int i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
        const auto a = ring[i], b = ring[j];
        if ((a.y() > q.y()) != (b.y() > q.y()) &&
            q.x() < a.x() + (q.y() - a.y()) * (b.x() - a.x()) / (b.y() - a.y()))
            in = !in;
    }
    return in;
}
static double distanceToSegment(Point2 q, Point2 a, Point2 b)
{
    const auto d = b - a;
    const double l = Point2::dotProduct(d, d);
    const double t = l > 0 ? std::max(0., std::min(1., Point2::dotProduct(q - a, d) / l)) : 0;
    const auto f = a + d * t;
    return std::hypot(f.x() - q.x(), f.y() - q.y());
}
static double distanceToRing(const plan::Polygon &ring, Point2 q)
{
    double d = std::numeric_limits<double>::infinity();
    for (int i = 0, j = ring.size() - 1; i < ring.size(); j = i++)
        d = std::min(d, distanceToSegment(q, ring[j], ring[i]));
    return d;
}

static void zoneBindsByRingNotBox()
{
    auto r = square(200, 40);
    r.sizeZones = {zone({{100, 40}, {160, 100}, {100, 160}, {40, 100}}, 8, "diamond")};
    const auto result = runJob(r);
    complete(result);
    CHECK(result.report.sizeConflicts == 0);
    int insideCells = 0, cornerCells = 0;
    double cornerSum = 0, cornerMin = std::numeric_limits<double>::infinity();
    for (const auto &cell : result.mesh.cells) {
        const auto c = info(result.mesh, cell);
        if (inside(r.sizeZones[0].ring, c.centroid)) {
            ++insideCells;
            CHECK(c.nominal <= 8 * 1.001);
        }
        // The bounding-box corner outside the diamond, well away from it: coarse cells.
        if (distanceToRing(r.sizeZones[0].ring, c.centroid) > 20 &&
            c.centroid.x() > 42 && c.centroid.x() < 60 && c.centroid.y() > 42 && c.centroid.y() < 60) {
            ++cornerCells;
            cornerSum += c.nominal;
            cornerMin = std::min(cornerMin, c.nominal);
        }
    }
    std::printf("  diamond zone: %d cells inside (<= 8), %d cells in the bounding-box corner 20+ "
                "away: smallest %.1f, mean %.1f\n",
                insideCells, cornerCells, cornerMin, cornerSum / std::max(1, cornerCells));
    CHECK(insideCells > 50 && cornerCells > 0);
    CHECK(cornerMin > 8 * 1.001 && cornerSum / cornerCells > 12); // not capped by the zone
    CHECK(result.report.zones.size() == 1);
    CHECK(result.report.zones[0].tag == "diamond");
    CHECK(result.report.zones[0].maximumSize == 8);
    CHECK(result.report.zones[0].cells >= std::uint64_t(insideCells));
    CHECK(result.report.zones[0].over == 0);
    CHECK(result.report.zones[0].largestSize <= 8 * 1.001);
}

static void overlappingZonesTakeTheSmallest()
{
    auto r = square(200, 40);
    r.sizeZones = {zone({{40, 40}, {120, 40}, {120, 120}, {40, 120}}, 10, "ten"),
                   zone({{80, 80}, {160, 80}, {160, 160}, {80, 160}}, 5, "five")};
    const auto result = runJob(r);
    complete(result);
    double sumTenOnly = 0;
    int tenOnly = 0;
    for (const auto &cell : result.mesh.cells) {
        const auto c = info(result.mesh, cell);
        const bool inTen = inside(r.sizeZones[0].ring, c.centroid),
                   inFive = inside(r.sizeZones[1].ring, c.centroid);
        if (inTen && inFive)
            CHECK(c.nominal <= 5 * 1.001);
        else if (inTen && distanceToRing(r.sizeZones[1].ring, c.centroid) > 12) {
            CHECK(c.nominal <= 10 * 1.001);
            sumTenOnly += c.nominal;
            ++tenOnly;
        }
    }
    CHECK(tenOnly > 10 && sumTenOnly / tenOnly > 6); // not over-refined by the finer zone
    CHECK(result.report.zones[0].over == 0 && result.report.zones[1].over == 0);
    CHECK(result.report.zones[1].largestSize <= 5 * 1.001);
}

static void narrowDiagonalZoneBinds()
{
    auto r = square(100, 25);
    // A sliver half a unit wide along the diagonal: no cell centre could ever fall inside it.
    r.sizeZones = {zone({{10, 10.25}, {10.25, 10}, {90, 89.75}, {89.75, 90}}, 3, "sliver")};
    const auto result = runJob(r);
    complete(result);
    CHECK(result.report.zones[0].cells > 20);
    CHECK(result.report.zones[0].over == 0);
    int offDiagonal = 0;
    double offSum = 0, offMin = std::numeric_limits<double>::infinity();
    for (const auto &cell : result.mesh.cells) {
        const auto c = info(result.mesh, cell);
        if (std::abs(c.centroid.x() - c.centroid.y()) / std::sqrt(2.) > 20 && c.centroid.x() > 20 &&
            c.centroid.x() < 80 && c.centroid.y() > 20 && c.centroid.y() < 80) {
            ++offDiagonal;
            offSum += c.nominal;
            offMin = std::min(offMin, c.nominal);
        }
    }
    std::printf("  sliver zone: %llu cells meet it, %d cells 20+ off the diagonal: smallest %.1f, "
                "mean %.1f\n",
                (unsigned long long)result.report.zones[0].cells, offDiagonal, offMin,
                offSum / std::max(1, offDiagonal));
    // The bounding box of the sliver is the whole square: those cells must not be capped at 3.
    CHECK(offDiagonal > 0 && offMin > 3 * 1.001 && offSum / offDiagonal > 8);
}

static void zoneWithHoleLeavesTheHoleAlone()
{
    auto r = square(100, 30);
    auto z = zone({{20, 20}, {80, 20}, {80, 80}, {20, 80}}, 4, "ring");
    plan::Polygon hole;
    for (auto q : {Point2(40, 40), Point2(60, 40), Point2(60, 60), Point2(40, 60)})
        hole.append(q);
    z.holes.append(hole);
    r.sizeZones = {z};
    const auto result = runJob(r);
    complete(result);
    int inHole = 0, inZone = 0;
    double holeMin = std::numeric_limits<double>::infinity(), holeMax = 0;
    for (const auto &cell : result.mesh.cells) {
        const auto c = info(result.mesh, cell);
        if (inside(hole, c.centroid) && distanceToRing(hole, c.centroid) > 6) {
            ++inHole;
            holeMin = std::min(holeMin, c.nominal);
            holeMax = std::max(holeMax, c.nominal);
        } else if (inside(z.ring, c.centroid) && !inside(hole, c.centroid)) {
            ++inZone;
            CHECK(c.nominal <= 4 * 1.001);
        }
    }
    std::printf("  zone with a hole: %d cells in the zone (<= 4), %d cells 6+ inside the hole: "
                "smallest %.1f, largest %.1f\n",
                inZone, inHole, holeMin, holeMax);
    // The hole's cells are not capped at 4; they grade up from the zone around them.
    CHECK(inHole > 0 && inZone > 100 && holeMin > 4 * 1.001 && holeMax > 6);
}

static void zonesGradeWithTheSizeField()
{
    auto r = square(300, 40);
    r.sizeZones = {zone({{120, 120}, {180, 120}, {180, 180}, {120, 180}}, 4, "core")};
    plan::SizeFieldOptions field;
    field.nearSize = 4;
    field.gradation = .25;
    field.maxSize = 40;
    r.sizeField = field;
    r.sizeFieldFeatures = false; // only the zone grades the field
    const auto result = runJob(r);
    complete(result);
    int graded = 0;
    for (const auto &cell : result.mesh.cells) {
        const auto c = info(result.mesh, cell);
        const double d = distanceToRing(r.sizeZones[0].ring, c.centroid);
        if (inside(r.sizeZones[0].ring, c.centroid))
            CHECK(c.nominal <= 4 * 1.001);
        else if (d > 16 && d < 24) {
            ++graded;
            CHECK(c.nominal <= 4 + .25 * d + 4); // the gradation, with a cell of slack
        }
    }
    CHECK(graded > 0);
}

static void auditWarningsAndInvalidZones()
{
    auto r = square(100, 20);
    r.options.minimumTarget = 2;
    r.sizeZones = {zone({{20, 20}, {40, 20}, {40, 40}, {20, 40}}, 1, "fine")};
    const auto result = runJob(r);
    complete(result);
    CHECK(result.report.warnings.size() == 1);
    CHECK(result.report.warnings[0].find("minimum target") != std::string::npos);
    CHECK(result.report.warnings[0].find("fine") != std::string::npos);
    auto bad = square(100, 20);
    bad.sizeZones = {zone({{20, 20}, {40, 20}}, 5)};
    CHECK(runJob(bad).report.code == "size_zone");
    bad.sizeZones = {zone({{20, 20}, {40, 20}, {40, 40}}, 0)};
    CHECK(runJob(bad).report.code == "size_zone");
    bad.sizeZones = {zone({{20, 20}, {40, 20}, {40, std::nan("")}}, 5)};
    CHECK(runJob(bad).report.code == "size_zone");
}

// Lattice seeding (S4): a zone's interior starts as a hexagonal lattice at the zone's size, so
// most of its triangles are near-equilateral; without seeding they are not.
static double equilateralShare(const JobResult &result, const plan::Polygon &ring, double margin)
{
    int counted = 0, good = 0;
    for (const auto &cell : result.mesh.cells) {
        const auto c = info(result.mesh, cell);
        if (cell.count != 3 || !inside(ring, c.centroid) || distanceToRing(ring, c.centroid) < margin)
            continue;
        ++counted;
        good += c.minAngle >= 45 && c.maxAngle <= 75;
    }
    CHECK(counted > 100);
    return double(good) / counted;
}
static void latticeKeepsAZoneEquilateral()
{
    auto r = square(300, 40);
    r.sizeZones = {zone({{100, 100}, {200, 100}, {200, 200}, {100, 200}}, 10, "zone")};
    const auto plain = runJob(r);
    complete(plain);
    r.options.latticeSpacing = 10;
    const auto seeded = runJob(r);
    complete(seeded);
    const double before = equilateralShare(plain, r.sizeZones[0].ring, 15),
                 after = equilateralShare(seeded, r.sizeZones[0].ring, 15);
    std::printf("  zone interior triangles with all angles within 60 +- 15 degrees: %.0f%% without "
                "lattice seeding, %.0f%% with it (%llu seeds)\n",
                100 * before, 100 * after, (unsigned long long)seeded.report.latticeSeeds);
    CHECK(seeded.report.latticeSeeds > 0);
    CHECK(after > before);
    CHECK(after >= .6);
    CHECK(seeded.report.zones[0].over == 0);
}

// B3: a 3:1 fixed patch under strict sizing passes by its width; its length is reported.
static void rectangularCellsAreAuditedByWidth()
{
    JobRequest r;
    r.points = {{0, 0}, {400, 0}, {400, 200}, {0, 200}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer, 0, 1, true}};
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.maximumSize = 10;
    r.options.minimumTarget = 2;
    r.options.strictSizing = true;
    plan::BankPairPatch bp;
    bp.bankA = {{50, 90}, {350, 90}};
    bp.bankB = {{50, 110}, {350, 110}};
    bp.across = 2;
    bp.along = 30;
    plan::Text error;
    r.fixedPatches = {plan::makeBankPairPatch(bp, &error)};
    CHECK(error.empty());
    const auto result = runJob(r);
    complete(result);
    CHECK(result.report.counts.quads == 20);
    CHECK(result.report.sizeConflicts == 0);
    CHECK(result.report.largestQuadAspect > 2.99 && result.report.largestQuadAspect < 3.01);
    CHECK(result.report.largestQuadLengthRatio > 2.99 && result.report.largestQuadLengthRatio < 3.01);
    // A zone over the patch: its cells count as the zone's, judged by width.
    r.sizeZones = {zone({{40, 80}, {360, 80}, {360, 120}, {40, 120}}, 10, "channel")};
    const auto zoned = runJob(r);
    complete(zoned);
    CHECK(zoned.report.zones[0].cells >= 20 && zoned.report.zones[0].over == 0);
}

// B1: the strip aspect shapes conduit strips; the default keeps 0.3.3's cells.
static JobResult conduit(double aspect, double maximumSize)
{
    JobRequest r;
    r.points = {{0, 0}, {400, 0}, {400, 200}, {0, 200}, {60, 100}, {340, 100}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer, 0, 1, true}, {{4, 5}, PathKind::Line, 3, 2}};
    r.stripWidths = {0, 8};
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.maximumSize = maximumSize;
    r.options.minimumTarget = 1;
    r.options.strictSizing = false;
    r.options.stripAspect = aspect;
    return runJob(r);
}
static void stripAspectShapesConduitStrips()
{
    const auto square1 = conduit(1, 40), today = conduit(2, 40), long3 = conduit(3, 40);
    for (const auto *result : {&square1, &today, &long3})
        complete(*result);
    CHECK(square1.report.counts.quads > today.report.counts.quads);
    CHECK(today.report.counts.quads > long3.report.counts.quads);
    CHECK(square1.report.largestQuadAspect < 1.01);
    CHECK(today.report.largestQuadAspect > 1.99 && today.report.largestQuadAspect < 2.01);
    CHECK(long3.report.largestQuadAspect > 2.99 && long3.report.largestQuadAspect < 3.01);
    // The size along the line caps the length first, and the decision says so.
    const auto capped = conduit(3, 6);
    complete(capped);
    CHECK(capped.report.largestQuadAspect < 2.0);
    bool said = false;
    for (const auto &d : capped.report.planning)
        said = said || std::string(d.reason).find("shortened") != std::string::npos;
    CHECK(said);
    CHECK(conduit(.5, 40).report.code == "option");
    CHECK(conduit(6, 40).report.code == "option");
}

int main()
{
    try {
        zoneBindsByRingNotBox();
        overlappingZonesTakeTheSmallest();
        narrowDiagonalZoneBinds();
        zoneWithHoleLeavesTheHoleAlone();
        zonesGradeWithTheSizeField();
        auditWarningsAndInvalidZones();
        latticeKeepsAZoneEquilateral();
        rectangularCellsAreAuditedByWidth();
        stripAspectShapesConduitStrips();
        std::cout << "size zone checks passed\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
