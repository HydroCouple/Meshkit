// SPDX-License-Identifier: Apache-2.0
// Corridor cell shape: midline stations of makeBankPairPatch (BankPairPatch::aspect), the bend and
// bank rules, the swept patch's aspect, and the unchanged aspect == 0 path (plan items B1-B4, S5;
// 2026-12-20). A river wants cells about three times as long as wide, rectangular, with cross
// lines perpendicular to the flow and no cell turning the flow by more than about 15 degrees.
#include "meshkit/patch.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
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
using namespace meshkit::plan;

static std::string text(const Text &t) { return std::string(t.begin(), t.end()); }
static bool contains(const std::string &s, const char *part) { return s.find(part) != std::string::npos; }
static double length(const Point2 &a, const Point2 &b) { return std::hypot(b.x() - a.x(), b.y() - a.y()); }
static double degrees(const Point2 &u, const Point2 &v)
{
    return std::atan2(std::abs(u.x() * v.y() - u.y() * v.x()), u.x() * v.x() + u.y() * v.y()) * 180.0 / pi;
}

/// Station-row view of a bank-pair patch: vertex(i, j), station i, row j (0 and across are banks).
struct Rows {
    const PatchMesh &pm;
    int across, stations;
    Rows(const PatchMesh &p, int na) : pm(p), across(na), stations(int(p.xy.size()) / (na + 1))
    {
        CHECK(stations * (across + 1) == pm.xy.size());
        CHECK(pm.quads.size() == (stations - 1) * across);
    }
    const Point2 &at(int i, int j) const { return pm.xy[i * (across + 1) + j]; }
    Point2 midpoint(int i) const { return (at(i, 0) + at(i, across)) * 0.5; }
    /// Cell between stations i and i + 1, rows j and j + 1: mean along side over mean across side.
    double aspect(int i, int j) const
    {
        const double along = 0.5 * (length(at(i, j), at(i + 1, j)) + length(at(i, j + 1), at(i + 1, j + 1)));
        const double acrossSide = 0.5 * (length(at(i, j), at(i, j + 1)) + length(at(i + 1, j), at(i + 1, j + 1)));
        return along / acrossSide;
    }
    Point2 centroid(int i, int j) const
    {
        return (at(i, j) + at(i + 1, j) + at(i + 1, j + 1) + at(i, j + 1)) * 0.25;
    }
    /// Largest |corner - 90| over the cell's four corners, degrees.
    double squareness(int i, int j) const
    {
        const Point2 c[4] = {at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)};
        double worst = 0;
        for (int k = 0; k < 4; ++k) {
            const Point2 u = c[(k + 3) % 4] - c[k], v = c[(k + 1) % 4] - c[k];
            worst = std::max(worst, std::abs(degrees(u, v) - 90.0));
        }
        return worst;
    }
};

/// Share of cells whose four corners are all within `tolerance` degrees of square, and the worst.
static double squareShare(const Rows &rows, double tolerance, double *worst)
{
    int good = 0, total = 0;
    *worst = 0;
    for (int i = 0; i + 1 < rows.stations; ++i)
        for (int j = 0; j < rows.across; ++j) {
            const double d = rows.squareness(i, j);
            *worst = std::max(*worst, d);
            good += d <= tolerance;
            ++total;
        }
    return double(good) / total;
}

// ---------------------------------------------------------------------------------------------
// 1. A 90 degree bend of radius R with straights of 300 before and after, corridor width 20. The
//    first straight runs along +x to (0, 0); the bend turns right about (0, -R) to (R, -R); the
//    second straight runs down to (R, -R - 300). Bank A is the outer bank (radius R + 10), bank B
//    the inner (R - 10); vertices every 10 in the straights and every 5 degrees in the arc.
// ---------------------------------------------------------------------------------------------
static const double R = 60;
static Vector<Point2> bendBank(double offset)
{
    const double r = R + offset;
    Vector<Point2> pts;
    for (int i = 0; i < 30; ++i)
        pts.append(Point2(-300 + 10 * i, offset));
    for (int j = 0; j < 18; ++j) {
        const double theta = (90 - 5 * j) * pi / 180;
        pts.append(Point2(r * std::cos(theta), -R + r * std::sin(theta)));
    }
    for (int k = 0; k <= 30; ++k)
        pts.append(Point2(r, -R - 10 * k));
    return pts;
}
static bool inStraight(const Point2 &p) { return p.x() < -20 || p.y() < -R - 20; }

static void bendAtAspectThree()
{
    BankPairPatch p;
    p.bankA = bendBank(+10);
    p.bankB = bendBank(-10);
    p.across = 4;

    // The station-union rule at along 15, for comparison (phase 0 measured 23% on this bend).
    BankPairPatch unionRule = p;
    unionRule.along = 15;
    Text err;
    const PatchMesh before = makeBankPairPatch(unionRule, &err);
    CHECK(err.isEmpty());
    const Rows beforeRows(before, p.across);
    double worstBefore = 0;
    const double shareBefore = squareShare(beforeRows, 10, &worstBefore);

    p.aspect = 3;
    BankPairShaping shaping;
    const PatchMesh pm = makeBankPairPatch(p, &err, &shaping);
    if (!err.isEmpty())
        throw std::runtime_error("bend: " + text(err));
    CHECK(validate(pm).isEmpty());
    const Rows rows(pm, p.across);
    double worstAfter = 0;
    const double shareAfter = squareShare(rows, 10, &worstAfter);
    std::printf("bend R=%g w=20 across=4: corners within 10 deg of square: along 15 (aspect 0) "
                "%.0f%% (worst %.1f deg) -> aspect 3 %.0f%% (worst %.1f deg); %d stations, "
                "turn-limited %d, deviation-limited %d, requested along %.2f, shortest %.2f, "
                "mean aspect %.2f, largest turn %.2f deg\n",
                R, 100 * shareBefore, worstBefore, 100 * shareAfter, worstAfter, shaping.stations,
                shaping.turnLimited, shaping.deviationLimited, shaping.requestedAlong,
                shaping.shortestAlong, shaping.meanAspect, shaping.largestTurnDegrees);
    CHECK(shareAfter >= 0.8);
    CHECK(shareAfter > shareBefore);
    CHECK(shaping.stations == rows.stations);
    CHECK(std::abs(shaping.requestedAlong - 15) < 0.2);
    // A cell of length 15 on a midline of radius 60 turns 14.3 degrees: under the default limit.
    CHECK(shaping.largestTurnDegrees <= 15.5);
    CHECK(shaping.shortestAlong > 5);

    // The straights: 3:1 rectangles with cross lines perpendicular to the flow.
    double aspectSum = 0;
    int straightCells = 0;
    for (int i = 0; i + 1 < rows.stations; ++i)
        for (int j = 0; j < rows.across; ++j) {
            if (!inStraight(rows.centroid(i, j)))
                continue;
            aspectSum += rows.aspect(i, j);
            ++straightCells;
            CHECK(rows.squareness(i, j) <= 3.0);
        }
    CHECK(straightCells > 40);
    const double straightAspect = aspectSum / straightCells;
    std::printf("  straights: %d cells, mean aspect %.3f\n", straightCells, straightAspect);
    CHECK(straightAspect >= 2.4 && straightAspect <= 3.1);
    for (int i = 0; i < rows.stations; ++i) {
        const Point2 mid = rows.midpoint(i);
        if (!inStraight(mid))
            continue;
        const Point2 cross = rows.at(i, rows.across) - rows.at(i, 0);
        const Point2 flow = mid.x() < -20 ? Point2(1, 0) : Point2(0, -1);
        CHECK(std::abs(degrees(cross, flow) - 90.0) <= 3.0);
    }
    // Bank ends are exact.
    CHECK(length(rows.at(0, 0), p.bankA.first()) == 0 || length(rows.at(0, 0), p.bankB.first()) == 0 ||
          length(rows.at(0, 0), p.bankA.last()) == 0 || length(rows.at(0, 0), p.bankB.last()) == 0);

    // Swapped or reversed banks describe the same corridor and give the same stations.
    for (int variant = 1; variant <= 3; ++variant) {
        BankPairPatch other = p;
        if (variant & 1)
            std::swap(other.bankA, other.bankB);
        if (variant & 2) {
            std::reverse(other.bankA.begin(), other.bankA.end());
            std::reverse(other.bankB.begin(), other.bankB.end());
        }
        BankPairShaping otherShaping;
        const PatchMesh otherMesh = makeBankPairPatch(other, &err, &otherShaping);
        if (!err.isEmpty())
            throw std::runtime_error("bend variant " + std::to_string(variant) + ": " + text(err));
        CHECK(validate(otherMesh).isEmpty());
        CHECK(otherShaping.stations == shaping.stations);
        CHECK(otherMesh.quads.size() == pm.quads.size());
        double otherWorst = 0;
        CHECK(squareShare(Rows(otherMesh, p.across), 10, &otherWorst) == shareAfter);
    }

    // A tighter turn limit binds in the bend: cells there shorten to 10 degrees of arc.
    BankPairPatch tight = p;
    tight.maximumTurnDegrees = 10;
    BankPairShaping tightShaping;
    const PatchMesh tightMesh = makeBankPairPatch(tight, &err, &tightShaping);
    if (!err.isEmpty())
        throw std::runtime_error("bend at 10 degrees: " + text(err));
    std::printf("  maximumTurnDegrees 10: %d stations, turn-limited %d, shortest %.2f, largest turn %.2f deg\n",
                tightShaping.stations, tightShaping.turnLimited, tightShaping.shortestAlong,
                tightShaping.largestTurnDegrees);
    CHECK(tightShaping.turnLimited > 0);
    CHECK(tightShaping.largestTurnDegrees <= 10.5);
    CHECK(tightShaping.stations > shaping.stations);
    CHECK(tightShaping.shortestAlong > 5);
}

// ---------------------------------------------------------------------------------------------
// 2. Banks converging from width 20 at x = 0 to width 10 at x = 300: cells follow the local width.
// ---------------------------------------------------------------------------------------------
static void varyingWidthFollowsLocalWidth()
{
    BankPairPatch p;
    for (int i = 0; i <= 30; ++i) {
        const double x = 10.0 * i, half = 10 - x / 60;
        p.bankA.append(Point2(x, half));
        p.bankB.append(Point2(x, -half));
    }
    p.across = 2;
    p.aspect = 3;
    Text err;
    BankPairShaping shaping;
    const PatchMesh pm = makeBankPairPatch(p, &err, &shaping);
    if (!err.isEmpty())
        throw std::runtime_error("varying width: " + text(err));
    CHECK(validate(pm).isEmpty());
    const Rows rows(pm, p.across);
    Vector<double> cells;
    for (int i = 0; i + 1 < rows.stations; ++i)
        cells.append(length(rows.midpoint(i), rows.midpoint(i + 1)));
    // Cells run from x = 0 to x = 300 or the reverse; compare by position, not by index.
    if (rows.midpoint(0).x() > rows.midpoint(rows.stations - 1).x())
        std::reverse(cells.begin(), cells.end());
    std::printf("varying width: %td cells, first %.2f (want 30), last %.2f (want 15), mean aspect %.2f\n",
                cells.size(), cells.first(), cells.last(), shaping.meanAspect);
    CHECK(std::abs(cells.first() - 30) <= 0.3 * 30);
    CHECK(std::abs(cells.last() - 15) <= 0.3 * 15);
    for (int i = 1; i < cells.size(); ++i)
        CHECK(cells[i] <= 1.1 * cells[i - 1]);
    CHECK(cells.first() > cells.last());
    CHECK(shaping.turnLimited == 0 && shaping.deviationLimited == 0);
}

// ---------------------------------------------------------------------------------------------
// 3. A wiggly bank: the deviation rule inserts stations until every bank vertex is near its chord.
// ---------------------------------------------------------------------------------------------
static void wigglyBankTriggersDeviationRule()
{
    BankPairPatch p;
    for (int i = 0; i <= 30; ++i)
        p.bankA.append(Point2(10.0 * i, 10));
    for (int i = 0; i <= 150; ++i) {
        const double x = 2.0 * i;
        p.bankB.append(Point2(x, -10 + 1.5 * std::sin(2 * pi * x / 40)));
    }
    p.across = 2;
    p.aspect = 3;
    p.bankDeviation = 0.5;
    Text err;
    BankPairShaping shaping;
    const PatchMesh pm = makeBankPairPatch(p, &err, &shaping);
    if (!err.isEmpty())
        throw std::runtime_error("wiggly: " + text(err));
    CHECK(validate(pm).isEmpty());
    const Rows rows(pm, p.across);
    std::printf("wiggly bank, deviation 0.5: %d stations, deviation-limited %d, shortest %.2f, largest turn %.2f deg\n",
                shaping.stations, shaping.deviationLimited, shaping.shortestAlong, shaping.largestTurnDegrees);
    CHECK(shaping.deviationLimited > 0);
    // The bank-B row is the one below the axis. Every input bank-B vertex lies within 0.5 of the
    // chord between the two stations that bracket it.
    const int rowB = rows.at(0, 0).y() < 0 ? 0 : rows.across;
    double worst = 0;
    for (const Point2 &v : p.bankB) {
        double best = std::numeric_limits<double>::infinity();
        for (int i = 0; i + 1 < rows.stations; ++i) {
            const Point2 c0 = rows.at(i, rowB), c1 = rows.at(i + 1, rowB);
            const double x0 = std::min(c0.x(), c1.x()), x1 = std::max(c0.x(), c1.x());
            if (v.x() < x0 - 1e-9 || v.x() > x1 + 1e-9)
                continue;
            const Point2 chord = c1 - c0, d = v - c0;
            const double u = std::clamp(Point2::dotProduct(d, chord) / Point2::dotProduct(chord, chord), 0.0, 1.0);
            const Point2 offset = d - chord * u;
            best = std::min(best, std::hypot(offset.x(), offset.y()));
        }
        CHECK(std::isfinite(best));
        worst = std::max(worst, best);
    }
    std::printf("  worst bank-B vertex deviation from its chord %.3f\n", worst);
    CHECK(worst <= 0.5 + 1e-9);

    BankPairPatch loose = p;
    loose.bankDeviation = 5;
    BankPairShaping looseShaping;
    const PatchMesh looseMesh = makeBankPairPatch(loose, &err, &looseShaping);
    if (!err.isEmpty())
        throw std::runtime_error("wiggly, deviation 5: " + text(err));
    std::printf("  deviation 5: %d stations, deviation-limited %d\n", looseShaping.stations, looseShaping.deviationLimited);
    CHECK(looseShaping.deviationLimited == 0);
    CHECK(looseShaping.stations < shaping.stations);
}

// ---------------------------------------------------------------------------------------------
// 4. aspect == 0 is the station-union rule, bit for bit (numbers recorded before this change).
// ---------------------------------------------------------------------------------------------
static void aspectZeroIsUnchanged()
{
    for (double along : {0.0, 7.0}) {
        BankPairPatch p;
        p.bankA = {{10, 30}, {90, 30}};
        p.bankB = {{10, 40}, {90, 42}};
        p.across = 3;
        p.along = along;
        Text err;
        BankPairShaping shaping;
        shaping.stations = 99;
        const PatchMesh pm = makeBankPairPatch(p, &err, &shaping);
        CHECK(err.isEmpty());
        CHECK(pm.xy.size() == (along == 0 ? 8 : 52));
        CHECK(pm.quads.size() == (along == 0 ? 3 : 36));
        CHECK(pm.boundarySegments.size() == (along == 0 ? 8 : 30));
        CHECK(pm.xy.first().x() == 10 && pm.xy.first().y() == 30);
        CHECK(pm.xy.last().x() == 90 && pm.xy.last().y() == 42);
        CHECK(pm.quads.first().v0 == 0 && pm.quads.first().v1 == 4 && pm.quads.first().v2 == 5 && pm.quads.first().v3 == 1);
        if (along == 0)
            CHECK(pm.quads.last().v0 == 2 && pm.quads.last().v1 == 6 && pm.quads.last().v2 == 7 && pm.quads.last().v3 == 3);
        else
            CHECK(pm.quads.last().v0 == 46 && pm.quads.last().v1 == 50 && pm.quads.last().v2 == 51 && pm.quads.last().v3 == 47);
        CHECK(shaping.stations == 0); // zero-filled for the station-union rule
    }
}

// ---------------------------------------------------------------------------------------------
// 5. Invalid shape fields are refused up front; the swept patch's aspect sets its spacing.
// ---------------------------------------------------------------------------------------------
static void invalidShapeFields()
{
    BankPairPatch p;
    p.bankA = {{10, 30}, {90, 30}};
    p.bankB = {{10, 40}, {90, 42}};
    p.across = 3;
    Text err;
    p.aspect = 9;
    CHECK(makeBankPairPatch(p, &err).xy.isEmpty() && contains(text(err), "aspect"));
    p.aspect = 3;
    p.along = 5;
    CHECK(makeBankPairPatch(p, &err).xy.isEmpty() && contains(text(err), "along"));
    p.along = 0;
    for (double turn : {0.0, 95.0}) {
        p.maximumTurnDegrees = turn;
        CHECK(makeBankPairPatch(p, &err).xy.isEmpty() && !err.isEmpty());
    }
    p.maximumTurnDegrees = 15;
    p.bankDeviation = -1;
    CHECK(makeBankPairPatch(p, &err).xy.isEmpty() && !err.isEmpty());
    p.bankDeviation = 0;
    // The valid request builds (the WebAssembly smoke test's banks at 3:1).
    const PatchMesh pm = makeBankPairPatch(p, &err);
    if (!err.isEmpty())
        throw std::runtime_error("smoke banks at aspect 3: " + text(err));
    CHECK(!pm.xy.isEmpty());

    SweptPatch s;
    s.centreline = {{0, 0}, {150, 0}};
    s.width = 10;
    s.across = 2;
    s.aspect = 3;
    s.along = 2;
    CHECK(contains(text(validate(s)), "along"));
    s.along = 0;
    CHECK(validate(s).isEmpty());
    const PatchMesh swept = makeSweptPatch(s, &err);
    CHECK(err.isEmpty());
    CHECK(swept.xy.size() == 11 * 3); // along = 3 × 10 / 2 = 15: ten cells after the first station
    CHECK(swept.quads.size() == 10 * 2);
    s.aspect = 9;
    CHECK(contains(text(validate(s)), "aspect"));
}

int main()
{
    try {
        bendAtAspectThree();
        varyingWidthFollowsLocalWidth();
        wigglyBankTriggersDeviationRule();
        aspectZeroIsUnchanged();
        invalidShapeFields();
    } catch (const std::exception &e) {
        std::cerr << "corridor shape checks failed: " << e.what() << "\n";
        return 1;
    }
    std::cout << "corridor shape checks passed\n";
    return 0;
}
