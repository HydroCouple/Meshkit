// SPDX-License-Identifier: Apache-2.0
// Quads running into quads where corridors meet (corridorjoin.hpp): square, slanted, short,
// overdrawn and four-way joints, the branches that can't be joined, and the joined patches
// through a whole job, where the triangles must conform to them.
#include "meshkit/corridorjoin.hpp"
#include "meshkit/job.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x))                                                                                  \
            throw std::runtime_error(std::string(#x) + ":" + std::to_string(__LINE__));            \
    } while (false)
using namespace meshkit;
using namespace meshkit::plan;

static bool contains(const std::string &s, const char *part) { return s.find(part) != std::string::npos; }

static PatchMesh swept(const Vector<Point2> &line, double width, int across, double along)
{
    SweptPatch p;
    p.centreline = line;
    p.width = width;
    p.across = across;
    p.along = along;
    Text err;
    const PatchMesh pm = makeSweptPatch(p, &err);
    if (!err.isEmpty())
        throw std::runtime_error("swept: " + err);
    return pm;
}
static CorridorBranch branch(const Vector<Point2> &line, double width = 12, int across = 2)
{
    CorridorBranch b;
    b.patch = swept(line, width, across, 15);
    b.across = across;
    return b;
}
/// The main corridor of most checks: 24 wide, 4 across, along y = 0 from x = 0 to 300.
static PatchMesh street() { return swept({{0, 0}, {300, 0}}, 24, 4, 20); }

/// Smallest corner of any cell, degrees.
static double smallestAngle(const PatchMesh &pm)
{
    double least = 180;
    for (const auto &q : pm.quads) {
        const Point2 c[4] = {pm.xy[q.v0], pm.xy[q.v1], pm.xy[q.v2], pm.xy[q.v3]};
        for (int k = 0; k < 4; ++k) {
            const Point2 u = c[(k + 3) % 4] - c[k], v = c[(k + 1) % 4] - c[k];
            least = std::min(least, std::atan2(std::abs(u.x() * v.y() - u.y() * v.x()),
                                               u.x() * v.x() + u.y() * v.y()) * 180 / pi);
        }
    }
    return least;
}

/// Join, and check what must hold for every result.
static CorridorJoinResult join(const PatchMesh &main, int across, const Vector<CorridorBranch> &branches,
                               const CorridorJoinOptions &options = {})
{
    Text err;
    const auto r = joinCorridors(main, across, branches, options, &err);
    if (!err.isEmpty())
        throw std::runtime_error("join: " + err);
    CHECK(validate(r.main).isEmpty());
    CHECK(smallestAngle(r.main) >= options.minimumAngleDegrees - 1e-6);
    CHECK(r.branches.size() == branches.size() && r.joints.size() == branches.size());
    for (int k = 0; k < r.branches.size(); ++k) {
        const auto &j = r.joints[k];
        CHECK(validate(r.branches[k]).isEmpty());
        CHECK(j.joined == j.reason.isEmpty());
        if (!j.joined) {
            CHECK(j.mainVertices.isEmpty());
            CHECK(r.branches[k].xy == branches[k].patch.xy);
            continue;
        }
        CHECK(smallestAngle(r.branches[k]) >= options.minimumAngleDegrees - 1e-6);
        CHECK(j.mainVertices.size() == branches[k].across + 1);
        CHECK(j.branchVertices.size() == j.mainVertices.size());
        for (int i = 0; i < j.mainVertices.size(); ++i) {
            // The same place to the last bit, on one side of the main corridor, on
            // consecutive stations.
            CHECK(r.main.xy[j.mainVertices[i]] == r.branches[k].xy[j.branchVertices[i]]);
            CHECK(j.mainVertices[i] % (across + 1) == (j.mainVertices[0] % (across + 1)));
            CHECK(i == 0 || std::abs(j.mainVertices[i] - j.mainVertices[i - 1]) == across + 1);
        }
    }
    return r;
}

/// Mesh the joined patches and check that they conform: every edge has at most two cells, and
/// every edge with one lies on the area's outline.
static JobReport mesh(const Vector<PatchMesh> &patches, double shift = 0)
{
    JobRequest r;
    r.points = {{shift - 80, shift - 200}, {shift + 380, shift - 200}, {shift + 380, shift + 200}, {shift - 80, shift + 200}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer, 0, 1, true}};
    r.options.cells = CellPlan::AutomaticMixed;
    r.options.maximumSize = 40;
    r.options.minimumTarget = 4;
    r.options.strictSizing = false;
    std::size_t quads = 0;
    for (const auto &pm : patches) {
        r.fixedPatches.push_back(pm);
        quads += pm.quads.size();
    }
    const auto result = runJob(r);
    if (!result.report.complete())
        throw std::runtime_error("job: " + result.report.code + ": " + result.report.message);
    CHECK(result.report.counts.quads == quads);
    std::map<std::pair<Index, Index>, int> edges;
    for (const auto &c : result.mesh.cells) {
        const int n = c.count;
        for (int k = 0; k < n; ++k)
            ++edges[std::minmax(c.vertices[k], c.vertices[(k + 1) % n])];
    }
    const auto onOutline = [&](Index i) {
        const auto &v = result.mesh.vertices[i];
        return v.x == shift - 80 || v.x == shift + 380 || v.y == shift - 200 || v.y == shift + 200;
    };
    for (const auto &e : edges)
        CHECK(e.second == 2 || (e.second == 1 && onOutline(e.first.first) && onOutline(e.first.second)));
    return result.report;
}
static Vector<PatchMesh> all(const CorridorJoinResult &r)
{
    Vector<PatchMesh> out = r.branches;
    out.append(r.main);
    return out;
}

static void squareJoint()
{
    // Stops 5 short, exactly touches, or is drawn right into the middle.
    for (double end : {17., 12., 0.}) {
        const auto r = join(street(), 4, {branch({{150, 150}, {150, end}})});
        CHECK(r.joints[0].joined);
        CHECK(!r.joints[0].bent);
        // The mouth is as wide as the branch, on the side y = 12.
        const auto &m = r.joints[0].mainVertices;
        CHECK(std::abs(r.main.xy[m.first()].y() - 12) < 1e-9);
        CHECK(std::abs(std::abs(r.main.xy[m.first()].x() - r.main.xy[m.last()].x()) - 12) < 1e-6);
        CHECK(end == 17. ? r.joints[0].extended > 4.9 : r.joints[0].extended < 1e-6);
        mesh(all(r));
    }
    // The direction of either corridor makes no difference to the joint's place.
    const auto down = join(street(), 4, {branch({{150, 150}, {150, 17}})});
    const auto up = join(swept({{300, 0}, {0, 0}}, 24, 4, 20), 4, {branch({{150, 17}, {150, 150}})});
    CHECK(up.joints[0].joined);
    CHECK(down.main.xy.size() == up.main.xy.size());
    CHECK(down.branches[0].xy.size() == up.branches[0].xy.size());
    mesh(all(up));
}

static void slantedJoints()
{
    // From square down to 35 degrees off the main corridor, from either way along it.
    for (int degrees = 90; degrees >= 35; degrees -= 5)
        for (int way : {1, -1}) {
            const double a = degrees * pi / 180;
            const Point2 out(way * std::cos(a), std::sin(a));
            const auto r = join(street(), 4, {branch({Point2(150, 12) + out * 150, Point2(150, 12)})});
            if (!r.joints[0].joined)
                throw std::runtime_error("slant " + std::to_string(degrees) + ": " + r.joints[0].reason);
            mesh(all(r));
        }
}

static void crossing()
{
    // Two branches a little out of line share one set of stations.
    const auto r = join(street(), 4, {branch({{150, 150}, {150, 12}}), branch({{154, -150}, {154, -12}})});
    CHECK(r.joints[0].joined && r.joints[1].joined);
    auto stations = [](const CorridorJoint &j) {
        std::vector<int> s;
        for (int v : j.mainVertices)
            s.push_back(v / 5);
        std::sort(s.begin(), s.end());
        return s;
    };
    CHECK(stations(r.joints[0]) == stations(r.joints[1]));
    mesh(all(r));
    // Well apart they have their own, and two on one side don't disturb one another.
    const auto t = join(street(), 4, {branch({{90, 150}, {90, 12}}), branch({{200, -150}, {200, -12}}),
                                      branch({{170, 150}, {170, 12}})});
    for (const auto &j : t.joints)
        CHECK(j.joined);
    mesh(all(t));
}

static void bendAndNetwork()
{
    // A winding main corridor from two banks, a branch, and a smaller one that joins the branch.
    BankPairPatch p;
    for (int i = 0; i <= 60; ++i) {
        const double x = 5. * i, y = 15 * std::sin(x / 45), slope = 15. / 45 * std::cos(x / 45);
        const Point2 n = Point2(-slope, 1) / std::hypot(slope, 1);
        p.bankA.append(Point2(x, y) + n * 10);
        p.bankB.append(Point2(x, y) - n * 10);
    }
    p.across = 4;
    p.aspect = 3;
    Text err;
    const PatchMesh river = makeBankPairPatch(p, &err);
    CHECK(err.isEmpty());
    const auto first = join(river, 4, {branch({{160, 170}, {130, 20}}, 12, 2)});
    CHECK(first.joints[0].joined);
    const auto second = join(first.branches[0], 2, {branch({{40, 100}, {135, 100}}, 6, 2)});
    CHECK(second.joints[0].joined);
    // The branch's end on the river is untouched, so all three still meet.
    for (int v : first.joints[0].branchVertices)
        CHECK(std::find(second.main.xy.begin(), second.main.xy.end(), first.branches[0].xy[v]) != second.main.xy.end());
    mesh({first.main, second.main, second.branches[0]});
}

static void leftAlone()
{
    const PatchMesh main = street();
    // Too far; along the main corridor; at its very end; heading away.
    const auto far = join(main, 4, {branch({{150, 150}, {150, 60}})});
    CHECK(!far.joints[0].joined && contains(far.joints[0].reason, "further than its reach"));
    CHECK(far.main.xy == main.xy); // and the main corridor is as given
    CHECK(!join(main, 4, {branch({{20, 24}, {280, 20}})}).joints[0].joined);
    CHECK(!join(main, 4, {branch({{2, 150}, {2, 14}})}).joints[0].joined);
    // A longer reach takes the first.
    CorridorJoinOptions options;
    options.reach = 50;
    const auto near = join(main, 4, {branch({{150, 150}, {150, 60}})}, options);
    CHECK(near.joints[0].joined && std::abs(near.joints[0].extended - 48) < 1);
    // Two on top of one another: the wider one is joined.
    const auto two = join(main, 4, {branch({{150, 150}, {150, 14}}, 8), branch({{152, 160}, {152, 14}}, 12)});
    CHECK(!two.joints[0].joined && two.joints[1].joined);
    CHECK(contains(two.joints[0].reason, "no room"));
    // Nothing to join.
    CHECK(join(main, 4, {}).main.xy == main.xy);
}

static void keepsPatchFields()
{
    PatchMesh main = street();
    main.tag = "main";
    main.fitTerrain = false;
    for (auto &q : main.quads)
        q.tag = "main";
    auto b = branch({{150, 150}, {150, 17}});
    b.patch.tag = "side";
    const auto r = join(main, 4, {b});
    CHECK(r.main.tag == "main" && !r.main.fitTerrain && r.main.quads.first().tag == "main");
    CHECK(r.branches[0].tag == "side" && r.branches[0].fitTerrain);
}

static void largeCoordinates()
{
    // State plane feet: the shared points stay identical and the job conforms.
    const double shift = 2500000;
    const Point2 s(shift, shift);
    const PatchMesh main = swept({s, s + Point2(300, 0)}, 24, 4, 20);
    const auto r = join(main, 4, {branch({s + Point2(230, 130), s + Point2(150, 12)})});
    CHECK(r.joints[0].joined);
    mesh(all(r), shift);
}

static void invalidInput()
{
    const auto error = [](const PatchMesh &main, int across, const Vector<CorridorBranch> &branches,
                          const CorridorJoinOptions &options = {}) {
        Text err;
        const auto r = joinCorridors(main, across, branches, options, &err);
        CHECK(!err.isEmpty() && r.main.xy.isEmpty() && r.branches.isEmpty());
        return std::string(err);
    };
    CHECK(contains(error(street(), 3, {}), "Main corridor"));
    CHECK(contains(error(street(), 0, {}), "across"));
    auto b = branch({{150, 150}, {150, 17}});
    b.across = 5;
    CHECK(contains(error(street(), 4, {b}), "Branch 0"));
    auto lined = street();
    lined.lines.append(PatchLine());
    CHECK(contains(error(lined, 4, {}), "interior lines"));
    CorridorJoinOptions options;
    options.minimumAngleDegrees = 90;
    CHECK(contains(error(street(), 4, {}, options), "minimum angle"));
    options = {};
    options.reach = -1;
    CHECK(contains(error(street(), 4, {}, options), "reach"));
}

int main()
{
    try {
        squareJoint();
        slantedJoints();
        crossing();
        bendAndNetwork();
        leftAlone();
        keepsPatchFields();
        largeCoordinates();
        invalidInput();
    } catch (const std::exception &e) {
        std::cerr << "corridor join checks failed: " << e.what() << "\n";
        return 1;
    }
    std::cout << "corridor join checks passed\n";
    return 0;
}
