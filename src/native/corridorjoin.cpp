// SPDX-License-Identifier: Apache-2.0
// Side corridors whose quads run into the quads of the corridor they meet (corridorjoin.hpp).
#include "meshkit/corridorjoin.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace meshkit::plan
{
namespace
{
using Row = Vector<Point2>;

double cross(const Point2 &a, const Point2 &b) { return a.x() * b.y() - a.y() * b.x(); }
double dot(const Point2 &a, const Point2 &b) { return a.x() * b.x() + a.y() * b.y(); }
double norm(const Point2 &a) { return std::hypot(a.x(), a.y()); }
Point2 lerp(const Point2 &a, const Point2 &b, double f)
{
    return f <= 0 ? a : f >= 1 ? b : a + (b - a) * f;
}
Point2 unit(const Point2 &a)
{
    const double n = norm(a);
    return n > 0 ? a / n : Point2();
}
double segmentDistance(const Point2 &p, const Point2 &a, const Point2 &b)
{
    const Point2 d = b - a;
    const double square = dot(d, d);
    return norm(p - lerp(a, b, square > 0 ? dot(p - a, d) / square : 0));
}

/*! A corridor as rows of points; a place along it is a fractional row number. */
struct Corridor {
    Vector<Row> rows;
    bool alongFirst = true; ///< Cells list (i,j), (i+1,j), ... rather than (i,j), (i,j+1), ...
    Polygon outline;

    int across() const { return rows.first().size() - 1; }
    double last() const { return rows.size() - 1; }
    Point2 at(double s, int j) const
    {
        const int i = std::clamp(int(s), 0, int(rows.size()) - 2);
        return lerp(rows[i][j], rows[i + 1][j], s - i);
    }
    Point2 middle(double s) const { return (at(s, 0) + at(s, across())) * 0.5; }
    Row row(double s) const
    {
        Row out;
        for (int j = 0; j <= across(); ++j)
            out.append(at(s, j));
        return out;
    }
    double width(double s) const { return norm(at(s, across()) - at(s, 0)); }
    /// Length of the interval that holds place s, along the middle.
    double interval(double s) const
    {
        const int i = std::clamp(int(s), 0, int(rows.size()) - 2);
        return norm(middle(i + 1) - middle(i));
    }
    double length(double from, double to) const
    {
        double total = 0;
        for (double s = from; s < to;) {
            const double next = std::min(to, std::floor(s) + 1);
            total += norm(middle(next) - middle(s));
            s = next;
        }
        return total;
    }
    void trace()
    {
        outline = Polygon();
        for (int i = 0; i < rows.size(); ++i)
            outline.append(rows[i].first());
        for (int j = 1; j < across(); ++j)
            outline.append(rows.last()[j]);
        for (int i = int(rows.size()) - 1; i >= 0; --i)
            outline.append(rows[i].last());
        for (int j = across() - 1; j > 0; --j)
            outline.append(rows.first()[j]);
    }
    double edgeDistance(const Point2 &p) const
    {
        double best = std::numeric_limits<double>::infinity();
        for (int i = 0; i < outline.size(); ++i)
            best = std::min(best, segmentDistance(p, outline[i], outline[(i + 1) % outline.size()]));
        return best;
    }
    bool contains(const Point2 &p) const
    {
        bool inside = false;
        for (int i = 0, k = int(outline.size()) - 1; i < outline.size(); k = i++) {
            const Point2 &a = outline[i], &b = outline[k];
            if ((a.y() > p.y()) != (b.y() > p.y()) &&
                p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x())
                inside = !inside;
        }
        return inside;
    }
    /// Distance outside the corridor; 0 inside it.
    double gap(const Point2 &p) const { return contains(p) ? 0 : edgeDistance(p); }
    bool touches(double s, const Corridor &other) const
    {
        return other.contains(at(s, 0)) || other.contains(middle(s)) || other.contains(at(s, across()));
    }
};

/// Read a patch's rows back, checking that its cells are those of the row layout.
Text readRows(const PatchMesh &pm, int across, Corridor *out)
{
    if (across < 1)
        return Text("across must be at least 1.");
    if (!pm.lines.isEmpty())
        return Text("a patch with interior lines cannot be joined.");
    const std::int64_t per = std::int64_t(across) + 1, n = pm.xy.size();
    if (n < 2 * per || n % per != 0 || pm.quads.size() != (n / per - 1) * across)
        return Text("the patch is not stations x (across + 1) vertices.");
    const int stations = int(n / per);
    const auto id = [&](int i, int j) { return int(i * per + j); };
    out->alongFirst = pm.quads.first().v1 == id(1, 0);
    int k = 0;
    for (int i = 0; i + 1 < stations; ++i)
        for (int j = 0; j < across; ++j, ++k) {
            const auto &q = pm.quads[k];
            const int b = id(i + 1, j), d = id(i, j + 1);
            if (q.v0 != id(i, j) || q.v2 != id(i + 1, j + 1) || q.v1 != (out->alongFirst ? b : d) ||
                q.v3 != (out->alongFirst ? d : b))
                return Text("the patch's cells do not follow its rows.");
        }
    if (const Text bad = validate(pm); !bad.isEmpty())
        return bad;
    for (int i = 0; i < stations; ++i) {
        Row row;
        for (int j = 0; j <= across; ++j)
            row.append(pm.xy[id(i, j)]);
        out->rows.append(row);
    }
    out->trace();
    return {};
}

PatchMesh makePatch(const Vector<Row> &rows, const PatchMesh &like, bool alongFirst)
{
    PatchMesh pm;
    pm.tag = like.tag;
    pm.fitTerrain = like.fitTerrain;
    const int ns = rows.size(), na = rows.first().size() - 1;
    const auto id = [na](int i, int j) { return i * (na + 1) + j; };
    for (const Row &row : rows)
        pm.xy.append(row);
    for (int i = 0; i + 1 < ns; ++i)
        for (int j = 0; j < na; ++j) {
            MeshTriangle q;
            q.tag = like.tag;
            q.v0 = id(i, j);
            q.v1 = alongFirst ? id(i + 1, j) : id(i, j + 1);
            q.v2 = id(i + 1, j + 1);
            q.v3 = alongFirst ? id(i, j + 1) : id(i + 1, j);
            pm.quads.append(q);
        }
    for (int i = 0; i + 1 < ns; ++i)
        for (int j : {0, na})
            pm.boundarySegments.append(std::make_pair(id(i, j), id(i + 1, j)));
    for (int j = 0; j < na; ++j)
        for (int i : {0, ns - 1})
            pm.boundarySegments.append(std::make_pair(id(i, j), id(i, j + 1)));
    return pm;
}

/// Every cell between two rows convex, wound as \p alongFirst says, with no corner whose sine is
/// below \p sharpest.
bool sound(const Row &a, const Row &b, bool alongFirst, double sharpest)
{
    for (int j = 0; j + 1 < a.size(); ++j) {
        const Point2 c[4] = {a[j], b[j], b[j + 1], a[j + 1]};
        for (int k = 0; k < 4; ++k) {
            const Point2 u = c[k] - c[(k + 3) % 4], v = c[(k + 1) % 4] - c[k];
            const double turn = alongFirst ? cross(u, v) : -cross(u, v);
            if (!(turn > 0) || turn < sharpest * norm(u) * norm(v))
                return false;
        }
    }
    return true;
}
bool sound(const Vector<Row> &rows, bool alongFirst, double sharpest)
{
    for (int i = 0; i + 1 < rows.size(); ++i)
        if (!sound(rows[i], rows[i + 1], alongFirst, sharpest))
            return false;
    return true;
}

/*! Where a branch opens onto the main corridor. */
struct Mouth {
    int side = 0;              ///< Column of the main corridor: 0 or its across count.
    Vector<double> places;     ///< Along the main corridor, one per branch column, monotonic.
    double cut = 0;            ///< The branch's own rows stop here.
    bool bent = false;

    double first() const { return std::min(places.first(), places.last()); }
    double last() const { return std::max(places.first(), places.last()); }
};

/// Places along one side of the main corridor by arc length.
class Side
{
public:
    Side(const Corridor &main, int column)
    {
        lengths_.append(0);
        for (int i = 0; i + 1 < main.rows.size(); ++i)
            lengths_.append(lengths_.last() + norm(main.rows[i + 1][column] - main.rows[i][column]));
    }
    double length() const { return lengths_.last(); }
    double lengthAt(double place) const
    {
        const int i = std::clamp(int(place), 0, int(lengths_.size()) - 2);
        return lengths_[i] + (lengths_[i + 1] - lengths_[i]) * (place - i);
    }
    double placeAt(double length) const
    {
        const auto next = std::upper_bound(lengths_.begin() + 1, lengths_.end() - 1, length);
        const int i = int(next - lengths_.begin()) - 1;
        return i + (length - lengths_[i]) / (lengths_[i + 1] - lengths_[i]);
    }

private:
    Vector<double> lengths_;
};

/*! One branch, turned so that its last row is the one that meets the main corridor. */
struct Arm {
    Corridor corridor;
    bool turned = false; ///< Its rows run opposite to the given patch's.
    bool joined = false;
    Mouth mouth;
    double reach = 0;
    Text reason;

    /// The branch's rows from its cut to the main corridor's side.
    Vector<Row> turn(const Corridor &main, const Mouth &m) const
    {
        const Row here = corridor.row(m.cut);
        Row there;
        for (double place : m.places)
            there.append(main.at(place, m.side));
        double furthest = 0;
        for (int j = 0; j < here.size(); ++j)
            furthest = std::max(furthest, norm(there[j] - here[j]));
        // Cells about as long as the branch's own. (At least one, and no overflow of the count.)
        const double cells = std::ceil(furthest / corridor.interval(m.cut) - 0.05);
        int n = int(std::clamp(cells, 1.0, 1000.0));
        if (m.bent)
            n = std::max(n, 3);
        // Curves leave the last row the way the branch runs, and arrive halfway between that and
        // square to the main corridor's side.
        const Point2 u = unit(corridor.middle(m.cut) - corridor.middle(m.cut - 0.5));
        const Point2 along = unit(there.last() - there.first());
        Point2 square(-along.y(), along.x());
        if (dot(square, u) < 0)
            square = square * -1.0;
        const Point2 v = unit(u + square);
        Vector<Row> rows;
        rows.append(here);
        for (int i = 1; i < n; ++i) {
            const double f = double(i) / n, g = 1 - f;
            Row row;
            for (int j = 0; j < here.size(); ++j) {
                const Point2 &p = here[j], &q = there[j];
                const double d = norm(q - p) / 3;
                row.append(m.bent ? p * (g * g * g) + (p + u * d) * (3 * f * g * g) +
                                        (q - v * d) * (3 * f * f * g) + q * (f * f * f)
                                  : lerp(p, q, f));
            }
            rows.append(row);
        }
        rows.append(there);
        return rows;
    }
    /// The whole branch: its own rows up to the cut, then the turn.
    Vector<Row> rows(const Corridor &main, const Mouth &m) const
    {
        Vector<Row> out;
        for (int i = 0; i < m.cut; ++i)
            // A row just before the cut would leave a sliver of a cell.
            if (i == 0 || m.cut - i > 0.35)
                out.append(corridor.rows[i]);
        out.append(turn(main, m));
        return out;
    }
    /// Can the branch turn to this mouth, clear of the main corridor?
    bool fits(const Corridor &main, const Mouth &m, double sharpest) const
    {
        const Vector<Row> turned = turn(main, m);
        if (!sound(turned, corridor.alongFirst, sharpest))
            return false;
        const double slack = 0.02 * main.width(m.places.first());
        for (int i = 0; i + 1 < turned.size(); ++i)
            for (int j : {0, corridor.across()})
                for (int k = 1; k < 8; ++k) {
                    const Point2 p = lerp(turned[i][j], turned[i + 1][j], k / 8.0);
                    if (main.contains(p) && main.edgeDistance(p) > slack)
                        return false;
                }
        return validate(makePatch(rows(main, m), PatchMesh(), corridor.alongFirst)).isEmpty();
    }
};

/*! The main corridor's places: its own stations, with the mouths' in place of those they cover
 *  or crowd. False when that would move its sides too far. */
bool mainPlaces(const Corridor &main, const Vector<Mouth> &mouths, Vector<double> *out)
{
    Vector<double> fixed;
    for (const Mouth &m : mouths)
        fixed.append(m.places);
    std::sort(fixed.begin(), fixed.end());
    fixed.erase(std::unique(fixed.begin(), fixed.end()), fixed.end());
    out->clear();
    int next = 0;
    // Is station i close enough to the chord between its new neighbors to be left out?
    const auto spare = [&](int i, double before, double after) {
        const double most = 0.1 * main.width(i);
        for (int j : {0, main.across()})
            if (segmentDistance(main.rows[i][j], main.at(before, j), main.at(after, j)) > most)
                return false;
        return true;
    };
    for (int i = 0; i < main.rows.size(); ++i) {
        while (next < fixed.size() && fixed[next] < i)
            out->append(fixed[next++]);
        if (next < fixed.size() && fixed[next] == i)
            continue; // the joint's own place is this station
        bool inside = false;
        for (const Mouth &m : mouths)
            inside = inside || (m.first() < i && i < m.last());
        const bool end = i == 0 || i + 1 == main.rows.size();
        const bool crowded = (next > 0 && i - fixed[next - 1] < 0.35) ||
                             (next < fixed.size() && fixed[next] - i < 0.35);
        if (inside || (crowded && !end)) {
            const double before = out->last();
            const double after = next < fixed.size() ? std::min<double>(fixed[next], i + 1) : i + 1;
            if (spare(i, before, after))
                continue;
            if (inside)
                return false;
        }
        out->append(i);
    }
    return true;
}

/*! Places the joints one branch at a time, the widest first. */
class Joiner
{
public:
    Joiner(const Corridor &main, const CorridorJoinOptions &options)
        : main_(main), options_(options), sides_{Side(main, 0), Side(main, main.across())},
          sharpest_(std::sin(options.minimumAngleDegrees * pi / 180)),
          widest_(std::sin(options.widestMouthDegrees * pi / 180))
    {
    }

    void place(Vector<Arm> &arms, int index)
    {
        Arm &arm = arms[index];
        const Corridor &b = arm.corridor;
        const double tip = b.last();
        arm.reach = options_.reach > 0 ? options_.reach : b.width(tip);
        if (main_.gap(b.middle(tip)) > arm.reach) {
            arm.reason = Text("The branch ends %1 from the main corridor, further than its reach of %2.")
                             .arg(main_.gap(b.middle(tip)))
                             .arg(arm.reach);
            return;
        }
        // Back out of the main corridor, if it was drawn into it.
        double out = tip;
        while (out >= 1 && b.touches(out, main_))
            out -= 0.1;
        if (out < 1) {
            arm.reason = Text("The branch has no station of its own outside the main corridor.");
            return;
        }
        const double room = 3 * std::max(b.width(out), b.interval(out));
        Text nearest("The branch meets the main corridor at too sharp an angle, or too near its end.");
        // Corners near 50 degrees first, then down to the limit; straight rows before bent ones,
        // and as little of the branch given up as will do.
        for (const double limit : {std::max(0.75, sharpest_), sharpest_}) {
            for (double cut = out; cut >= 1 && b.length(cut, out) <= room; cut -= 0.25)
                for (Mouth &m : mouths(arm, cut))
                    for (const bool bent : {false, true}) {
                        m.bent = bent;
                        if (!arm.fits(main_, m, limit))
                            continue;
                        if (settle(arms, index, m, limit))
                            return;
                        nearest = Text("The branch has no room beside another joint, or the main "
                                       "corridor bends too sharply there.");
                    }
            if (sharpest_ >= 0.75)
                break;
        }
        arm.reason = nearest;
    }

private:
    /// Where the branch, cut at \p cut, could open: straight ahead, and at the nearest point.
    Vector<Mouth> mouths(const Arm &arm, double cut) const
    {
        const Corridor &b = arm.corridor;
        const Point2 p = b.middle(cut), u = unit(p - b.middle(cut - 0.5));
        const double w = b.width(cut), tip = b.last();
        Vector<Mouth> found;
        // Leave room for a cell between the last row and the side.
        const double clear = 0.3 * std::min(b.interval(cut), w);
        for (const Point2 &q : {b.at(cut, 0), p, b.at(cut, b.across())})
            if (main_.gap(q) < clear)
                return found;
        const double ahead = arm.reach + b.length(cut, tip);
        struct Spot {
            double distance = std::numeric_limits<double>::infinity();
            int side = 0;
            double place = 0;
        } hit, near;
        for (int side = 0; side < 2; ++side) {
            const int column = side ? main_.across() : 0;
            for (int i = 0; i + 1 < main_.rows.size(); ++i) {
                const Point2 &a = main_.rows[i][column], &c = main_.rows[i + 1][column];
                const Point2 d = c - a;
                const double f = std::clamp(dot(p - a, d) / dot(d, d), 0.0, 1.0);
                const double distance = norm(lerp(a, c, f) - p);
                if (distance < near.distance)
                    near = {distance, side, i + f};
                const double slant = cross(u, d);
                if (std::abs(slant) > 1e-12 * norm(d)) {
                    const double t = cross(a - p, d) / slant, g = cross(a - p, u) / slant;
                    if (t >= 0 && t < hit.distance && g >= 0 && g <= 1)
                        hit = {t, side, i + g};
                }
            }
        }
        for (const Spot &spot : {hit, near}) {
            const int column = spot.side ? main_.across() : 0;
            const Point2 way = unit(main_.at(spot.place, column) - p);
            if (!(spot.distance <= ahead) || dot(u, way) < 0.3)
                continue;
            const int i = std::clamp(int(spot.place), 0, int(main_.rows.size()) - 2);
            const Point2 along = unit(main_.rows[i + 1][column] - main_.rows[i][column]);
            const double half = 0.5 * w / std::max(std::abs(cross(way, along)), widest_);
            const Side &line = sides_[spot.side];
            const double at = line.lengthAt(spot.place);
            // Clear of the main corridor's ends by half a mouth.
            if (at < 2 * half || at > line.length() - 2 * half)
                continue;
            // Columns run from the one that comes first along the side to the one that comes last.
            const bool forward = dot(b.at(cut, b.across()) - b.at(cut, 0), along) > 0;
            Mouth m;
            m.side = column;
            m.cut = cut;
            for (int j = 0; j <= b.across(); ++j) {
                const double f = 2.0 * j / b.across() - 1;
                m.places.append(line.placeAt(at + (forward ? f : -f) * half));
            }
            found.append(m);
        }
        return found;
    }

    bool settle(Vector<Arm> &arms, int index, Mouth m, double limit)
    {
        int twin = -1;
        for (int k = 0; k < arms.size(); ++k) {
            if (!arms[k].joined)
                continue;
            const Mouth &o = arms[k].mouth;
            if (m.last() + 0.25 < o.first() || o.last() + 0.25 < m.first())
                continue;
            const double wide = std::max(m.last() - m.first(), o.last() - o.first());
            if (twin >= 0 || o.side == m.side || o.places.size() != m.places.size() ||
                std::max(std::abs(m.first() - o.first()), std::abs(m.last() - o.last())) > 0.5 * wide)
                return false;
            twin = k;
        }
        Mouth other;
        if (twin >= 0) {
            // Opposite one another: the main corridor's rows serve both.
            other = arms[twin].mouth;
            const int n = m.places.size();
            const bool same = (m.places.last() > m.places.first()) ==
                              (other.places.last() > other.places.first());
            for (int j = 0; j < n; ++j) {
                double &a = m.places[j], &b = other.places[same ? j : n - 1 - j];
                a = b = 0.5 * (a + b);
            }
            if (!arms[index].fits(main_, m, limit) || !arms[twin].fits(main_, other, sharpest_))
                return false;
        }
        Vector<Mouth> all;
        all.append(m);
        for (int k = 0; k < arms.size(); ++k)
            if (arms[k].joined)
                all.append(k == twin ? other : arms[k].mouth);
        for (int i = 0; i < all.size(); ++i)
            for (int k = 0; twin >= 0 && k < i; ++k)
                if (all[i].first() != all[k].first() && all[i].last() + 0.25 >= all[k].first() &&
                    all[k].last() + 0.25 >= all[i].first())
                    return false; // averaging moved the twin onto a third
        Vector<double> places;
        if (!mainPlaces(main_, all, &places))
            return false;
        // Rows the joints changed must be sound; the corridor's own cells are its builder's.
        for (int i = 0; i + 1 < places.size(); ++i) {
            const double a = places[i], c = places[i + 1];
            if ((a != std::floor(a) || c != a + 1) &&
                !sound(main_.row(a), main_.row(c), main_.alongFirst, sharpest_))
                return false;
        }
        if (twin >= 0)
            arms[twin].mouth = other;
        arms[index].mouth = m;
        arms[index].joined = true;
        return true;
    }

    const Corridor &main_;
    const CorridorJoinOptions &options_;
    Side sides_[2];
    double sharpest_, widest_;
};
} // namespace

CorridorJoinResult joinCorridors(const PatchMesh &main, int across,
                                 const Vector<CorridorBranch> &branches,
                                 const CorridorJoinOptions &options, Text *err)
{
    if (err)
        err->clear();
    const auto fail = [&](const Text &message) {
        if (err)
            *err = message;
        return CorridorJoinResult();
    };
    if (!std::isfinite(options.reach) || options.reach < 0)
        return fail(Text("Corridor join reach must be finite and nonnegative."));
    if (!(options.minimumAngleDegrees > 0 && options.minimumAngleDegrees < 90))
        return fail(Text("Corridor join minimum angle must be in (0, 90) degrees."));
    if (!(options.widestMouthDegrees > 0 && options.widestMouthDegrees <= 90))
        return fail(Text("Corridor join widest mouth angle must be in (0, 90] degrees."));
    Corridor street;
    if (const Text bad = readRows(main, across, &street); !bad.isEmpty())
        return fail(Text("Main corridor: %1").arg(bad));
    Vector<Arm> arms(branches.size());
    for (int k = 0; k < branches.size(); ++k) {
        if (const Text bad = readRows(branches[k].patch, branches[k].across, &arms[k].corridor);
            !bad.isEmpty())
            return fail(Text("Branch %1: ").arg(k) + bad);
        Corridor &b = arms[k].corridor;
        // (Two ends inside the main corridor tie at 0, and the last one joins.)
        if (street.gap(b.middle(0)) < street.gap(b.middle(b.last()))) {
            std::reverse(b.rows.begin(), b.rows.end());
            b.alongFirst = !b.alongFirst;
            arms[k].turned = true;
        }
    }
    Vector<int> order(arms.size());
    std::iota(order.begin(), order.end(), 0);
    const auto tipWidth = [&](int k) { return arms[k].corridor.width(arms[k].corridor.last()); };
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return tipWidth(a) > tipWidth(b); });
    Joiner joiner(street, options);
    for (int k : order)
        joiner.place(arms, k);

    CorridorJoinResult result;
    Vector<Mouth> mouths;
    for (const Arm &arm : arms)
        if (arm.joined)
            mouths.append(arm.mouth);
    Vector<double> places;
    if (!mainPlaces(street, mouths, &places))
        return fail(Text("The joints do not fit the main corridor together."));
    Vector<Row> rows;
    for (double s : places)
        rows.append(street.row(s));
    result.main = makePatch(rows, main, street.alongFirst);
    if (const Text bad = validate(result.main); !bad.isEmpty())
        return fail(Text("The joined main corridor is invalid: ") + bad);

    for (int k = 0; k < arms.size(); ++k) {
        const Arm &arm = arms[k];
        const Corridor &b = arm.corridor;
        CorridorJoint joint;
        joint.joined = arm.joined;
        joint.reason = arm.reason;
        if (!arm.joined) {
            result.branches.append(branches[k].patch);
            result.joints.append(joint);
            continue;
        }
        const Mouth &m = arm.mouth;
        Vector<Row> own = arm.rows(street, m);
        joint.bent = m.bent;
        const Point2 end = (own.last().first() + own.last().last()) * 0.5;
        joint.cutBack = b.length(m.cut, b.last());
        joint.extended =
            std::max(0.0, norm(end - b.middle(m.cut)) - joint.cutBack);
        bool alongFirst = b.alongFirst;
        int row = own.size() - 1;
        if (arm.turned) {
            std::reverse(own.begin(), own.end());
            alongFirst = !alongFirst;
            row = 0;
        }
        for (int j = 0; j <= b.across(); ++j) {
            const int station =
                int(std::lower_bound(places.begin(), places.end(), m.places[j]) - places.begin());
            joint.mainVertices.append(station * (across + 1) + m.side);
            joint.branchVertices.append(row * (b.across() + 1) + j);
        }
        result.branches.append(makePatch(own, branches[k].patch, alongFirst));
        result.joints.append(joint);
    }
    return result;
}

} // namespace meshkit::plan
