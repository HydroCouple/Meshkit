// SPDX-License-Identifier: Apache-2.0
#include <emscripten/bind.h>
#include <meshkit/constraintaudit.hpp>
#include <meshkit/job.hpp>
#include <meshkit/raster.hpp>
#include <meshkit/terrainblocks.hpp>
#include <meshkit/terrainlines.hpp>
#include <memory>
#include <meshkit/patch.hpp>
#include <meshkit/regions.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

namespace {
using emscripten::val;

template<typename T>
val copyArray(const std::vector<T>& values)
{
    return val(emscripten::typed_memory_view(values.size(), values.data())).call<val>("slice");
}

bool has(const val& object, const char* key)
{
    if (object.isUndefined() || object.isNull()) return false;
    const val v = object[key];
    return !v.isUndefined() && !v.isNull();
}

double integer(val value, double minimum, double maximum, const char* what)
{
    const auto n = value.as<double>();
    if (!std::isfinite(n) || n < minimum || n > maximum || std::floor(n) != n)
        throw std::invalid_argument(std::string("Invalid integer for ") + what);
    return n;
}

unsigned boundedUnsigned(val value, unsigned maximum)
{
    return static_cast<unsigned>(integer(value, 0, maximum, "mesh request"));
}

double finiteOption(const val& options, const char* key, double fallback)
{
    if (!has(options, key)) return fallback;
    const auto n = options[key].as<double>();
    if (!std::isfinite(n)) throw std::invalid_argument(std::string("Option ") + key + " must be finite");
    return n;
}

int intOption(const val& options, const char* key, int fallback, int minimum, int maximum)
{
    if (!has(options, key)) return fallback;
    return static_cast<int>(integer(options[key], minimum, maximum, key));
}

bool boolOption(const val& options, const char* key, bool fallback)
{
    return has(options, key) ? options[key].as<bool>() : fallback;
}

std::string stringOption(const val& options, const char* key)
{
    return has(options, key) ? options[key].as<std::string>() : std::string();
}

/// Meshing policy from `request.options`; every key is optional and the native job checks ranges.
void applyOptions(meshkit::JobOptions& o, const val& options)
{
    if (options.isUndefined() || options.isNull()) return;
    o.minimumTarget = finiteOption(options, "minimumTarget", o.minimumTarget);
    o.minimumEdge = finiteOption(options, "minimumEdge", o.minimumEdge);
    o.minimumAngleDegrees = finiteOption(options, "minimumAngleDegrees", o.minimumAngleDegrees);
    o.adjacentRatio = finiteOption(options, "adjacentRatio", o.adjacentRatio);
    o.flatElevation = finiteOption(options, "flatElevation", o.flatElevation);
    o.coarseningReferenceSize = finiteOption(options, "coarseningReferenceSize", o.coarseningReferenceSize);
    o.terrainTolerance = finiteOption(options, "terrainTolerance", o.terrainTolerance);
    o.latticeSpacing = finiteOption(options, "latticeSpacing", o.latticeSpacing);
    o.stripSizeScale = finiteOption(options, "stripSizeScale", o.stripSizeScale);
    o.stripAspect = finiteOption(options, "stripAspect", o.stripAspect);
    o.slopeMatchDegrees = finiteOption(options, "slopeMatchDegrees", o.slopeMatchDegrees);
    const auto stations = stringOption(options, "corridorStations");
    if (stations == "midline") o.corridorStations = meshkit::CorridorStations::Midline;
    else if (stations == "arcFraction" || stations.empty()) o.corridorStations = meshkit::CorridorStations::ArcFraction;
    else throw std::invalid_argument("Unknown corridorStations " + stations);
    o.minimumTerrainLineLength = finiteOption(options, "minimumTerrainLineLength", o.minimumTerrainLineLength);
    if (has(options, "terrainPolicy")) {
        // The desktop's tolerance rule: constant, or scaled with the footprint's target size.
        const val t = options["terrainPolicy"];
        const auto mode = stringOption(t, "mode");
        if (mode == "targetSize") o.terrainPolicy.mode = meshkit::TerrainToleranceMode::TargetSize;
        else if (mode == "constant" || mode.empty()) o.terrainPolicy.mode = meshkit::TerrainToleranceMode::Constant;
        else throw std::invalid_argument("Unknown terrainPolicy mode " + mode);
        o.terrainPolicy.referenceSize = finiteOption(t, "referenceSize", o.terrainPolicy.referenceSize);
        o.terrainPolicy.minimumTolerance = finiteOption(t, "minimumTolerance", o.terrainPolicy.minimumTolerance);
        o.terrainPolicy.maximumTolerance = finiteOption(t, "maximumTolerance", o.terrainPolicy.maximumTolerance);
    }
    o.smoothingPasses = intOption(options, "smoothingPasses", o.smoothingPasses, 0, 10);
    o.coarsenPasses = intOption(options, "coarsenPasses", o.coarsenPasses, 0, 10);
    o.shapePasses = intOption(options, "shapePasses", o.shapePasses, 0, 10);
    o.sizingRepairPasses = intOption(options, "sizingRepairPasses", o.sizingRepairPasses, 0, 3);
    if (has(options, "repairInsertions"))
        o.repairInsertions = static_cast<std::uint32_t>(integer(options["repairInsertions"], 0, 4294967295.0, "repairInsertions"));
    o.strictSizing = boolOption(options, "strictSizing", o.strictSizing);
    o.requireTerrainCertification = boolOption(options, "requireTerrainCertification", o.requireTerrainCertification);
    o.retainInputMapping = boolOption(options, "retainInputMapping", o.retainInputMapping);
    o.hilbertOrder = boolOption(options, "hilbertOrder", o.hilbertOrder);
    const auto order = stringOption(options, "coarseningOrder");
    if (order == "resolutionAware") o.coarseningOrder = meshkit::CoarseningOrder::ResolutionAware;
    else if (order == "legacyFlatness" || order.empty()) o.coarseningOrder = meshkit::CoarseningOrder::LegacyFlatness;
    else throw std::invalid_argument("Unknown coarseningOrder " + order);
    const auto cells = stringOption(options, "cells");
    if (cells == "automaticMixed") o.cells = meshkit::CellPlan::AutomaticMixed;
    else if (cells == "triangles" || cells.empty()) o.cells = meshkit::CellPlan::Triangles;
    else throw std::invalid_argument("Unknown cells plan " + cells);
    const auto routing = stringOption(options, "patchRouting");
    if (routing == "legacy") o.patchRouting = meshkit::PatchRouting::Legacy;
    else if (routing == "unified" || routing.empty()) o.patchRouting = meshkit::PatchRouting::Unified;
    else throw std::invalid_argument("Unknown patchRouting " + routing);
    o.automaticBlocks = boolOption(options, "automaticBlocks", o.automaticBlocks);
    o.quadsBetweenBreaklines = boolOption(options, "quadsBetweenBreaklines", o.quadsBetweenBreaklines);
    o.maximumAutomaticBlocks = intOption(options, "maximumAutomaticBlocks", o.maximumAutomaticBlocks, 1, 100000);
    if (has(options, "maximumPatchCells"))
        o.maximumPatchCells = static_cast<std::uint64_t>(integer(options["maximumPatchCells"], 1, 4000000, "maximumPatchCells"));
}

/// A flat XY array of at least `minimum` finite points.
std::vector<meshkit::Point2> pointsOf(const val& flat, unsigned minimum, const char* what)
{
    const auto m = boundedUnsigned(flat["length"], 400000);
    if (m % 2 || m < 2 * minimum)
        throw std::invalid_argument(std::string(what) + " needs " + std::to_string(minimum) + " or more XY pairs");
    std::vector<meshkit::Point2> out;
    out.reserve(m / 2);
    for (unsigned j = 0; j < m; j += 2) {
        const double x = flat[j].as<double>(), y = flat[j + 1].as<double>();
        if (!std::isfinite(x) || !std::isfinite(y)) throw std::invalid_argument(std::string(what) + " has a nonfinite coordinate");
        out.push_back({x, y});
    }
    return out;
}

/// A quad region's scheme by name ("auto" when absent).
meshkit::plan::QuadRegionMode quadRegionMode(const std::string& s)
{
    using M = meshkit::plan::QuadRegionMode;
    if (s.empty() || s == "auto") return M::Auto;
    if (s == "mapped") return M::Mapped;
    if (s == "submapped") return M::Submapped;
    if (s == "free") return M::Free;
    if (s == "trianglesOnly") return M::TrianglesOnly;
    throw std::invalid_argument("Unknown quad region mode " + s);
}

/// A quad patch for JS: local vertices (flat XY), quads (4 indices each), boundary segments (index pairs), tag.
val patchObject(const meshkit::plan::PatchMesh& p)
{
    std::vector<double> xy;
    std::vector<std::uint32_t> quads, boundary;
    for (const auto& q : p.xy) xy.insert(xy.end(), {q.x(), q.y()});
    for (const auto& c : p.quads)
        quads.insert(quads.end(), {std::uint32_t(c.v0), std::uint32_t(c.v1), std::uint32_t(c.v2), std::uint32_t(c.v3)});
    for (const auto& s : p.boundarySegments) boundary.insert(boundary.end(), {std::uint32_t(s.first), std::uint32_t(s.second)});
    val out = val::object();
    out.set("ok", true);
    out.set("xy", copyArray(xy));
    out.set("quads", copyArray(quads));
    out.set("boundary", copyArray(boundary));
    out.set("tag", std::string(p.tag));
    return out;
}

/// A fixed patch from JS (patchObject's shape); the native job validates it.
meshkit::plan::PatchMesh patchOf(const val& v)
{
    meshkit::plan::PatchMesh p;
    p.xy = pointsOf(v["xy"], 4, "A fixed patch");
    const auto n = static_cast<unsigned>(p.xy.size());
    const val quads = v["quads"], boundary = v["boundary"];
    const auto q = boundedUnsigned(quads["length"], 1600000), b = boundedUnsigned(boundary["length"], 1600000);
    if (q % 4 || !q) throw std::invalid_argument("A fixed patch needs quads of four vertex indices");
    if (b % 2 || b < 8) throw std::invalid_argument("A fixed patch needs boundary segments");
    for (unsigned i = 0; i < q; i += 4) {
        meshkit::plan::MeshTriangle c;
        c.v0 = int(boundedUnsigned(quads[i], n - 1));
        c.v1 = int(boundedUnsigned(quads[i + 1], n - 1));
        c.v2 = int(boundedUnsigned(quads[i + 2], n - 1));
        c.v3 = int(boundedUnsigned(quads[i + 3], n - 1));
        p.quads.push_back(c);
    }
    for (unsigned i = 0; i < b; i += 2)
        p.boundarySegments.push_back({int(boundedUnsigned(boundary[i], n - 1)), int(boundedUnsigned(boundary[i + 1], n - 1))});
    p.tag = stringOption(v, "tag");
    p.fitTerrain = boolOption(v, "fitTerrain", true);
    return p;
}

val failureObject(const std::string& message)
{
    val failure = val::object();
    failure.set("ok", false);
    failure.set("status", std::string("failed"));
    failure.set("message", message);
    return failure;
}

/// The desktop's swept corridor: a centerline offset ±width/2 and cut into `across` quads per station.
val sweptPatch(val input)
{
    try {
        meshkit::plan::SweptPatch p;
        p.centreline = pointsOf(input["centreline"], 2, "A corridor centerline");
        p.width = finiteOption(input, "width", 0);
        p.across = intOption(input, "across", 0, 1, 100000);
        p.along = finiteOption(input, "along", 0);
        p.aspect = finiteOption(input, "aspect", 0);
        p.tag = stringOption(input, "tag");
        if (const auto e = meshkit::plan::validate(p); !e.empty()) return failureObject(e);
        meshkit::plan::Text err;
        const auto patch = meshkit::plan::makeSweptPatch(p, &err);
        if (!err.empty()) return failureObject(err);
        return patchObject(patch);
    } catch (const std::exception& e) { return failureObject(e.what()); }
}

/// The desktop's bank-pair corridor: the quads between two bank polylines.
val bankPairPatch(val input)
{
    try {
        meshkit::plan::BankPairPatch p;
        p.bankA = pointsOf(input["bankA"], 2, "A corridor bank");
        p.bankB = pointsOf(input["bankB"], 2, "A corridor bank");
        p.across = intOption(input, "across", 0, 1, 100000);
        p.along = finiteOption(input, "along", 0);
        p.aspect = finiteOption(input, "aspect", 0);
        p.maximumTurnDegrees = finiteOption(input, "maximumTurnDegrees", p.maximumTurnDegrees);
        p.bankDeviation = finiteOption(input, "bankDeviation", 0);
        p.tag = stringOption(input, "tag");
        meshkit::plan::Text err;
        meshkit::plan::BankPairShaping shaping;
        const auto patch = meshkit::plan::makeBankPairPatch(p, &err, &shaping);
        if (!err.empty()) return failureObject(err);
        val out = patchObject(patch);
        val s = val::object();
        s.set("stations", shaping.stations);
        s.set("turnLimited", shaping.turnLimited);
        s.set("deviationLimited", shaping.deviationLimited);
        s.set("requestedAlong", shaping.requestedAlong);
        s.set("shortestAlong", shaping.shortestAlong);
        s.set("meanAspect", shaping.meanAspect);
        s.set("largestTurnDegrees", shaping.largestTurnDegrees);
        out.set("shaping", s);
        return out;
    } catch (const std::exception& e) { return failureObject(e.what()); }
}

template<typename T>
std::vector<T> perPoint(const val& input, const char* key, unsigned count, double minimum, double maximum, bool allowNaN)
{
    std::vector<T> out;
    if (!has(input, key)) return out;
    const val array = input[key];
    if (boundedUnsigned(array["length"], count) != count)
        throw std::invalid_argument(std::string(key) + " must have one entry per point");
    out.reserve(count);
    for (unsigned i = 0; i < count; ++i) {
        const auto n = array[i].as<double>();
        if (allowNaN && std::isnan(n)) { out.push_back(static_cast<T>(n)); continue; }
        if (!std::isfinite(n) || n < minimum || n > maximum)
            throw std::invalid_argument(std::string("Invalid value in ") + key);
        out.push_back(static_cast<T>(n));
    }
    return out;
}

val reportObject(const meshkit::JobReport& r)
{
    val out = val::object();
    out.set("algorithmVersion", r.algorithmVersion);
    out.set("constraintAuditPassed", r.constraintAuditPassed);
    out.set("constraintSegments", static_cast<double>(r.constraintSegments));
    out.set("plannedPatches", static_cast<double>(r.plannedPatches));
    out.set("planningRetries", static_cast<double>(r.planningRetries));
    out.set("inserted", static_cast<double>(r.inserted));
    out.set("removed", static_cast<double>(r.removed));
    out.set("latticeSeeds", static_cast<double>(r.latticeSeeds));
    out.set("stripsPlaced", static_cast<double>(r.stripsPlaced));
    out.set("stripsDropped", static_cast<double>(r.stripsDropped));
    out.set("breaklineStrips", static_cast<double>(r.breaklineStrips));
    out.set("breaklineStripsDropped", static_cast<double>(r.breaklineStripsDropped));
    out.set("openBlocksPlaced", static_cast<double>(r.openBlocksPlaced));
    out.set("openBlocksEmbedded", static_cast<double>(r.openBlocksEmbedded));
    out.set("openBlockQuads", static_cast<double>(r.openBlockQuads));
    out.set("terrainLines", static_cast<double>(r.terrainLines));
    out.set("terrainLinesKept", static_cast<double>(r.terrainLinesKept));
    out.set("terrainLinesDropped", static_cast<double>(r.terrainLinesDropped));
    out.set("belowMinimum", static_cast<double>(r.belowMinimum));
    out.set("edgeConflicts", static_cast<double>(r.edgeConflicts));
    out.set("sizeConflicts", static_cast<double>(r.sizeConflicts));
    out.set("transitionConflicts", static_cast<double>(r.transitionConflicts));
    out.set("terrainConflicts", static_cast<double>(r.terrainConflicts));
    out.set("terrainUnknown", static_cast<double>(r.terrainUnknown));
    out.set("terrainExempt", static_cast<double>(r.terrainExempt));
    val warnings = val::array();
    for (const auto& w : r.warnings) warnings.call<void>("push", w);
    out.set("warnings", warnings);
    out.set("largestAdjacentRatio", r.largestAdjacentRatio);
    out.set("largestTerrainRatio", r.largestTerrainRatio);
    out.set("largestQuadAspect", r.largestQuadAspect);
    out.set("largestQuadLengthRatio", r.largestQuadLengthRatio);
    out.set("nearEquilateralShare", r.nearEquilateralShare);
    out.set("medianSmallestAngle", r.medianSmallestAngle);
    out.set("nearRectangularShare", r.nearRectangularShare);
    out.set("largestCornerDeviation", r.largestCornerDeviation);
    out.set("slopeRejected", double(r.slopeRejected));
    out.set("slopeUnknown", double(r.slopeUnknown));
    out.set("shapeMoves", double(r.shapeMoves));
    out.set("largestSlopeDeviation", r.largestSlopeDeviation);
    out.set("slopeWithinShare", r.slopeWithinShare);
    val zones = val::array();
    for (const auto& z : r.zones) {
        val e = val::object();
        e.set("tag", z.tag);
        e.set("maximumSize", z.maximumSize);
        e.set("largestSize", z.largestSize);
        e.set("cells", static_cast<double>(z.cells));
        e.set("over", static_cast<double>(z.over));
        zones.call<void>("push", e);
    }
    out.set("zones", zones);
    out.set("sharedSides", static_cast<double>(r.sharedSides));
    val planning = val::array();
    for (const auto& d : r.planning) {
        using D = meshkit::plan::PatchDisposition;
        val e = val::object();
        e.set("source", std::string(d.source));
        e.set("reason", std::string(d.reason));
        e.set("region", d.region);
        e.set("required", d.required);
        e.set("disposition", std::string(d.disposition == D::Accepted ? "accepted" : d.disposition == D::Repaired ? "repaired" : d.disposition == D::RequiredFailure ? "requiredFailure" : "triangles"));
        e.set("cells", static_cast<double>(d.cells));
        e.set("repairRounds", d.repairRounds);
        planning.call<void>("push", e);
    }
    out.set("planning", planning);
    out.set("exampleCount", static_cast<double>(r.examples.size()));
    val resolved = val::object();
    const auto& o = r.resolvedOptions;
    resolved.set("maximumSize", o.maximumSize);
    resolved.set("minimumTarget", o.minimumTarget);
    resolved.set("minimumEdge", o.minimumEdge);
    resolved.set("minimumAngleDegrees", o.minimumAngleDegrees);
    resolved.set("adjacentRatio", o.adjacentRatio);
    resolved.set("smoothingPasses", o.smoothingPasses);
    resolved.set("coarsenPasses", o.coarsenPasses);
    resolved.set("sizingRepairPasses", o.sizingRepairPasses);
    resolved.set("strictSizing", o.strictSizing);
    resolved.set("terrainTolerance", o.terrainTolerance);
    resolved.set("latticeSpacing", o.latticeSpacing);
    resolved.set("slopeMatchDegrees", o.slopeMatchDegrees);
    resolved.set("shapePasses", o.shapePasses);
    resolved.set("terrainPolicy", std::string(o.terrainPolicy.mode == meshkit::TerrainToleranceMode::TargetSize ? "targetSize" : "constant"));
    out.set("resolvedOptions", resolved);
    return out;
}

/// A node grid {columns, rows, x, y (node 0, 0: minimum X and Y), dx, dy, heights (NaN unknown)}.
meshkit::RasterData rasterOf(const val& raster)
{
    meshkit::RasterData grid;
    grid.columns = boundedUnsigned(raster["columns"], 16384);
    grid.rows = boundedUnsigned(raster["rows"], 16384);
    const auto cells = grid.rows * grid.columns;
    if (cells > 16000000 || boundedUnsigned(raster["heights"]["length"], 16000000) != cells)
        throw std::invalid_argument("Raster dimensions and height count must agree");
    grid.origin = {raster["x"].as<double>(), raster["y"].as<double>()};
    grid.xSpacing = raster["dx"].as<double>();
    grid.ySpacing = raster["dy"].as<double>();
    grid.heights = emscripten::convertJSArrayToNumberVector<double>(raster["heights"]);
    return grid;
}

/// Polylines from an array of flat XY arrays (two or more pairs each).
std::vector<std::vector<meshkit::Point2>> linesOf(const val& lines, const char* what)
{
    std::vector<std::vector<meshkit::Point2>> out;
    const auto n = boundedUnsigned(lines["length"], 4000000);
    out.reserve(n);
    for (unsigned i = 0; i < n; ++i) out.push_back(pointsOf(lines[i], 2, what));
    return out;
}

/// Polylines as an array of flat XY Float64Arrays.
val linesObject(const std::vector<std::vector<meshkit::Point2>>& lines)
{
    val out = val::array();
    for (const auto& line : lines) {
        std::vector<double> xy;
        xy.reserve(2 * line.size());
        for (const auto& p : line) xy.insert(xy.end(), {p.x(), p.y()});
        out.call<void>("push", copyArray(xy));
    }
    return out;
}

/// The desktop's TerrainErrorField::sampleAt on a node grid (nodes are its pixel centers, rows
/// counted from the top as its north-up window): bilinear between nodes; the outer node's value
/// held up to one spacing beyond it (the outer half pixel and half a pixel past the extent); NaN
/// farther out or when any of the four supporting nodes, even one with zero weight, is unknown.
double sampleGrid(const meshkit::RasterData& g, double x, double y)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const int width = int(g.columns), height = int(g.rows);
    const double cf = (x - g.origin.x()) / g.xSpacing, rf = (height - 1) - (y - g.origin.y()) / g.ySpacing;
    if (!(cf >= -1 && rf >= -1 && cf < width && rf < height)) return nan;
    const double fc = std::floor(cf), fr = std::floor(rf);
    const int c0 = std::max(0, int(fc)), r0 = std::max(0, int(fr));
    const int c1 = std::min(c0 + 1, width - 1), r1 = std::min(r0 + 1, height - 1);
    const double dx = fc < 0 || c0 == c1 ? 0 : cf - fc, dy = fr < 0 || r0 == r1 ? 0 : rf - fr;
    double z[4];
    int i = 0;
    for (int r : {r0, r1})
        for (int c : {c0, c1}) z[i++] = g.heights[std::size_t(height - 1 - r) * width + c];
    for (double v : z)
        if (!std::isfinite(v)) return nan;
    return (z[0] * (1 - dx) + z[1] * dx) * (1 - dy) + (z[2] * (1 - dx) + z[3] * dx) * dy;
}

/// The desktop's terrain break-line detector on a node grid: {grid, tolerance, lowRatio?, minPixels?}.
val extractLines(val input)
{
    try {
        meshkit::TerrainLineOptions o;
        o.tolerance = finiteOption(input, "tolerance", 0);
        o.lowRatio = finiteOption(input, "lowRatio", o.lowRatio);
        o.minPixels = intOption(input, "minPixels", o.minPixels, 0, 1 << 30);
        std::vector<std::vector<meshkit::Point2>> lines;
        if (!meshkit::extractTerrainLines(rasterOf(input["grid"]), o, lines))
            return failureObject("Terrain lines need a valid grid and a positive tolerance");
        val out = val::object();
        out.set("ok", true);
        out.set("lines", linesObject(lines));
        return out;
    } catch (const std::exception& e) { return failureObject(e.what()); }
}

/// The desktop's break-line ranking, sampling the grid as its terrain reference: {lines, grid, offset, maxKeep}.
val rankLines(val input)
{
    try {
        const auto lines = linesOf(input["lines"], "A terrain line");
        const auto grid = rasterOf(input["grid"]);
        if (!grid.columns || !grid.rows || !std::isfinite(grid.origin.x()) || !std::isfinite(grid.origin.y()) ||
            !(grid.xSpacing > 0) || !(grid.ySpacing > 0) || !std::isfinite(grid.xSpacing) || !std::isfinite(grid.ySpacing))
            return failureObject("Ranking needs a grid with finite origin and positive spacing");
        const double offset = finiteOption(input, "offset", 0);
        const int maxKeep = intOption(input, "maxKeep", 0, 0, std::numeric_limits<int>::max());
        meshkit::TerrainLineRanking ranking;
        const auto kept = meshkit::rankTerrainLines(
            lines, [&grid](double x, double y) { return sampleGrid(grid, x, y); }, offset, maxKeep, &ranking);
        val out = val::object();
        out.set("ok", true);
        out.set("lines", linesObject(kept));
        out.set("kept", static_cast<double>(ranking.kept));
        out.set("smallestStep", ranking.smallestStep);
        return out;
    } catch (const std::exception& e) { return failureObject(e.what()); }
}

/// A string field, empty when absent; any other type is refused.
std::string textOf(const val& object, const char* key)
{
    if (!has(object, key)) return {};
    const val v = object[key];
    if (!v.isString()) throw std::invalid_argument(std::string(key) + " must be a string");
    return v.as<std::string>();
}

/// A feature's limits as the native ConstraintSimplificationPolicy: omitted fields keep its defaults and
/// simplifyConstraints checks the ranges.
meshkit::plan::ConstraintSimplificationPolicy simplificationPolicy(const val& p)
{
    using Mode = meshkit::plan::ConstraintSimplificationPolicy::Mode;
    meshkit::plan::ConstraintSimplificationPolicy o;
    const auto mode = textOf(p, "mode");
    if (mode == "simplify") o.mode = Mode::Simplify;
    else if (!mode.empty() && mode != "preserve") throw std::invalid_argument("Unknown simplification mode " + mode);
    o.maxDeviation = finiteOption(p, "maxDeviation", o.maxDeviation);
    o.maxZDeviation = finiteOption(p, "maxZDeviation", o.maxZDeviation);
    o.maxTurnDegrees = finiteOption(p, "maxTurnDegrees", o.maxTurnDegrees);
    o.maxAreaChangeFraction = finiteOption(p, "maxAreaChangeFraction", o.maxAreaChangeFraction);
    o.maxAreaChange = finiteOption(p, "maxAreaChange", o.maxAreaChange);
    o.minimumClearance = finiteOption(p, "minimumClearance", o.minimumClearance);
    return o;
}

/// A constraint feature's role by name ("line" when absent).
meshkit::plan::SimplificationFeature::Role constraintRole(const std::string& s)
{
    using R = meshkit::plan::SimplificationFeature::Role;
    if (s.empty() || s == "line") return R::Line;
    if (s == "domain") return R::Domain;
    if (s == "hole") return R::Hole;
    if (s == "protected") return R::Protected;
    throw std::invalid_argument("Unknown constraint role " + s);
}

val simplificationFailure(const std::string& error)
{
    val failure = val::object();
    failure.set("ok", false);
    failure.set("error", error);
    return failure;
}

/// The desktop's constraint preparation under its Preserve and Bounded geometry policies: one simplifyConstraints
/// pass over the whole graph with the protected points, then the independent auditConstraintSimplification of that
/// result with the same points. ok only when both pass, the only outcome the desktop meshes with.
val simplify(val input)
{
    namespace plan = meshkit::plan;
    try {
        if (!has(input, "features") || !input["features"].isArray()) return simplificationFailure("Simplification needs an array of features");
        const val list = input["features"];
        const auto count = boundedUnsigned(list["length"], 100000);
        plan::Vector<plan::SimplificationFeature> features;
        features.reserve(count);
        std::size_t vertices = 0;
        for (unsigned i = 0; i < count; ++i) {
            const val v = list[i];
            plan::SimplificationFeature f;
            f.id = textOf(v, "id");
            const std::string what = "Constraint feature " + (f.id.empty() ? std::to_string(i) : std::string(f.id));
            if (!has(v, "xy")) throw std::invalid_argument(what + " needs xy");
            f.xy = pointsOf(v["xy"], 2, what.c_str());
            if ((vertices += f.xy.size()) > 400000) throw std::invalid_argument("Constraint features exceed 400000 vertices");
            if (has(v, "z")) {
                const val z = v["z"];
                if (boundedUnsigned(z["length"], 200000) != f.xy.size())
                    throw std::invalid_argument(what + " needs one z per XY vertex");
                for (std::size_t j = 0; j < f.xy.size(); ++j) f.z.push_back(z[j].as<double>());
            }
            f.closed = boolOption(v, "closed", false);
            f.role = constraintRole(textOf(v, "role"));
            if (has(v, "policy")) f.policy = simplificationPolicy(v["policy"]);
            features.push_back(std::move(f));
        }
        plan::ConstraintSimplificationOptions options;
        if (has(input, "protectedPoints")) options.protectedPoints = pointsOf(input["protectedPoints"], 0, "Protected points");
        const auto result = plan::simplifyConstraints(features, options);
        if (!result.ok) return simplificationFailure(result.error);
        plan::ConstraintAuditOptions auditOptions;
        auditOptions.protectedPoints = options.protectedPoints;
        const auto audit = plan::auditConstraintSimplification(features, result, auditOptions);
        val report = val::object(), examples = val::array();
        report.set("ok", audit.ok);
        report.set("error", std::string(audit.error));
        for (const auto& e : audit.examples) {
            val example = val::object();
            example.set("featureId", std::string(e.featureId));
            example.set("segment", e.segment);
            example.set("message", std::string(e.message));
            examples.call<void>("push", example);
        }
        report.set("examples", examples);
        report.set("featuresChecked", static_cast<double>(audit.featuresChecked));
        report.set("segmentsChecked", static_cast<double>(audit.segmentsChecked));
        report.set("maximumXYDeviation", audit.maximumXYDeviation);
        report.set("maximumZDeviation", audit.maximumZDeviation);
        if (!audit.ok) {
            val out = simplificationFailure("Constraint preparation failed its independent audit: " + audit.error);
            out.set("audit", report);
            return out;
        }
        val out = val::object(), outFeatures = val::array(), changes = val::array();
        for (const auto& f : result.features) {
            std::vector<double> xy;
            xy.reserve(2 * f.xy.size());
            for (const auto& p : f.xy) xy.insert(xy.end(), {p.x(), p.y()});
            val feature = val::object();
            feature.set("id", std::string(f.id));
            feature.set("xy", copyArray(xy));
            if (!f.z.empty()) feature.set("z", copyArray(f.z));
            outFeatures.call<void>("push", feature);
        }
        for (const auto& c : result.changes) {
            val change = val::object();
            change.set("id", std::string(c.id));
            change.set("removed", static_cast<double>(c.removed));
            change.set("rolledBack", c.rolledBack);
            change.set("budgetRetained", c.budgetRetained);
            change.set("maxDeviation", c.maxDeviation);
            change.set("maxZDeviation", c.maxZDeviation);
            change.set("areaChange", c.areaChange);
            change.set("rejectedShortcuts", static_cast<double>(c.rejectedShortcuts));
            changes.call<void>("push", change);
        }
        out.set("ok", true);
        out.set("features", outFeatures);
        out.set("changes", changes);
        out.set("sharedSegments", static_cast<double>(result.sharedSegments));
        out.set("sharedChains", static_cast<double>(result.sharedChains));
        out.set("audit", report);
        return out;
    } catch (const std::exception& e) { return simplificationFailure(e.what()); }
}

val generate(val input)
{
    meshkit::JobRequest request;
    const val points = input["points"], paths = input["paths"];
    const auto length = boundedUnsigned(points["length"], 400000);
    if (length % 2) throw std::invalid_argument("Points must be XY pairs");
    const unsigned count = length / 2;
    for (unsigned i = 0; i < length; i += 2)
        request.points.push_back({points[i].as<double>(), points[i+1].as<double>()});
    const auto pathCount = boundedUnsigned(paths["length"], 200000);
    unsigned remaining = 400000;
    for (unsigned i = 0; i < pathCount; ++i) {
        const val source = paths[i], indices = source["vertices"];
        meshkit::Path path;
        path.kind = static_cast<meshkit::PathKind>(boundedUnsigned(source["kind"], 3));
        path.marker = has(source, "marker") ? source["marker"].as<int>() : 0;
        if (has(source, "closed")) path.closed = source["closed"].as<bool>();
        if (has(source, "stripWidth")) {
            request.stripWidths.resize(pathCount, 0);
            request.stripWidths[i] = finiteOption(source, "stripWidth", 0);
        }
        const auto n = boundedUnsigned(indices["length"], remaining);
        remaining -= n;
        for (unsigned j = 0; j < n; ++j)
            path.vertices.push_back(boundedUnsigned(indices[j], count));
        request.paths.push_back(std::move(path));
    }
    request.pointElevations = perPoint<double>(input, "pointElevations", count, -1e12, 1e12, true);
    request.pointIds = perPoint<std::int64_t>(input, "pointIds", count, 1, 9007199254740991.0, false);
    request.pointMarkers = perPoint<std::int32_t>(input, "pointMarkers", count, -2147483648.0, 2147483647.0, false);
    if (has(input, "labels")) {
        const val labels = input["labels"];
        const auto n = boundedUnsigned(labels["length"], 100000);
        for (unsigned i = 0; i < n; ++i) {
            meshkit::Label label;
            label.id = static_cast<std::int32_t>(integer(labels[i]["id"], -2147483648.0, 2147483647.0, "label id"));
            label.name = labels[i]["name"].as<std::string>();
            request.labels.push_back(std::move(label));
        }
    }
    if (has(input, "regions")) {
        const val regions = input["regions"];
        const auto n = boundedUnsigned(regions["length"], 100000);
        for (unsigned i = 0; i < n; ++i) {
            meshkit::RegionSeed seed;
            seed.point = {regions[i]["x"].as<double>(), regions[i]["y"].as<double>()};
            seed.region = static_cast<std::int32_t>(integer(regions[i]["region"], -2147483648.0, 2147483647.0, "region id"));
            request.regions.push_back(seed);
        }
    }
    if (has(input, "quadRegions")) {
        // Quad region policies: outline, holes, scheme, spacing cap and the region id (labels name it).
        const val regions = input["quadRegions"];
        const auto n = boundedUnsigned(regions["length"], 100000);
        for (unsigned i = 0; i < n; ++i) {
            const val r = regions[i];
            meshkit::plan::QuadRegion q;
            q.ring = meshkit::plan::Polygon(pointsOf(r["ring"], 3, "A quad region ring"));
            if (has(r, "holes")) {
                const val holes = r["holes"];
                const auto h = boundedUnsigned(holes["length"], 100000);
                for (unsigned k = 0; k < h; ++k) q.holes.push_back(meshkit::plan::Polygon(pointsOf(holes[k], 3, "A quad region hole")));
            }
            if (has(r, "attribute"))
                q.attribute = static_cast<std::int32_t>(integer(r["attribute"], -2147483648.0, 2147483647.0, "quad region attribute"));
            q.mode = quadRegionMode(stringOption(r, "mode"));
            q.requireMapped = boolOption(r, "requireMapped", false);
            q.isBackground = boolOption(r, "isBackground", false);
            q.spacing = finiteOption(r, "spacing", 0);
            q.hAlong = finiteOption(r, "hAlong", 0);
            q.hAcross = finiteOption(r, "hAcross", 0);
            q.mappedAlongAngleDeg = finiteOption(r, "alongAngleDegrees", 0);
            q.directionalSpacing = q.hAlong > 0 || q.hAcross > 0;
            q.aspectMax = finiteOption(r, "aspectMax", -1);
            if (has(r, "corners")) {
                const val corners = r["corners"];
                const auto c = boundedUnsigned(corners["length"], 4);
                if (c != 4) throw std::invalid_argument("Quad region corners need four ring vertex indices");
                for (unsigned k = 0; k < 4; ++k) q.corners.push_back(int(boundedUnsigned(corners[k], 4000000)));
            }
            q.tag = stringOption(r, "tag");
            q.fitTerrain = boolOption(r, "fitTerrain", true);
            request.quadRegions.push_back(std::move(q));
        }
    }
    if (has(input, "fixedPatches")) {
        const val patches = input["fixedPatches"];
        const auto n = boundedUnsigned(patches["length"], 100000);
        for (unsigned i = 0; i < n; ++i) request.fixedPatches.push_back(patchOf(patches[i]));
    }
    if (has(input, "sizeZones")) {
        // Size zones: a polygon (flat XY) with holes and the largest nominal cell size inside.
        const val zones = input["sizeZones"];
        const auto n = boundedUnsigned(zones["length"], 100000);
        for (unsigned i = 0; i < n; ++i) {
            const val z = zones[i];
            meshkit::SizeZone zone;
            zone.ring = meshkit::plan::Polygon(pointsOf(z["ring"], 3, "A size zone ring"));
            if (has(z, "holes")) {
                const val holes = z["holes"];
                const auto h = boundedUnsigned(holes["length"], 100000);
                for (unsigned k = 0; k < h; ++k) zone.holes.push_back(meshkit::plan::Polygon(pointsOf(holes[k], 3, "A size zone hole")));
            }
            zone.maximumSize = finiteOption(z, "maximumSize", 0);
            zone.tag = stringOption(z, "tag");
            request.sizeZones.push_back(std::move(zone));
        }
    }
    // Terrain break lines (extractTerrainLines / rankTerrainLines): the job keeps what clears the
    // other constraints as alignment-only edges.
    if (has(input, "terrainLines")) request.terrainLines = linesOf(input["terrainLines"], "A terrain line");
    if (has(input, "metadata")) {
        const val m = input["metadata"];
        request.metadata.horizontalMetresPerUnit = finiteOption(m, "horizontalMetresPerUnit", 1);
        request.metadata.verticalMetresPerUnit = finiteOption(m, "verticalMetresPerUnit", 1);
        request.metadata.crs = stringOption(m, "crs");
        request.metadata.description = stringOption(m, "description");
    }
    if (has(input, "sizeField")) {
        // Graded size field built from the request's lines, region rings and marked points (the job
        // forces footprint bounds; `features: false` leaves the lines and points out), with the
        // desktop's Legacy terrain block sizes as its terrain term when `terrainBlocks` is given.
        const val f = input["sizeField"];
        meshkit::plan::SizeFieldOptions s;
        request.sizeFieldFeatures = boolOption(f, "features", true);
        if (has(f, "terrainBlocks")) {
            const val t = f["terrainBlocks"];
            meshkit::TerrainBlockOptions o;
            o.tolerance = finiteOption(t, "tolerance", 0);
            o.outputLevel = intOption(t, "outputLevel", o.outputLevel, 1, 6);
            o.maximumLevel = intOption(t, "maximumLevel", o.maximumLevel, 1, 24);
            const double scale = finiteOption(t, "scale", 1);
            auto blocks = std::make_shared<meshkit::TerrainBlockSizes>();
            if (!(scale > 0) || !blocks->build(rasterOf(t), o))
                throw std::invalid_argument("Terrain block sizes need a positive tolerance and scale and a valid grid");
            s.terrainSizeAt = [blocks, scale](double x, double y) { return blocks->sizeAt(x, y) * scale; };
        }
        s.nearSize = finiteOption(f, "nearSize", 0);
        s.gradation = finiteOption(f, "gradation", s.gradation);
        s.areaFloor = finiteOption(f, "areaFloor", 0);
        s.maxSize = finiteOption(f, "maxSize", 0);
        if (has(f, "maxGridCells"))
            s.maxGridCells = static_cast<std::int64_t>(integer(f["maxGridCells"], 1, 16000000, "sizeField maxGridCells"));
        if (has(f, "regions")) {
            const val regions = f["regions"];
            const auto n = boundedUnsigned(regions["length"], 100000);
            for (unsigned i = 0; i < n; ++i) {
                meshkit::plan::SizeFieldOptions::Region region;
                const val ring = regions[i]["ring"];
                const auto m = boundedUnsigned(ring["length"], 400000);
                if (m % 2 || m < 6) throw std::invalid_argument("A size-field region ring needs three or more XY pairs");
                for (unsigned j = 0; j < m; j += 2)
                    region.ring.push_back({ring[j].as<double>(), ring[j + 1].as<double>()});
                region.h = finiteOption(regions[i], "h", 0);
                s.regions.push_back(std::move(region));
            }
        }
        request.sizeField = std::move(s);
    }
    request.options.maximumSize = input["maximumSize"].as<double>();
    applyOptions(request.options, input["options"]);
    const val limits = input["limits"];
    request.options.limits.maxCells = has(limits, "maxCells") ? boundedUnsigned(limits["maxCells"], 4000000) : 200000;
    request.options.limits.maxVertices = has(limits, "maxVertices") ? boundedUnsigned(limits["maxVertices"], 4000000) : 200000;
    request.options.limits.maxWorkspaceBytes =
        std::uint64_t(has(limits, "maxWorkspaceMB") ? boundedUnsigned(limits["maxWorkspaceMB"], 2048) : 256u) << 20;

    meshkit::Providers providers;
    if (has(input, "raster"))
        providers = meshkit::RasterSurface(rasterOf(input["raster"])).providers();
    const auto job = meshkit::runJob(request, providers);
    val out = val::object();
    out.set("ok", job.report.complete());
    out.set("status", std::string(meshkit::statusName(job.report.status)));
    out.set("code", job.report.code);
    out.set("message", job.report.message);
    out.set("constraintAuditPassed", job.report.constraintAuditPassed);
    out.set("schemaVersion", job.report.schemaVersion);
    out.set("report", reportObject(job.report));
    if (!job.report.complete()) return out;
    std::vector<double> xyz, vertexIds;
    std::vector<meshkit::Index> triangles, quads, edges, terrainEdges;
    std::vector<std::int32_t> markers, triangleRegion, quadRegion;
    for (const auto& p : job.mesh.vertices) xyz.insert(xyz.end(), {p.x, p.y, p.z});
    for (const auto& c : job.mesh.cells) {
        if (c.count == 4) {
            quads.insert(quads.end(), c.vertices.begin(), c.vertices.begin() + 4);
            quadRegion.push_back(c.region);
        } else {
            triangles.insert(triangles.end(), c.vertices.begin(), c.vertices.begin() + 3);
            triangleRegion.push_back(c.region);
        }
    }
    // Terrain lines' edges come apart, as the desktop leaves them out of its boundary edges:
    // edgeVertices stay the region barriers and boundary edges.
    auto key = [](meshkit::Index a, meshkit::Index b) {
        return std::uint64_t(std::min(a, b)) << 32 | std::max(a, b);
    };
    std::unordered_set<std::uint64_t> terrainKeys;
    for (const auto& path : job.mesh.paths)
        if (path.kind == meshkit::PathKind::Terrain)
            for (std::size_t k = 0; k + 1 < path.vertices.size() + (path.closed ? 1 : 0); ++k)
                terrainKeys.insert(key(path.vertices[k], path.vertices[(k + 1) % path.vertices.size()]));
    for (const auto& edge : job.mesh.edges) {
        if (terrainKeys.count(key(edge.a, edge.b))) {
            terrainEdges.insert(terrainEdges.end(), {edge.a, edge.b});
            continue;
        }
        edges.insert(edges.end(), {edge.a, edge.b});
        markers.push_back(edge.marker);
    }
    for (const auto id : job.mesh.vertexIds) vertexIds.push_back(static_cast<double>(id));
    out.set("xyz", copyArray(xyz));
    out.set("triangles", copyArray(triangles));
    out.set("triangleRegion", copyArray(triangleRegion));
    out.set("quads", copyArray(quads));
    out.set("quadRegion", copyArray(quadRegion));
    out.set("edgeVertices", copyArray(edges));
    out.set("edgeMarkers", copyArray(markers));
    out.set("terrainEdgeVertices", copyArray(terrainEdges));
    out.set("vertexMarkers", copyArray(job.mesh.vertexMarkers));
    out.set("vertexIds", copyArray(vertexIds));
    out.set("sourceVertex", copyArray(job.inputVertexToOutput));
    val labels = val::array();
    for (const auto& label : job.mesh.labels) {
        val entry = val::object();
        entry.set("id", label.id);
        entry.set("name", label.name);
        labels.call<void>("push", entry);
    }
    out.set("labels", labels);
    val metadata = val::object();
    metadata.set("horizontalMetresPerUnit", job.mesh.metadata.horizontalMetresPerUnit);
    metadata.set("verticalMetresPerUnit", job.mesh.metadata.verticalMetresPerUnit);
    metadata.set("crs", job.mesh.metadata.crs);
    metadata.set("description", job.mesh.metadata.description);
    out.set("metadata", metadata);
    return out;
}

val run(val input)
{
    try { return generate(input); }
    catch (const std::exception& e) { return failureObject(e.what()); }
}
}
EMSCRIPTEN_BINDINGS(meshkit_browser)
{
    emscripten::function("runJob", &run);
    emscripten::function("makeSweptPatch", &sweptPatch);
    emscripten::function("makeBankPairPatch", &bankPairPatch);
    emscripten::function("extractTerrainLines", &extractLines);
    emscripten::function("rankTerrainLines", &rankLines);
    emscripten::function("simplifyConstraints", &simplify);
}
