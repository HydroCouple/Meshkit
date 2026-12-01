// SPDX-License-Identifier: Apache-2.0
#include <emscripten/bind.h>
#include <meshkit/job.hpp>
#include <meshkit/raster.hpp>
#include <meshkit/terrainblocks.hpp>
#include <memory>
#include <meshkit/patch.hpp>
#include <meshkit/regions.hpp>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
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
    o.sizingRepairPasses = intOption(options, "sizingRepairPasses", o.sizingRepairPasses, 0, 3);
    if (has(options, "repairInsertions"))
        o.repairInsertions = static_cast<std::uint32_t>(integer(options["repairInsertions"], 0, 4294967295.0, "repairInsertions"));
    o.strictSizing = boolOption(options, "strictSizing", o.strictSizing);
    o.requireTerrainCertification = boolOption(options, "requireTerrainCertification", o.requireTerrainCertification);
    o.retainInputMapping = boolOption(options, "retainInputMapping", o.retainInputMapping);
    const auto order = stringOption(options, "coarseningOrder");
    if (order == "resolutionAware") o.coarseningOrder = meshkit::CoarseningOrder::ResolutionAware;
    else if (order == "legacyFlatness" || order.empty()) o.coarseningOrder = meshkit::CoarseningOrder::LegacyFlatness;
    else throw std::invalid_argument("Unknown coarseningOrder " + order);
    const auto cells = stringOption(options, "cells");
    if (cells == "automaticMixed") o.cells = meshkit::CellPlan::AutomaticMixed;
    else if (cells == "triangles" || cells.empty()) o.cells = meshkit::CellPlan::Triangles;
    else throw std::invalid_argument("Unknown cells plan " + cells);
    o.automaticBlocks = boolOption(options, "automaticBlocks", o.automaticBlocks);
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
        p.tag = stringOption(input, "tag");
        meshkit::plan::Text err;
        const auto patch = meshkit::plan::makeBankPairPatch(p, &err);
        if (!err.empty()) return failureObject(err);
        return patchObject(patch);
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
    out.set("belowMinimum", static_cast<double>(r.belowMinimum));
    out.set("edgeConflicts", static_cast<double>(r.edgeConflicts));
    out.set("sizeConflicts", static_cast<double>(r.sizeConflicts));
    out.set("transitionConflicts", static_cast<double>(r.transitionConflicts));
    out.set("terrainConflicts", static_cast<double>(r.terrainConflicts));
    out.set("terrainUnknown", static_cast<double>(r.terrainUnknown));
    out.set("largestAdjacentRatio", r.largestAdjacentRatio);
    out.set("largestTerrainRatio", r.largestTerrainRatio);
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
            q.tag = stringOption(r, "tag");
            request.quadRegions.push_back(std::move(q));
        }
    }
    if (has(input, "fixedPatches")) {
        const val patches = input["fixedPatches"];
        const auto n = boundedUnsigned(patches["length"], 100000);
        for (unsigned i = 0; i < n; ++i) request.fixedPatches.push_back(patchOf(patches[i]));
    }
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
    std::vector<meshkit::Index> triangles, quads, edges;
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
    for (const auto& edge : job.mesh.edges) {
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
}
