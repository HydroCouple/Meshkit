// SPDX-License-Identifier: Apache-2.0
#include "meshkit/mesh.hpp"
#include "meshkit/cdt.hpp"
#include "operation.hpp"
#include <algorithm>
#include <limits>
#include <numeric>
#include <type_traits>
#include <unordered_set>
#include <utility>

namespace meshkit
{
OperationReport validateMesh(const Mesh &mesh, const Limits &limits,
                             const std::function<bool()> &cancelled)
{
    using namespace native_detail;
    OperationReport report;
    const auto start = std::chrono::steady_clock::now();
    try {
        Work work(limits, cancelled);
        if (mesh.vertices.size() > limits.maxVertices || mesh.cells.size() > limits.maxCells ||
            mesh.edges.size() > limits.maxEdges || mesh.vertices.size() >= missingIndex ||
            mesh.paths.size() > limits.maxEdges || mesh.aliases.size() > limits.maxVertices ||
            mesh.labels.size() > limits.maxMetadataBytes / 4)
            fail("count_limit", "Mesh counts exceed configured/index limits.",
                 RunStatus::ResourceLimit);
        if (!(mesh.metadata.horizontalMetresPerUnit > 0) ||
            !(mesh.metadata.verticalMetresPerUnit > 0) ||
            !std::isfinite(mesh.metadata.horizontalMetresPerUnit) ||
            !std::isfinite(mesh.metadata.verticalMetresPerUnit))
            fail("units", "Unit scales must be positive and finite.");
        std::uint64_t text = mesh.metadata.crs.size() + mesh.metadata.description.size();
        if (!utf8(mesh.metadata.crs) || !utf8(mesh.metadata.description))
            fail("utf8", "Metadata must be valid UTF-8.");
        std::unordered_set<std::int32_t> labels;
        for (const auto &label : mesh.labels) {
            work.tick();
            text += label.name.size();
            if (text > limits.maxMetadataBytes)
                fail("metadata_limit", "Metadata limit exceeded.", RunStatus::ResourceLimit);
            if (!labels.insert(label.id).second || !utf8(label.name))
                fail("label", "Invalid or duplicate label.");
        }
        if (text > limits.maxMetadataBytes)
            fail("metadata_limit", "Metadata limit exceeded.", RunStatus::ResourceLimit);
        auto ids = [&](const auto &values, std::size_t count) {
            if (values.empty())
                return;
            if (values.size() != count)
                fail("id_count", "External id count does not match geometry.");
            bool dense = true;
            for (std::size_t i = 0; i < count; ++i) {
                work.tick();
                dense = dense && values[i] == std::int64_t(i + 1);
            }
            if (dense)
                return;
            work.memory(count * 48);
            std::unordered_set<std::int64_t> seen;
            seen.reserve(count);
            for (auto id : values) {
                work.tick();
                if (!seen.insert(id).second)
                    fail("duplicate_id", "Duplicate external identifier.");
            }
        };
        ids(mesh.vertexIds, mesh.vertices.size());
        ids(mesh.cellIds, mesh.cells.size());
        ids(mesh.edgeIds, mesh.edges.size());
        if (!mesh.vertexMarkers.empty() && mesh.vertexMarkers.size() != mesh.vertices.size())
            fail("marker_count", "Vertex marker count mismatch.");
        for (const auto &p : mesh.vertices) {
            work.tick();
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
                fail("nonfinite_vertex", "Mesh vertex is not finite.");
        }
        auto validIndex = [&](Index id) {
            if (id >= mesh.vertices.size())
                fail("connectivity", "Connectivity index is out of range.");
        };
        for (const auto &cell : mesh.cells) {
            work.tick();
            if (cell.count != 3 && cell.count != 4)
                fail("cell_type", "Only triangles and quadrilaterals are supported.");
            Point2 p[4];
            for (int k = 0; k < cell.count; ++k) {
                validIndex(cell.vertices[k]);
                const auto &v = mesh.vertices[cell.vertices[k]];
                p[k] = {v.x, v.y};
            }
            for (int k = 0; k < cell.count; ++k) {
                const double turn = ConstrainedDelaunay::orientExact(p[k], p[(k + 1) % cell.count],
                                                                     p[(k + 2) % cell.count]);
                if (!(turn > 0) || !std::isfinite(turn))
                    fail(
                        "cell_geometry",
                        "Cell is clockwise, nonconvex, degenerate or numerically unrepresentable.");
            }
        }
        for (auto edge : mesh.edges) {
            work.tick();
            validIndex(edge.a);
            validIndex(edge.b);
            if (edge.a == edge.b)
                fail("edge_geometry", "Zero-length edge identity.");
        }
        std::uint64_t pathRecords = 0;
        for (const auto &path : mesh.paths) {
            work.tick();
            if (int(path.kind) > int(PathKind::Terrain))
                fail("path_kind", "Unknown path kind.");
            if (path.vertices.size() < 2)
                fail("path_geometry", "Path needs at least two vertices.");
            for (auto v : path.vertices) {
                work.tick();
                validIndex(v);
            }
            if (pathRecords > limits.maxEdges ||
                path.vertices.size() > limits.maxEdges - pathRecords)
                fail("path_limit", "Path connectivity exceeds the limit.",
                     RunStatus::ResourceLimit);
            pathRecords += path.vertices.size();
            if (pathRecords > limits.maxEdges)
                fail("path_limit", "Path connectivity exceeds the limit.",
                     RunStatus::ResourceLimit);
        }
        for (const auto &alias : mesh.aliases) {
            work.tick();
            validIndex(alias.vertex);
        }
        report.work = work.used;
        report.counts.vertices = mesh.vertices.size();
        report.counts.triangles = 0;
        report.counts.quads = 0;
        for (const auto &cell : mesh.cells)
            (cell.count == 4 ? report.counts.quads : report.counts.triangles)++;
        report.status = RunStatus::Complete;
        report.code = "valid";
        report.message = "Local mesh geometry and connectivity validated.";
    } catch (const Stop &e) {
        report.status = e.status;
        report.code = e.code;
        report.message = e.message;
    } catch (const std::bad_alloc &) {
        report.status = RunStatus::ResourceLimit;
        report.code = "allocation";
        report.message = "Insufficient memory.";
    } catch (const std::exception &e) {
        report.status = RunStatus::Failed;
        report.code = "exception";
        report.message = e.what();
    }
    report.seconds = seconds(start);
    return report;
}
namespace
{
// Hilbert distance of (x, y) on a 2^order grid: the rotate-and-reflect form of the desktop
// mesh::reorderMeshHilbert, so a quantized point gets the same key in both.
std::uint64_t hilbertKey(std::uint32_t order, std::uint32_t x, std::uint32_t y)
{
    std::uint64_t d = 0;
    for (std::uint32_t s = 1u << (order - 1); s > 0; s >>= 1) {
        const std::uint32_t rx = (x & s) ? 1 : 0;
        const std::uint32_t ry = (y & s) ? 1 : 0;
        d += std::uint64_t(s) * std::uint64_t(s) * std::uint64_t((3 * rx) ^ ry);
        if (ry == 0) {
            if (rx == 1) {
                x = s - 1 - x;
                y = s - 1 - y;
            }
            std::swap(x, y);
        }
    }
    return d;
}
} // namespace
void reorderHilbert(Mesh &mesh, std::vector<Index> *vertexOldToNew,
                    std::vector<Index> *cellOldToNew)
{
    const std::size_t nc = mesh.cells.size(), nv = mesh.vertices.size();
    if (nc == 0 || nv == 0) {
        if (vertexOldToNew) {
            vertexOldToNew->resize(nv);
            std::iota(vertexOldToNew->begin(), vertexOldToNew->end(), Index(0));
        }
        if (cellOldToNew) {
            cellOldToNew->resize(nc);
            std::iota(cellOldToNew->begin(), cellOldToNew->end(), Index(0));
        }
        return;
    }
    double x0 = std::numeric_limits<double>::max(), y0 = x0;
    double x1 = std::numeric_limits<double>::lowest(), y1 = x1;
    for (const auto &v : mesh.vertices) {
        x0 = std::min(x0, v.x);
        x1 = std::max(x1, v.x);
        y0 = std::min(y0, v.y);
        y1 = std::max(y1, v.y);
    }
    constexpr double maxQ = 65535;
    const double sx = x1 > x0 ? maxQ / (x1 - x0) : 0, sy = y1 > y0 ? maxQ / (y1 - y0) : 0;
    const auto &p = mesh.vertices;
    std::vector<std::uint64_t> key(nc);
    for (std::size_t c = 0; c < nc; ++c) {
        const auto &cell = mesh.cells[c];
        const auto &a = p[cell.vertices[0]], &b = p[cell.vertices[1]], &d = p[cell.vertices[2]];
        double cx = (a.x + b.x + d.x) / 3.0, cy = (a.y + b.y + d.y) / 3.0;
        if (cell.count == 4) {
            // Centroid of the two halves weighted by signed area: the quad's area centroid,
            // convex or not.
            const auto &e = p[cell.vertices[3]];
            const double w1 = (b.x - a.x) * (d.y - a.y) - (d.x - a.x) * (b.y - a.y);
            const double w2 = (d.x - a.x) * (e.y - a.y) - (e.x - a.x) * (d.y - a.y);
            if (w1 + w2 != 0) {
                cx = (w1 * cx + w2 * (a.x + d.x + e.x) / 3.0) / (w1 + w2);
                cy = (w1 * cy + w2 * (a.y + d.y + e.y) / 3.0) / (w1 + w2);
            } else {
                cx = (a.x + b.x + d.x + e.x) / 4.0;
                cy = (a.y + b.y + d.y + e.y) / 4.0;
            }
        }
        const auto qx = std::uint32_t(std::clamp((cx - x0) * sx, 0.0, maxQ));
        const auto qy = std::uint32_t(std::clamp((cy - y0) * sy, 0.0, maxQ));
        key[c] = hilbertKey(16, qx, qy);
    }
    std::vector<Index> order(nc);
    std::iota(order.begin(), order.end(), Index(0));
    std::stable_sort(order.begin(), order.end(), [&](Index l, Index r) {
        const bool ql = mesh.cells[l].count == 4, qr = mesh.cells[r].count == 4;
        if (ql != qr)
            return !ql;
        return key[l] < key[r];
    });
    std::vector<Index> cellMap(nc);
    std::vector<Cell> cells(nc);
    for (std::size_t i = 0; i < nc; ++i) {
        cellMap[order[i]] = Index(i);
        cells[i] = mesh.cells[order[i]];
    }
    std::vector<Index> vertexMap(nv, missingIndex);
    Index next = 0;
    for (const auto &cell : cells)
        for (int k = 0; k < cell.count; ++k)
            if (vertexMap[cell.vertices[k]] == missingIndex)
                vertexMap[cell.vertices[k]] = next++;
    for (auto &v : vertexMap)
        if (v == missingIndex)
            v = next++;
    for (auto &cell : cells)
        for (int k = 0; k < cell.count; ++k)
            cell.vertices[k] = vertexMap[cell.vertices[k]];
    auto permute = [](auto &items, const std::vector<Index> &map) {
        if (items.empty())
            return;
        std::remove_reference_t<decltype(items)> moved(items.size());
        for (std::size_t i = 0; i < items.size(); ++i)
            moved[map[i]] = std::move(items[i]);
        items = std::move(moved);
    };
    permute(mesh.vertices, vertexMap);
    permute(mesh.vertexIds, vertexMap);
    permute(mesh.vertexMarkers, vertexMap);
    permute(mesh.cellIds, cellMap);
    mesh.cells = std::move(cells);
    for (auto &edge : mesh.edges) {
        edge.a = vertexMap[edge.a];
        edge.b = vertexMap[edge.b];
    }
    for (auto &path : mesh.paths)
        for (auto &v : path.vertices)
            v = vertexMap[v];
    for (auto &alias : mesh.aliases)
        alias.vertex = vertexMap[alias.vertex];
    if (vertexOldToNew)
        *vertexOldToNew = std::move(vertexMap);
    if (cellOldToNew)
        *cellOldToNew = std::move(cellMap);
}
}
