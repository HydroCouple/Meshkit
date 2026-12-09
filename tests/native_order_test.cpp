// SPDX-License-Identifier: Apache-2.0
// reorderHilbert and JobOptions::hilbertOrder: a pure permutation that brings neighbors together.
#include "meshkit/job.hpp"
#include <algorithm>
#include <array>
#include <cstdlib>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x))                                                                                  \
            throw std::runtime_error(std::string(#x) + " at line " + std::to_string(__LINE__));   \
    } while (false)
using namespace meshkit;
namespace
{
using XY = std::pair<double, double>;
XY at(const Mesh &m, Index v)
{
    return {m.vertices[v].x, m.vertices[v].y};
}
// A cell as its sorted corner coordinates: the same in any vertex numbering.
std::vector<XY> corners(const Mesh &m, const Cell &c)
{
    std::vector<XY> xy;
    for (int k = 0; k < c.count; ++k)
        xy.push_back(at(m, c.vertices[k]));
    std::sort(xy.begin(), xy.end());
    return xy;
}
// Mean index distance of the cells on either side of each shared side.
double meanNeighborDistance(const Mesh &m)
{
    std::map<std::pair<Index, Index>, std::vector<Index>> sides;
    for (Index c = 0; c < m.cells.size(); ++c) {
        const auto &cell = m.cells[c];
        for (int k = 0; k < cell.count; ++k) {
            const Index a = cell.vertices[k], b = cell.vertices[(k + 1) % cell.count];
            sides[{std::min(a, b), std::max(a, b)}].push_back(c);
        }
    }
    double sum = 0;
    int n = 0;
    for (const auto &[side, cells] : sides)
        if (cells.size() == 2) {
            sum += std::abs(double(cells[0]) - double(cells[1]));
            ++n;
        }
    return n ? sum / n : 0;
}
// Two quads, two triangles and a third quad on a 3 x 3 lattice, plus vertex 9 that no cell uses.
Mesh lattice()
{
    Mesh m;
    for (int j = 0; j < 3; ++j)
        for (int i = 0; i < 3; ++i)
            m.vertices.push_back({double(i), double(j), double(i + j)});
    m.vertices.push_back({5, 5, 0});
    auto quad = [](Index a, Index b, Index c, Index d) {
        Cell cell;
        cell.vertices = {a, b, c, d};
        cell.count = 4;
        return cell;
    };
    auto tri = [](Index a, Index b, Index c) {
        Cell cell;
        cell.vertices = {a, b, c, 0};
        return cell;
    };
    m.cells = {quad(0, 1, 4, 3), tri(1, 2, 5), tri(1, 5, 4), quad(3, 4, 7, 6), quad(4, 5, 8, 7)};
    m.cells[3].region = 7;
    m.cellIds = {10, 20, 30, 40, 50};
    for (int v = 0; v < 10; ++v) {
        m.vertexIds.push_back(100 + v);
        m.vertexMarkers.push_back(v);
    }
    m.edges = {{0, 1, 3}, {8, 9, 4}};
    Path path;
    path.vertices = {0, 1, 2};
    path.kind = PathKind::Line;
    m.paths = {path};
    m.aliases = {{4, 999}};
    return m;
}
void reorderKeepsEveryAttribute()
{
    const Mesh before = lattice();
    Mesh after = before;
    std::vector<Index> vmap, cmap;
    reorderHilbert(after, &vmap, &cmap);
    CHECK(validateMesh(after).complete());
    CHECK(after.cells.size() == before.cells.size() && after.vertices.size() == before.vertices.size());
    CHECK(after.cells[0].count == 3 && after.cells[1].count == 3);
    CHECK(after.cells[2].count == 4 && after.cells[3].count == 4 && after.cells[4].count == 4);
    CHECK(vmap[9] == 9); // unused, so last
    for (Index c = 0; c < before.cells.size(); ++c) {
        const auto &moved = after.cells[cmap[c]];
        CHECK(corners(after, moved) == corners(before, before.cells[c]));
        CHECK(moved.region == before.cells[c].region && moved.count == before.cells[c].count);
        CHECK(after.cellIds[cmap[c]] == before.cellIds[c]);
        for (int k = 0; k < moved.count; ++k) // corner order kept
            CHECK(at(after, moved.vertices[k]) == at(before, before.cells[c].vertices[k]));
    }
    for (Index v = 0; v < before.vertices.size(); ++v) {
        CHECK(at(after, vmap[v]) == at(before, v));
        CHECK(after.vertexIds[vmap[v]] == before.vertexIds[v]);
        CHECK(after.vertexMarkers[vmap[v]] == before.vertexMarkers[v]);
    }
    for (std::size_t e = 0; e < before.edges.size(); ++e) {
        CHECK(at(after, after.edges[e].a) == at(before, before.edges[e].a));
        CHECK(at(after, after.edges[e].b) == at(before, before.edges[e].b));
        CHECK(after.edges[e].marker == before.edges[e].marker);
    }
    for (std::size_t k = 0; k < before.paths[0].vertices.size(); ++k)
        CHECK(at(after, after.paths[0].vertices[k]) == at(before, before.paths[0].vertices[k]));
    CHECK(at(after, after.aliases[0].vertex) == at(before, 4) && after.aliases[0].sourceId == 999);
    // An ordered mesh stays as it is.
    Mesh again = after;
    std::vector<Index> vmap2, cmap2;
    reorderHilbert(again, &vmap2, &cmap2);
    for (Index i = 0; i < vmap2.size(); ++i)
        CHECK(vmap2[i] == i);
    for (Index i = 0; i < cmap2.size(); ++i)
        CHECK(cmap2[i] == i);
}
JobRequest field()
{
    // A square with a hole and a constrained line: enough cells for the order to matter.
    JobRequest r;
    r.points = {{0, 0}, {100, 0}, {100, 100}, {0, 100}, {30, 30}, {50, 30},
                {50, 50}, {30, 50}, {60, 70}, {90, 80}};
    r.paths = {{{0, 1, 2, 3}, PathKind::Outer, 1, 1, true},
               {{4, 5, 6, 7}, PathKind::Hole, 2, 2, true},
               {{8, 9}, PathKind::Line, 3, 3, false}};
    r.options.maximumSize = 2.5;
    r.options.minimumAngleDegrees = 25;
    return r;
}
void jobDeliversThePermutedMesh()
{
    JobRequest r = field();
    r.options.hilbertOrder = false;
    const auto generated = runJob(r);
    r.options.hilbertOrder = true;
    const auto ordered = runJob(r);
    CHECK(generated.report.complete() && ordered.report.complete());
    CHECK(ordered.report.resolvedOptions.hilbertOrder);
    const Mesh &g = generated.mesh, &o = ordered.mesh;
    CHECK(validateMesh(o).complete());
    CHECK(g.cells.size() == o.cells.size() && g.vertices.size() == o.vertices.size());
    CHECK(g.edges.size() == o.edges.size() && g.paths.size() == o.paths.size());
    std::vector<std::vector<XY>> gc, oc;
    for (const auto &c : g.cells)
        gc.push_back(corners(g, c));
    for (const auto &c : o.cells)
        oc.push_back(corners(o, c));
    std::sort(gc.begin(), gc.end());
    std::sort(oc.begin(), oc.end());
    CHECK(gc == oc);
    CHECK(generated.inputVertexToOutput.size() == r.points.size());
    for (std::size_t i = 0; i < r.points.size(); ++i)
        CHECK(at(g, generated.inputVertexToOutput[i]) == at(o, ordered.inputVertexToOutput[i]));
    for (std::size_t e = 0; e < g.edges.size(); ++e)
        CHECK(at(g, g.edges[e].a) == at(o, o.edges[e].a) && at(g, g.edges[e].b) == at(o, o.edges[e].b));
    const double before = meanNeighborDistance(g), after = meanNeighborDistance(o);
    std::cout << o.cells.size() << " cells: mean neighbor index distance " << before << " -> "
              << after << '\n';
    CHECK(after < before);
}
} // namespace
int main()
{
    try {
        reorderKeepsEveryAttribute();
        jobDeliversThePermutedMesh();
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
