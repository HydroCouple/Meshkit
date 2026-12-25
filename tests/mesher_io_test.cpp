// SPDX-License-Identifier: Apache-2.0
#include "mesh/inpmeshreader.h"
#include "mesh/inpmeshwriter.h"
#include "mesh/meshgenerator.h"
#include "mesh/sms2dmreader.h"
#include <QCoreApplication>
#include <QFile>
#include <QTemporaryDir>
#include <cmath>
#include <cstdlib>
#include <iostream>

static void require(bool condition, const char *message)
{
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(1);
    }
}

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    mesh::MeshGenerator generator;
    generator.setDomain(QPolygonF{{0, 0}, {20, 0}, {20, 20}, {0, 20}, {0, 0}});
    mesh::GenerationOptions options;
    options.maxArea = 4.0;
    generator.setOptions(options);
    const auto generated = generator.generate();
    require(generated.ok, qPrintable(generated.errorMsg));
    require(generated.triangles.size() > 10, "independent mesher must refine the domain");
    require(!generated.boundaryEdges.empty(), "domain constraints must be retained");

    // Sparse IDs, mixed connectivity and material tags exercise the standalone
    // codec surface without any application/engine or GDAL dependency.
    const auto original = mesh::Sms2dmReader::parse(
        QStringLiteral("MESH2D\nND 10 0 0 1\nND 20 2 0 2\nND 30 2 2 3\nND 40 0 2 4\n"
                       "ND 50 4 0 5\nE3T 7 20 50 30 3\nE4Q 8 10 20 30 40 4\n"));
    require(original.ok, qPrintable(original.errorMsg));
    require(original.vertices.size() == 5 && original.triangles.size() == 2,
            "mixed SMS mesh must preserve node/cell counts");
    require(original.triangles[0].v3 < 0 && original.triangles[1].v3 >= 0,
            "triangles and quadrilaterals must retain their cell types");
    QTemporaryDir dir;
    require(dir.isValid(), "temporary test directory required");
    const auto path = dir.filePath("roundtrip.2dm");
    QFile file(path);
    require(file.open(QIODevice::WriteOnly), "roundtrip file must open");
    mesh::InpMeshWriter::UnitInfo units;
    units.linearUnitName = "SI (m)";
    const auto text = mesh::InpMeshWriter::buildSectionText(original, {}, .035, units).toUtf8();
    require(file.write(text) == text.size(), "complete mesh text must be written");
    file.close();
    const auto read = mesh::InpMeshReader::read(path);
    require(read.hasMesh && read.errorMsg.isEmpty(), qPrintable(read.errorMsg));
    require(read.mesh.vertices.size() == original.vertices.size() &&
                read.mesh.triangles.size() == original.triangles.size(),
            "roundtrip counts must match");
    require(mesh::unitsHeaderIsSI(read.unitsHeader), "unit metadata must survive the roundtrip");
    for (int i = 0; i < original.vertices.size(); ++i) {
        require(read.mesh.vertices[i].xy == original.vertices[i].xy, "roundtrip XY changed");
        require(read.mesh.vertices[i].z == original.vertices[i].z, "roundtrip elevation changed");
    }
    for (int i = 0; i < original.triangles.size(); ++i) {
        const auto &a = original.triangles[i], &b = read.mesh.triangles[i];
        require(a.v0 == b.v0 && a.v1 == b.v1 && a.v2 == b.v2 && a.v3 == b.v3,
                "roundtrip connectivity changed");
    }
    require(!QString::fromUtf8(text).contains("[2D_REFINEMENT]"),
            "a mesh without a tree must write no [2D_REFINEMENT] section");

    // The refinement tree rides with the cells: rows written in tree order come back as given,
    // through the sidecar and through an attribute patch of an .inp that carries them inline.
    auto withTree = original;
    withTree.refineBase = {{0, 1, 2}, {2, 1, 4}};
    withTree.refineSplit = {{1, 5, 6, 7}};
    require(withTree.hasRefinement() && !original.hasRefinement(), "hasRefinement follows BASE rows");
    const auto treePath = dir.filePath("tree.2dm");
    QFile treeFile(treePath);
    require(treeFile.open(QIODevice::WriteOnly), "tree file must open");
    const auto treeText = mesh::InpMeshWriter::buildSectionText(withTree, {}, .035, units).toUtf8();
    require(treeText.contains("[2D_REFINEMENT]\n;;BASE   V1       V2       V3\n"
                              ";;SPLIT  Node     M12      M23      M31\n"
                              "BASE     0        1        2\nBASE     2        1        4\n"
                              "SPLIT    1        5        6        7\n"),
            "the section is written in the engine's layout");
    require(treeFile.write(treeText) == treeText.size(), "tree text must be written");
    treeFile.close();
    const auto readTree = mesh::InpMeshReader::read(treePath);
    require(readTree.hasMesh && readTree.errorMsg.isEmpty(), qPrintable(readTree.errorMsg));
    require(readTree.mesh.refineBase.size() == 2 && readTree.mesh.refineSplit.size() == 1,
            "roundtrip must keep every BASE and SPLIT row");
    require(readTree.mesh.refineBase[1].v1 == 2 && readTree.mesh.refineBase[1].v2 == 1 &&
                readTree.mesh.refineBase[1].v3 == 4,
            "BASE rows must come back in order and verbatim");
    require(readTree.mesh.refineSplit[0].node == 1 && readTree.mesh.refineSplit[0].m12 == 5 &&
                readTree.mesh.refineSplit[0].m23 == 6 && readTree.mesh.refineSplit[0].m31 == 7,
            "SPLIT rows must come back verbatim");
    const auto inlinePath = dir.filePath("tree_inline.inp");
    QFile inlineFile(inlinePath);
    require(inlineFile.open(QIODevice::WriteOnly), "inline file must open");
    inlineFile.write("[TITLE]\ntree\n\n");
    inlineFile.write(treeText);
    inlineFile.close();
    QString patchError;
    require(mesh::InpMeshWriter::patchAttributeSections(inlinePath, readTree.mesh, &patchError, .035),
            qPrintable(patchError));
    const auto patched = mesh::InpMeshReader::read(inlinePath);
    require(patched.hasMesh && patched.mesh.refineBase.size() == 2 &&
                patched.mesh.refineSplit.size() == 1,
            "an attribute patch must keep the tree, once");
    QFile patchedFile(inlinePath);
    require(patchedFile.open(QIODevice::ReadOnly), "patched file must open");
    require(QString::fromUtf8(patchedFile.readAll()).count("[2D_REFINEMENT]") == 1,
            "an attribute patch must not duplicate the section");
    patchedFile.close();

    // Roof runoff rows name cells of the old mesh. Only the row with the subcatchment alone,
    // which finds the cells around its building again, survives a topology replacement.
    const auto roofPath = dir.filePath("roofs.inp");
    const auto roofGuard = [&](const QByteArray &rows, QString *why) {
        QFile roofFile(roofPath);
        require(roofFile.open(QIODevice::WriteOnly), "roof file must open");
        roofFile.write("[SUBCATCHMENTS]\nR1 G1 * 1 100 20 1 0\n\n[2D_SUBCATCHMENT_CELL_MAP]\n"
                       ";;SUBCATCH CELL FRACTION\n" + rows);
        roofFile.close();
        return mesh::InpMeshWriter::validateTopologyReplacement(roofPath, why);
    };
    QString roofError;
    require(roofGuard("R1\n\"Roof 2\" ; automatic\n", &roofError), qPrintable(roofError));
    for (const QByteArray rows : {"R1 4\n", "R1 4 0.5\nR1 5 0.5\n", "R1 bank\n",
                                  "R2\n\"Roof 1\" 4 1\n"}) {
        roofError.clear();
        require(!roofGuard(rows, &roofError), "chosen roof cells must block a new topology");
        require(roofError.contains("[2D_SUBCATCHMENT_CELL_MAP] at line"),
                "the refusal must name the section and line");
    }

    const auto smsPath = dir.filePath("streamed.2dm");
    QFile smsFile(smsPath); require(smsFile.open(QIODevice::WriteOnly), "SMS fixture open");
    smsFile.write("MESH2D\nE3T 8 10 20 30 earth\nND 10 0 0 1\nND 20 2 0 2\nND 30 0 2 3\nNS 10 -20\nUNSUPPORTED data\n");smsFile.close();
    QStringList warnings;const auto streamed=mesh::Sms2dmReader::read(smsPath,false,&warnings);
    require(streamed.ok,qPrintable(streamed.errorMsg));require(streamed.triangles[0].tag=="matearth","legacy tag retained");
    require(streamed.boundaryEdges.size()==1,"node string retained");require(!warnings.empty(),"unknown card reported");
    std::cout << "Standalone generation, mixed-cell SMS/native mesh codec and refinement-tree roundtrips passed.\n";
}
