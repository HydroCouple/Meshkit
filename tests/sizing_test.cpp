// SPDX-License-Identifier: Apache-2.0
#include "mesh/sizingaudit.h"
#include "mesh/meshgenerator.h"
#include "mesh/sizefield.h"
#include "mesh/meshresolution.h"
#include "mesh/meshcdt.h"
#include <QTest>
#include <QElapsedTimer>
#include <cmath>
using namespace mesh;
class TestSizing : public QObject
{
    Q_OBJECT
    MeshResult twoSizes()
    {
        MeshResult m;
        m.ok = true;
        m.vertices = {{{0, 0}}, {{1, 0}}, {{0, 1}}, {{0, -16}}};
        m.triangles = {{0, 1, 2}, {1, 0, 3}};
        m.boundaryEdges = {{0, 1, 7}};
        return m;
    }
private slots:
    void verifiedSpatialCallbacksMustSupplyValidFootprintBounds()
    {
        MeshGenerator generator;
        generator.setDomain({{0, 0}, {10, 0}, {10, 10}, {0, 10}});
        GenerationOptions options;
        options.verifiedSizing = true;
        options.minCellSize = 1;
        generator.setOptions(options);
        RefineHook hook;
        hook.targetAreaAt = [](double, double) { return 10.; };
        generator.setRefineHook(hook);
        auto result = generator.generate();
        QVERIFY(!result.ok);
        QVERIFY(result.errorMsg.contains("footprint bound"));
        hook.footprintMaximumSize = [](const QRectF &) {
            return std::numeric_limits<double>::quiet_NaN();
        };
        generator.setRefineHook(hook);
        result = generator.generate();
        QVERIFY(!result.ok);
        QVERIFY(result.errorMsg.contains("invalid footprint bound"));
    }
    void nominalMetricsAdjacencyAndTampering()
    {
        auto m = twoSizes();
        SizingAuditOptions o;
        o.maximumSize = 2;
        o.minimumTarget = 1.5;
        o.minimumEdge = 1.1;
        o.adjacentRatio = 2;
        auto r = auditMeshSizing(m, o);
        QVERIFY(r.complete && r.valid);
        QVERIFY(!r.limitsSatisfied());
        QCOMPARE(r.cellsChecked, quint64(2));
        QCOMPARE(r.facesChecked, quint64(1));
        QCOMPARE(r.transitionFaces, quint64(1));
        QCOMPARE(r.aboveMaximum, quint64(1));
        QCOMPARE(r.belowEdgeFloor, quint64(2));
        QVERIFY(std::abs(r.largestAdjacentRatio - 4) < 1e-12);
        QVERIFY(r.cellFlags[0] & TouchesConstraint);
        std::swap(m.triangles[1].v0, m.triangles[1].v1);
        QVERIFY(!auditMeshSizing(m, o).valid);
        m = twoSizes();
        m.triangles.append(m.triangles[0]);
        QVERIFY(!auditMeshSizing(m, o).valid);
    }
    void mixedMetricsAndFootprints()
    {
        MeshResult m;
        m.ok = true;
        m.vertices = {{{0, 0}}, {{2, 0}}, {{2, 2}}, {{0, 2}}, {{4, 0}}};
        m.triangles = {{0, 1, 2, 3}, {1, 4, 2}};
        SizingAuditOptions o;
        o.adjacentRatio = 1.1;
        o.footprintMaximum = [](const QRectF &box) { return box.left() < 1.5 ? 1. : 0.; };
        auto r = auditMeshSizing(m, o);
        QVERIFY(r.valid);
        QCOMPARE(r.aboveLocalMaximum, quint64(1));
        QCOMPARE(r.transitionFaces, quint64(0));
        QVERIFY(std::abs(r.smallestNominal - 2) < 1e-12);
        o.footprintMaximum = [](const QRectF &) {
            return std::numeric_limits<double>::quiet_NaN();
        };
        QVERIFY(!auditMeshSizing(m, o).valid);
    }
    void auditCancellationAndBudgets()
    {
        auto m = twoSizes();
        SizingAuditOptions o;
        o.cancelled = [] { return true; };
        QVERIFY(auditMeshSizing(m, o).cancelled);
        o.cancelled = {};
        o.maximumWorkspaceBytes = 1;
        auto r = auditMeshSizing(m, o);
        QVERIFY(r.resourceLimited && !r.complete && !r.limitsSatisfied());
        o.maximumWorkspaceBytes = 100000;
        o.workBudget = 1;
        r = auditMeshSizing(m, o);
        QVERIFY(r.resourceLimited && !r.complete);
    }
    void legacyMigrationAndVersionedRules()
    {
        QCOMPARE(ResolutionSettings::fromJson({}).sizing, ResolutionSettings::Sizing::Legacy);
        ResolutionSettings r;
        r.sizing = ResolutionSettings::Sizing::Strict;
        r.minimumEdgeM = .25;
        auto restored = ResolutionSettings::fromJson(r.toJson());
        QCOMPARE(restored.sizing, r.sizing);
        QCOMPARE(restored.minimumEdgeM, r.minimumEdgeM);
        QVERIFY(restored.validate().isEmpty());
        auto bad = r.toJson();
        bad["sizingVersion"] = 2;
        QVERIFY(!ResolutionSettings::fromJson(bad).validate().isEmpty());
        QCOMPARE(ResolutionSettings::migrate({}, r, 100).sizing,
                 ResolutionSettings::Sizing::Legacy);
    }
    void footprintPyramidBoundsSamplesAndNarrowSources()
    {
        SizeField field;
        SizeFieldOptions o;
        o.nearSize = 2;
        o.maxSize = 20;
        o.gradation = .5;
        o.footprintBounds = true;
        ConstraintSegment line;
        line.path = {{0, 0}, {0, 100}};
        o.regions = {{{{45.01, 0}, {45.02, 0}, {45.02, 100}, {45.01, 100}}, 1.}};
        QVERIFY(field.build({0, 0, 100, 100}, {line}, {}, {}, o));
        for (const auto box :
             {QRectF(5, 5, 10, 10), QRectF(-10, -10, 150, 150), QRectF(70, 40, 3, 2)}) {
            const double bound = field.minimumSizeInBox(box);
            QVERIFY(bound > 0);
            for (int y = 0; y <= 10; ++y)
                for (int x = 0; x <= 10; ++x)
                    QVERIFY(field.sizeAt(box.left() + box.width() * x / 10,
                                         box.top() + box.height() * y / 10) >= bound * (1 - 1e-6));
        }
        QVERIFY(field.minimumSizeInBox({44.9, 40, 1, 1}) <= 1.);
        o.footprintBounds = false;
        QVERIFY(field.build({0, 0, 100, 100}, {line}, {}, {}, o));
        QVERIFY(field.minimumSizeInBox({70, 40, 3, 2}) > 1);
    }
    void manyNarrowRegionsUseIndexedFootprintQueries()
    {
        SizeFieldOptions options;
        options.nearSize = 10;
        options.maxSize = 20;
        options.footprintBounds = true;
        for (int i = 0; i < 1000; ++i) {
            const double x = i + .123;
            options.regions.append({{{x, 0}, {x + .0001, 0}, {x + .0001, 10}, {x, 10}}, 1.});
        }
        SizeField field;
        QVERIFY(field.build({0, 0, 1000, 10}, {}, {}, {}, options));
        const int requested = qEnvironmentVariableIntValue("MESHKIT_FOOTPRINT_QUERIES");
        const int n = requested > 0 ? std::min(requested, 6000000) : 1000;
        QElapsedTimer clock;
        clock.start();
        for (int i = 0; i < n; ++i)
            QVERIFY(field.minimumSizeInBox({(i % 1000) + .12, 4, .01, 1}) <= 1.);
        qInfo("indexed footprint queries: regions=1000 queries=%d ms=%lld", n,
              (long long)clock.elapsed());
    }
    void regionBindsByRingNotBox()
    {
        // A diamond: its bounding box (20..80)² covers corners the ring does not reach.
        SizeFieldOptions o;
        o.nearSize = 20;
        o.maxSize = 20;
        // With pitch 10 (nearSize / 2) a slope of 1 keeps the grid's own grading above 10 at
        // the support nodes of a box 18 units from the diamond; a slope of .5 would not.
        o.gradation = 1;
        o.footprintBounds = true;
        o.regions = {{{{50, 20}, {80, 50}, {50, 80}, {20, 50}}, 2.}};
        SizeField field;
        QVERIFY(field.build({0, 0, 100, 100}, {}, {}, {}, o));
        QVERIFY(field.minimumSizeInBox({22, 22, 2, 2}) > 10); // in the bounding box, outside
        QVERIFY(field.minimumSizeInBox({49, 49, 2, 2}) <= 2); // inside
        QVERIFY(field.minimumSizeInBox({64, 34, 2, 2}) <= 2); // across the edge x - y = 30
        QVERIFY(field.minimumSizeInBox({50, 50, 0, 0}) <= 2); // a point inside
        QVERIFY(field.minimumSizeInBox({22, 22, 0, 0}) > 10); // a point outside
        o.footprintBounds = false;
        QVERIFY(field.build({0, 0, 100, 100}, {}, {}, {}, o));
        QVERIFY(field.minimumSizeInBox({22, 22, 2, 2}) > 10);
        QVERIFY(field.sizeAt(22, 22) > 10);
        // (50, 50) is a grid centre (centres at -10 + 10 k), so the bilinear read is the cap.
        QVERIFY(field.sizeAt(50, 50) <= 2 + 1e-6);
    }
    void overlappingRegionsTakeTheSmallest()
    {
        SizeFieldOptions o;
        o.nearSize = 10;
        o.maxSize = 20;
        o.footprintBounds = true;
        o.regions = {{{{10, 10}, {60, 10}, {60, 60}, {10, 60}}, 3.},
                     {{{40, 40}, {90, 40}, {90, 90}, {40, 90}}, 5.}};
        SizeField field;
        QVERIFY(field.build({0, 0, 100, 100}, {}, {}, {}, o));
        QVERIFY(field.minimumSizeInBox({45, 45, 2, 2}) <= 3); // in both
        const double onlyLarger = field.minimumSizeInBox({75, 75, 2, 2});
        QVERIFY(onlyLarger <= 5);
        QVERIFY(onlyLarger > 3);
    }
    void narrowRegionStillBinds()
    {
        // A sliver 0.02 wide along the diagonal (10,10)-(90,90): far narrower than the grid
        // pitch, and its bounding box covers nearly the whole field.
        SizeFieldOptions o;
        o.nearSize = 10;
        o.maxSize = 20;
        o.footprintBounds = true;
        o.regions = {{{{10, 10}, {10.02, 10}, {90.02, 90}, {90, 90}}, 1.}};
        SizeField field;
        QVERIFY(field.build({0, 0, 100, 100}, {}, {}, {}, o));
        QVERIFY(field.minimumSizeInBox({49.9, 49.9, .2, .2}) <= 1); // on the sliver
        QVERIFY(field.minimumSizeInBox({50.01, 50, 0, 0}) <= 1);    // a point on it
        QVERIFY(field.minimumSizeInBox({57, 43, 1, 1}) > 1); // in its bounding box, 10 off it
        QVERIFY(field.minimumSizeInBox({20, 70, 5, 5}) > 1);
    }
    void regionHoleIsNotCapped()
    {
        // The Qt mirror of SizeFieldOptions carries no holes yet: build the native field.
        namespace n = meshkit::plan;
        n::SizeFieldOptions o;
        o.nearSize = 10;
        o.maxSize = 20;
        o.footprintBounds = true;
        n::SizeFieldOptions::Region region;
        region.ring = n::Polygon{{20, 20}, {80, 20}, {80, 80}, {20, 80}};
        region.h = 2;
        region.holes = {n::Polygon{{40, 40}, {60, 40}, {60, 60}, {40, 60}}};
        o.regions.append(region);
        n::SizeField field;
        QVERIFY(field.build(meshkit::Box2(0, 0, 100, 100), {}, {}, {}, o));
        QVERIFY(field.minimumSizeInBox(meshkit::Box2(48, 48, 2, 2)) > 2);  // inside the hole
        QVERIFY(field.minimumSizeInBox(meshkit::Box2(39, 48, 2, 2)) <= 2); // across the hole's edge
        QVERIFY(field.minimumSizeInBox(meshkit::Box2(50, 50, 0, 0)) > 2);  // a point in the hole
        QVERIFY(field.minimumSizeInBox(meshkit::Box2(25, 25, 2, 2)) <= 2); // in the ring, off the hole
        QVERIFY(field.sizeAt(50, 50) > 2);                           // grid centres likewise
        QVERIFY(field.sizeAt(25, 25) <= 2 + 1e-6);
    }
    void largeRingFootprintQueriesUseTheEdgeIndex()
    {
        // One ring of 10,000 vertices (a circle of radius 400 about (500, 500)) and 100,000
        // point-box queries: the exact ring test must not cost O(vertices) per query.
        SizeFieldOptions o;
        o.nearSize = 10;
        o.maxSize = 20;
        o.footprintBounds = true;
        const int vertices = 10000;
        QPolygonF circle;
        circle.reserve(vertices);
        for (int i = 0; i < vertices; ++i) {
            const double a = 2 * 3.14159265358979323846 * i / vertices;
            circle.append(QPointF(500 + 400 * std::cos(a), 500 + 400 * std::sin(a)));
        }
        o.regions = {{circle, 1.}};
        SizeField field;
        QVERIFY(field.build({0, 0, 1000, 1000}, {}, {}, {}, o));
        const int queries = 100000;
        int inside = 0, outside = 0;
        QElapsedTimer clock;
        clock.start();
        for (int i = 0; i < queries; ++i) {
            const double x = (i % 1000) + .5, y = (i / 1000) * 10 + .5;
            const double bound = field.minimumSizeInBox({x, y, 0, 0});
            const double r = std::hypot(x - 500, y - 500);
            const auto where = [&] {
                return QStringLiteral("(%1, %2) r=%3 bound=%4").arg(x).arg(y).arg(r).arg(bound);
            };
            if (r < 399.5) {
                if (!(bound <= 1)) // the ring itself binds, whatever the grid says
                    QFAIL(qPrintable(where()));
                ++inside;
            } else if (r > 400 + 5 * 1.4143) {
                // No bilinear support node (within a pitch of 5 on each axis) is in the ring.
                if (!(bound > 1))
                    QFAIL(qPrintable(where()));
                ++outside;
            }
        }
        qInfo("large ring footprint queries: vertices=%d queries=%d ms=%lld", vertices, queries,
              (long long)clock.elapsed());
        QVERIFY(inside > 10000);
        QVERIFY(outside > 10000);
    }
    void footprintBoundsKeepTheEffectiveDoublePrecisionFloor()
    {
        SizeFieldOptions options;
        options.nearSize = 1.3;
        options.maxSize = 1.3;
        options.areaFloor = .4330127018922193 * 1.3 * 1.3;
        options.footprintBounds = true;
        SizeField field;
        QVERIFY(field.build({0, 0, 10, 10}, {}, {}, {}, options));
        QVERIFY(field.minimumSizeInBox({2, 2, 1, 1}) >= 1.3 * (1 - 1e-14));
    }
    void verifiedGeneratorEnforcesNominalCap()
    {
        MeshGenerator g;
        g.setDomain({{0, 0}, {40, 0}, {40, 40}, {0, 40}});
        GenerationOptions o;
        o.maxArea = .4330127018922193 * 25;
        o.minCellSize = 1;
        o.minAngleDeg = 0;
        o.verifiedSizing = true;
        o.maximumAdjacentRatio = 2;
        o.latticeSeeding = true;
        o.coarsenPasses = 3;
        g.setOptions(o);
        const auto m = g.generate();
        QVERIFY2(m.ok, qPrintable(m.errorMsg));
        SizingAuditOptions audit;
        audit.maximumSize = 5;
        auto r = auditMeshSizing(m, audit);
        QVERIFY2(r.limitsSatisfied(), qPrintable(r.error));
        QVERIFY(g.stats().sizingRepairPasses <= 3);
    }
    void boundedTransitionRepairKeepsInputAndImprovesRatio()
    {
        ConstrainedDelaunay cdt;
        QVERIFY(cdt.build({{0, 0}, {1, 0}, {0, 1}, {0, -16}}));
        QVERIFY(cdt.insertConstraint(0, 1));
        cdt.removeSuperTriangles();
        ConstrainedDelaunay::QualityOptions o;
        o.minAngleDeg = 0;
        o.minEdge = .01;
        o.maximumAdjacentRatio = 1.5;
        o.sizingRepairPasses = 3;
        o.maximumSizingRepairInsertions = 20;
        o.maxTriangles = 1000;
        const auto report = cdt.refineQuality(o);
        QVERIFY(report.sizingRepairInserted > 0);
        QVERIFY(report.sizingRepairInserted <= 20);
        QVERIFY(report.sizingRepairPasses <= 3);
        QVERIFY(!report.cancelled);
        MeshResult m;
        m.ok = true;
        for (auto p : cdt.vertices())
            m.vertices.append({p});
        for (auto t : cdt.triangles())
            if (t.alive)
                m.triangles.append({t.v[0], t.v[1], t.v[2]});
        const auto r = auditMeshSizing(m);
        QVERIFY2(r.valid, qPrintable(r.error));
        QVERIFY(r.largestAdjacentRatio < 4);
        QVERIFY(!cdt.constrainedChain(0, 1).isEmpty());
    }
};
QTEST_APPLESS_MAIN(TestSizing)
#include "sizing_test.moc"
