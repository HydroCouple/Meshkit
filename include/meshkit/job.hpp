// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "mesh.hpp"
#include "terrainpolicy.hpp"
#include "planning.hpp"
#include "sizefield.hpp"
#include <optional>
#include <functional>

namespace meshkit
{
/** @brief Cell types a job may deliver (JobOptions::cells). */
enum class CellPlan : std::uint8_t { Triangles, AutomaticMixed };
/// @var CellPlan::Triangles
/// @brief Triangles only. Quad regions still add their outlines and spacing caps but get no
///        quads; fixed patches are rejected (code "quad_conflict").
/// @var CellPlan::AutomaticMixed
/// @brief Jointly planned mapped quad patches (plus optional automatic blocks) with triangle
///        infill.

/** @brief How runJob() places quad regions and automatic blocks (JobOptions::patchRouting). */
enum class PatchRouting : std::uint8_t { Unified, Legacy };
/// Station placement of bank-pair strips; see JobOptions::corridorStations.
enum class CorridorStations { ArcFraction, Midline };
/// @var CorridorStations::ArcFraction
/// @brief The 0.3.3 rule (the default): the banks' vertices paired by arc fraction, subdivided
///        to the requested spacing.
/// @var CorridorStations::Midline
/// @brief Cross lines perpendicular to the corridor midline, spaced by JobOptions::stripAspect
///        and shortened where the midline bends or a bank chord would stray.
/// @var PatchRouting::Unified
/// @brief The desktop's "Unified patch planning" (the default): quad regions, fixed patches and
///        automatic blocks are planned jointly (plan::planQuadRegions()) after the conduit strips.
/// @var PatchRouting::Legacy
/// @brief The desktop's "Legacy patch routing": each four-sided quad region becomes one mapped
///        patch on its own before the conduit strips, and automatic blocks come from a first,
///        blockless mesh (see JobOptions::patchRouting).

/**
 * @brief Point that assigns a region id to the constrained component containing it.
 *
 * After meshing, runJob() groups cells into components separated by delivered constraint
 * edges and gives every cell of the seed's component #region. Seeds or quad region attributes
 * that give one component different ids fail the job (code "region_conflict").
 */
struct RegionSeed {
    /**
     * @brief Seed position in XY plane units; must be finite, inside the delivered domain and not
     * on a delivered constraint edge.
     */
    Point2 point;
    std::int32_t region = 0; ///< Region id given to every cell of the component.
};
/**
 * @brief Meshing policy of a JobRequest.
 *
 * Sizes and edge lengths are in XY plane units; elevations and terrain tolerances are in Z
 * units (see Metadata). runJob() checks the values first and fails with code "option" (or
 * "size_range") when one is out of range. The nominal size of a triangle is the side of the
 * equilateral triangle of equal area; that of a quadrilateral is the square root of its area.
 */
struct JobOptions {
    CellPlan cells = CellPlan::Triangles; ///< Cell types to deliver; default triangles only.
    /**
     * @var minimumTarget
     * @brief Advisory minimum nominal cell size, finite and >= 0; 0 (default) disables it.
     * Smaller delivered cells are counted in JobReport::belowMinimum (CompleteWithExceptions)
     * but never refused. It must not exceed a positive maximumSize. It also sets the spacing
     * floor of terrain points, and a quarter of it is an edge length below which refinement
     * stops splitting for angle quality; when 0, maximumSize / 4 takes its place there.
     * @var maximumSize
     * @brief Global upper bound on nominal cell size, finite and >= 0; 0 (default) means no
     * global bound. Combined with Providers::maximumSize and quad region spacing by taking the
     * smallest positive value; larger cells are counted in JobReport::sizeConflicts.
     * @var minimumEdge
     * @brief Minimum actual edge length, finite and >= 0; 0 (default) disables it. Shorter
     * cell sides are counted in JobReport::edgeConflicts; refinement also stops splitting for
     * angle quality below it.
     * @var minimumAngleDegrees
     * @brief Smallest triangle angle sought by refinement, in degrees from 0 to 34; default
     * 30. Also bounds the corner angles of planned quad patches.
     */
    double minimumTarget = 0, maximumSize = 0, minimumEdge = 0, minimumAngleDegrees = 30;
    /**
     * @var adjacentRatio
     * @brief Largest allowed ratio between the nominal sizes of two cells sharing a side: 0
     * (default) disables it, otherwise it must be >= 1. Exceeding sides are counted in
     * JobReport::transitionConflicts, and sizing repair refines towards it.
     * @var flatElevation
     * @brief Elevation (Z units, finite; default 0) given to vertices without a finite
     * authored height when Providers::elevation is not set.
     */
    double adjacentRatio = 0, flatElevation = 0;
    /**
     * @var smoothingPasses
     * @brief Passes of non-degrading smoothing of free vertices after size and angle
     * refinement, 0 to 10; default 0 (off).
     * @var coarsenPasses
     * @brief Maximum coarsening (removal) attempts per free vertex, i.e. one inserted by
     * refinement and not on a constraint, 0 to 10; default 0 (off).
     * @var sizingRepairPasses
     * @brief Bounded sizing-repair passes after smoothing, terrain insertion and coarsening,
     * 0 to 3; default 2.
     */
    int smoothingPasses = 0, coarsenPasses = 0, sizingRepairPasses = 2;
    /**
     * @brief Cap on vertices inserted by sizing repair; default 200 000. Reaching it ends the job
     * with RunStatus::ResourceLimit (code "refinement_limit"), so 0 does so whenever
     * sizingRepairPasses is positive.
     */
    std::uint32_t repairInsertions = 200000;
    /// Order in which coarsening tries vertices; default CoarseningOrder::LegacyFlatness.
    CoarseningOrder coarseningOrder = CoarseningOrder::LegacyFlatness;
    /**
     * @var coarseningReferenceSize
     * @brief Positive finite size (XY units; default 10) that resolution-aware coarsening uses
     * as the target where no size bound applies.
     * @var terrainTolerance
     * @brief Reference terrain tolerance in Z units, finite and >= 0; 0 (default) disables
     * terrain checks. When positive, Providers::elevation, Providers::terrainWitness and
     * Providers::terrainBound are all required, and #terrainPolicy derives each footprint's
     * tolerance from it.
     */
    double coarseningReferenceSize = 10, terrainTolerance = 0;
    /**
     * @brief Footprint tolerance policy; must be TerrainTolerancePolicy::valid(), and its
     * TargetSize mode needs a positive terrainTolerance.
     */
    TerrainTolerancePolicy terrainPolicy;
    /**
     * @var strictSizing
     * @brief When true (default), remaining size, edge or transition conflicts fail the job
     * (code "unresolved_size", Infeasible) instead of returning CompleteWithExceptions; with
     * quad patches, transition conflicts first trigger up to three planning retries. Cells
     * below minimumTarget never fail the job.
     * @var requireTerrainCertification
     * @brief When true, any terrain conflict or unknown terrain bound fails the job (code
     * "unverified_terrain", Infeasible); it requires a positive terrainTolerance. Default
     * false.
     * @var retainInputMapping
     * @brief When true (default), JobResult::inputVertexToOutput is filled.
     */
    bool strictSizing = true, requireTerrainCertification = false, retainInputMapping = true;
    /**
     * @brief When true (default), a complete job delivers its mesh renumbered by reorderHilbert():
     * cells along a Hilbert curve, vertices by first use. JobResult::inputVertexToOutput and the
     * cells of JobReport::examples refer to the delivered order. False keeps the generation order.
     */
    bool hilbertOrder = true;
    /**
     * @brief Most cells one mapped patch may hold; default 250 000. A larger preferred patch is
     * declined; a larger required patch fails the job with RunStatus::ResourceLimit. It also scales
     * the tiles of automatic blocks.
     */
    std::uint64_t maximumPatchCells = 250000;
    /**
     * @brief Whether patch planning also places automatic open-area quad blocks; default false.
     * Takes effect only when planning runs (cells is AutomaticMixed, or quad regions or fixed
     * patches are given).
     */
    bool automaticBlocks = false;
    int maximumAutomaticBlocks = 4096; ///< Cap on automatic block tiles; default 4096.
    /**
     * @brief How quad regions and automatic blocks are placed, as the desktop generator's two
     * routings; default PatchRouting::Unified. Fixed patches and conduit strips are placed the
     * same way under both, and terrain lines are prepared after every patch.
     *
     * Unified: conduit strips first, then the joint planner, which is also given the terrain lines
     * the job would keep before the strips (the desktop's previewTerrainBreaklines(); see
     * JobRequest::terrainLines) as protected lines and as automatic-block blockers, so a region or
     * block they cross falls back to triangles.
     *
     * Legacy (meshgenerator.cpp's non-unified region loop): before the conduit strips, each quad
     * region in order (not a background or automatic candidate, a ring of three or more points,
     * quads allowed and not TrianglesOnly) becomes one plan::makeMappedPatch() on its CCW ring when
     * plan::classifyQuadRegion() finds exactly four corners: at its spacing, else the smallest size
     * (size bound / stripSizeScale, at least the floor size) at quarter steps along its ring, or at
     * hAlong and hAcross with directionalSpacing. The patch is kept when its ring lies in the
     * domain, a floor size clear of every other path, quad region ring, fixed patch and kept patch,
     * with no node, other constraint or patch inside (the conduit strips' rule), and, only with a
     * TerrainToleranceMode::TargetSize terrain policy, when it holds no TrianglesOnly region's cell
     * center and passes the patch limits. Otherwise the region gets triangles and its ring stays a
     * constraint; a kept patch's boundary replaces the ring. Terrain lines do not refuse a region:
     * they are cut back from its patch. The conduit strips then keep clear of the kept patches. A
     * required region (QuadRegion::requireMapped) fails the job (code "patch_routing"), as the
     * desktop, and a patch whose interface does not conform or that a transition retry blames falls
     * back to triangles. With automaticBlocks and CellPlan::AutomaticMixed, as the desktop dialog's
     * pilot pass, the job is meshed without blocks first; plan::placeQuadBlocks()
     * (maximumAutomaticBlocks blocks at most, spacing at least 2m) then places blocks on
     * plan::quadBlockGridFromMesh() of that mesh, at pitch max(4m, the domain extent / 3000) with
     * the domain and hole rings, the other paths, the kept terrain lines and the nodes as blockers
     * (m the minimum target, else a quarter of maximumSize / stripSizeScale). When any is placed
     * the job is meshed again with them as quad regions, and the first mesh is returned when that
     * fails. A block's spacing is its size band's (powers of 1.3), up to 30 % above the size bound,
     * which the desktop accepts: with strictSizing such a second pass fails.
     * JobReport::openBlocksPlaced, openBlocksEmbedded and openBlockQuads count them.
     */
    PatchRouting patchRouting = PatchRouting::Unified;
    /**
     * @brief Smallest lattice spacing (XY units), finite and >= 0; 0 (default) disables lattice
     * seeding. When positive, before refinement one hexagonal lattice per size band [s, 2s),
     * s = latticeSpacing * 2^k, seeds the triangulation: a point is kept where the size bound,
     * raised to at least latticeSpacing, falls in its band, inside the domain and at least s / 2
     * from every constraint and vertex. Points where no size bound applies are not seeded.
     */
    double latticeSpacing = 0;
    /**
     * @brief The size bound divided by a conduit strip's target cell size, positive and finite;
     * default 1. A caller whose size bound is a multiple of its target sizes (the browser's
     * Legacy sizing passes 1.22) gives that multiple, so strips size their quads as the desktop.
     */
    double stripSizeScale = 1;
    /**
     * @brief Cell shape of conduit strips and bank-pair strips, length over width, in [1, 5];
     * default 2 (0.3.3 built cells at most twice as long as wide). A strip's cells are at most
     * this many times as long as wide, and the length is also capped by the size bound beside
     * the strip (plan::PatchLimits::lengthFactor is set to this value for strips).
     */
    double stripAspect = 2;
    /**
     * @brief How bank-pair strips (quadsBetweenBreaklines) place their stations; default
     * CorridorStations::ArcFraction, the 0.3.3 rule. CorridorStations::Midline uses
     * plan::BankPairPatch::aspect = #stripAspect: cross lines perpendicular to the corridor
     * midline, cells shortened where it bends (15 degrees per cell) or where a bank chord
     * would stray; the planning decision records the shaping.
     */
    CorridorStations corridorStations = CorridorStations::ArcFraction;
    /**
     * @brief Slope match for coarsening, in degrees, finite in [0, 45]; default 0 (off). With a
     * positive value a free vertex is removed only if every replacement triangle's normal lies
     * within this angle of the reference surface normal at every reference sample it covers
     * (Providers::terrainSlope; heights scaled to XY units by the metadata's vertical over
     * horizontal metres), on top of the size, angle and terrain-tolerance tests. The elevation
     * tolerance bounds how far the surface is off vertically; slope match bounds how far its
     * direction is off. Unknown coverage rejects the removal. The final shape pass
     * (#shapePasses) keeps it too. Needs a positive #terrainTolerance and
     * Providers::terrainSlope (RasterSurface::providers() sets it). The report gives the
     * removals it rejected and, over the delivered triangles, the largest deviation and the
     * share of covered samples within the angle.
     */
    double slopeMatchDegrees = 0;
    /**
     * @brief Passes of the final shape pass, 0 to 10; default 0 (off). After terrain insertion,
     * coarsening and sizing repair, each free vertex (inserted by refinement, on no constraint,
     * not on the domain edge) moves toward the mean of the apexes that would make each of its
     * triangles equilateral. Its height is sampled again at the new place, and the move is
     * kept only if the smallest angle around it does not fall, the triangles around it come
     * closer to equilateral, and each still meets the size bounds, the terrain tolerance
     * (Providers::terrainBound) and slope match (where refinement left a triangle beyond the
     * angle, the move must not make it worse); no constraint, pin or patch vertex moves.
     * With coarsening, removals that tie on flatness also go first where the triangles left
     * behind have the best smallest angle.
     */
    int shapePasses = 0;
    /**
     * @brief Shortest terrain line piece kept (JobRequest::terrainLines), XY units, finite and
     * >= 0; 0 (default) means four floor sizes, as the desktop generator's terrainMinLineLength.
     * The desktop dialog passes the resolution's minimum break-line length, by default four
     * minimum cell sizes.
     */
    double minimumTerrainLineLength = 0;
    /**
     * @brief Streets and ditches, as the desktop generator's quadsBetweenBreaklines; default
     * false, as the generator's. Needs CellPlan::AutomaticMixed (with triangles it is off, as the
     * desktop turns it off without quads) and Providers::elevation, which samples the ground.
     *
     * After every other patch is placed and the terrain lines are prepared (see
     * JobRequest::terrainLines), two kept pieces that face each other become a bank-pair quad
     * strip (plan::makeBankPairPatch) whose long sides are the two pieces: within 20 degrees of
     * parallel, 2h to W apart (h the floor size; W = max(10 H, 8h) with H = maximumSize /
     * stripSizeScale, else 40h), with no other constraint, patch, node or piece between them, the
     * separation changing by at most a quarter from one station to the next (stations every h),
     * for at least three separations and, once a quarter separation is given up at each end,
     * four stations, and lower between them than outside both (elevations summed over the
     * stations, sampled at the middle and min(half the separation, 2h) beyond each piece, with at
     * least half the stations sampled). Pairs go longest first and never share a portion of a
     * piece. A strip has at least two rows, its cells no larger than the size at its middle, at
     * its banks and caps and their clearance from other features; one that does not fit, as a
     * conduit strip would not, is dropped (one whose ring does not match its neighbors too, and
     * the attempt is run again without it). The lines are then prepared again, so what remains of
     * them keeps clear of the strips. JobReport::planning lists every pair as "terrain bank pair".
     */
    bool quadsBetweenBreaklines = false;
    Limits limits; ///< Resource caps of the job.
};
/**
 * @brief A size zone: a polygon whose cells may be no larger than maximumSize (JobRequest::sizeZones).
 */
struct SizeZone {
    plan::Polygon ring;                ///< Three or more finite XY points, closed implicitly.
    plan::Vector<plan::Polygon> holes; ///< Rings inside #ring where the zone does not apply.
    double maximumSize = 0;            ///< Largest nominal cell size inside, XY units; > 0 and finite.
    std::string tag;                   ///< Name copied to JobReport::zones; may be empty.
};
/**
 * @brief Complete input of runJob(): source geometry, optional attributes, sizing inputs,
 * metadata and options.
 *
 * runJob() only reads it. Coordinates are XY plane units of one Cartesian frame. Each
 * optional per-point array is either empty or exactly as long as #points.
 */
struct JobRequest {
    /**
     * @brief Mandatory source points: at least three, at most Limits::maxVertices. A point outside
     * the delivered domain or inside a hole fails the job (code "unused_source_point"). Exactly
     * equal XY points share one output vertex (see VertexAlias).
     */
    std::vector<Point2> points;
    /**
     * @brief Source paths indexing #points; at least one PathKind::Outer path is required (no
     * bounding box is inferred). Crossing paths must be noded by the caller (NATIVE_API.md).
     */
    std::vector<Path> paths;
    /// Optional authored Z per point; NaN samples the elevation provider, or uses
    /// JobOptions::flatElevation when there is none.
    std::vector<double> pointElevations;
    /**
     * @brief Positive, unique external ids of #points; empty means 1, 2, 3, ... Generated vertices
     * get ids above the largest source id.
     */
    std::vector<std::int64_t> pointIds;
    /**
     * @brief Markers of #points, delivered as vertex markers; empty means all zero. With
     * #sizeField, points with a nonzero marker also seed the size field.
     */
    std::vector<std::int32_t> pointMarkers;
    /// Region names copied to Mesh::labels; ids must be unique and names UTF-8.
    std::vector<Label> labels;
    std::vector<RegionSeed> regions; ///< Seeds that assign region ids to constrained components.
    /**
     * @brief Quad region policies (see plan::QuadRegion). A positive spacing also caps the size of
     * every cell whose footprint meets the region's bounding box; the attribute becomes the
     * Cell::region of the region's quads. Each region but a background or automatic candidate
     * constrains the mesh and is delivered as a closed PathKind::Region path: the boundary of its
     * quad patch when it gets one (its ring is then dropped, as the desktop's), else its ring.
     */
    std::vector<plan::QuadRegion> quadRegions;
    /**
     * @brief Local quad patches inserted as given after validation; every cell center must lie in
     * the domain. Rejected when options.cells is CellPlan::Triangles.
     */
    std::vector<plan::PatchMesh> fixedPatches;
    /**
     * @brief Conduit strip widths: empty, or one per path, finite and >= 0; positive only on an
     * open PathKind::Line path, and not with CellPlan::Triangles. As the desktop generator, a
     * line is cut into runs where it turns by more than 45 degrees, and each run gets a strip of
     * quads that wide, the line on its middle row, stopping one, two or four widths short of the
     * run's ends. A strip that does not fit (it crowds another constraint, holds a node or
     * another constraint, leaves the domain, or fails the patch limits) is dropped and its run
     * stays a constrained line. JobReport::planning lists every strip as "conduit:<path id>".
     */
    std::vector<double> stripWidths;
    /**
     * @brief Terrain break lines, as the desktop generator's setTerrainBreaklines(): dense XY
     * polylines (about one grid spacing between points, e.g. from extractTerrainLines() and
     * rankTerrainLines()), a closed loop repeating its first point. Nonfinite and repeated
     * points are skipped.
     *
     * As the desktop, after every quad patch is placed (conduit strips, fixed patches, quad region
     * patches and automatic blocks, which therefore win over the lines; under
     * PatchRouting::Unified the planner keeps its patches off the preview lines described below),
     * each line (longest first) is cut back to where every point lies at least
     * D = h + 2s + 2dev from the other paths, quad region rings, patch boundaries, nodes (points on
     * no path, or marked) and the lines already kept, and at least three quarters of an edge's
     * length from each patch boundary edge, inside the domain and outside holes and patches.
     * Here s is the line's largest point spacing, dev = max(h / 4, 0.75 s) and h the floor size:
     * the minimum target, else a quarter of the smallest target size (size bound /
     * stripSizeScale) at a path vertex or node. Each remaining run is simplified within dev
     * (Douglas-Peucker, then points closer than h dropped), split where it folds back (an angle
     * under 30 degrees), and kept when at least JobOptions::minimumTerrainLineLength long and
     * h / 4 clear of everything else and of itself. A kept piece becomes a PathKind::Terrain path
     * with marker 0: constrained, delivered as edges, but no region barrier. The lines the job
     * would keep before strip and patch placement (prepared at the minimum target, or all lines
     * when it is 0, as the desktop's previewTerrainBreaklines()) are added to the
     * SizeFieldOptions::steps of #sizeField and, under PatchRouting::Unified, protect the planned
     * patches. With JobOptions::quadsBetweenBreaklines, facing pieces may become
     * bank-pair strips, and the lines are then prepared again around them. JobReport counts the
     * lines given, the pieces kept and the lines dropped.
     */
    std::vector<std::vector<Point2>> terrainLines;
    /**
     * @brief Size zones: polygons with a largest cell size (see SizeZone). Every delivered cell
     * that meets a zone (plan::regionMeetsBox() on its XY bounding box) has a nominal size of at
     * most the zone's value: the smallest value wins where zones overlap, the global maximum
     * applies outside them, and the sizing audit reports each zone (JobReport::zones). A zone
     * does not constrain cell edges to its outline (give the outline as a path for that) and
     * does not choose cell types. With #sizeField the zones also enter its regions, so the
     * field grades into them at its gradation. A zone smaller than options.minimumTarget is
     * noted in JobReport::warnings.
     */
    std::vector<SizeZone> sizeZones;
    /**
     * @brief Optional graded size field built from the source paths and marked points; its bound is
     * combined with Providers::maximumSize (smallest positive value). footprintBounds is forced on.
     */
    std::optional<plan::SizeFieldOptions> sizeField;
    /**
     * @brief Whether the source paths and marked points seed #sizeField; default true. False
     * grades it from its regions, terrain term and caps only (the desktop without refinement near
     * features).
     */
    bool sizeFieldFeatures = true;
    Metadata metadata; ///< Units, CRS text and description; copied to the delivered mesh.
    JobOptions options; ///< Meshing policy and limits.
};
/**
 * @brief Answer of Providers::terrainSlope for one linear triangle (slope match).
 *
 * The reference samples are the reference surface's own sample points (for a RasterSurface,
 * its nodes) that the triangle covers, edges included; each sample's normal comes from the
 * surface around it. A triangle that covers no sample has samples 0 and largestDegrees 0.
 */
struct SlopeCheck {
    /// False: coverage is unknown (a covered sample, or a neighbour its normal needs, has no
    /// value, or the triangle leaves the surface), which slope match treats as a failure.
    bool known = false;
    /// True: a bound alone showed every covered sample within the limit; largestDegrees is that
    /// bound (no more than the limit) and the counts are zero.
    bool certified = false;
    /// Largest angle in degrees between the triangle's normal and a covered sample's normal;
    /// exact unless certified.
    double largestDegrees = 0;
    /**
     * @var samples
     * @brief Covered samples; zero when certified.
     * @var within
     * @brief Of the covered samples, the ones within the limit; zero when certified.
     */
    std::uint64_t samples = 0, within = 0;
};
/**
 * @brief Optional caller callbacks used by runJob(), plus the provider identity.
 *
 * runJob() copies this object and calls the callbacks synchronously on the calling thread.
 * Callbacks may be empty, except that a positive JobOptions::terrainTolerance requires
 * #elevation, #terrainWitness and #terrainBound. An exception thrown by a callback ends the
 * job without a mesh (normally with RunStatus::Failed). Pointer arguments are valid only
 * during the call.
 */
struct Providers {
    // Immutable, synchronous native callbacks on the job thread. They must not
    // reenter the job or mutate request arrays. Exceptions end the job without a mesh:
    // std::bad_alloc as ResourceLimit, other exceptions as Failed.
    // Footprint bounds include every prescribed source, including narrow strips.
    /**
     * @brief Upper bound on nominal cell size (XY units) over a whole footprint box. It must return
     * a finite value >= 0, otherwise the job fails (code "size_provider"); 0 means no limit.
     */
    std::function<double(const Box2 &)> maximumSize;
    /**
     * @brief Elevation (Z units) at XY position (x, y). Used for every delivered vertex without a
     * finite authored height (JobOptions::flatElevation when empty); a nonfinite result for a
     * delivered vertex fails the job (code "elevation").
     */
    std::function<double(double, double)> elevation;
    /**
     * @brief Refinement witness: given three XY corners and their heights, returns the triangle's
     * residual against the reference surface (Z units) and writes the point where it occurs to the
     * third argument; NaN means unknown coverage.
     */
    std::function<double(const Point2 *, const double *, Point2 *)> terrainWitness;
    /**
     * @brief Certified maximum residual (Z units) of the linear triangle over three XY corners with
     * the given heights, coverage included. Used by coarsening, patch planning and the final check,
     * which tests a quad as two triangles and counts a nonfinite or negative result as unknown.
     */
    std::function<double(const Point2 *, const double *)> terrainBound;
    /**
     * @brief Slope comparison of the linear triangle over three XY corners with the given heights
     * against the reference surface (JobOptions::slopeMatchDegrees). The third argument turns
     * height differences into XY units (vertical over horizontal metres per unit); the fourth is
     * the limit in degrees; with the fifth false the answer may be a certified bound (see
     * SlopeCheck::certified), with it true it is exact with counts. Required when slope match is
     * on.
     */
    std::function<SlopeCheck(const Point2 *, const double *, double, double, bool)> terrainSlope;
    /// Polled during the job; returning true stops it with RunStatus::Cancelled.
    std::function<bool()> cancelled;
    std::string identity; ///< Caller supplied dataset/provider version or fingerprint.
};
/** @brief One requirement exception recorded by runJob() as a bounded example. */
struct JobException {
    /// Kind of exception: "size", "edge", "transition", "terrain" or "terrain_unknown".
    std::string code;
    /**
     * @brief Index of the cell in the job's output Mesh::cells (for "transition", one of the two
     * cells, the lower index in generation order); missingIndex by default.
     */
    Index cell = missingIndex;
    /**
     * @var measured
     * @brief Measured value: nominal size or edge length (XY units), size ratio, or terrain
     * bound (Z units); 0 for "terrain_unknown".
     * @var allowed
     * @brief Limit it was compared with: the size bound, JobOptions::minimumEdge,
     * JobOptions::adjacentRatio, or the footprint terrain tolerance.
     */
    double measured = 0, allowed = 0;
};
/**
 * @brief Report of runJob(): the OperationReport fields plus options, provider identity,
 * planning, refinement and certification statistics.
 *
 * Counters are totals; #examples keeps at most 64 individual exceptions. When a job stops
 * early, the fields keep the values reached so far.
 */
struct JobReport : OperationReport {
    std::string algorithmVersion = "cdt-1/job-2"; ///< Algorithm and report version identifier.
    /**
     * @brief Copy of the options of the returned attempt as supplied (zero defaults such as
     * Limits::maxWork are not expanded); shows automaticBlocks off if a retry disabled it.
     */
    JobOptions resolvedOptions;
    std::string providerIdentity; ///< Copy of Providers::identity.
    /** @brief Whether the independent audit of the delivered source constraints passed. */
    bool constraintAuditPassed = false;
    std::uint64_t constraintSegments = 0; ///< Source segments checked by that audit.
    /**
     * @var plannedPatches
     * @brief Quad patches (fixed and planned) prepared for the returned attempt.
     * @var sharedSides
     * @brief Patch sides shared between planned patches.
     * @var planningRetries
     * @brief Mixed-interface retries before the returned attempt, 0 to 3.
     */
    std::uint64_t plannedPatches = 0, sharedSides = 0, planningRetries = 0;
    /**
     * @brief Patch planning decisions of the returned attempt followed by those of earlier retries;
     * at most 256.
     */
    std::vector<plan::PatchDecision> planning;
    /**
     * @var inserted
     * @brief Vertices inserted by refinement, segment splits included.
     * @var removed
     * @brief Vertices removed by coarsening.
     * @var removalAttempts
     * @brief Coarsening removal attempts.
     * @var queuePeak
     * @brief Peak size of the coarsening priority queue.
     */
    std::uint64_t inserted = 0, removed = 0, removalAttempts = 0, queuePeak = 0;
    std::uint64_t latticeSeeds = 0; ///< Vertices inserted by lattice seeding.
    /**
     * @var stripsPlaced
     * @brief Conduit strips meshed as quads (one per run of a line with a strip width).
     * @var stripsDropped
     * @brief Conduit strip runs left as constrained lines; #planning gives the reasons.
     */
    std::uint64_t stripsPlaced = 0, stripsDropped = 0;
    /**
     * @var breaklineStrips
     * @brief Bank-pair strips meshed as quads between facing terrain lines
     * (JobOptions::quadsBetweenBreaklines).
     * @var breaklineStripsDropped
     * @brief Facing pairs whose strip did not fit, left to the terrain lines; #planning gives the
     * reasons.
     */
    std::uint64_t breaklineStrips = 0, breaklineStripsDropped = 0;
    /**
     * @var openBlocksPlaced
     * @brief Blocks the Legacy pilot pass placed on its first mesh (JobOptions::patchRouting).
     * @var openBlocksEmbedded
     * @brief Of those, blocks meshed as quads by the second pass; 0 when the first mesh was kept.
     * @var openBlockQuads
     * @brief Quads the second pass delivered beyond the first mesh's; 0 when the first was kept.
     */
    std::uint64_t openBlocksPlaced = 0, openBlocksEmbedded = 0, openBlockQuads = 0;
    /**
     * @var terrainLines
     * @brief Lines in JobRequest::terrainLines.
     * @var terrainLinesKept
     * @brief Pieces kept as PathKind::Terrain paths (a line cut back around a constraint or split
     * where it folds can give several).
     * @var terrainLinesDropped
     * @brief Lines of which no piece was kept.
     */
    std::uint64_t terrainLines = 0, terrainLinesKept = 0, terrainLinesDropped = 0;
    /**
     * @var belowMinimum
     * @brief Cells whose nominal size is below JobOptions::minimumTarget (advisory).
     * @var edgeConflicts
     * @brief Cell sides shorter than JobOptions::minimumEdge, counted per cell (a shared side
     * counts twice).
     * @var sizeConflicts
     * @brief Cells whose nominal size exceeds the size bound over their bounding box.
     * @var transitionConflicts
     * @brief Shared sides whose cell size ratio exceeds JobOptions::adjacentRatio.
     */
    std::uint64_t belowMinimum = 0, edgeConflicts = 0, sizeConflicts = 0, transitionConflicts = 0;
    /**
     * @var terrainConflicts
     * @brief Cells whose certified terrain bound exceeds their footprint tolerance.
     * @var terrainUnknown
     * @brief Cells whose terrain bound is unknown (nonfinite or negative).
     * @var terrainExempt
     * @brief Cells of regions and fixed patches with fitTerrain false, left out of the terrain
     * check.
     */
    std::uint64_t terrainConflicts = 0, terrainUnknown = 0, terrainExempt = 0;
    /**
     * @var largestQuadAspect
     * @brief Quads: the largest cell length over width (means of opposite sides); 0 without
     * quads. A quad's nominal size for the audit is its width, so a requested rectangle is not
     * a size conflict; its length is reported here.
     * @var largestQuadLengthRatio
     * @brief Quads: the largest cell length over the size bound at the cell; 0 without quads or
     * without a bound.
     */
    double largestQuadAspect = 0, largestQuadLengthRatio = 0;
    /**
     * @var nearEquilateralShare
     * @brief Share of delivered triangles whose three angles all lie within 60 +- 15 degrees;
     * 0 without triangles.
     * @var medianSmallestAngle
     * @brief Median over delivered triangles of the smallest angle, in degrees; 0 without
     * triangles.
     * @var nearRectangularShare
     * @brief Share of delivered quads whose four corners all lie within 90 +- 10 degrees; 0
     * without quads.
     * @var largestCornerDeviation
     * @brief Largest departure of a quad corner from 90 degrees, in degrees; 0 without quads.
     */
    double nearEquilateralShare = 0, medianSmallestAngle = 0, nearRectangularShare = 0,
           largestCornerDeviation = 0;
    /**
     * @var slopeRejected
     * @brief Removals refused by slope match (JobOptions::slopeMatchDegrees).
     * @var slopeUnknown
     * @brief Delivered triangles (outside fitTerrain-false patches) whose slope comparison is
     * unknown; counted only with slope match on.
     * @var shapeMoves
     * @brief Vertices moved by the final shape pass (a vertex moved in two passes counts twice).
     */
    std::uint64_t slopeRejected = 0, slopeUnknown = 0, shapeMoves = 0;
    /**
     * @var largestSlopeDeviation
     * @brief With slope match on: the largest angle, in degrees, between a delivered triangle's
     * normal and the reference normal at a sample it covers. Refinement does not use slope, so
     * this can exceed the slope match angle; it is a measure, not a conflict.
     * @var slopeWithinShare
     * @brief With slope match on: the share of covered reference samples within the slope match
     * angle of their triangle; 0 when none was measured.
     */
    double largestSlopeDeviation = 0, slopeWithinShare = 0;
    /// One entry per JobRequest::sizeZones, in order: the cells that meet the zone.
    struct ZoneAudit {
        std::string tag;         ///< SizeZone::tag.
        double maximumSize = 0;  ///< SizeZone::maximumSize.
        double largestSize = 0;  ///< Largest nominal size among the cells that meet the zone.
        std::uint64_t cells = 0; ///< Cells that meet the zone.
        std::uint64_t over = 0;  ///< Of those, cells whose nominal size exceeds maximumSize.
    };
    std::vector<ZoneAudit> zones; ///< One ZoneAudit per JobRequest::sizeZones, in order.
    /**
     * @brief Advisory notes on the input that did not stop the job, in English; empty when
     * there is none. Today: coordinates that look like longitude and latitude in degrees.
     */
    std::vector<std::string> warnings;
    /**
     * @var largestAdjacentRatio
     * @brief Largest nominal-size ratio over all shared sides; 1 when none was measured.
     * @var largestTerrainRatio
     * @brief Largest terrain bound / tolerance over cells with a known bound; 0 when terrain
     * is not checked.
     */
    double largestAdjacentRatio = 1, largestTerrainRatio = 0;
    /// Up to 64 individual exceptions; the counters above hold the totals.
    std::vector<JobException> examples; // At most 64, never one object per cell.
};
/** @brief Owned output of runJob(). */
struct JobResult {
    Mesh mesh; ///< Delivered mesh; empty unless report.complete() is true.
    /**
     * @brief Output vertex index of each JobRequest::points entry when
     * JobOptions::retainInputMapping is set; empty otherwise or when the job did not complete.
     */
    std::vector<Index> inputVertexToOutput;
    JobReport report; ///< Status, counters and diagnostics of the job.
};
/**
 * @brief Feature flags of the native backend, as returned by nativeCapabilities().
 *
 * Every flag is true in this release; MeshKit itself does not read them.
 */
struct Capabilities {
    /**
     * @var qtFree
     * @brief The native core and I/O need no Qt.
     * @var triangles
     * @brief Triangle-only jobs (CellPlan::Triangles) are supported.
     * @var automaticMixed
     * @brief Mixed triangle/quad jobs (CellPlan::AutomaticMixed) are supported.
     */
    bool qtFree = true, triangles = true, automaticMixed = true;
    /**
     * @var terrainProviders
     * @brief Terrain provider callbacks (see Providers) are supported.
     * @var coarsening
     * @brief Coarsening (JobOptions::coarsenPasses) is supported.
     * @var streamingIO
     * @brief Streaming mesh file I/O is supported.
     */
    bool terrainProviders = true, coarsening = true, streamingIO = true;
    /**
     * @var slopeMatch
     * @brief Slope match in coarsening (JobOptions::slopeMatchDegrees) is supported.
     * @var shapePass
     * @brief The final shape pass (JobOptions::shapePasses) is supported.
     */
    bool slopeMatch = true, shapePass = true;
};
/**
 * @brief Feature flags of this native build.
 * @return A default-constructed Capabilities, in which every flag is true.
 */
constexpr Capabilities nativeCapabilities()
{
    return {};
}
// Borrowed immutable inputs for this synchronous call; owned result buffers.
// No mesh is returned on infeasible/cancelled/resource/failed jobs. The native
// backend supports triangles and jointly planned mapped/automatic mixed meshes.
// CompleteWithExceptions is distinct from a certified result. No CRS conversion,
// DEM access, Python callbacks, or file publication occurs inside runJob.
/**
 * @brief Run one meshing job synchronously on the calling thread.
 *
 * Checks the request, plans quad patches when requested, builds and refines the constrained
 * Delaunay triangulation, assembles the mesh, validates it with validateMesh(), and audits
 * constraints, sizes, transitions and terrain. When a planned patch interface does not
 * conform, or (with strict sizing and quad patches present) a transition exceeds
 * JobOptions::adjacentRatio, it retries with the region's spacing halved (required region),
 * the region meshed as triangles (preferred region) or automatic blocks disabled, at most
 * three times. Independent jobs may run on independent threads.
 *
 * @param[in] original Source geometry and options; borrowed and only read during the call.
 * @param[in] providers Callbacks and identity; copied, and called only on this thread
 *            during the call.
 * @param[in,out] events Optional channel (may be nullptr) that receives Stage and Progress
 *                events, a Diagnostic event per retry and one final Completed event. A channel
 *                ignores events after Completed, so use a new one per job.
 * @return Owned result. Complete and CompleteWithExceptions deliver a mesh; Infeasible,
 *         Cancelled, ResourceLimit and Failed return an empty mesh and mapping with the
 *         report. Exceptions raised during an attempt, including from callbacks, are caught
 *         and reported.
 */
JobResult runJob(const JobRequest &, const Providers & = {}, EventChannel *events = nullptr);
}
