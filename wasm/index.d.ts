/** Coordinates in XY plane units (metres unless `metadata` says otherwise). Raster nodes run west to east, then south to north. */
export interface MeshRequest {
  points: ArrayLike<number>;
  /** kind: 0 outer ring, 1 hole, 2 line (breakline; `closed` makes it a ring), 3 region ring. */
  /**
   * Source paths (0 outer, 1 hole, 2 line, 3 region). `stripWidth` on an open line asks for the desktop's conduit strip
   * of quads (needs `cells: "automaticMixed"`); the report's planning lists it as "conduit:<one-based path index>".
   */
  paths: {kind: 0 | 1 | 2 | 3; vertices: number[]; marker?: number; closed?: boolean; stripWidth?: number}[];
  /** Global upper bound on nominal cell size; 0 means none. */
  maximumSize: number;
  /** Elevation provider; without it vertices take `pointElevations` or `options.flatElevation`. */
  raster?: {columns: number; rows: number; x: number; y: number; dx: number; dy: number; heights: ArrayLike<number>};
  /** One entry per point; NaN samples the raster (or flatElevation). */
  pointElevations?: ArrayLike<number>;
  /** Positive unique ids per point, delivered as `vertexIds`; empty means 1, 2, 3, ... */
  pointIds?: ArrayLike<number>;
  /** Per-point markers delivered as `vertexMarkers`. */
  pointMarkers?: ArrayLike<number>;
  /** Region names for the ids used by `regions`. */
  labels?: {id: number; name: string}[];
  /** Seeds giving a region id to every cell of the constrained component around the seed point. */
  regions?: {x: number; y: number; region: number}[];
  metadata?: {horizontalMetresPerUnit?: number; verticalMetresPerUnit?: number; crs?: string; description?: string};
  /**
   * Graded size field from the request's lines, region rings and marked points: `nearSize` (> 0) at a feature,
   * growing by `gradation` per unit distance up to `maxSize` (0 unbounded); `areaFloor` (squared units) floors
   * the refinement; `regions` cap the size inside a ring (flat XY, three or more pairs). The smaller of the field
   * and `maximumSize` applies. Terrain terms are not available through the bridge.
   */
  /**
   * Graded size field. `features: false` leaves the request's lines and marked points out of its seeds; `terrainBlocks`
   * adds the desktop's Legacy terrain block sizes (a node grid like `raster`, the tolerance in its Z units, output
   * cells of 2^outputLevel nodes, blocks up to 2^maximumLevel nodes, sizes times `scale`) as its terrain term.
   */
  sizeField?: {nearSize: number; gradation?: number; areaFloor?: number; maxSize?: number; maxGridCells?: number; regions?: {ring: ArrayLike<number>; h: number}[];
    features?: boolean;
    terrainBlocks?: {columns: number; rows: number; x: number; y: number; dx: number; dy: number; heights: ArrayLike<number>;
      tolerance: number; outputLevel?: number; maximumLevel?: number; scale?: number}};
  /**
   * Quad region policies (the desktop's quad region layer and subcatchment regions): a closed ring (flat XY, three or
   * more pairs) with holes, a scheme, a spacing cap (0: from the size field) and an attribute that becomes the cells'
   * region id across the ring's constrained component (name it with `labels`). With `cells: "triangles"` regions keep
   * their outlines and spacing but get no quads.
   */
  quadRegions?: {ring: ArrayLike<number>; holes?: ArrayLike<number>[]; attribute?: number;
    mode?: "auto" | "mapped" | "submapped" | "free" | "trianglesOnly"; requireMapped?: boolean; isBackground?: boolean;
    spacing?: number; tag?: string;
    /** Directional spacing along and across `alongAngleDegrees` (degrees counter-clockwise from +x); setting either makes
     *  the spacing a hard requirement with no isotropic fallback. */
    hAlong?: number; hAcross?: number; alongAngleDegrees?: number;
    /** Limit on the ratio of opposite side means; -1 (default) inherits the global limit, 0 is unbounded. */
    aspectMax?: number;
    /** Four ring vertex indices, in ring order, to use as the mapped patch's corners; omitted picks them. */
    corners?: ArrayLike<number>;
    /** False leaves the region's cells out of the terrain tolerance (no refinement or repair against the terrain, counted
     *  as `terrainExempt`): for a channel whose bed you set after meshing. Default true. */
    fitTerrain?: boolean}[];
  /**
   * Size zones: every cell that meets the ring (flat XY, three or more pairs; outside its `holes`) has a nominal size of at
   * most `maximumSize`. The smallest zone wins where zones overlap; `maximumSize` applies outside them; the zone adds no
   * constraint (give the outline as a path for that) and chooses no cell type. With `sizeField` the field grades into
   * the zones. The report lists each zone (`zones`).
   */
  sizeZones?: {ring: ArrayLike<number>; holes?: ArrayLike<number>[]; maximumSize: number; tag?: string}[];
  /** Prebuilt quad patches (makeSweptPatch / makeBankPairPatch), inserted as given; refused with `cells: "triangles"`. */
  fixedPatches?: QuadPatch[];
  /**
   * Terrain break lines (flat XY, two or more pairs each; a loop repeats its first point), e.g. from extractTerrainLines and
   * rankTerrainLines. As the desktop generator, each is cut back from the other constraints, strips, patches and nodes,
   * simplified, split where it folds back and kept when at least `options.minimumTerrainLineLength` long; kept pieces are
   * mesh edges (`terrainEdgeVertices`) that do not bound regions. With `sizeField` they are its steps. With
   * `options.quadsBetweenBreaklines`, facing pieces may become bank-pair quad strips first.
   */
  terrainLines?: ArrayLike<number>[];
  /** Meshing policy; the native job refuses out-of-range values with code "option". */
  options?: {
    minimumTarget?: number;        // advisory minimum nominal size, >= 0 (0 off)
    minimumEdge?: number;          // minimum edge length, >= 0 (0 off)
    minimumAngleDegrees?: number;  // 0..34, default 30
    adjacentRatio?: number;        // 0 off, else >= 1
    flatElevation?: number;        // Z for unauthored vertices without a raster
    coarseningReferenceSize?: number;
    terrainTolerance?: number;     // >= 0; positive enables terrain certification (raster required)
    latticeSpacing?: number;       // smallest hexagonal seeding lattice spacing, >= 0 (0 off)
    stripSizeScale?: number;       // size bound ÷ a strip's target cell size, > 0 (1.22 under Legacy sizing)
    /** Cell shape of conduit and bank-pair strips, length over width, 1..5; default 2 (0.3.3). */
    stripAspect?: number;
    /** Station placement of bank-pair strips: "arcFraction" (default, 0.3.3) or "midline" (cross lines perpendicular to the
     *  corridor midline, cells shortened in bends; the planning decision records the shaping). */
    corridorStations?: "arcFraction" | "midline";
    /** Slope match for coarsening, degrees, 0..45; default 0 (off). A vertex is removed only if every new triangle's
     *  normal is within this angle of the raster's normal at every node it covers. Needs terrainTolerance and a raster. */
    slopeMatchDegrees?: number;
    /** Final shape pass, 0..10 passes; default 0 (off). Free vertices move toward equilateral triangles where the size
     *  bounds, the terrain tolerance and slope match still hold; no constraint vertex moves. */
    shapePasses?: number;
    minimumTerrainLineLength?: number; // shortest terrain line piece kept, >= 0 (0: four floor sizes)
    /** The terrain tolerance rule: constant (default) or scaled with the footprint's target size (needs terrainTolerance). */
    terrainPolicy?: {mode?: "constant" | "targetSize"; referenceSize?: number; minimumTolerance?: number; maximumTolerance?: number};
    smoothingPasses?: number;      // 0..10
    coarsenPasses?: number;        // 0..10
    sizingRepairPasses?: number;   // 0..3, default 2
    repairInsertions?: number;
    strictSizing?: boolean;        // default true: unresolved size conflicts fail the job
    requireTerrainCertification?: boolean;
    retainInputMapping?: boolean;  // default true: fills sourceVertex
    hilbertOrder?: boolean;        // default true: cells along a Hilbert curve, vertices by first use
    coarseningOrder?: "legacyFlatness" | "resolutionAware";
    cells?: "triangles" | "automaticMixed";
    /**
     * The desktop's patch routing (default "unified"). "unified": quad regions, fixed patches and automatic blocks are
     * planned jointly after the conduit strips, kept off the terrain lines the job would keep. "legacy": each four-sided
     * quad region becomes one mapped patch on its own, before the strips (a region a line crosses keeps its quads and the
     * line is cut back); `requireMapped` regions are refused; automatic blocks come from a first, blockless mesh, which is
     * kept when the second pass with them fails (`openBlocksPlaced`, `openBlocksEmbedded`, `openBlockQuads`).
     */
    patchRouting?: "unified" | "legacy";
    automaticBlocks?: boolean;      // automatic open-area quad blocks while planning (default false)
    /**
     * Streets and ditches, as the desktop's "Quads between facing break lines" (default false): two kept terrain line
     * pieces that face each other, near-parallel, with nothing between them and lower ground (sampled from `raster`)
     * between them than outside both, become a bank-pair quad strip. Needs `cells: "automaticMixed"` (off with
     * triangles) and a raster.
     */
    quadsBetweenBreaklines?: boolean;
    maximumAutomaticBlocks?: number; // 1..100000, default 4096
    maximumPatchCells?: number;     // most cells of one mapped patch, default 250 000
  };
  /** Resource caps; defaults 200 000 cells and vertices, 256 MB workspace. */
  limits?: {maxCells?: number; maxVertices?: number; maxWorkspaceMB?: number};
}
export interface MeshReport {
  algorithmVersion: string; constraintAuditPassed: boolean; constraintSegments: number;
  plannedPatches: number; planningRetries: number; inserted: number; removed: number; latticeSeeds: number; stripsPlaced: number; stripsDropped: number;
  /** Bank-pair strips placed between facing terrain lines, and facing pairs whose strip did not fit (see planning). */
  breaklineStrips: number; breaklineStripsDropped: number;
  /** Legacy automatic blocks: blocks placed on the first mesh, of those meshed as quads by the second pass, and its added quads. */
  openBlocksPlaced: number; openBlocksEmbedded: number; openBlockQuads: number;
  /** Terrain lines given, pieces kept (a line cut around a constraint gives several) and lines with no piece kept. */
  terrainLines: number; terrainLinesKept: number; terrainLinesDropped: number;
  belowMinimum: number; edgeConflicts: number; sizeConflicts: number; transitionConflicts: number;
  terrainConflicts: number; terrainUnknown: number; largestAdjacentRatio: number; largestTerrainRatio: number;
  /** Cells of regions and fixed patches with `fitTerrain: false`, left out of the terrain check. */
  terrainExempt: number;
  /** Advisory notes that did not stop the job, e.g. coordinates that look like longitude and latitude in degrees. */
  warnings: string[];
  /** Quads: the largest length over width, and the largest length over the size bound at the cell (a quad's nominal size
   *  for the audit is its width; its length is only reported). 0 without quads. */
  largestQuadAspect: number; largestQuadLengthRatio: number;
  /** Shape: share of triangles with all angles within 60 ± 15 degrees, median smallest triangle angle (degrees), share of
   *  quads with all corners within 90 ± 10 degrees, and the largest quad corner departure from 90 degrees. */
  nearEquilateralShare: number; medianSmallestAngle: number; nearRectangularShare: number; largestCornerDeviation: number;
  /** Slope match: removals it refused, triangles with unknown coverage, the largest deviation (degrees) and the share of
   *  covered raster nodes within the angle; all 0 with slopeMatchDegrees 0. shapeMoves: vertices moved by the shape pass. */
  slopeRejected: number; slopeUnknown: number; largestSlopeDeviation: number; slopeWithinShare: number; shapeMoves: number;
  /** One entry per `sizeZones` entry, in order: the cells that meet the zone, the largest nominal size among them and how
   *  many exceed the zone's maximum. */
  zones: {tag: string; maximumSize: number; largestSize: number; cells: number; over: number}[];
  sharedSides: number;
  /** Patch planning decisions: the region's tag (or "region:<index>"), why, and what it became. */
  planning: {source: string; reason: string; region: number; required: boolean;
    disposition: "triangles" | "accepted" | "repaired" | "requiredFailure"; cells: number; repairRounds: number}[];
  exampleCount: number;
  resolvedOptions: {maximumSize: number; minimumTarget: number; minimumEdge: number; minimumAngleDegrees: number;
    adjacentRatio: number; smoothingPasses: number; coarsenPasses: number; sizingRepairPasses: number;
    strictSizing: boolean; terrainTolerance: number; latticeSpacing: number; slopeMatchDegrees: number; shapePasses: number;
    terrainPolicy: "constant" | "targetSize"};
}
export type MeshResult =
  | {ok: false; status: string; message: string; code?: string; report?: MeshReport}
  | {ok: true; status: string; message: string; code: string; constraintAuditPassed: boolean;
     schemaVersion: number; report: MeshReport;
     xyz: Float64Array; triangles: Uint32Array; triangleRegion: Int32Array;
     quads: Uint32Array; quadRegion: Int32Array;
     edgeVertices: Uint32Array; edgeMarkers: Int32Array;
     /** Edges of the kept terrain lines (vertex pairs): alignment only, not in edgeVertices. */
     terrainEdgeVertices: Uint32Array;
     vertexMarkers: Int32Array; vertexIds: Float64Array; sourceVertex: Uint32Array;
     labels: {id: number; name: string}[];
     metadata: {horizontalMetresPerUnit: number; verticalMetresPerUnit: number; crs: string; description: string}};
/** A quad patch in local indices: vertices (flat XY), quads (four indices each), boundary segments (index pairs). */
export interface QuadPatch {ok?: true; xy: ArrayLike<number>; quads: ArrayLike<number>; boundary: ArrayLike<number>; tag?: string;
  /** As a fixed patch: false leaves its cells out of the terrain tolerance (see quadRegions). Default true. */
  fitTerrain?: boolean}
export type PatchResult = (QuadPatch & {ok: true}) | {ok: false; status: string; message: string};
/** How makeBankPairPatch shaped a midline-station patch; zeros for the arc-fraction rule. */
export interface BankPairShaping {stations: number; turnLimited: number; deviationLimited: number; requestedAlong: number;
  shortestAlong: number; meanAspect: number; largestTurnDegrees: number}
/** A node grid like `raster`: nodes west to east, then south to north; NaN heights unknown. */
export interface TerrainGrid {columns: number; rows: number; x: number; y: number; dx: number; dy: number; heights: ArrayLike<number>}
export type TerrainLinesResult = {ok: true; lines: Float64Array[]} | {ok: false; status: string; message: string};
/**
 * Per-feature simplification limits (the native ConstraintSimplificationPolicy). XY values use the features' common
 * planar frame, Z values the authored elevation units; nothing is converted or clamped, and out-of-range values are
 * refused. Omitted fields take the defaults shown.
 */
export interface SimplificationPolicy {
  /** "preserve" (default) keeps every vertex; "simplify" removes vertices whose replacing shortcut passes every limit. */
  mode?: "preserve" | "simplify";
  /** Largest XY distance of a removed vertex from the shortcut replacing it, >= 0; 0 (default) removes only vertices exactly on it. */
  maxDeviation?: number;
  /** Largest |z - linear interpolation along the shortcut| of a removed vertex, >= 0; only for features with z. 0 (default) keeps exact heights. */
  maxZDeviation?: number;
  /** Vertices turning by more than this many degrees (0 straight on, 180 reversal) stay as corners, as do vertices next to a zero-length edge; [0, 180], default 5. */
  maxTurnDegrees?: number;
  /** Rings only: largest |area change| / |original area|, [0, 1] or exactly -1 (off); default 0.001. A failing ring is restored. */
  maxAreaChangeFraction?: number;
  /** Rings only: largest absolute area change in squared XY units, >= 0 or exactly -1 (off, default). A ring whose area changes sign or vanishes is always restored. */
  maxAreaChange?: number;
  /** XY distance a shortcut keeps from original segments outside its span and from protected points, unless an endpoint lies on them; 0 (default) is off. */
  minimumClearance?: number;
}
/**
 * One constraint polyline or ring. It is a ring when `closed` or when its last XY pair repeats its first (that
 * duplicate is kept and needs the first vertex's z). `role` is the feature's meaning for the mesh audit (default
 * "line"); simplification copies it and the audit checks it is unchanged. Ids are copied to the output and prefix
 * error messages; uniqueness is not checked.
 */
export interface SimplificationFeature {
  id: string;
  /** Flat XY, two or more finite pairs. */
  xy: ArrayLike<number>;
  /** Optional authored elevations, one finite value per XY pair; never changed, compared with maxZDeviation. */
  z?: ArrayLike<number>;
  closed?: boolean;
  role?: "line" | "domain" | "hole" | "protected";
  policy?: SimplificationPolicy;
}
/** Outcome of one feature, in input order. */
export interface SimplificationChange {
  id: string;
  /** Vertices removed (input count minus output count). */
  removed: number;
  /** An accepted edit was reverted: a ring area limit failed, output shortcuts of different features crossed, or a feature sharing its segments was reverted. */
  rolledBack: boolean;
  /** The original was kept because the work budget or workspace estimate ran out (then every feature is). */
  budgetRetained: boolean;
  /** Largest XY distance of a removed vertex from its shortcut; 0 when nothing was removed. */
  maxDeviation: number;
  /** Largest Z deviation of a removed vertex from linear interpolation along its shortcut; 0 when nothing was removed. */
  maxZDeviation: number;
  /** Rings: absolute area change in squared XY units; 0 for lines and reverted edits. */
  areaChange: number;
  /** Candidate shortcuts refused; each was split at its worst vertex and both halves retried. */
  rejectedShortcuts: number;
}
/**
 * The independent audit of the result (auditConstraintSimplification): ok only when it finished without a violation.
 * Examples are the first 20 violations: the feature id (or "pin" / "graph"), the vertex, segment or pin index
 * (-1 when none) and the message.
 */
export interface SimplificationAudit {
  ok: boolean; error: string; examples: {featureId: string; segment: number; message: string}[];
  featuresChecked: number; segmentsChecked: number; maximumXYDeviation: number; maximumZDeviation: number;
}
export type SimplificationResult =
  | {ok: true; features: {id: string; xy: Float64Array; z?: Float64Array}[]; changes: SimplificationChange[];
     /** Exact segments, and canonical chains, owned by more than one feature (simplified once under the strictest owner policy). */
     sharedSegments: number; sharedChains: number; audit: SimplificationAudit}
  | {ok: false; error: string; audit?: SimplificationAudit};
export default function createMeshKit(options?: {locateFile?: (name: string) => string}):
  Promise<{
    runJob(request: MeshRequest): MeshResult;
    /**
     * A swept corridor: the centerline (flat XY) offset ±width/2, `across` quads per station, stations every `along`
     * (0: at vertices); `aspect` > 0 (at most 8) sets the station spacing to aspect × width / across instead (then `along`
     * must be 0).
     */
    makeSweptPatch(spec: {centreline: ArrayLike<number>; width: number; across: number; along?: number; aspect?: number; tag?: string}): PatchResult;
    /**
     * A bank-pair corridor: `across` quads between two bank polylines (flat XY). With `along` (and no `aspect`) the
     * stations are the union of the banks' vertices by arc fraction, subdivided to `along`. With `aspect` > 0 (at most 8,
     * `along` 0) the stations are midline stations: cross lines perpendicular to the corridor midline meeting both banks,
     * cells aspect × local width / across long, shortened where the midline turns by more than `maximumTurnDegrees`
     * (default 15) over one cell or where a bank chord would leave a bank vertex more than `bankDeviation` (default a tenth
     * of the local width) away; the result's `shaping` says how many stations each rule added.
     */
    makeBankPairPatch(spec: {bankA: ArrayLike<number>; bankB: ArrayLike<number>; across: number; along?: number; aspect?: number;
      maximumTurnDegrees?: number; bankDeviation?: number; tag?: string}): PatchResult & {shaping?: BankPairShaping};
    /**
     * The desktop's terrain break-line detector: lines (flat XY; a loop repeats its first point) where the grid bends
     * sharply. `tolerance` (> 0, Z units) is the break strength a line must reach; it grows through nodes of at least
     * `lowRatio` (default 0.7) times that; lines of fewer than `minPixels` points (default 5) are dropped.
     */
    extractTerrainLines(spec: {grid: TerrainGrid; tolerance: number; lowRatio?: number; minPixels?: number}): TerrainLinesResult;
    /**
     * The desktop's ranking: the `maxKeep` lines with the largest integrated step |z(left) - z(right)| sampled `offset`
     * to either side, in input order. The grid is sampled as the desktop's terrain reference: bilinear between nodes, the
     * outer value held up to one spacing beyond the outer nodes, NaN where a supporting node is unknown.
     */
    rankTerrainLines(spec: {lines: ArrayLike<number>[]; grid: TerrainGrid; offset: number; maxKeep: number}):
      {ok: true; lines: Float64Array[]; kept: number; smallestStep: number} | {ok: false; status: string; message: string};
    /**
     * The desktop's constraint preparation under its "Preserve authored geometry" and "Bounded simplification"
     * policies: one simplification pass over the whole graph (domains, holes, lines, region and patch outlines), then
     * the independent audit of that result with the same protected points. Vertices are only removed, never moved.
     * `protectedPoints` (flat XY) are points no shortcut may pass through or sweep over, e.g. coupled nodes. At most
     * 100 000 features and 400 000 vertices. `ok` only when the input is valid and the audit passed; a failed audit
     * gives ok false with the audit and no features.
     */
    simplifyConstraints(spec: {features: SimplificationFeature[]; protectedPoints?: ArrayLike<number>}): SimplificationResult;
  }>;
