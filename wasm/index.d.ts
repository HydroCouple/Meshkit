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
    spacing?: number; tag?: string}[];
  /** Prebuilt quad patches (makeSweptPatch / makeBankPairPatch), inserted as given; refused with `cells: "triangles"`. */
  fixedPatches?: QuadPatch[];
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
    /** The terrain tolerance rule: constant (default) or scaled with the footprint's target size (needs terrainTolerance). */
    terrainPolicy?: {mode?: "constant" | "targetSize"; referenceSize?: number; minimumTolerance?: number; maximumTolerance?: number};
    smoothingPasses?: number;      // 0..10
    coarsenPasses?: number;        // 0..10
    sizingRepairPasses?: number;   // 0..3, default 2
    repairInsertions?: number;
    strictSizing?: boolean;        // default true: unresolved size conflicts fail the job
    requireTerrainCertification?: boolean;
    retainInputMapping?: boolean;  // default true: fills sourceVertex
    coarseningOrder?: "legacyFlatness" | "resolutionAware";
    cells?: "triangles" | "automaticMixed";
    automaticBlocks?: boolean;      // automatic open-area quad blocks while planning (default false)
    maximumAutomaticBlocks?: number; // 1..100000, default 4096
    maximumPatchCells?: number;     // most cells of one mapped patch, default 250 000
  };
  /** Resource caps; defaults 200 000 cells and vertices, 256 MB workspace. */
  limits?: {maxCells?: number; maxVertices?: number; maxWorkspaceMB?: number};
}
export interface MeshReport {
  algorithmVersion: string; constraintAuditPassed: boolean; constraintSegments: number;
  plannedPatches: number; planningRetries: number; inserted: number; removed: number; latticeSeeds: number; stripsPlaced: number; stripsDropped: number;
  belowMinimum: number; edgeConflicts: number; sizeConflicts: number; transitionConflicts: number;
  terrainConflicts: number; terrainUnknown: number; largestAdjacentRatio: number; largestTerrainRatio: number;
  sharedSides: number;
  /** Patch planning decisions: the region's tag (or "region:<index>"), why, and what it became. */
  planning: {source: string; reason: string; region: number; required: boolean;
    disposition: "triangles" | "accepted" | "repaired" | "requiredFailure"; cells: number; repairRounds: number}[];
  exampleCount: number;
  resolvedOptions: {maximumSize: number; minimumTarget: number; minimumEdge: number; minimumAngleDegrees: number;
    adjacentRatio: number; smoothingPasses: number; coarsenPasses: number; sizingRepairPasses: number;
    strictSizing: boolean; terrainTolerance: number; latticeSpacing: number; terrainPolicy: "constant" | "targetSize"};
}
export type MeshResult =
  | {ok: false; status: string; message: string; code?: string; report?: MeshReport}
  | {ok: true; status: string; message: string; code: string; constraintAuditPassed: boolean;
     schemaVersion: number; report: MeshReport;
     xyz: Float64Array; triangles: Uint32Array; triangleRegion: Int32Array;
     quads: Uint32Array; quadRegion: Int32Array;
     edgeVertices: Uint32Array; edgeMarkers: Int32Array;
     vertexMarkers: Int32Array; vertexIds: Float64Array; sourceVertex: Uint32Array;
     labels: {id: number; name: string}[];
     metadata: {horizontalMetresPerUnit: number; verticalMetresPerUnit: number; crs: string; description: string}};
/** A quad patch in local indices: vertices (flat XY), quads (four indices each), boundary segments (index pairs). */
export interface QuadPatch {ok?: true; xy: ArrayLike<number>; quads: ArrayLike<number>; boundary: ArrayLike<number>; tag?: string}
export type PatchResult = (QuadPatch & {ok: true}) | {ok: false; status: string; message: string};
export default function createMeshKit(options?: {locateFile?: (name: string) => string}):
  Promise<{
    runJob(request: MeshRequest): MeshResult;
    /** A swept corridor: the centerline (flat XY) offset ±width/2, `across` quads per station, stations every `along` (0: at vertices). */
    makeSweptPatch(spec: {centreline: ArrayLike<number>; width: number; across: number; along?: number; tag?: string}): PatchResult;
    /** A bank-pair corridor: `across` quads between two bank polylines (flat XY), stations every `along` on the longer bank. */
    makeBankPairPatch(spec: {bankA: ArrayLike<number>; bankB: ArrayLike<number>; across: number; along?: number; tag?: string}): PatchResult;
  }>;
