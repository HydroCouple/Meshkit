# Changelog

## Unreleased

Added:

- `plan::joinCorridors` (`meshkit/corridorjoin.hpp`; Python `join_corridors`):
  runs the quads of side corridors (tributaries, ditches, side streets) into the
  quads of the corridor they meet. The main corridor gains stations where a
  branch opens onto its side, the branch's last rows turn to lie along that side
  (on curves where a straight turn would be too sharp), and the patches returned
  share vertices exactly, for `fixedPatches`. Branches nearly opposite one
  another share one set of stations. A branch that cannot be joined within the
  limits comes back as given with the reason. Existing requests produce the same
  meshes.

Fixed:

- Python `make_swept_patch` and `make_bank_pair_patch` return `fit_terrain`, as
  documented.

## 0.4.1 — 2026-12-21

Documentation, process and one reporting fix; meshes and the native API are
unchanged from 0.4.0.

- Python `capabilities()["version"]` reports the build's version; it had
  said `"0.2.0"` since 0.2.0.
- The Python type stub `meshkit/_meshkit.pyi` declares `make_swept_patch` and
  `make_bank_pair_patch`, so the Python manual builds again, and its API page
  lists them under Corridor patches.
- The C++ manual builds again: `JobRequest` has its description back (it had
  been attached to `SizeZone`), and the members 0.4.0 added without doc
  comments have them (`CorridorStations` values, `SlopeCheck::within`,
  `JobReport::largestQuadLengthRatio` and `JobReport::zones`).
- `dev` is the staging branch: fix and feature branches, and pull requests
  from contributors, target `dev`; `main` moves only by bringing in `dev`, and
  releases are tagged on `main`. CI, CodeQL and Documentation also run on
  `dev` (CONTRIBUTING.md).

## 0.4.0 — 2026-12-21

Size zones, exact region caps, corridor cell shape, slope match in coarsening
and a final shape pass, with fixes for the four problems a downstream
river-channel mesher reported against 0.3.3 and the longitude/latitude note
they asked for. Default options leave existing meshes unchanged, except that a
quad region's spacing now caps only the cells that meet its ring rather than
its bounding box.

Added (zones and shape):

- `JobRequest::sizeZones` (Python `size_zones`, WebAssembly `sizeZones`): a
  polygon with holes and a maximum nominal cell size inside, for triangles and
  quads alike. The smallest zone wins where they overlap; the zones grade into
  a size field; a zone below the minimum target is noted in the warnings.
  `JobReport::zones` (`zones`) counts each zone's cells, their largest size
  and how many exceed the zone. A zone adds no constraint and chooses no cell
  type.
- `plan::regionMeetsBox` and `plan::ringMeetsBox`: a footprint meets a region
  where it crosses or lies inside the ring and outside its holes. The size
  field's region overrides (`plan::SizeFieldOptions::Region`, now with
  `holes`), the job's quad-region spacing caps and the new zones all use it,
  so a concave, holed or diagonal region no longer refines the ground inside
  its bounding box, and a region narrower than a cell still binds the cells it
  crosses. `MeshGenerator::addSizeZone` brings zones to the Qt generator.
- `JobOptions::stripAspect` (`strip_aspect`, `stripAspect`; 1 to 5, default 2,
  the fixed 2 of 0.3.3): the length over width of conduit-strip and bank-pair
  cells. The size along the line still caps the length, and the planning
  decision says when it did.
- `JobOptions::corridorStations` (`corridor_stations`, `corridorStations`):
  `Midline` places bank-pair stations on cross lines perpendicular to the
  corridor midline, `stripAspect` times the local width over the rows apart,
  shortened where the midline turns by more than 15 degrees over one cell or a
  bank chord would leave a bank vertex more than a tenth of the width away.
  The default, `ArcFraction`, is 0.3.3's rule. `plan::BankPairPatch` gained
  `aspect`, `maximumTurnDegrees` and `bankDeviation`, `plan::SweptPatch`
  gained `aspect`, and `plan::makeBankPairPatch` reports a
  `plan::BankPairShaping` (stations, how many the bend and deviation rules
  shortened, the largest turn). Python gained `make_swept_patch`,
  `make_bank_pair_patch`, `fixed_patches` and `strip_widths`; the WebAssembly
  builders take the same fields and return `shaping`.
- The Qt layer carries the same shape and terrain choices: `mesh::SweptPatch::aspect`,
  `mesh::BankPairPatch::aspect`, `maximumTurnDegrees` and `bankDeviation` reach the native
  builders; `mesh::PatchMesh::fitTerrain` (default true) lets `MeshGenerator::addPatch` take a
  fixed patch that misses the terrain tolerance, counted in
  `GenerationStats::terrainExemptCells`, where before generation failed; and
  `GenerationOptions::conduitStripAspect` (1 to 5, default 2) sets the conduit-strip cell
  shape, as `JobOptions::stripAspect` does for the job.
- `JobReport::largestQuadAspect` and `largestQuadLengthRatio`
  (`largest_quad_aspect`, `largest_quad_length_ratio`): the largest quad
  length over width, and over the size bound at the cell.
  `plan::PatchLimits::lengthFactor` bounds a mapped cell's length; the job
  sets it to the strip aspect for strips and leaves regions and fixed patches
  unbounded.
- Python options `lattice_spacing`, `strip_size_scale`, `patch_routing` and
  `quads_between_breaklines`, and WebAssembly quad-region fields `hAlong`,
  `hAcross`, `alongAngleDegrees`, `aspectMax` and `corners`, which the native
  API already had.

Added (slope and shape):

- `JobOptions::slopeMatchDegrees` (`slope_match_degrees`,
  `slopeMatchDegrees`; 0 to 45, default 0 = off): coarsening removes a free
  vertex only if every new triangle's normal lies within the angle of the
  terrain's normal at every raster node it covers. Unknown coverage refuses
  the removal. Vertical and horizontal units are reconciled from the metadata.
  It needs a terrain tolerance and the new `Providers::terrainSlope`, which
  `RasterSurface::providers()` sets from `RasterSurface::slope()`: a node
  normal comparison that first tries a gradient-range pyramid (built once, on
  first use) and scans the covered nodes only when that cannot certify.
- `JobOptions::shapePasses` (`shape_passes`, `shapePasses`; 0 to 10, default
  0): a final shape pass after terrain insertion, coarsening and sizing
  repair. Each free vertex moves toward the mean of the apexes that would make
  its triangles equilateral, its height read again at the new place; the move
  is kept only if the smallest angle around it does not fall and the size
  bounds, the certified terrain tolerance and slope match still hold. No
  constraint, pin or patch vertex moves and no edge is flipped. With
  coarsening on, removals that tie on flatness go first where they leave the
  better smallest angle.
- Report fields, always: `nearEquilateralShare` (triangles with all angles in
  60 ± 15 degrees), `medianSmallestAngle`, `nearRectangularShare` (quads with
  all corners in 90 ± 10 degrees) and `largestCornerDeviation`; with slope
  match: `slopeRejected`, `slopeUnknown`, `largestSlopeDeviation` and
  `slopeWithinShare`; and `shapeMoves`. Python and WebAssembly carry them in
  their own spelling.
- The CDT (`QualityOptions::slopeMatchDegrees`, `terrainSlope`,
  `shapePasses`; `QualityReport::coarsenRejectedSlope`, `shapeMoves` and
  their skip flags) and the Qt generator (`GenerationOptions::
  slopeMatchDegrees`, `shapePasses`, `RefineHook::terrainSlope`) carry the
  same rules.

Fixed:

- A quad region or fixed patch whose corner is computed as a point on a slanted
  boundary or line segment, and so lies a few ulps off it, failed with
  `cdt: constraint crosses another constraint` (near the origin as well as at
  state-plane coordinates). The job now moves a corner within 1e-9 of the
  coordinate magnitude onto the segment and splits the segment there, and
  splits a segment at the stations of a patch side that runs along it, so the
  boundary and the patch share those vertices. Corners exactly on a segment
  are handled as before.
- A fixed patch of rectangular cells was refused with `Mapped cell exceeds its
  footprint size limit` once a nearby line's graded size reached it, because
  the cell was judged by its equal-area side; planned 3:1 cells were refined
  to squares for the same reason. A mapped cell now passes the bound by its
  equal-area side or by its width (`plan::assessPlannedPatch`), and the
  sizing audit judges a quad the same way. The cell's length is not bounded
  by this check.
- `RasterSurface` answered NaN outside its node centres, so a mesh area that
  reached the extent a raster's pixels cover failed with `Elevation provider
  returned a nonfinite delivered height`. It now holds the outer node's value
  up to one node spacing beyond the node extent, in `elevation()` and in
  `query()`, the rule the desktop and the WebAssembly line-ranking sampler
  already applied.

Added (0.3.3 feedback):

- `plan::QuadRegion::fitTerrain` and `plan::PatchMesh::fitTerrain` (Python
  `fit_terrain`, WebAssembly `fitTerrain`; default true). False leaves the
  region's or fixed patch's cells out of the terrain tolerance: no refinement
  or repair against the terrain, and the audit counts them as
  `JobReport::terrainExempt` (`terrain_exempt`, `terrainExempt`) instead of
  checking them. For a channel whose bed the caller sets after meshing, where
  a hydro-flattened lidar surface is the water, not the bed; on 0.3.3 a 0.25
  tolerance turned such a channel's 112 quads into 7,168.
- `JobReport::warnings` (`warnings` in Python and WebAssembly): advisory notes
  that did not stop the job. One is issued, with a `Severity::Warning`
  diagnostic event, when every coordinate lies within 180 by 90, the extent is
  at most 10 units and the requested cell size is at least that extent: the
  input looks like longitude and latitude in degrees.

Changed:

- Messages name their places: `cdt: constraint crosses another constraint`
  gives both segments and where they meet; `The patch crosses a protected
  boundary or line` gives the patch side and the segment; the footprint
  refusal gives the cell, its size, its width and the limit; the nonfinite
  height failure gives the count and the first location.
- Patches are certified against the heights their cells are delivered with
  (authored heights first, then the provider's), as the final audit judges
  them.

## 0.3.3 — 2026-12-19

A mesh can carry the red-green refinement tree it is the conforming closure of,
for the engine's 2D adaptive mesh refinement (release 1), and the resolution
settings know the mesher mode that builds one.

Added:

- `MeshResult::refineBase` / `refineSplit` (`RefinementBaseRow`,
  `RefinementSplitRow`) and `hasRefinement()`: the `[2D_REFINEMENT]` rows,
  `BASE V1 V2 V3` and `SPLIT NODE M12 M23 M31`, in tree order. `InpMeshWriter`
  writes the section after the cells on every path (section text, sidecar,
  inline, attribute patch) in the engine's own layout and strips it with the
  other mesh sections; `InpMeshReader` reads it back verbatim. A mesh without
  rows writes nothing new.
- `ResolutionSettings::Terrain::Hierarchical` with `hierarchyLevels` (1 to 4):
  the base mesh at the target size, then refinement by elevation error through
  the engine's refinement forest, level by level. Serialized as
  `"terrain": "hierarchical"` and `"hierarchyLevels"`; older readers fall back
  to adaptive.

## 0.3.2 — 2026-12-09

Meshes leave a job in Hilbert order on every path, as the desktop generator
already delivered them. Version 0.3.1 was tagged on these sources without a
version bump, so it has no wheels; 0.3.2 is the same code with the version
declared.

Added:

- `meshkit::reorderHilbert` renumbers a mesh's cells along a 16-bit Hilbert
  curve over the vertex bounding box (triangles before quads, stable) and its
  vertices by first use; a pure permutation that remaps edges, paths, aliases,
  ids and markers. The keys are those of the desktop
  `mesh::reorderMeshHilbert`.
- `JobOptions::hilbertOrder` (default true; native, Python and WebAssembly):
  a complete job delivers its mesh in that order, with
  `JobResult::inputVertexToOutput` and the report's example cells referring
  to the delivered numbering. False keeps the generation order.

Changed:

- A quad's centroid is the area centroid of its two halves weighted by signed
  area, so a non-convex quad gets its true centroid; the desktop's can differ
  in the last bits.

## 0.3.0 — 2026-12-01

The desktop generator's remaining meshing behavior moves into the native core
(`meshkit::core`, `meshkit::runtime`), and a browser can run mesh jobs
through WebAssembly bindings.

Added:

- Terrain break lines: `extractTerrainLines` ports the desktop's break-line
  detector and ranking (smoothed Hessian curvature, non-maximum suppression,
  hysteresis, tracing, minimum length). `JobRequest::terrainLines` meshes
  them as non-barrier edges, prepared after the patches as the desktop's
  Legacy routing does; `JobOptions::quadsBetweenBreaklines` lays bank-pair
  strips of quads between facing lines (streets, ditches).
- Conduit strips: `JobRequest::stripWidths` places the desktop generator's
  strips of quads along open lines, with its cuts at turns, end set-backs,
  sizing and fit checks. `JobReport::stripsPlaced` and `stripsDropped`
  count every strip; strip decisions follow the quad region decisions in
  the planning list.
- Terrain sizing: `TerrainBlockSizes` ports the desktop's Legacy terrain
  block sizing (largest dyadic block within a vertical tolerance of the
  bilinear surface); `JobRequest::sizeFieldFeatures` grades the size field;
  `JobOptions::terrainPolicy` carries the constant or scaled tolerance rule.
- `JobOptions::latticeSpacing` seeds one hexagonal lattice per size band
  before refinement, as the desktop generator, so open ground stays
  near-equilateral; `JobReport::latticeSeeds` counts the points.
- `JobOptions::patchRouting` offers the desktop's Legacy patch routing
  beside Unified planning: each quad region mapped on its own before the
  strips, automatic open blocks from the desktop's pilot pass.
- WebAssembly bindings (`wasm/`, `@hydrocouple/meshkit-wasm`): `runJob` runs
  a mesh job in the browser and returns the owned buffers and the report.
  The bindings marshal the graded size field, quad regions, corridor
  patches and open blocks, the terrain tolerance rule, and
  `simplifyConstraints` with the independent audit the desktop runs.

Fixed:

- A planned quad region is outlined by its patch boundary rather than its
  ring, so a skewed or bent region no longer fails with "constraint crosses
  another constraint".

Breaking (Qt targets, transitional per CONTRIBUTING Section 8):

- `mesh::InfilLookupTable::applyFallback` says whether keys no entry lists
  receive the `fallback` row; an explicit None fallback switches infiltration
  off for those cells. `saveLookupTableCsv` writes the `*` row only when it
  is set and `loadLookupTableCsv` sets it when a `*` row is read, so a table
  built in code must set it to keep its fallback. Before, a non-None fallback
  was written unconditionally and a None one was dropped.

Documentation:

- A documentation site, built by a new Documentation workflow and published
  to GitHub Pages from `main`: Doxygen reference for the C++ library, with the
  project's Markdown pages, and Sphinx documentation for the Python package
  (install, quickstart, guides to requests, results, source preparation and
  files, and the API reference). Both builds fail on warnings.
- `python/meshkit/_meshkit.pyi`: a type stub documenting the native
  extension's functions, `MeshResult` and `Job`.
- Doxygen comments for every class, function, member, enum value and namespace
  of the C++ library (about 1,300 were undocumented), written from the
  implementation; the Documentation workflow now fails on undocumented code.
- Corrected existing comments that disagreed with the code, among them: ten
  `@file` names that pointed at the old Qt header names; `Limits::maxWork`
  (20 billion applies only to the job's own counter); `SizeField::build`
  (a failed build can leave `isValid()` true); `QualityReport::capped` and
  `blockedByFixed`; `MeshEdgeBC::operator==` (also compares `wallDrag`);
  `QuadRegionMode::Submapped` and `Free` (classifications that the generator
  meshes like `Mapped`); and `NATIVE_API.md` on the work limit.
- The manuals adopt the HydroCouple website theme (dark mode, menu of the
  live manuals) and are built with Doxygen 1.17.0, pinned and checksummed in
  the Documentation workflow.
- American spelling in comments, docstrings, documentation and messages;
  identifiers, saved values, file names and keywords keep their spelling.

## 0.2.0 — first standalone release

MeshKit moves out of the OpenSWMM GUI repository (`libraries/meshkit`) into its
own repository, with its history. Apart from the addition and fixes below, the
library is unchanged from the GUI's 2026-11-12 copy; what is new is the
repository around it.

Added:

- Initial cell velocity: `MeshTriangle::initU` and `initV` (m/s whatever the
  project units; 0, 0 = at rest), read from and written to the
  `[2D_INITIAL_VELOCITY]` section, offered as the `initU`/`initV` cell
  parameters and kept through quad pairing. An external mesh file's section
  wins over the `.inp`'s. Ported from the GUI's copy (2026-11-13).

Fixed:

- The robust predicates are compiled without floating-point contraction
  (`-ffp-contract=off`). GCC fuses multiply-adds by default wherever the CPU has
  FMA, which every arm64 CPU does; a fused multiply-add skips a rounding the
  exact `orient2d`/`incircle` arithmetic depends on. On Linux arm64 that made
  constraint insertion and point location fail (`meshkit_meshcdt_test`,
  `meshkit_meshgenerator_v2_test`); Apple Clang can fuse within an expression.
- macOS wheels for x86_64, which cibuildwheel cross-builds on arm64 runners,
  now contain x86_64 code: `setup.py` passes the architecture named in
  `ARCHFLAGS` to CMake, and always sets one, so a reused build tree cannot keep
  another.

Repository:


- Builds, tests and installs on its own (`cmake -S .`); consumers use
  `find_package(MeshKit)` or fetch a tagged release with `FetchContent`.
- Continuous integration: the Qt-free targets on Linux, macOS and Windows, and
  the Qt targets on Linux. macOS jobs run on `macos-latest` (GitHub retired the
  `macos-14` runners).
- Release wheels: on a `v*` tag, cibuildwheel builds the Python package for
  CPython 3.10–3.13 on Linux, macOS and Windows and publishes it, with an sdist,
  to PyPI as `hydrocouple.meshkit` (`pip install hydrocouple.meshkit`, then
  `import meshkit`; PyPI refuses the name `meshkit` as too close to the
  unrelated `mesh-kit`). The release refuses a tag that does not match the
  version in `CMakeLists.txt` and `setup.py`.
- Apache-2.0 (rights-holder authorization recorded in RELICENSING.md); the
  vendored robust predicates keep their public-domain notice.
- Project governance shared with the other HydroCouple repositories:
  contribution guide, individual and corporate CLAs, Code of Conduct, security
  policy, privacy statement, authors, citation metadata (CITATION.cff,
  .zenodo.json), issue templates, and CodeQL and OpenSSF Scorecard workflows.
