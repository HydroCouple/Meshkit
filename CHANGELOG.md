# Changelog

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
