Requests and options
====================

A meshing job is described by one :class:`dict`, passed to :func:`meshkit.run`
or :func:`meshkit.start`. Every mapping in it must be a :class:`dict`; an unknown
key or a value of the wrong type raises :class:`ValueError` before the job
starts. Values that are well-typed but inconsistent (an option out of range,
mismatched array lengths, missing units) do not raise: the job finishes with
status ``infeasible`` and a code such as ``option``, ``size_range`` or
``units_required`` in its report.

.. _requests:

The request
-----------

.. list-table::
   :header-rows: 1
   :widths: 22 28 50

   * - Key
     - Type
     - Meaning
   * - ``points``
     - float64 buffer ``(N, 2)`` or rows ``[x, y]``
     - **Required.** Source points in one Cartesian XY frame, at most 20 million.
       Paths index them from zero. Exact XY duplicates share one vertex.
   * - ``paths``
     - list of :class:`dict`
     - Constraint paths over ``points``; see `Paths`_. An ``outer`` path is
       required.
   * - ``options``
     - :class:`dict`
     - Sizing, cell and quality options; see `Options`_.
   * - ``metadata``
     - :class:`dict`
     - Units and description; see `Metadata`_.
   * - ``point_elevations``
     - sequence of float, one per point
     - Authored heights. NaN takes the height from the terrain raster (or
       ``flat_elevation`` without one). Coincident points must agree.
   * - ``point_ids``
     - sequence of int64, one per point
     - External IDs of the vertices made from these points
       (:attr:`~meshkit.MeshResult.vertex_ids`); default: one-based point
       order. Generated vertices get IDs above the highest. A point that shares
       a vertex with an earlier one keeps its ID as an alias
       (:attr:`~meshkit.MeshResult.alias_ids`).
   * - ``point_markers``
     - sequence of int32, one per point
     - Markers of those vertices (:attr:`~meshkit.MeshResult.vertex_markers`),
       kept the same way.
   * - ``quad_regions``
     - list of :class:`dict`
     - Areas to fill with quadrilaterals; see `Quadrilateral regions`_.
   * - ``size_field``
     - :class:`dict`
     - Sizes that grade away from the constraints; see `Size field`_.
   * - ``size_zones``
     - list of :class:`dict`
     - Polygons with a maximum cell size inside; see `Size zones`_.
   * - ``fixed_patches``
     - list of :class:`dict`
     - Quadrilateral patches inserted as given, from
       :func:`meshkit.make_swept_patch` or :func:`meshkit.make_bank_pair_patch`;
       see `Fixed patches`_.
   * - ``strip_widths``
     - sequence of float, one per path
     - With ``"mixed"`` cells, a positive width on an open ``line`` path fills
       a strip of that width along it with quadrilaterals (a conduit); 0 for
       the other paths. Their shape follows ``strip_aspect``.
   * - ``region_seeds``
     - list of ``{"point": [x, y], "region": int}``
     - Assign a region number to the constrained area containing each point.
       A seed must lie strictly inside the domain; conflicting seeds fail.
   * - ``labels``
     - list of ``{"id": int, "name": str}``
     - Names for region numbers, carried into the result and ``.mkb`` files.

Paths
~~~~~

.. list-table::
   :header-rows: 1
   :widths: 22 18 60

   * - Key
     - Default
     - Meaning
   * - ``vertices``
     - —
     - **Required.** Indexes into ``points``.
   * - ``kind``
     - ``"line"``
     - ``"outer"`` bounds the domain (outer paths form a union), ``"hole"`` is
       subtracted from it, ``"region"`` and ``"line"`` force mesh edges along
       themselves; ``"terrain"`` does too but does not bound region labels.
   * - ``closed``
     - ``False``
     - Outer, hole and region paths close implicitly; a line or terrain path
       closes only when this is true.
   * - ``marker``
     - ``0``
     - Integer carried with the path.
   * - ``id``
     - ``0``
     - Integer identifier carried with the path.

Crossing paths must be split at their intersections before meshing:
:func:`meshkit.prepare_sources` does not node crossings, and the job rejects
them. Exactly shared vertices and overlapping stretches need no welding.

Metadata
~~~~~~~~

.. list-table::
   :header-rows: 1
   :widths: 30 15 55

   * - Key
     - Default
     - Meaning
   * - ``horizontal_metres_per_unit``
     - ``1``
     - Metres per XY unit. Must be positive.
   * - ``vertical_metres_per_unit``
     - ``1``
     - Metres per Z unit. Must be positive.
   * - ``units_known``
     - ``True``
     - False refuses the job (code ``units_required``).
   * - ``crs``
     - ``""``
     - Coordinate reference system text, stored, never used to transform.
   * - ``description``
     - ``""``
     - Free text, stored with the mesh.

Sizes and distances are in XY units; heights and terrain tolerances in Z units.

.. _options:

Options
-------

.. list-table::
   :header-rows: 1
   :widths: 30 16 54

   * - Key
     - Default
     - Meaning
   * - ``cells``
     - ``"triangles"``
     - ``"triangles"``, or ``"mixed"`` to plan mapped quadrilateral patches with
       triangle infill.
   * - ``maximum_size``
     - ``0``
     - Largest nominal cell size; 0 sets no global limit.
   * - ``minimum_target``
     - ``0``
     - Advisory smallest target size; constraints may still need smaller cells.
       0 uses a quarter of ``maximum_size``. Must not exceed ``maximum_size``.
   * - ``minimum_edge``
     - ``0``
     - Shortest edge allowed in the result; 0 does not check.
   * - ``minimum_angle_degrees``
     - ``30``
     - Smallest triangle angle refinement aims for; at most 34.
   * - ``adjacent_ratio``
     - ``0``
     - Largest size ratio between neighbouring cells; 0 does not check,
       otherwise at least 1.
   * - ``flat_elevation``
     - ``0``
     - Height used where neither an authored height nor a raster applies.
   * - ``smoothing_passes``
     - ``0``
     - Vertex smoothing passes, 0–10.
   * - ``coarsen_passes``
     - ``0``
     - Passes that remove generated vertices where sizing allows (and, with a
       raster, where the terrain bound is certified), 0–10.
   * - ``slope_match_degrees``
     - ``0``
     - Slope match for coarsening, 0–45 degrees (0 off). A generated vertex is
       removed only if every new triangle's normal lies within this angle of
       the raster's normal at every node the triangle covers, on top of the
       size, angle and terrain-tolerance tests; a node whose normal is unknown
       refuses the removal. The tolerance bounds how far the surface is off
       vertically, slope match how far its direction is off. Needs
       ``terrain_tolerance`` and a raster. Refinement does not look at slope,
       so it keeps only what refinement placed.
   * - ``shape_passes``
     - ``0``
     - Final shape pass, 0–10 passes (0 off). After terrain refinement,
       coarsening and sizing repair, each generated vertex not on a constraint
       moves toward the place that makes its triangles most nearly
       equilateral. Its height is read again there, and the move is kept only
       if the smallest angle around it does not fall and every triangle still
       meets the size bounds, the terrain tolerance and slope match. With
       coarsening it also prefers removals that leave better angles.
   * - ``coarsening_order``
     - ``"legacy_flatness"``
     - Order of coarsening candidates: ``"legacy_flatness"`` or
       ``"resolution_aware"``.
   * - ``coarsening_reference_size``
     - ``10``
     - Reference size for the ``resolution_aware`` order. Must be positive.
   * - ``sizing_repair_passes``
     - ``2``
     - Passes that refine cells breaking a size requirement, 0–3.
   * - ``repair_insertions``
     - ``200000``
     - Most vertices the repair passes may insert.
   * - ``terrain_tolerance``
     - ``0``
     - Largest allowed gap between the mesh surface and the raster, in Z
       units; 0 disables terrain checks. Needs a raster; see `Terrain`_.
   * - ``terrain_policy``
     - constant
     - How the tolerance varies with cell size; see `Terrain`_.
   * - ``strict_sizing``
     - ``True``
     - Refuse the job when maximum-size, edge or transition requirements
       remain unmet, instead of returning it with exceptions.
   * - ``require_terrain_certification``
     - ``False``
     - Refuse the job when any cell's terrain bound is unknown or unmet.
   * - ``retain_input_mapping``
     - ``True``
     - Fill :attr:`~meshkit.MeshResult.input_mapping`.
   * - ``hilbert_order``
     - ``True``
     - Deliver cells along a Hilbert curve and vertices by first use, so
       neighboring cells are close in the arrays; ``False`` keeps the
       generation order.
   * - ``automatic_blocks``
     - ``False``
     - With ``"mixed"``, also place quadrilateral blocks in open areas.
   * - ``maximum_patch_cells``
     - ``250000``
     - Cell limit per planned quadrilateral patch.
   * - ``maximum_automatic_blocks``
     - ``4096``
     - Limit on automatic blocks.
   * - ``lattice_spacing``
     - ``0``
     - Seed open areas with a hexagonal lattice of this spacing before
       refinement, so their triangles start near-equilateral; 0 seeds nothing.
       Inside a size zone the lattice is scaled to the zone's size.
   * - ``strip_size_scale``
     - ``1``
     - Size bound over a strip's target cell size (1.22 under ``"legacy"``
       routing).
   * - ``strip_aspect``
     - ``2``
     - Cell shape of conduit and bank-pair strips, length over width, from 1
       (squares) to 5. The size along the line still caps the length; the
       planning decision says when it did.
   * - ``corridor_stations``
     - ``"arc_fraction"``
     - Station placement of bank-pair strips. ``"arc_fraction"`` pairs the
       banks by normalized arc length and keeps every bank vertex as a station
       (0.3.3). ``"midline"`` cuts the corridor perpendicular to its midline at
       ``strip_aspect`` times the local width over the rows, shortening the
       cells where the midline turns by more than 15 degrees over one cell or
       a bank chord would leave a bank vertex more than a tenth of the width
       away; the planning decision records the shaping.
   * - ``patch_routing``
     - ``"unified"``
     - ``"legacy"`` plans quadrilateral regions one at a time, as 0.2 did.
   * - ``quads_between_breaklines``
     - ``False``
     - With a terrain raster, fill the ground between facing break-line pairs
       (streets, ditches) with a bank-pair strip.
   * - ``limits``
     - see below
     - Resource limits.

Nominal size is the side of the equilateral triangle of equal area for a
triangle, and the square root of the area for a quadrilateral.

Limits
~~~~~~

``limits`` bounds counts, estimated workspace and orchestration work; it does
not bound process memory or time spent elsewhere. A job that reaches a limit
returns status ``resource_limit`` with no geometry.

.. list-table::
   :header-rows: 1
   :widths: 30 25 45

   * - Key
     - Default
     - Meaning
   * - ``max_vertices``
     - 20,000,000
     - Vertices in the result.
   * - ``max_cells``
     - 20,000,000
     - Cells in the result.
   * - ``max_edges``
     - 40,000,000
     - Edges in the result.
   * - ``max_workspace_bytes``
     - 4 GiB
     - Estimated working memory.
   * - ``max_work``
     - 0
     - Work units for the job's own counter (0 = 20 billion), also passed as
       the budget of patch planning and the final constraint audit (0 = sized
       from their inputs).
   * - ``max_metadata_bytes``
     - 8 MiB
     - Metadata size (file I/O).
   * - ``max_record_bytes``
     - 1 MiB
     - Size of one file record (file I/O).

.. _terrain:

Terrain
-------

Pass a raster to :func:`meshkit.run` or :func:`meshkit.start` to give the job
heights and a terrain error check:

.. code-block:: python

   raster = {"heights": dem,              # float32 or float64, shape (rows, columns)
             "origin": [x0, y0],          # coordinates of heights[0, 0]
             "spacing": [dx, dy]}         # positive
   result = meshkit.run(request, raster=raster, provider_identity="dem-2026-v1")

.. list-table::
   :header-rows: 1
   :widths: 28 18 54

   * - Key
     - Default
     - Meaning
   * - ``heights``
     - —
     - **Required.** Node samples, row index increasing in +Y, at least 2 × 2 and
       at most 100 million. NaN marks missing data.
   * - ``origin``
     - ``[0, 0]``
     - XY of the first sample.
   * - ``spacing``
     - ``[1, 1]``
     - Sample spacing in X and Y.
   * - ``maximum_cells_per_query``
     - 4,000,000
     - Raster cells one bound query may visit.

The raster is a bilinear surface. For each triangular facet MeshKit checks its
whole intersection with the raster cells, including extremes along clipped
edges, and reports the largest gap. Missing data is unknown, not interpolated
across. The check concerns this surface, not the accuracy of the source DEM.
``provider_identity`` is copied into the report as evidence of which dataset
was used; MeshKit does not compute or check it.

``terrain_policy`` makes the tolerance grow with cell size:

.. list-table::
   :header-rows: 1
   :widths: 28 18 54

   * - Key
     - Default
     - Meaning
   * - ``mode``
     - ``"constant"``
     - ``"constant"`` uses ``terrain_tolerance`` everywhere. ``"target_size"``
       scales it by size / ``reference_size``, clamped to the range below.
   * - ``reference_size``
     - ``10``
     - Size at which the tolerance equals ``terrain_tolerance``.
   * - ``minimum_tolerance``
     - ``0``
     - Lower clamp.
   * - ``maximum_tolerance``
     - ``0``
     - Upper clamp; 0 uses ``terrain_tolerance``.

Quadrilateral regions
---------------------

Each entry in ``quad_regions`` describes an area to fill with mapped
quadrilaterals when ``cells`` is ``"mixed"``.

.. list-table::
   :header-rows: 1
   :widths: 24 16 60

   * - Key
     - Default
     - Meaning
   * - ``ring``
     - —
     - **Required.** Outline as rows ``[x, y]`` or a float64 ``(N, 2)`` buffer;
       simple, either orientation, closing point optional.
   * - ``cells``
     - ``"auto"``
     - ``"required_quads"`` fails the job if the region cannot be mapped;
       ``"auto"`` falls back to triangles; ``"triangles"`` keeps the outline
       as a constraint but meshes the inside with triangles.
   * - ``spacing``
     - ``0``
     - Quadrilateral edge length; 0 derives it from the sizing.
   * - ``h_along``, ``h_across``
     - ``0``
     - Separate spacings along and across ``along_angle_degrees``; setting
       either makes the spacing directional, with no isotropic fallback.
   * - ``along_angle_degrees``
     - ``0``
     - Direction of the along axis, degrees counter-clockwise from +x.
   * - ``aspect_max``
     - ``-1``
     - Limit on the ratio of opposite side means; negative inherits the global
       limit, 0 is unbounded.
   * - ``corners``
     - automatic
     - Four ring vertex indexes, in ring order, to use as the patch corners.
   * - ``holes``
     - none
     - Rings subtracted from the region.
   * - ``attribute``
     - ``0``
     - Integer stored with the region.
   * - ``tag``
     - ``""``
     - Text tag for the region's cells; empty inherits the region marker's.
   * - ``fit_terrain``
     - ``True``
     - ``False`` leaves the region's cells out of ``terrain_tolerance``: the
       planner neither refines nor repairs its patch against the terrain, and
       the report counts them as ``terrain_exempt``. For a channel whose bed
       you set after meshing, where the raster shows the water surface.

Size field
----------

``size_field`` grades sizes from ``near_size`` at the constraints outward at
the rate ``gradation``, with polygon overrides.

.. list-table::
   :header-rows: 1
   :widths: 24 16 60

   * - Key
     - Default
     - Meaning
   * - ``near_size``
     - ``0``
     - Edge length at the constraints. Must be positive.
   * - ``gradation``
     - ``0.25``
     - Growth of size per unit distance; typically 0.1–0.5.
   * - ``max_size``
     - ``0``
     - Upper clamp on the size; 0 is unbounded.
   * - ``area_floor``
     - ``0``
     - Smallest cell area the field asks for; 0 sets no floor.
   * - ``max_grid_cells``
     - 4,000,000
     - Background grid budget.
   * - ``regions``
     - none
     - ``{"ring": ..., "size": h}`` rows; inside a ring the size is at most
       ``h``.
   * - ``terrain_regions``
     - none
     - Rows of the same form, used only by terrain footprint queries.

A region or zone binds exactly: a footprint is capped where it meets the ring
(outside its holes), not where it meets the ring's bounding box, so a concave,
holed or diagonal region does not refine the ground around it, and a region
narrower than a cell still binds the cells it crosses.

Size zones
----------

Each entry in ``size_zones`` caps the nominal size of every cell that meets its
polygon. A zone adds no constraint (give its outline as a path for that) and
chooses no cell type: it only bounds the size, for triangles and quadrilaterals
alike. Where zones overlap the smallest wins; outside them ``maximum_size``
holds. With a ``size_field`` the zones also enter the field, so sizes grade
into them at its ``gradation``. A zone below ``minimum_target`` is noted in
``warnings``: the minimum target wins there. The report lists each zone under
``zones``.

.. list-table::
   :header-rows: 1
   :widths: 24 16 60

   * - Key
     - Default
     - Meaning
   * - ``ring``
     - —
     - **Required.** Outline as rows ``[x, y]`` or a float64 ``(N, 2)`` buffer.
   * - ``maximum_size``
     - —
     - **Required.** Largest nominal cell size inside; positive.
   * - ``holes``
     - none
     - Rings subtracted from the zone.
   * - ``tag``
     - ``""``
     - Text carried into the report's ``zones`` entry.

Fixed patches
-------------

``fixed_patches`` inserts quadrilateral patches exactly as given, under the
usual mapped-cell checks (a cell passes a size bound by its equal-area side or
its width; its length is reported, not judged). Build them with the module
functions, which return the ``dict`` a fixed patch takes (``xy``, ``quads``,
``boundary``, ``tag``, ``fit_terrain``) with ``ok`` true, or ``ok`` false and a
``message``:

* :func:`meshkit.make_swept_patch` takes ``centreline`` (rows ``[x, y]``),
  ``width``, ``across`` (cells across), ``along`` (station spacing; 0 places
  stations at the centreline's vertices), ``aspect`` (> 0 and at most 8 sets
  the station spacing to ``aspect`` times the width over ``across``; ``along``
  must then be 0) and ``tag``.
* :func:`meshkit.make_bank_pair_patch` takes ``bank_a`` and ``bank_b`` (the two
  bank polylines), ``across``, ``along``, ``aspect``, ``maximum_turn_degrees``
  (default 15), ``bank_deviation`` (default a tenth of the local width) and
  ``tag``. With ``along`` the stations are the banks' vertices paired by arc
  fraction, subdivided to ``along``. With ``aspect`` the stations are midline
  stations, as ``corridor_stations`` ``"midline"`` describes them, and the
  result carries ``shaping``: ``stations``, ``turn_limited``,
  ``deviation_limited``, ``requested_along``, ``shortest_along``,
  ``mean_aspect`` and ``largest_turn_degrees``.

Where one corridor ends at another (a tributary, a side street),
:func:`meshkit.join_corridors` runs its quads into the other's: it takes ``main``
and ``across``, and ``branches`` (rows of ``patch`` and ``across``), and returns
the patches sharing vertices at each joint, ready for ``fixed_patches``. A branch
that cannot be joined comes back as given, and its entry in ``joints`` says why:

.. code-block:: python

   river = meshkit.make_swept_patch(
       dict(centreline=[[0, 0], [300, 0]], width=24, across=4, along=20))
   creek = meshkit.make_swept_patch(
       dict(centreline=[[200, 140], [150, 15]], width=12, across=2, along=15))
   joined = meshkit.join_corridors(
       dict(main=river, across=4, branches=[dict(patch=creek, across=2)]))
   request["fixed_patches"] = [joined["main"], *joined["branches"]]
