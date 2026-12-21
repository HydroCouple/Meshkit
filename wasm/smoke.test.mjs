import {test} from "node:test";
import assert from "node:assert/strict";
import create from "./dist/meshkit.mjs";

const base = {
  points: [0,0, 10,0, 10,10, 0,10, 3,3, 4,3, 4,4, 3,4, 6,2, 8,2],
  paths: [{kind:0,vertices:[0,1,2,3]}, {kind:1,vertices:[4,5,6,7]},
          {kind:2,marker:7,vertices:[8,9]}],
  maximumSize: 3,
  raster: {columns:2,rows:2,x:0,y:0,dx:10,dy:10,heights:[0,10,20,30]}
};
const triangleArea = (r) => {
  let area = 0;
  for (let i=0; i<r.triangles.length; i+=3) {
    const [a,b,c] = r.triangles.slice(i,i+3).map(v=>v*3);
    const p=r.xyz;
    area += ((p[b]-p[a])*(p[c+1]-p[a+1])-(p[b+1]-p[a+1])*(p[c]-p[a]))/2;
  }
  return area;
};

test("raster elevations, excluded hole and constrained breakline survive WASM", async () => {
  const mesh = await create();
  const result = mesh.runJob(base);
  assert.ok(result.ok, result.message);
  assert.ok(result.constraintAuditPassed);
  assert.ok(result.edgeMarkers.includes(7));
  assert.equal(result.sourceVertex.length, 10);
  assert.ok(Math.abs(triangleArea(result)-99)<1e-8);
  assert.equal(result.quads.length, 0);
  assert.equal(result.triangleRegion.length, result.triangles.length / 3);
  for (let i=0; i<result.xyz.length; i+=3)
    assert.ok(Math.abs(result.xyz[i+2]-result.xyz[i]-2*result.xyz[i+1])<1e-8);
  const invalid = mesh.runJob({...base,raster:{...base.raster,rows:3}});
  assert.equal(invalid.ok,false);
});

test("a size field refines near a line and inside a region cap, and an invalid one is refused", async () => {
  const mesh = await create();
  const square = {points: [0,0, 100,0, 100,100, 0,100, 50,10, 50,90], paths: [{kind:0,vertices:[0,1,2,3]}, {kind:2,marker:5,vertices:[4,5]}], maximumSize: 20};
  const shortest = (r, near) => {
    let best = Infinity;
    for (let i = 0; i < r.triangles.length; i += 3)
      for (let k = 0; k < 3; k++) {
        const a = r.triangles[i + k] * 3, b = r.triangles[i + (k + 1) % 3] * 3, p = r.xyz;
        if (near(p[a], p[a+1]) && near(p[b], p[b+1])) best = Math.min(best, Math.hypot(p[b]-p[a], p[b+1]-p[a+1]));
      }
    return best;
  };
  const plain = mesh.runJob(square);
  // A size zone caps the cells that meet its ring, not its bounding box, and the report audits it.
  const zoned = mesh.runJob({...square, paths: [square.paths[0]], points: square.points.slice(0, 8), maximumSize: 25,
    sizeZones: [{ring: [50,20, 80,50, 50,80, 20,50], maximumSize: 4, tag: "diamond"}]});
  assert.ok(zoned.ok, zoned.message);
  assert.equal(zoned.report.zones.length, 1);
  assert.equal(zoned.report.zones[0].tag, "diamond");
  assert.equal(zoned.report.zones[0].over, 0);
  assert.ok(zoned.report.zones[0].cells > 50 && zoned.report.zones[0].largestSize <= 4.001, JSON.stringify(zoned.report.zones[0]));
  let coarseCorner = 0;
  for (let i = 0; i < zoned.triangles.length; i += 3) {
    const p = zoned.xyz, a = zoned.triangles[i] * 3, b = zoned.triangles[i + 1] * 3, c = zoned.triangles[i + 2] * 3;
    const cx = (p[a] + p[b] + p[c]) / 3, cy = (p[a + 1] + p[b + 1] + p[c + 1]) / 3;
    const area = Math.abs((p[b] - p[a]) * (p[c + 1] - p[a + 1]) - (p[c] - p[a]) * (p[b + 1] - p[a + 1])) / 2;
    if (cx > 20 && cx < 30 && cy > 20 && cy < 30 && Math.sqrt(area / 0.4330127) > 6) coarseCorner++;
  }
  assert.ok(coarseCorner > 0, "the bounding-box corner outside the diamond stays coarse");
  assert.equal(mesh.runJob({...square, sizeZones: [{ring: [0,0, 1,1], maximumSize: 4}]}).ok, false);
  const graded = mesh.runJob({...square, sizeField: {nearSize: 2, gradation: 0.25}});
  assert.ok(plain.ok && graded.ok, graded.message);
  assert.ok(graded.triangles.length > 2 * plain.triangles.length, plain.triangles.length + " vs " + graded.triangles.length);
  const onLine = (x, y) => Math.abs(x - 50) < 1e-9 && y > 20 && y < 80;
  assert.ok(shortest(graded, onLine) < 4 && shortest(plain, onLine) > 4, shortest(graded, onLine) + " vs " + shortest(plain, onLine));
  const capped = mesh.runJob({...square, paths: [square.paths[0]], points: square.points.slice(0, 8), sizeField: {nearSize: 20, regions: [{ring: [0,0, 30,0, 30,30, 0,30], h: 3}]}});
  assert.ok(capped.ok, capped.message);
  assert.ok(shortest(capped, (x, y) => x > 2 && x < 28 && y > 2 && y < 28) < 5);
  assert.equal(mesh.runJob({...square, sizeField: {nearSize: 0}}).ok, false);
});

test("ids, markers, labels, regions, metadata and the report cross the bridge", async () => {
  const mesh = await create();
  const result = mesh.runJob({
    ...base,
    pointIds: [101,102,103,104,105,106,107,108,109,110],
    pointMarkers: [1,1,1,1,2,2,2,2,0,0],
    labels: [{id:5, name:"parking lot"}],
    regions: [{x:1, y:8, region:5}],
    metadata: {crs:"EPSG:32616", description:"smoke"},
    options: {minimumAngleDegrees: 25, smoothingPasses: 1, strictSizing: false},
  });
  assert.ok(result.ok, result.message);
  assert.equal(result.vertexIds[result.sourceVertex[0]], 101);
  assert.equal(result.vertexMarkers[result.sourceVertex[4]], 2);
  assert.ok(result.triangleRegion.every((r) => r === 5), "every cell lies in the seeded region");
  assert.deepEqual(result.labels, [{id:5, name:"parking lot"}]);
  assert.equal(result.metadata.crs, "EPSG:32616");
  assert.equal(result.report.resolvedOptions.minimumAngleDegrees, 25);
  assert.equal(result.report.resolvedOptions.smoothingPasses, 1);
  assert.equal(result.report.constraintAuditPassed, true);
  assert.ok(result.report.inserted >= 0);
  assert.equal(typeof result.report.algorithmVersion, "string");
});

test("authored heights and flatElevation work without a raster", async () => {
  const mesh = await create();
  const {raster, ...noRaster} = base;
  const heights = [1,2,3,4, NaN,NaN,NaN,NaN, 9,9];
  const result = mesh.runJob({...noRaster, pointElevations: heights, options: {flatElevation: 42}});
  assert.ok(result.ok, result.message);
  assert.equal(result.xyz[result.sourceVertex[0]*3+2], 1);
  assert.equal(result.xyz[result.sourceVertex[8]*3+2], 9);
  assert.equal(result.xyz[result.sourceVertex[4]*3+2], 42);
});

test("quad regions, fixed corridor patches, open blocks and planning decisions cross the bridge", async () => {
  const mesh = await create();
  const square = {points: [0,0, 100,0, 100,100, 0,100], paths: [{kind:0,marker:1,vertices:[0,1,2,3]}], maximumSize: 10, options: {cells: "automaticMixed", strictSizing: false}};
  // A mapped region: its quads carry the region id, which labels name.
  const region = mesh.runJob({...square, labels: [{id: 9, name: "pond"}], quadRegions: [{ring: [20,20, 60,20, 60,60, 20,60], attribute: 9, mode: "mapped", spacing: 5, tag: "pond"}]});
  assert.ok(region.ok, region.message);
  assert.ok(region.quads.length > 0, "the region holds quads");
  assert.ok([...region.quadRegion].every((r) => r === 9));
  assert.ok(region.report.planning.some((d) => d.source === "pond" && (d.disposition === "accepted" || d.disposition === "repaired")), JSON.stringify(region.report.planning));
  // Triangles only: the region keeps its outline (delivered constraint edges) but delivers no quads.
  const outline = mesh.runJob({...square, options: {cells: "triangles", strictSizing: false}, quadRegions: [{ring: [20,20, 60,20, 60,60, 20,60], attribute: 9, mode: "trianglesOnly", spacing: 5}]});
  assert.ok(outline.ok, outline.message);
  assert.equal(outline.quads.length, 0);
  const onRing = (v) => Math.abs(outline.xyz[3 * v + 1] - 20) < 1e-9 && outline.xyz[3 * v] >= 20 && outline.xyz[3 * v] <= 60;
  let ringEdges = 0;
  for (let i = 0; i < outline.edgeVertices.length; i += 2) if (onRing(outline.edgeVertices[i]) && onRing(outline.edgeVertices[i + 1])) ringEdges++;
  assert.ok(ringEdges >= 4, "the outline is a constraint");
  assert.equal(outline.report.planning[0].disposition, "triangles");
  // A swept corridor patch, inserted as given.
  const swept = mesh.makeSweptPatch({centreline: [10,80, 90,80], width: 8, across: 2, along: 10, tag: "street"});
  assert.ok(swept.ok, swept.message);
  assert.equal(swept.quads.length / 4, 16);
  assert.equal(swept.tag, "street");
  const corridor = mesh.runJob({...square, fixedPatches: [swept]});
  assert.ok(corridor.ok, corridor.message);
  assert.equal(corridor.quads.length / 4, 16);
  const refused = mesh.runJob({...square, options: {cells: "triangles"}, fixedPatches: [swept]});
  assert.equal(refused.ok, false);
  // A bank pair between two banks; an invalid spec is refused, not crashed.
  const banks = mesh.makeBankPairPatch({bankA: [10,30, 90,30], bankB: [10,40, 90,42], across: 3, along: 10});
  assert.ok(banks.ok, banks.message);
  assert.equal(banks.quads.length / 4 % 3, 0);
  assert.equal(banks.shaping.stations, 0, "arc-fraction stations report no shaping");
  assert.equal(mesh.makeSweptPatch({centreline: [0,0], width: 1, across: 1}).ok, false);
  // Midline stations: cells aspect times the width over the rows long; a bend shortens them.
  const bend = [];
  for (let k = 0; k <= 16; k++) { const a = Math.PI * k / 16; bend.push(60 - 50 * Math.cos(a), 50 * Math.sin(a)); }
  const inner = [];
  for (let k = 0; k <= 16; k++) { const a = Math.PI * k / 16; inner.push(60 - 70 * Math.cos(a), 70 * Math.sin(a)); }
  // Cells 3 x 20 / 4 = 15 long turn 15 / 60 rad = 14.3 degrees on this bend, under the default 15; a 10 degree limit binds.
  const shaped = mesh.makeBankPairPatch({bankA: bend, bankB: inner, across: 4, aspect: 3, maximumTurnDegrees: 10});
  assert.ok(shaped.ok, shaped.message);
  assert.ok(shaped.shaping.stations > 4 && shaped.shaping.turnLimited > 0, JSON.stringify(shaped.shaping));
  assert.ok(shaped.shaping.largestTurnDegrees <= 10.5, "bend rule holds the turn per cell");
  const relaxed = mesh.makeBankPairPatch({bankA: bend, bankB: inner, across: 4, aspect: 3});
  assert.ok(relaxed.ok && relaxed.shaping.stations < shaped.shaping.stations, "the default limit places fewer stations");
  assert.equal(mesh.makeBankPairPatch({bankA: bend, bankB: inner, across: 4, aspect: 3, along: 5}).ok, false, "along and aspect together are refused");
  // A rectangular fixed patch (cells 5 wide, 16 long) passes strict sizing at 5 by its width; its length is reported.
  const channel = mesh.makeBankPairPatch({bankA: [10,45, 90,45], bankB: [10,55, 90,55], across: 2, along: 16});
  assert.ok(channel.ok, channel.message);
  assert.equal(channel.quads.length / 4, 10);
  const strict = mesh.runJob({...square, options: {cells: "automaticMixed", strictSizing: true}, maximumSize: 5, fixedPatches: [channel]});
  assert.ok(strict.ok, strict.message);
  assert.equal(strict.report.sizeConflicts, 0);
  assert.ok(Math.abs(strict.report.largestQuadAspect - 3.2) < 1e-6 && Math.abs(strict.report.largestQuadLengthRatio - 3.2) < 1e-6, "quad shape reported");
  // Automatic open blocks plan quads in open ground large enough for a block at the bounded size.
  const open = {points: [0,0, 400,0, 400,400, 0,400], paths: [{kind:0,marker:1,vertices:[0,1,2,3]}], maximumSize: 10};
  const blocks = mesh.runJob({...open, options: {cells: "automaticMixed", automaticBlocks: true, strictSizing: false}});
  assert.ok(blocks.ok, blocks.message);
  assert.ok(blocks.quads.length > 0, "open blocks deliver quads");
  const none = mesh.runJob({...open, options: {cells: "automaticMixed", automaticBlocks: false, strictSizing: false}});
  assert.equal(none.quads.length, 0, "no blocks without automaticBlocks");
  assert.equal(mesh.runJob({...square, quadRegions: [{ring: [20,20, 60,20, 60,60, 20,60], mode: "nonsense"}]}).ok, false);
});

test("patch routing crosses the bridge: legacy maps four-sided regions alone and reports its open blocks", async () => {
  const mesh = await create();
  const field = {points: [0,0, 200,0, 200,100, 0,100], paths: [{kind:0,vertices:[0,1,2,3]}], maximumSize: 10};
  const options = {cells: "automaticMixed", minimumTarget: 2, strictSizing: false};
  // A parallelogram turning 63.4 degrees at two corners: not four-sided for Legacy (90 +- 25), mapped by the planner.
  const skewed = {...field, quadRegions: [{ring: [60,30, 120,30, 140,70, 80,70], spacing: 10}]};
  const legacy = mesh.runJob({...skewed, options: {...options, patchRouting: "legacy"}});
  assert.ok(legacy.ok, legacy.message);
  assert.equal(legacy.quads.length, 0);
  assert.equal(legacy.report.planning[0].reason, "not four-sided, so triangles inside (split it into four-sided pieces for quads)");
  const unified = mesh.runJob({...skewed, options: {...options, patchRouting: "unified"}});
  assert.ok(unified.ok && unified.quads.length > 0, unified.message);
  // A square crossed by a terrain line: Legacy keeps its 16 quads (the line cut back), Unified falls back to triangles.
  const line = Array.from({length: 161}, (_, k) => [20 + k, 50]).flat();
  const crossed = {...field, quadRegions: [{ring: [80,30, 120,30, 120,70, 80,70], spacing: 10}], terrainLines: [line]};
  const kept = mesh.runJob({...crossed, options: {...options, patchRouting: "legacy"}});
  assert.ok(kept.ok, kept.message);
  assert.deepEqual([kept.quads.length / 4, kept.report.terrainLinesKept], [16, 2]);
  assert.equal(kept.report.planning[0].disposition, "accepted");
  const fallback = mesh.runJob({...crossed, options});
  assert.ok(fallback.ok, fallback.message);
  assert.deepEqual([fallback.quads.length, fallback.report.terrainLinesKept, fallback.report.planning[0].disposition], [0, 3, "triangles"]);
  // Legacy open blocks: a first mesh without them, blocks on it, a second mesh with them.
  const open = {points: [0,0, 400,0, 400,400, 0,400], paths: [{kind:0,vertices:[0,1,2,3]}], maximumSize: 10};
  const blocks = mesh.runJob({...open, options: {cells: "automaticMixed", automaticBlocks: true, patchRouting: "legacy", strictSizing: false}});
  assert.ok(blocks.ok, blocks.message);
  assert.ok(blocks.report.openBlocksPlaced > 0);
  assert.equal(blocks.report.openBlocksEmbedded, blocks.report.openBlocksPlaced);
  assert.equal(blocks.report.openBlockQuads, blocks.quads.length / 4);
  const planned = mesh.runJob({...open, options: {cells: "automaticMixed", automaticBlocks: true, strictSizing: false}});
  assert.ok(planned.ok && planned.quads.length > 0 && planned.report.openBlocksPlaced === 0, planned.message);
  // Refusals: an unknown routing, a required region under Legacy.
  assert.equal(mesh.runJob({...skewed, options: {...options, patchRouting: "joint"}}).ok, false);
  const required = mesh.runJob({...field, quadRegions: [{ring: [80,30, 120,30, 120,70, 80,70], requireMapped: true}], options: {...options, patchRouting: "legacy"}});
  assert.deepEqual([required.ok, required.code], [false, "patch_routing"]);
});

test("an out-of-range option and a stale request shape are refused, not crashed", async () => {
  const mesh = await create();
  const bad = mesh.runJob({...base, options: {minimumAngleDegrees: 40}});
  assert.equal(bad.ok, false);
  assert.ok(bad.message.length > 0);
  const badOrder = mesh.runJob({...base, options: {coarseningOrder: "random"}});
  assert.equal(badOrder.ok, false);
  const badIds = mesh.runJob({...base, pointIds: [1,2,3]});
  assert.equal(badIds.ok, false);
  const tooSmall = mesh.runJob({...base, limits: {maxCells: 4}});
  assert.equal(tooSmall.ok, false);
});

test("lattice seeding crosses the bridge, and a negative spacing is refused", async () => {
  const mesh = await create();
  const square = {points: [0,0, 100,0, 100,100, 0,100], paths: [{kind:0,vertices:[0,1,2,3]}], maximumSize: 12.2, options: {minimumTarget: 2}};
  const off = mesh.runJob(square), on = mesh.runJob({...square, options: {...square.options, latticeSpacing: 2.44}});
  assert.ok(off.ok && on.ok, on.message);
  assert.equal(off.report.latticeSeeds, 0);
  assert.ok(on.report.latticeSeeds > 0);
  assert.equal(on.report.resolvedOptions.latticeSpacing, 2.44);
  assert.equal(mesh.runJob({...square, options: {latticeSpacing: -1}}).ok, false);
});

test("Legacy terrain block sizes refine along a DEM step, without feature seeds, and a bad grid is refused", async () => {
  const mesh = await create();
  // A 101 by 101 node grid every metre with a 1 m step at x = 50; a 100 m square with a line that must not seed.
  const heights = new Float64Array(101 * 101).map((_, k) => (k % 101 >= 50 ? 1 : 0));
  const blocks = {columns: 101, rows: 101, x: 0, y: 0, dx: 1, dy: 1, heights, tolerance: 0.1, outputLevel: 2, maximumLevel: 5};
  const square = {points: [0,0, 100,0, 100,100, 0,100, 10,10, 10,90], paths: [{kind:0,vertices:[0,1,2,3]}, {kind:2,vertices:[4,5]}], maximumSize: 20, options: {strictSizing: false}};
  const sizeField = {nearSize: 2, gradation: 0.5, maxSize: 20, features: false};
  const plain = mesh.runJob({...square, sizeField}), terrain = mesh.runJob({...square, sizeField: {...sizeField, terrainBlocks: blocks}});
  assert.ok(plain.ok && terrain.ok, plain.message + terrain.message);
  const count = (r, near) => {
    let n = 0;
    for (let i = 0; i < r.xyz.length; i += 3) if (near(r.xyz[i], r.xyz[i+1])) n++;
    return n;
  };
  const atStep = (x, y) => Math.abs(x - 50) < 3 && y > 20 && y < 80, atLine = (x, y) => Math.abs(x - 10) < 3 && y > 20 && y < 80;
  assert.ok(count(terrain, atStep) > 4 * count(plain, atStep) + 10, count(terrain, atStep) + " vs " + count(plain, atStep));
  assert.ok(count(terrain, atLine) < count(terrain, atStep) / 4, "the line does not seed the field: " + count(terrain, atLine));
  assert.ok(terrain.triangles.length > plain.triangles.length);
  assert.equal(mesh.runJob({...square, sizeField: {...sizeField, terrainBlocks: {...blocks, tolerance: 0}}}).ok, false);
  assert.equal(mesh.runJob({...square, sizeField: {...sizeField, terrainBlocks: {...blocks, heights: heights.subarray(1)}}}).ok, false);
});

test("a conduit strip crosses the bridge: quads along the line, the line kept as marked edges, refusals", async () => {
  const mesh = await create();
  const request = {points: [0,0, 200,0, 200,100, 0,100, 20,50, 180,50], pointMarkers: [0,0,0,0,1,1],
    paths: [{kind:0,vertices:[0,1,2,3]}, {kind:2,marker:7,vertices:[4,5],stripWidth:6}], maximumSize: 12.2,
    options: {cells: "automaticMixed", minimumTarget: 2, stripSizeScale: 1.22, strictSizing: false}};
  const strip = mesh.runJob(request);
  assert.ok(strip.ok, strip.message);
  assert.equal(strip.quads.length / 4, 100);
  assert.deepEqual(strip.report.planning.map((d) => [d.source, d.disposition, d.cells]), [["conduit:2", "accepted", 100]]);
  assert.deepEqual([strip.report.stripsPlaced, strip.report.stripsDropped], [1, 0]);
  assert.equal(strip.sourceVertex.length, 6);
  let length = 0;
  for (let k = 0; k < strip.edgeMarkers.length; k++)
    if (strip.edgeMarkers[k] === 7) {
      const a = strip.edgeVertices[2 * k] * 3, b = strip.edgeVertices[2 * k + 1] * 3;
      length += Math.hypot(strip.xyz[b] - strip.xyz[a], strip.xyz[b+1] - strip.xyz[a+1]);
    }
  assert.ok(Math.abs(length - 160) < 1e-9, length);
  assert.equal(mesh.runJob({...request, options: {...request.options, cells: "triangles"}}).ok, false);
  assert.equal(mesh.runJob({...request, paths: [{...request.paths[0], stripWidth: 6}, request.paths[1]]}).ok, false);
});

test("the terrain tolerance rule crosses the bridge: scaled with the target size it refines less; bad rules refused", async () => {
  const mesh = await create();
  // A bowl z = (x² + y²) / 20 on 1 m nodes over 20 by 20 m, sized 4, tolerance 0.05.
  const heights = new Float64Array(21 * 21).map((_, k) => ((k % 21) ** 2 + Math.floor(k / 21) ** 2) / 20);
  const request = {points: [0,0, 20,0, 20,20, 0,20], paths: [{kind:0,vertices:[0,1,2,3]}], maximumSize: 4,
    raster: {columns: 21, rows: 21, x: 0, y: 0, dx: 1, dy: 1, heights}, options: {terrainTolerance: 0.05, strictSizing: false}};
  const constant = mesh.runJob(request),
    scaled = mesh.runJob({...request, options: {...request.options, terrainPolicy: {mode: "targetSize", referenceSize: 1, maximumTolerance: 1}}});
  assert.ok(constant.ok && scaled.ok, constant.message + scaled.message);
  assert.equal(scaled.report.resolvedOptions.terrainPolicy, "targetSize");
  assert.equal(constant.report.resolvedOptions.terrainPolicy, "constant");
  assert.ok(scaled.triangles.length < constant.triangles.length, scaled.triangles.length + " vs " + constant.triangles.length);
  assert.equal(mesh.runJob({...request, options: {...request.options, terrainPolicy: {mode: "sideways"}}}).ok, false);
  assert.equal(mesh.runJob({...request, options: {...request.options, terrainPolicy: {mode: "targetSize", minimumTolerance: 2, maximumTolerance: 1}}}).ok, false);
});

test("terrain break lines: extracted from a grid, ranked by step, sampled as the desktop's reference", async () => {
  const mesh = await create();
  // A raised 20 by 20 block on 1 m nodes gives one closed loop around it; no tolerance is refused.
  const block = new Float64Array(41 * 41).map((_, k) => {
    const i = k % 41, j = Math.floor(k / 41);
    return i >= 10 && i < 30 && j >= 10 && j < 30 ? 1 : 0;
  });
  const blockGrid = {columns: 41, rows: 41, x: 0, y: 0, dx: 1, dy: 1, heights: block};
  const loop = mesh.extractTerrainLines({grid: blockGrid, tolerance: 0.5});
  assert.ok(loop.ok, loop.message);
  assert.equal(loop.lines.length, 1);
  const l = loop.lines[0];
  assert.ok(l.length >= 16 && l[0] === l[l.length - 2] && l[1] === l[l.length - 1], "a closed loop");
  assert.equal(mesh.extractTerrainLines({grid: blockGrid, tolerance: 0}).ok, false);
  // Unit steps at x = 19.5 and 39.5 (41 by 21 nodes): sampled 1 to either side, the line on the first scores 16 over
  // 16 m; flat lines score 0. At the grid's edge the outer node's value holds for one spacing: a line at x = 40 sampled
  // 0.75 away compares 1.25 with the held 2 (0.75 per meter, 12); 1.25 away its outer sample is unknown and it scores 0.
  const steps = new Float64Array(41 * 21).map((_, k) => (k % 41 >= 20 ? 1 : 0) + (k % 41 >= 40 ? 1 : 0));
  const grid = {columns: 41, rows: 21, x: 0, y: 0, dx: 1, dy: 1, heights: steps};
  const vertical = (x) => [x, 2, x, 18];
  const ranked = mesh.rankTerrainLines({lines: [vertical(5), vertical(19.5), vertical(30)], grid, offset: 1, maxKeep: 1});
  assert.ok(ranked.ok, ranked.message);
  assert.deepEqual([ranked.kept, ranked.smallestStep, [...ranked.lines[0]]], [1, 16, vertical(19.5)]);
  const edge = mesh.rankTerrainLines({lines: [vertical(10), vertical(40)], grid, offset: 0.75, maxKeep: 1});
  assert.ok(edge.ok && edge.kept === 1 && Math.abs(edge.smallestStep - 12) < 1e-9, JSON.stringify(edge));
  assert.deepEqual([...edge.lines[0]], vertical(40));
  const beyond = mesh.rankTerrainLines({lines: [vertical(10), vertical(40)], grid, offset: 1.25, maxKeep: 1});
  assert.ok(beyond.ok && beyond.kept === 0 && beyond.lines.length === 0, JSON.stringify(beyond));
  // Rows run south to north: a step at y = 9.5 scores 16 on a line along it, not on one at y = 15.
  const rows = new Float64Array(21 * 21).map((_, k) => (Math.floor(k / 21) >= 10 ? 1 : 0));
  const across = mesh.rankTerrainLines({lines: [[2, 15, 18, 15], [2, 9.5, 18, 9.5]], grid: {...grid, columns: 21, heights: rows}, offset: 1, maxKeep: 1});
  assert.deepEqual([across.kept, across.smallestStep, [...across.lines[0]]], [1, 16, [2, 9.5, 18, 9.5]]);
  assert.equal(mesh.rankTerrainLines({lines: [vertical(5)], grid: {...grid, dx: 0}, offset: 1, maxKeep: 1}).ok, false);
});

test("terrain lines cross the bridge: kept as alignment-only edges that do not bound regions", async () => {
  const mesh = await create();
  const block = new Float64Array(41 * 41).map((_, k) => {
    const i = k % 41, j = Math.floor(k / 41);
    return i >= 10 && i < 30 && j >= 10 && j < 30 ? 1 : 0;
  });
  const {lines} = mesh.extractTerrainLines({grid: {columns: 41, rows: 41, x: 0, y: 0, dx: 1, dy: 1, heights: block}, tolerance: 0.5});
  const square = {points: [0,0, 40,0, 40,40, 0,40], paths: [{kind:0,vertices:[0,1,2,3]}], maximumSize: 4,
    regions: [{x: 2, y: 2, region: 5}], options: {minimumTarget: 1, strictSizing: false}};
  const result = mesh.runJob({...square, terrainLines: lines});
  assert.ok(result.ok, result.message);
  assert.deepEqual([result.report.terrainLines, result.report.terrainLinesKept, result.report.terrainLinesDropped], [1, 1, 0]);
  assert.ok(result.terrainEdgeVertices.length >= 8, "the loop is delivered as edges");
  assert.ok(result.triangleRegion.every((r) => r === 5), "the seed outside the loop tags the cells inside it too");
  const key = (a, b) => Math.min(a, b) + "," + Math.max(a, b);
  const terrain = new Set();
  for (let i = 0; i < result.terrainEdgeVertices.length; i += 2) terrain.add(key(result.terrainEdgeVertices[i], result.terrainEdgeVertices[i + 1]));
  for (let i = 0; i < result.edgeVertices.length; i += 2) assert.ok(!terrain.has(key(result.edgeVertices[i], result.edgeVertices[i + 1])));
  // The same loop as a closed line is a barrier: the inside keeps region 0.
  const ring = lines[0].slice(0, -2), n = ring.length / 2;
  const barrier = mesh.runJob({...square, points: [...square.points, ...ring],
    paths: [...square.paths, {kind: 2, closed: true, vertices: Array.from({length: n}, (_, k) => 4 + k)}]});
  assert.ok(barrier.ok, barrier.message);
  assert.ok(barrier.triangleRegion.some((r) => r === 0));
  assert.equal(barrier.terrainEdgeVertices.length, 0);
  assert.equal(mesh.runJob({...square, terrainLines: lines, options: {minimumTerrainLineLength: -1}}).ok, false);
});

test("quads between facing terrain lines: a street between its curbs on a raster", async () => {
  const mesh = await create();
  // Ground lowest midway between the curbs (y = 44 and 52), a node grid every 1 over the domain.
  const heights = new Float64Array(201 * 101).map((_, k) => Math.min(Math.abs(Math.floor(k / 201) - 48), 6));
  const curb = (y) => Array.from({length: 141}, (_, k) => [30 + k, y]).flat();
  const street = {points: [0,0, 200,0, 200,100, 0,100], paths: [{kind:0,vertices:[0,1,2,3]}], maximumSize: 10,
    raster: {columns: 201, rows: 101, x: 0, y: 0, dx: 1, dy: 1, heights}, terrainLines: [curb(44), curb(52)]};
  const options = {cells: "automaticMixed", minimumTarget: 2, strictSizing: false};
  const strip = mesh.runJob({...street, options: {...options, quadsBetweenBreaklines: true}});
  const longer = mesh.runJob({...street, options: {...options, quadsBetweenBreaklines: true, stripAspect: 3}});
  assert.ok(longer.ok, longer.message);
  assert.ok(longer.report.largestQuadAspect > strip.report.largestQuadAspect, "stripAspect lengthens bank-pair cells");
  const midline = mesh.runJob({...street, options: {...options, quadsBetweenBreaklines: true, corridorStations: "midline"}});
  assert.ok(midline.ok, midline.message);
  assert.ok(midline.report.planning.some((d) => d.reason.includes("midline stations")), "the decision records the shaping");
  assert.equal(mesh.runJob({...street, options: {...options, stripAspect: 9}}).ok, false);
  assert.ok(strip.ok, strip.message);
  assert.deepEqual([strip.report.breaklineStrips, strip.report.breaklineStripsDropped, strip.quads.length / 4], [1, 0, 34]);
  assert.ok(strip.report.planning.some((d) => d.source === "terrain bank pair" && d.disposition === "accepted"));
  assert.equal(strip.report.terrainLinesKept, 0, "the curbs are the strip's sides now");
  const plain = mesh.runJob({...street, options});
  assert.ok(plain.ok, plain.message);
  assert.deepEqual([plain.report.breaklineStrips, plain.quads.length, plain.report.terrainLinesKept], [0, 0, 2]);
});

test("constraint simplification: preserve keeps every vertex; bounded removes vertices within the XY limit and keeps corners", async () => {
  const mesh = await create();
  const xy = [0,0, 10,0.05, 20,-0.04, 30,0.02, 40,0];
  const preserve = mesh.simplifyConstraints({features: [{id: "line:0", xy, policy: {mode: "preserve", maxDeviation: 1}}]});
  assert.ok(preserve.ok, preserve.error);
  assert.deepEqual([...preserve.features[0].xy], xy);
  assert.equal(preserve.features[0].z, undefined);
  assert.deepEqual([preserve.changes[0].removed, preserve.changes[0].rejectedShortcuts], [0, 0]);
  const bounded = mesh.simplifyConstraints({features: [{id: "line:0", xy, policy: {mode: "simplify", maxDeviation: 0.1}}]});
  assert.ok(bounded.ok, bounded.error);
  assert.deepEqual([...bounded.features[0].xy], [0,0, 40,0]);
  const change = bounded.changes[0];
  assert.deepEqual([change.id, change.removed, change.rolledBack, change.budgetRetained, change.maxZDeviation, change.areaChange],
    ["line:0", 3, false, false, 0, 0]);
  assert.ok(Math.abs(change.maxDeviation - 0.05) < 1e-12, change.maxDeviation);
  const tight = mesh.simplifyConstraints({features: [{id: "line:0", xy, policy: {mode: "simplify", maxDeviation: 0.01}}]});
  assert.deepEqual([...tight.features[0].xy], xy);
  assert.ok(tight.changes[0].removed === 0 && tight.changes[0].rejectedShortcuts > 0);
  // The vertex at (10, 0) turns by atan(1/10) = 5.7 degrees: a corner under the default 5, removable under 6.
  const bend = (maxTurnDegrees) => mesh.simplifyConstraints({features: [{id: "bend", xy: [0,0, 10,0, 20,1], policy: {mode: "simplify", maxDeviation: 1, maxTurnDegrees}}]});
  assert.deepEqual([bend(5).changes[0].removed, bend(6).changes[0].removed], [0, 1]);
});

test("constraint simplification: a protected point keeps the vertex on it, any pocket holding it and the minimum clearance", async () => {
  const mesh = await create();
  const run = (xy, protectedPoints, minimumClearance) =>
    mesh.simplifyConstraints({features: [{id: "conduit:C1", xy, policy: {mode: "simplify", maxDeviation: 0.5, minimumClearance}}], protectedPoints});
  assert.equal(run([0,0, 10,0, 20,0]).changes[0].removed, 1);
  const pinned = run([0,0, 10,0, 20,0], [10,0]);
  assert.ok(pinned.ok, pinned.error);
  assert.deepEqual([...pinned.features[0].xy], [0,0, 10,0, 20,0]);
  // The shortcut from (0, 0) to (20, 0) would sweep over a point between it and the vertex at (10, 0.4).
  assert.equal(run([0,0, 10,0.4, 20,0], [10,0.2]).changes[0].removed, 0);
  assert.equal(run([0,0, 10,0.4, 20,0], [10,-0.2]).changes[0].removed, 1);
  // A point 0.2 from that shortcut on the other side blocks it only with a larger minimum clearance.
  assert.deepEqual([run([0,0, 10,0.4, 20,0], [10,-0.2], 0.1).changes[0].removed, run([0,0, 10,0.4, 20,0], [10,-0.2], 0.5).changes[0].removed], [1, 0]);
});

test("constraint simplification: rings, the area-change limits and the closing vertex", async () => {
  const mesh = await create();
  // A 10 by 10 square with a 0.2 bump on its top: removing (5, 10.2) changes the area by 1 of 101.
  const square = [0,0, 10,0, 10,10, 5,10.2, 0,10];
  const run = (policy, xy = square, closed = true) =>
    mesh.simplifyConstraints({features: [{id: "domain:0", role: "domain", xy, closed, policy: {mode: "simplify", maxDeviation: 0.5, ...policy}}]});
  const strict = run({});
  assert.ok(strict.ok, strict.error);
  assert.deepEqual([strict.changes[0].removed, strict.changes[0].rolledBack, strict.changes[0].areaChange], [0, true, 0]);
  assert.deepEqual([...strict.features[0].xy], square);
  const loose = run({maxAreaChangeFraction: 0.02});
  assert.deepEqual([...loose.features[0].xy], [0,0, 10,0, 10,10, 0,10]);
  assert.ok(Math.abs(loose.changes[0].areaChange - 1) < 1e-9, loose.changes[0].areaChange);
  assert.equal(run({maxAreaChangeFraction: -1, maxAreaChange: 0.5}).changes[0].rolledBack, true);
  assert.equal(run({maxAreaChangeFraction: -1, maxAreaChange: 2}).changes[0].removed, 1);
  // A repeated closing vertex makes a ring without `closed`; it is kept.
  const repeated = run({maxAreaChangeFraction: 0.02}, [...square, 0,0], false);
  assert.deepEqual([...repeated.features[0].xy], [0,0, 10,0, 10,10, 0,10, 0,0]);
  // Open, the same vertices are a line: no area limit applies.
  const open = run({}, square, false);
  assert.deepEqual([open.changes[0].removed, open.changes[0].rolledBack], [1, false]);
});

test("constraint simplification: authored heights limit removal by the Z deviation and are returned", async () => {
  const mesh = await create();
  const run = (maxZDeviation, z) => mesh.simplifyConstraints({features: [{id: "line:aux", xy: [0,0, 10,0, 20,0], z, policy: {mode: "simplify", maxZDeviation}}]});
  const loose = run(0.1, [0, 1.05, 2]);
  assert.ok(loose.ok, loose.error);
  assert.deepEqual([[...loose.features[0].xy], [...loose.features[0].z]], [[0,0, 20,0], [0, 2]]);
  assert.ok(Math.abs(loose.changes[0].maxZDeviation - 0.05) < 1e-12, loose.changes[0].maxZDeviation);
  const tight = run(0.01, [0, 1.05, 2]);
  assert.deepEqual([tight.changes[0].removed, [...tight.features[0].z]], [0, [0, 1.05, 2]]);
  const flat = run(0);
  assert.deepEqual([flat.changes[0].removed, flat.features[0].z], [1, undefined]);
});

test("constraint simplification: a desktop graph shares edges, keeps preserved sources and passes the audit", async () => {
  const mesh = await create();
  const bounded = {mode: "simplify", maxDeviation: 0.1, maxTurnDegrees: 5, maxAreaChangeFraction: 0.001};
  const result = mesh.simplifyConstraints({
    features: [
      {id: "domain:0", role: "domain", closed: true, xy: [0,0, 25,0.01, 50,-0.01, 75,0.02, 100,0, 100,100, 0,100], policy: bounded},
      {id: "hole:0", role: "hole", closed: true, xy: [60,60, 70,60.01, 80,60, 80,80, 60,80], policy: bounded},
      {id: "conduit:C1", xy: [10,50, 20,50, 30,50, 40,50.05]},
      {id: "line:aux", xy: [10,20, 20,20.02, 30,20, 40,20], z: [1, 2, 3, 4], policy: {...bounded, maxZDeviation: 0.01}},
      {id: "region:0", role: "protected", closed: true, xy: [0,0, 25,0.01, 50,-0.01, 50,10, 0,10]},
      {id: "patch:0", role: "protected", closed: true, xy: [60,20, 65,20, 70,20, 70,30, 60,30]},
    ],
    protectedPoints: [10,50, 40,50.05, 20,20.02],
  });
  assert.ok(result.ok, result.error);
  assert.deepEqual([result.audit.ok, result.audit.error, result.audit.examples, result.audit.featuresChecked], [true, "", [], 6]);
  assert.deepEqual(result.changes.map((c) => c.removed), [1, 1, 0, 1, 0, 0]);
  // The region shares the domain's first two edges and preserves them; the domain still drops (75, 0.02).
  assert.deepEqual([result.sharedSegments, result.sharedChains], [2, 1]);
  assert.deepEqual([...result.features[0].xy], [0,0, 25,0.01, 50,-0.01, 100,0, 100,100, 0,100]);
  // The aux point at (20, 20.02) keeps that vertex of the aux line.
  assert.deepEqual([...result.features[3].xy], [10,20, 20,20.02, 40,20]);
  assert.deepEqual([...result.features[3].z], [1, 2, 4]);
  assert.ok(result.audit.maximumXYDeviation > 0 && result.audit.maximumXYDeviation <= 0.1);
  assert.deepEqual(result.features.map((f) => f.id), ["domain:0", "hole:0", "conduit:C1", "line:aux", "region:0", "patch:0"]);
});

test("constraint simplification: invalid input is refused, not crashed", async () => {
  const mesh = await create();
  const line = {id: "a", xy: [0,0, 1,1]};
  // Parallel lines of 150 000 vertices each: two fit the 400 000 vertex cap, three do not.
  const big = (k) => ({id: "big" + k, xy: new Float64Array(300000).map((_, j) => (j % 2 ? k : j))});
  assert.ok(mesh.simplifyConstraints({features: [big(0), big(1)]}).ok);
  const refused = [
    undefined, {}, {features: 5},
    {features: [{id: "a"}]}, {features: [null]}, {features: [{id: "a", xy: [0,0]}]}, {features: [{id: "a", xy: [0,0, NaN,1]}]},
    {features: [{...line, id: 7}]}, {features: [{...line, role: "outer"}]},
    {features: [{...line, z: [0]}]}, {features: [{...line, z: [0, NaN]}]},
    {features: [{id: "a", xy: [0,0, 1,0, 0,0], z: [0, 1, 2]}]},
    {features: [{...line, policy: {mode: "bounded"}}]}, {features: [{...line, policy: {maxDeviation: -1}}]},
    {features: [{...line, policy: {maxDeviation: Infinity}}]}, {features: [{...line, policy: {maxAreaChangeFraction: -0.5}}]},
    {features: [{...line, policy: {maxTurnDegrees: 200}}]}, {features: [{...line, policy: {maxAreaChange: -2}}]},
    {features: [line], protectedPoints: [0, NaN]}, {features: [line], protectedPoints: [0]},
    {features: [big(0), big(1), big(2)]},
  ];
  for (const spec of refused) {
    const result = mesh.simplifyConstraints(spec);
    assert.equal(result.ok, false, JSON.stringify(spec)?.slice(0, 200));
    assert.ok(typeof result.error === "string" && result.error.length > 0);
    assert.equal(result.features, undefined);
  }
  assert.match(mesh.simplifyConstraints({features: [{...line, policy: {maxDeviation: -1}}]}).error, /^a: /);
  assert.ok(mesh.simplifyConstraints({features: []}).ok);
});

test("cells arrive in Hilbert order unless hilbertOrder is false, and they are the same cells", async () => {
  const mesh = await create();
  const square = {points: [0,0, 100,0, 100,100, 0,100], paths: [{kind:0,vertices:[0,1,2,3]}], maximumSize: 4, options: {cells: "triangles", strictSizing: false}};
  // Sorted corner coordinates of every triangle, and the mean index distance between triangles sharing an edge.
  const run = (hilbertOrder) => {
    const r = mesh.runJob({...square, options: {...square.options, hilbertOrder}});
    assert.ok(r.ok, r.message);
    const keys = [], first = new Map();
    let distance = 0, shared = 0;
    for (let t = 0; t < r.triangles.length / 3; ++t) {
      const v = Array.from(r.triangles.slice(3 * t, 3 * t + 3));
      keys.push(v.map(i => r.xyz[3 * i] + "," + r.xyz[3 * i + 1]).sort().join(" "));
      for (let k = 0; k < 3; ++k) {
        const a = v[k], b = v[(k + 1) % 3], edge = Math.min(a, b) + ":" + Math.max(a, b);
        if (first.has(edge)) { distance += t - first.get(edge); ++shared; } else first.set(edge, t);
      }
    }
    return {keys: keys.sort(), distance: distance / shared};
  };
  const generated = run(false), ordered = run(true);
  assert.deepEqual(ordered.keys, generated.keys);
  assert.ok(ordered.distance < generated.distance / 4, generated.distance + " vs " + ordered.distance);
});

test("slope match and the shape pass cross the bridge: fewer removals on a swale, better shapes, refusals", async () => {
  const mesh = await create();
  // The native test's swale: 0.1 deep, about 4 wide along x = 50, on half-unit nodes over 100 by 40.
  const columns = 201, rows = 81;
  const heights = new Float64Array(columns * rows).map((_, k) => {
    const x = (k % columns) / 2, y = Math.floor(k / columns) / 2;
    return 0.002 * x + 0.001 * y - 0.1 * Math.exp(-(((x - 50) / 2) ** 2));
  });
  const request = {points: [0,0, 100,0, 100,40, 0,40], paths: [{kind:0,vertices:[0,1,2,3]}], maximumSize: 10,
    raster: {columns, rows, x: 0, y: 0, dx: 0.5, dy: 0.5, heights},
    options: {minimumTarget: 1, strictSizing: false, coarsenPasses: 3, terrainTolerance: 0.03}};
  const off = mesh.runJob(request);
  const on = mesh.runJob({...request, options: {...request.options, slopeMatchDegrees: 1}});
  const shaped = mesh.runJob({...request, options: {...request.options, shapePasses: 3}});
  assert.ok(off.ok && on.ok && shaped.ok, off.message + on.message + shaped.message);
  assert.equal(off.report.slopeRejected, 0);
  assert.equal(off.report.largestSlopeDeviation, 0);
  assert.ok(on.report.slopeRejected > 0 && on.report.removed < off.report.removed);
  assert.ok(on.report.largestSlopeDeviation > 0 && on.report.slopeWithinShare > 0.9);
  assert.equal(on.report.resolvedOptions.slopeMatchDegrees, 1);
  assert.ok(shaped.report.shapeMoves > 0 && off.report.shapeMoves === 0);
  assert.ok(shaped.report.nearEquilateralShare > off.report.nearEquilateralShare,
    off.report.nearEquilateralShare + " vs " + shaped.report.nearEquilateralShare);
  assert.ok(shaped.report.medianSmallestAngle >= off.report.medianSmallestAngle);
  assert.equal(shaped.report.terrainConflicts, 0);
  assert.equal(shaped.report.resolvedOptions.shapePasses, 3);
  assert.equal(mesh.runJob({...request, options: {...request.options, slopeMatchDegrees: 46}}).ok, false);
  assert.equal(mesh.runJob({...request, options: {...request.options, slopeMatchDegrees: 1, terrainTolerance: 0}}).ok, false);
  assert.equal(mesh.runJob({...request, options: {...request.options, shapePasses: 11}}).ok, false);
});
