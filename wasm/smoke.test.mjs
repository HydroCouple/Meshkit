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
  assert.equal(mesh.makeSweptPatch({centreline: [0,0], width: 1, across: 1}).ok, false);
  // Automatic open blocks plan quads in open ground large enough for a block at the bounded size.
  const open = {points: [0,0, 400,0, 400,400, 0,400], paths: [{kind:0,marker:1,vertices:[0,1,2,3]}], maximumSize: 10};
  const blocks = mesh.runJob({...open, options: {cells: "automaticMixed", automaticBlocks: true, strictSizing: false}});
  assert.ok(blocks.ok, blocks.message);
  assert.ok(blocks.quads.length > 0, "open blocks deliver quads");
  const none = mesh.runJob({...open, options: {cells: "automaticMixed", automaticBlocks: false, strictSizing: false}});
  assert.equal(none.quads.length, 0, "no blocks without automaticBlocks");
  assert.equal(mesh.runJob({...square, quadRegions: [{ring: [20,20, 60,20, 60,60, 20,60], mode: "nonsense"}]}).ok, false);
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
