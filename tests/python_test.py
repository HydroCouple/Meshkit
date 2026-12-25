# SPDX-License-Identifier: Apache-2.0
import gc
import math
import os
import pathlib
import tempfile
import time
import unittest
import meshkit
import numpy as np

def request():
    return dict(points=np.array([[0.,0.],[20.,0.],[20.,20.],[0.,20.]]),
                paths=[dict(vertices=[0,1,2,3],kind="outer",marker=10,closed=True)],
                options=dict(cells="mixed",maximum_size=4.,minimum_target=.5,
                             minimum_angle_degrees=20.,adjacent_ratio=3.),
                quad_regions=[dict(ring=[[4,4],[16,4],[16,16],[4,16]],cells="required_quads",spacing=3.)])

class MeshKitTests(unittest.TestCase):
    def test_capabilities_report_the_package_version(self):
        self.assertEqual(meshkit.capabilities()["version"], meshkit.__version__)

    def test_mixed_buffers_and_ownership(self):
        events=[]
        result=meshkit.run(request(),progress=events.append)
        self.assertTrue(result.report["complete"],result.report)
        self.assertTrue(result.report["constraint_audit_passed"])
        self.assertGreater(result.report["triangles"],0)
        self.assertGreater(result.report["quads"],0)
        self.assertTrue(events)
        xyz=np.asarray(result.vertices)
        cells=np.asarray(result.cells)
        types=np.asarray(result.cell_types)
        self.assertEqual(xyz.shape[1],3)
        self.assertEqual(cells.shape[1],4)
        self.assertEqual(set(types),{3,4})
        self.assertFalse(xyz.flags.writeable)
        self.assertFalse(cells.flags.writeable)
        with self.assertRaises(ValueError): xyz[0,0]=999
        before=xyz.copy()
        del result
        gc.collect()
        np.testing.assert_equal(xyz,before)

    def test_hilbert_order(self):
        def run(order):
            r=request()
            r["options"]["hilbert_order"]=order
            result=meshkit.run(r)
            self.assertTrue(result.report["complete"],result.report)
            self.assertEqual(result.report["resolved_options"]["hilbert_order"],order)
            xyz=np.asarray(result.vertices)
            cells=np.asarray(result.cells)
            types=np.asarray(result.cell_types)
            key=sorted(tuple(sorted(map(tuple,xyz[c[:t]].tolist()))) for c,t in zip(cells,types))
            return types,key
        generated_types,generated=run(False)
        ordered_types,ordered=run(True)
        self.assertEqual(generated,ordered)
        # Triangles come before quads in the delivered order.
        self.assertTrue(np.all(np.diff(ordered_types)>=0))

    def test_strided_inputs_and_shared_ids(self):
        r=request()
        r["points"]=np.array([[0.,0.,99.],[20.,0.,99.],[20.,20.,99.],[0.,20.,99.],[0.,0.,99.]])[:,:2]
        r["point_ids"]=np.array([10,20,30,40,50],dtype=np.int64)
        r["point_markers"]=np.array([1,0,0,0,2],dtype=np.int32)
        result=meshkit.run(r)
        self.assertTrue(result.report["complete"],result.report)
        mapping=np.asarray(result.input_mapping)
        self.assertEqual(mapping[0],mapping[4])
        self.assertEqual(list(result.alias_ids),[50])
        self.assertEqual(list(result.alias_markers),[2])

    def test_native_raster_and_unknown_coverage(self):
        r=request()
        r["options"].update(terrain_tolerance=.01,require_terrain_certification=True)
        y,x=np.mgrid[-4:25.,-4:25.]
        data=dict(heights=(.01*x+.02*y).astype(np.float32),origin=[-4,-4],spacing=[1,1])
        result=meshkit.run(r,raster=data,provider_identity="plane-v1")
        self.assertTrue(result.report["complete"],result.report)
        self.assertEqual(result.report["provider_identity"],"plane-v1")
        self.assertEqual(result.report["terrain_unknown"],0)
        data["heights"][:]=np.nan
        bad=meshkit.run(r,raster=data)
        self.assertFalse(bad.report["complete"])
        self.assertEqual(len(bad.vertices),0)

    def test_terrain_exemption_and_warnings(self):
        r=request()
        r["quad_regions"][0]["fit_terrain"]=False
        r["options"].update(terrain_tolerance=.01)
        y,x=np.mgrid[-4:25.,-4:25.]
        data=dict(heights=(.01*x+.02*y).astype(np.float32),origin=[-4,-4],spacing=[1,1])
        result=meshkit.run(r,raster=data)
        self.assertTrue(result.report["complete"],result.report)
        self.assertEqual(result.report["terrain_exempt"],result.report["quads"])
        self.assertEqual(result.report["warnings"],[])
        degrees=dict(points=np.array([[-75.7,40.],[-75.68,40.],[-75.68,40.01],[-75.7,40.01]]),
                     paths=[dict(vertices=[0,1,2,3],kind="outer",closed=True)],
                     options=dict(maximum_size=10.))
        self.assertIn("longitude and latitude",meshkit.run(degrees).report["warnings"][0])

    def test_native_source_cleanup_with_heights(self):
        prepared=meshkit.prepare_sources([
            dict(id="domain",role="outer",xy=[[0.,0.],[10.,0.],[10.,10.],[0.,10.]]),
            dict(id="bank",xy=[[0.,5.],[5.,5.],[10.,5.]],z=[8.,8.,8.],marker=17,
                 policy=dict(mode="simplify",maximum_deviation=0.))])
        self.assertTrue(prepared["ok"],prepared)
        self.assertEqual(prepared["features"][1]["removed"],1)
        r=meshkit.prepared_request(prepared,options=dict(maximum_size=2.,minimum_angle_degrees=20))
        result=meshkit.run(r)
        self.assertTrue(result.report["complete"],result.report)
        xyz=np.asarray(result.vertices)
        self.assertTrue(np.any(xyz[:,2]==8.))
        self.assertTrue(result.report["constraint_audit_passed"])

    def test_io_and_atomic_no_replace(self):
        result=meshkit.run(request())
        with tempfile.TemporaryDirectory() as folder:
            p=pathlib.Path(folder)/"mesh.mkb"
            self.assertTrue(meshkit.write(p,result)["complete"])
            original=p.read_bytes()
            self.assertFalse(meshkit.write(p,result)["complete"])
            self.assertEqual(p.read_bytes(),original)
            read=meshkit.read(p)
            self.assertTrue(read.report["complete"],read.report)
            np.testing.assert_equal(np.asarray(read.vertices),np.asarray(result.vertices))
            np.testing.assert_equal(np.asarray(read.cells),np.asarray(result.cells))
            self.assertFalse(meshkit.write(pathlib.Path(folder)/"mesh.2dm",result)["complete"])
            lossy=meshkit.write(pathlib.Path(folder)/"mesh.2dm",result,options=dict(allow_attribute_loss=True))
            self.assertTrue(lossy["complete"],lossy)
            self.assertTrue(lossy["losses"])

    def test_metadata_and_reports(self):
        r=request();r["metadata"]={"description":"before\0after"};r["labels"]=[{"id":17,"name":"bank\0full"}]
        result=meshkit.run(r)
        self.assertEqual(result.metadata["description"],"before\0after")
        self.assertEqual(result.labels[0]["name"],"bank\0full")
        self.assertEqual(result.report["resolved_options"]["terrain_policy"]["mode"],"constant")
        self.assertEqual(result.report["resolved_options"]["limits"]["max_cells"],20000000)
        self.assertIn("examples",result.report)
        with self.assertRaises(ValueError):meshkit.read("invalid\0path.mkb")

    def test_cancellation_and_gil(self):
        n=400
        y,x=np.mgrid[:n,:n]
        r=dict(points=np.column_stack([x.ravel(),y.ravel()]).astype(np.float64),
               paths=[dict(vertices=[0,n-1,n*n-1,n*(n-1)],kind="outer",closed=True)],
               options=dict(maximum_size=1.1,minimum_angle_degrees=20))
        job=meshkit.start(r)
        # result(0) returns promptly while the native worker releases the GIL.
        with self.assertRaises(TimeoutError): job.result(0)
        job.cancel()
        result=job.result(20)
        self.assertEqual(result.report["status"],"cancelled")
        self.assertEqual(len(result.vertices),0)
        self.assertTrue(job.done)

    def test_size_zones_strips_and_patch_builders(self):
        # A diamond zone caps the cells that meet it, not its bounding box; the report audits it.
        square=dict(points=np.array([[0.,0.],[200.,0.],[200.,200.],[0.,200.]]),
                    paths=[dict(vertices=[0,1,2,3],kind="outer",closed=True)],
                    options=dict(maximum_size=40.,minimum_target=1.),
                    size_zones=[dict(ring=[[100,40],[160,100],[100,160],[40,100]],maximum_size=8.,tag="diamond")])
        report=meshkit.run(square).report
        self.assertTrue(report["complete"],report)
        zone,=report["zones"]
        self.assertEqual((zone["tag"],zone["maximum_size"],zone["over"]),("diamond",8.,0))
        self.assertGreater(zone["cells"],50)
        self.assertLessEqual(zone["largest_size"],8.001)
        self.assertEqual((report["largest_quad_aspect"],report["largest_quad_length_ratio"]),(0.,0.))
        fine=dict(square,options=dict(maximum_size=40.,minimum_target=10.))
        self.assertIn("minimum target",meshkit.run(fine).report["warnings"][0])
        bad=dict(square,size_zones=[dict(ring=[[1,1],[2,2]],maximum_size=8.)])
        self.assertEqual(meshkit.run(bad).report["code"],"size_zone")
        # A bank-pair patch from the builder, as a fixed patch, passes strict sizing by its width.
        patch=meshkit.make_bank_pair_patch(dict(bank_a=[[50,90],[350,90]],bank_b=[[50,110],[350,110]],across=2,along=30.))
        self.assertTrue(patch["ok"],patch)
        self.assertEqual((len(patch["quads"]),len(patch["xy"])),(20,33))
        channel=dict(points=np.array([[0.,0.],[400.,0.],[400.,200.],[0.,200.]]),
                     paths=[dict(vertices=[0,1,2,3],kind="outer",closed=True)],
                     options=dict(cells="mixed",maximum_size=10.,minimum_target=2.,strict_sizing=True),
                     fixed_patches=[patch])
        report=meshkit.run(channel).report
        self.assertTrue(report["complete"],report)
        self.assertEqual((report["quads"],report["size_conflicts"]),(20,0))
        self.assertAlmostEqual(report["largest_quad_aspect"],3.)
        self.assertFalse(meshkit.make_swept_patch(dict(centreline=[[0,0]],width=1.,across=1))["ok"])
        # Conduit strips take strip_aspect; corridor_stations is validated.
        strip=dict(points=np.array([[0.,0.],[400.,0.],[400.,200.],[0.,200.],[60.,100.],[340.,100.]]),
                   paths=[dict(vertices=[0,1,2,3],kind="outer",closed=True),dict(vertices=[4,5],kind="line",marker=3)],
                   strip_widths=[0.,8.],
                   options=dict(cells="mixed",maximum_size=40.,minimum_target=1.,strict_sizing=False,strip_aspect=3.,
                                corridor_stations="arc_fraction"))
        report=meshkit.run(strip).report
        self.assertTrue(report["complete"],report)
        self.assertGreater(report["quads"],0)
        self.assertAlmostEqual(report["largest_quad_aspect"],3.)
        strip["options"]["corridor_stations"]="sideways"
        with self.assertRaises(ValueError):meshkit.run(strip)

    def test_join_corridors(self):
        river=meshkit.make_swept_patch(dict(centreline=[[0,0],[300,0]],width=24.,across=4,along=20.))
        creek=meshkit.make_swept_patch(dict(centreline=[[200,140],[150,15]],width=12.,across=2,along=15.))
        self.assertTrue(river["fit_terrain"])
        creek["fit_terrain"]=False
        joined=meshkit.join_corridors(dict(main=river,across=4,branches=[dict(patch=creek,across=2)]))
        self.assertTrue(joined["ok"],joined)
        joint,branch=joined["joints"][0],joined["branches"][0]
        self.assertTrue(joint["joined"],joint)
        self.assertFalse(branch["fit_terrain"])
        self.assertEqual([joined["main"]["xy"][v] for v in joint["main_vertices"]],
                         [branch["xy"][v] for v in joint["branch_vertices"]])
        request=dict(points=np.array([[-80.,-200.],[380.,-200.],[380.,200.],[-80.,200.]]),
                     paths=[dict(vertices=[0,1,2,3],kind="outer",closed=True)],
                     options=dict(cells="mixed",maximum_size=40.,minimum_target=4.,strict_sizing=False),
                     fixed_patches=[joined["main"],branch])
        report=meshkit.run(request).report
        self.assertTrue(report["complete"],report)
        self.assertEqual(report["quads"],len(joined["main"]["quads"])+len(branch["quads"]))
        far=meshkit.join_corridors(dict(main=river,across=4,reach=1.,branches=[dict(patch=creek,across=2)]))
        self.assertFalse(far["joints"][0]["joined"])
        self.assertIn("reach",far["joints"][0]["reason"])
        self.assertFalse(meshkit.join_corridors(dict(main=river,across=3,branches=[]))["ok"])
        with self.assertRaises(ValueError):meshkit.join_corridors(dict(main=river,across=4,branches=[],width=2))

    def test_slope_match_and_shape_pass(self):
        # The native test's swale: 0.1 deep, about 4 wide along x = 50, on half-unit nodes.
        y,x=np.mgrid[0:40.5:.5,0:100.5:.5]
        data=dict(heights=.002*x+.001*y-.1*np.exp(-((x-50)/2)**2),origin=[0,0],spacing=[.5,.5])
        def job(**extra):
            options=dict(maximum_size=10.,minimum_target=1.,strict_sizing=False,coarsen_passes=3,
                         terrain_tolerance=.03)
            options.update(extra)
            return meshkit.run(dict(points=np.array([[0.,0.],[100.,0.],[100.,40.],[0.,40.]]),
                                    paths=[dict(vertices=[0,1,2,3],kind="outer",closed=True)],
                                    options=options),raster=data).report
        off,on,shaped=job(),job(slope_match_degrees=1.),job(shape_passes=3)
        for report in (off,on,shaped):
            self.assertTrue(report["complete"],report)
        self.assertEqual((off["slope_rejected"],off["largest_slope_deviation"],off["shape_moves"]),(0,0.,0))
        self.assertGreater(on["slope_rejected"],0)
        self.assertLess(on["removed"],off["removed"])
        self.assertGreater(on["slope_within_share"],.9)
        self.assertEqual(on["resolved_options"]["slope_match_degrees"],1.)
        self.assertGreater(shaped["shape_moves"],0)
        self.assertGreater(shaped["near_equilateral_share"],off["near_equilateral_share"])
        self.assertGreaterEqual(shaped["median_smallest_angle"],off["median_smallest_angle"])
        self.assertEqual(shaped["terrain_conflicts"],0)
        self.assertEqual((off["near_rectangular_share"],off["largest_corner_deviation"]),(0.,0.))
        self.assertFalse(job(slope_match_degrees=50.)["complete"])
        self.assertFalse(job(slope_match_degrees=1.,terrain_tolerance=0.)["complete"])
    def test_invalid_requests_are_explicit(self):
        r=request();r["options"]["misspelled"]=1
        with self.assertRaises(ValueError):meshkit.run(r)
        r=request();r["point_ids"]=np.array([2**63,2,3,4],dtype=np.uint64)
        with self.assertRaises(ValueError):meshkit.run(r)
        r=request();r["options"]["minimum_edge"]=100
        result=meshkit.run(r)
        self.assertFalse(result.report["complete"])
        self.assertEqual(len(result.cells),0)
        r=request();r["points"]=r["points"].astype('>f8')
        with self.assertRaises(ValueError):meshkit.run(r)

if __name__=="__main__":unittest.main()
