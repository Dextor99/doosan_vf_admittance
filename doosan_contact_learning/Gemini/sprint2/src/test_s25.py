"""Offline regression only. No sensor or motion calls."""
import unittest
import numpy as np
import s25_vision_generic as g
import s25_synthetic as s
import s25_tolerance_audit as t


class GenericTests(unittest.TestCase):
    def test_D_equivalence(self):
        import b32b_diagnostics as d
        for key,mask in d.regions().items():
            np.testing.assert_array_equal(g.regions(d.CAD)[key],mask)
        p=g.build_polygon_cad_model(d.CAD.outer_vertices_mm,40,d.CAD.inner_loops_mm)
        np.testing.assert_allclose(p.sample_points_mm,d.CAD.sample_points_mm,atol=1e-12)
        self.assertAlmostEqual(p.solid_area_mm2,d.CAD.solid_area_mm2,places=8)

    def test_optional_regions(self):
        cad=g.build_polygon_cad_model([[0,0],[0,3],[3,3],[3,0]],40,sample_step_mm=.37)
        self.assertEqual(set(g.regions(cad)),{"all","outer","edge1","edge2","edge3","edge4"})
        self.assertAlmostEqual(cad.solid_area_mm2,9)
        r={"outer":{"r075":.8},"all":{"median":.5}}
        self.assertEqual(g.gate(r,.05),[])
        self.assertEqual(g.gate(r,.049),["ambiguous_yaw"])
        r["hole"]={"r075":.59}
        self.assertIn("hole_support",g.gate(r,.05))

    def test_polygon(self):
        cad=g.build_polygon_cad_model([[0,0],[8,0],[6,3],[0,3]],10)
        m=g.regions(cad)
        np.testing.assert_array_equal(m["edge2"],m["chamfer"])
        with self.assertRaises(ValueError):
            g.build_polygon_cad_model([[0,0],[1,1],[2,0],[2,3],[0,3]],40)
        self.assertAlmostEqual(s.R84.solid_area_mm2,84*50.4-98)
        self.assertEqual(sum(k.startswith("edge") for k in g.regions(s.R84)),5)

    def test_landscape(self):
        x=g.OFFSETS
        self.assertFalse(g.valleys(x*x)["secondary"])
        r=g.valleys((x*x-1)**2)
        self.assertTrue(r["secondary"])
        self.assertEqual(r["delta"],0.)
        self.assertEqual(set(r["offsets_deg"]),{-1,1})

    def test_synthetic(self):
        # No inner loop: C1=C0 and C3=C2, hence two distinct objectives.
        for i in range(len(s.ANGLES)):
            for v in (0,2):
                with self.subTest(index=i,variant=v):
                    r,_=s.evaluate(i,v)
                    self.assertNotIn("hole",r["regions"])
                    self.assertGreaterEqual(r["gap"],.05)
                    self.assertEqual(r["reasons"],[])
                    self.assertLess(abs(r["yaw"]),1.)
                    self.assertLess(r["xy"],.5)


class AuditTests(unittest.TestCase):
    def test_lock(self):
        # Discovery may have already loaded the optional pure NumPy backend.
        # Verify the real frozen OpenCV manifest in a fresh interpreter.
        import subprocess,sys
        from pathlib import Path
        subprocess.run([sys.executable,"-B","-c",
                        "import s25_vision_generic,b33_freeze; b33_freeze.verify()"],
                       cwd=Path(__file__).parent,check=True)

    def test_inverse(self):
        pair=t.b.budgets()[0][t.b.DESIGN]
        for name in t.b.NAMES:
            d=t.critical(name,*pair)
            self.assertAlmostEqual(t.b.funnel(name,*pair,d,.125),.5,places=5)
        self.assertEqual(t.slot("D",pair,2.)["independent"]["tier_bounds"],[2,2])

    def test_radius(self):
        self.assertAlmostEqual(t.fillet(.25,.5),1.35355339059)
        self.assertEqual(len(t.radius_table()),27)

    def test_rotation_center(self):
        self.assertAlmostEqual(t.wide(3.,0,0.)["g_min"],.053535,places=5)
        self.assertLess(t.wide(3.,30,0.)["g_min"],0.)
        self.assertGreater(t.wide(3.5,30,0.)["g_min"],0.)


if __name__=="__main__":
    unittest.main()
