from copy import deepcopy
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from contact_sim.surface import SurfaceRun, axes, reference, control
from experiments.surface import CONFIG, MENU, plan, restore, save_state, branch
from experiments.surface_review import endpoint
from policy.surface import decisions, assess, radius, tolerance
from tasks.endpoints import surface, SurfacePoint


class SurfaceTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CONFIG.read_bytes())
        self.ep = json.loads((CONFIG.parent/"endpoints.json").read_bytes())["surface"]
        self.cfg["path_band_m"] = self.ep["path_band_m"]
        self.f = list(plan(self.cfg))
        self.run = SurfaceRun(self.cfg, self.f[2])
        self.run.advance(80, MENU["nominal"])
        self.model = dict(weights=np.zeros((7,10)), radius=np.array([.03,.0001]), force_scale=.4)

    def test_geometry(self):
        s, n = reference(np.array([.003,0.,.002]), self.f[0])
        self.assertAlmostEqual(s,.003)
        np.testing.assert_allclose(n,[0.,0.,1.])
        r = .1
        pos = np.array([.102*np.sin(.1),0.,.102*np.cos(.1)-r])
        s, n = reference(pos,dict(radius_m=r,slope_rad=0.))
        self.assertAlmostEqual(s,.010)
        np.testing.assert_allclose(n,[np.sin(.1),0.,np.cos(.1)])
        t,n = axes(-.06)
        self.assertAlmostEqual(reference(.007*t+.002*n,self.f[1] | {"slope_rad":-.06})[0],.007)

    def test_contact_and_moment(self):
        run = SurfaceRun(self.cfg,self.f[0])
        run.advance(1001,MENU["nominal"])
        r = endpoint(run,self.ep)
        self.assertTrue(r["completed"])
        self.assertEqual(r["loss_fraction"],0.)
        self.assertLess(r["rmse_n"],.01)
        t = np.asarray(run.trace)
        self.assertTrue(np.all(t[:,12]>0))
        self.assertLess(t[200,10],0)
        self.assertAlmostEqual(t[200,14],-.014*t[200,10],delta=1e-6)

    def test_gap_and_overload(self):
        run = SurfaceRun(self.cfg,self.f[0])
        run.data.qpos[2] += .0003
        run.advance(40,MENU["nominal"])
        self.assertFalse(run.points[0].contact)
        self.assertGreater(endpoint(run,self.ep)["loss_fraction"],0.)
        self.assertEqual(run.failure,"overload")
        saved = SurfaceRun.restore(run.snapshot())
        saved.advance(20,MENU["nominal"])
        self.assertEqual(run.step,saved.step)

    def test_counterexamples(self):
        def point(i, y=0., normal=(0.,0.,1.)):
            return SurfacePoint(i*.001,y,normal,(0.,0.,.3))
        for path, value in (([point(i) for i in (0,1,0,1)],.1),
                            ([point(0),point(10)],0.),
                            ([point(0),point(1,.001),point(2)],0.)):
            self.assertAlmostEqual(surface(path,self.ep,.02)["ph"],value)
        with self.assertRaises(ValueError):
            surface([point(0),point(1,normal=(0.,0.,-1.))],self.ep,.02)

    def test_projection_delay_and_future(self):
        view = self.run.view()
        self.assertEqual(len(view["wrist"]["values"]),8)
        self.assertEqual(view["wrist"]["age_s"],.002)
        self.assertNotIn("radius_m",str(view))
        for stream in self.run.messages.values():
            future = deepcopy(stream[-1])
            future.update(sampled=81,received=82,seq=999,value={})
            stream.append(future)
        self.assertEqual(view,self.run.view())
        self.run.messages["pose"].clear()
        self.assertIsNone(self.run.view())
        self.run.advance(1,MENU["nominal"])
        self.assertEqual(self.run.failure,"invalid_observation")

    def test_flip(self):
        view = self.run.view()
        view["vision"]["values"][-1]["axis"]=[0.,0.,1.]
        self.assertEqual(decisions(view,self.model,self.cfg),({},{}))
        with self.assertRaises(ValueError):
            control(view,MENU["nominal"],self.run.normal)

    def test_restore_history_and_order(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            save_state(folder,self.run.snapshot())
            expected = branch(self.run,"ease")
            other = branch(restore(folder),"press")
            self.assertFalse(np.array_equal(expected,other))
            np.testing.assert_array_equal(branch(restore(folder),"ease"),expected)

    def test_scope(self):
        self.assertEqual(len({f["group_id"] for f in self.f}),36)
        with self.assertRaises(ValueError):
            list(plan(dict(self.cfg,diagnostic=True)))
        np.testing.assert_equal(radius([[i,12-i] for i in range(12)],.9),[11,12])
        with self.assertRaises(ValueError):
            radius([[1,1]],.9)

    def test_stable_menu_and_margins(self):
        v = self.run.view()
        a = decisions(v,self.model,self.cfg)
        self.assertEqual(a,decisions(v,self.model,self.cfg,list(MENU)[::-1]+["slow"]))
        self.assertEqual(set(decisions(v,self.model,self.cfg,["nominal"])[1].values()),{"nominal"})
        self.assertFalse(decisions(None,self.model,self.cfg)[1])
        self.assertFalse(decisions(v,dict(self.model,radius=np.array([0.,.001])),self.cfg)[1])
        for name in MENU:
            margins=[assess(v,name,self.model,self.cfg,x)[0] for x in (0.,1.,2.,4.)]
            self.assertEqual(margins,sorted(margins,reverse=True))
            t = tolerance(v,name,self.model,self.cfg)
            if t is not None:
                self.assertGreaterEqual(assess(v,name,self.model,self.cfg,t)[0],0.)
