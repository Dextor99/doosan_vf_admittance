from dataclasses import fields, replace
from inspect import signature
import unittest

import numpy as np

from Gemini.sprint1.src.a2_geometry import FIXTURES, solids, walls
from Gemini.sprint1.src.a3_theorem import polygon_distance
from Gemini.sprint1.src.a6_gsp import (BLIND, EXIT, F1, F2, LIMIT, NO, PRIOR, Policy, capture,
                                       certify, chebyshev, fixed, test_point as next_point)
from Gemini.sprint1.src.a6_protocol import (camera, jobs, plant, probe, setup, specs, stream,
                                            triggered)
from Gemini.sprint1.src.a6_run import contains, ZERO
from Gemini.sprint1.src.a6_set_carving import (Reading, Vision, area, carve, event, exterior,
                                               initial, plausible, volume)
from Gemini.sprint1.src.a2_control import Observation
from Gemini.sprint1.src.continuous_fusion import Piece, rotation, vertices


def vision(j=8, bevel=2., radius=3.5, angle=1.):
    return Vision(FIXTURES[j],bevel,(0.,0.,0.),radius,angle)


def signal(drop, lateral=(0.,0.)):
    return Reading(20.-drop,(*lateral,2.,0.,0.,0.))


class CarvingTests(unittest.TestCase):
    def test_exact_closed_complement_and_disjoint_area(self):
        p = np.array([[-3.,-3.],[3.,-3.],[3.,3.],[-3.,3.]])
        n = np.vstack([np.eye(2),-np.eye(2)])
        parts = list(exterior(p,n,np.ones(4)))
        self.assertAlmostEqual(sum(map(area,parts)),32.)
        for x in np.linspace(-3,3,25):
            for y in np.linspace(-3,3,25):
                kept = any(polygon_distance(poly,np.array([x,y]))<1e-8 for poly in parts)
                self.assertEqual(kept,max(abs(x),abs(y))>=1)

    def test_initial_work_domain_and_no_yaw_grid_sampling(self):
        v = replace(vision(),camera=(6.8,0.,5.88))
        a = initial(v)
        self.assertTrue(contains(a,(6.85,0.,5.9999)))
        self.assertFalse(contains(a,(7.01,0.,5.9)))
        self.assertTrue(all(p.hi-p.lo<=.50000001 for p in a))
        self.assertEqual(max(p.hi for p in a),6.)
        self.assertFalse(contains(a,(6.85,0.,6.2)))

    def test_drop_thresholds_and_no_change_after_entry(self):
        v = vision()
        for d,kind in ((.3999,"top"),(.4001,"bevel"),(2.5,"bevel"),(2.501,"entered")):
            self.assertEqual(event(v,signal(d)),kind)
        p = initial(v)
        self.assertIs(carve(v,p,ZERO,signal(3.)),p)
        self.assertEqual(event(vision(bevel=.5),signal(1.001)),"entered")

    def test_top_removes_interior_without_removing_actual_overhang(self):
        for j in (4,5,8,9):
            v = vision(j)
            full = initial(v)
            action = (.25,-.1,.35)
            cut = carve(v,full,action,signal(.1))
            self.assertLess(volume(cut),volume(full))
            self.assertFalse(contains(cut,(-.25,.1,-.35)))
            n,b = walls(v.fixture)
            hull = solids(v.fixture)[0][::2,:2]
            for yaw in np.linspace(-1.,1.,11):
                h = (hull@rotation(yaw+action[2])@n.T).max(axis=0)
                for normal,excess in zip(n,b+v.bevel-h):
                    t = normal*(excess+.01)-action[:2]
                    if contains(full,(*t,yaw)):
                        self.assertTrue(contains(cut,(*t,yaw)))

    def test_contact_bands_cover_each_single_and_adjacent_double(self):
        rng = np.random.default_rng(216)
        checked = [0,0]
        for j,w in ((4,2.),(5,2.),(8,2.),(9,2.),(5,.5),(9,.5)):
            v = vision(j,w,5.)
            parts = initial(v)
            n,b = walls(v.fixture)
            hull = solids(v.fixture)[0][::2,:2]
            for yaw in (-.81,-.37,.07,.49):
                d = min(w,.71)
                rhs = b+w-d-(hull@rotation(yaw)@n.T).max(axis=0)
                feasible = vertices(n,rhs)
                for i in range(len(n)):
                    ix = [i-1,i]
                    corner = np.linalg.solve(n[ix],rhs[ix])
                    # Some oblique walls become redundant at large yaw.
                    edge = feasible[np.abs(feasible@n[i-1]-rhs[i-1])<1e-7]
                    pts = [(0,edge.mean(axis=0))] if len(edge)>=2 else []
                    if np.all(n@corner<=rhs+1e-7):
                        pts.append((1,corner))
                    for double,pt in pts:
                        self.assertTrue(contains(parts,(*pt,yaw)))
                        self.assertLessEqual(np.max(n@pt-rhs),1e-7)
                        weights = np.array([1.,0.]) if not double else rng.dirichlet([.3,.3])
                        # Independent in-cone friction perturbations at each face.
                        f = 2*(weights@(n[ix]+rng.uniform(-.22,.22,(2,1))*n[ix,::-1]*[1.,-1.]))
                        refined = carve(v,parts,ZERO,signal(d,-f))
                        self.assertTrue(contains(refined,(*pt,yaw)))
                        checked[double] += 1
        self.assertEqual(checked,[129,126])

    def test_cone_backs_and_height_only_ablation(self):
        v = vision()
        n,_ = walls(v.fixture)
        self.assertTrue(plausible(n,(-.5,0.)).all())
        self.assertTrue((plausible(n,(-2.,0.))[n[:,0]>=0]).all())
        self.assertFalse(plausible(n,(-2.,0.))[n[:,0]<-.99].any())
        p = initial(v)
        obs = signal(1.,(-2.,0.))
        full = carve(v,p,ZERO,obs)
        bands = carve(v,p,ZERO,obs,False,all_bands=True)
        ablated = carve(v,p,ZERO,obs,False)
        self.assertLess(volume(full),volume(bands))
        self.assertLess(volume(bands),volume(ablated))
        self.assertTrue(contains(full,(2.2,0.,0.)))
        self.assertFalse(contains(full,(-2.2,0.,0.)))
        self.assertTrue(contains(ablated,(0.,0.,0.)))


class PolicyTests(unittest.TestCase):
    def test_sensor_only_signature(self):
        self.assertEqual([f.name for f in fields(Reading)],["z","wrench"])
        self.assertEqual([f.name for f in fields(Vision)],["fixture","bevel","camera","radius","yaw_error"])
        self.assertEqual(list(signature(Policy.decide).parameters),["self","previous","reading"])
        self.assertEqual(list(signature(Policy).parameters),["v","method"])

    def test_adaptive_cap_and_zero_probes(self):
        v = vision(4,2.,.6,.25)
        for m in (F1,F2,NO):
            p = Policy(v,m)
            self.assertEqual(p.decide().status,"phase_II")
            self.assertFalse(p.trials)
        self.assertEqual(capture(v,F1),0.)
        self.assertEqual(capture(v,F2),.5)
        self.assertEqual(capture(vision(9,.5),F2),.25)
        self.assertEqual(capture(vision(5,.5),NO),.25)
        self.assertEqual(Policy(v,BLIND).decide().status,"probe")

    def test_largest_piece_chebyshev_center(self):
        square = np.array([[1.,1.],[3.,1.],[3.,3.],[1.,3.]])
        parts = [Piece("rim",-1.,-.5,.1*square),Piece("rim",.5,1.,square)]
        np.testing.assert_allclose(chebyshev(square),[2.,2.])
        np.testing.assert_allclose(next_point(parts),[-2.,-2.,0.])

    def test_frozen_triangle_blind_schedule_and_best_depth(self):
        v = vision()
        p = Policy(v,BLIND)
        d = p.decide()
        a = np.array(fixed(d.action,v.radius))[:,:2]
        np.testing.assert_allclose(np.linalg.norm(a[1:]-a[0],axis=1),.6*v.radius)
        np.testing.assert_allclose(a[1:].mean(axis=0),a[0],atol=1e-9)
        for k,depth in enumerate((.1,.3,.25,0.)):
            np.testing.assert_allclose(d.action[:2],a[k])
            d = p.decide(d,signal(depth))
        self.assertEqual(d.status,"blind_deepest")
        np.testing.assert_allclose(d.action[:2],a[1])
        self.assertTrue(all(np.linalg.norm(p[:2])<=8.00001 for p in fixed((7.,0.,0.),3.5)))

    def test_common_first_action_early_entry_and_budget(self):
        v = vision(9,.5,2.,.5)
        center = Policy(v,PRIOR).decide()
        for m in (F1,F2,NO,BLIND):
            p = Policy(v,m)
            d = p.decide()
            self.assertEqual(d.status,"probe")
            np.testing.assert_allclose(center.action[:2],d.action[:2])
            done = p.decide(d,signal(1.01))
            self.assertEqual(done.status,"entered")
            self.assertEqual(done.action,d.action)
        p = Policy(v,F2)
        d = p.decide()
        for _ in range(LIMIT):
            self.assertEqual(d.status,"probe")
            d = p.decide(d,signal(0.))
        self.assertEqual(d.status,EXIT)

    def test_certification_can_recover_and_yaw_remains_hard(self):
        v = vision(8)
        small = initial(vision(8,2.,.2,.25))
        self.assertTrue(certify(v,small,0.)[2])
        v = vision(5,2.,.2,3.)
        self.assertFalse(certify(v,initial(v),10.)[2])


class ProtocolTests(unittest.TestCase):
    def test_protocol_and_independent_h2_geometry(self):
        self.assertEqual(len(set(jobs())),256)
        for j in (5,9):
            f = FIXTURES[j]
            w,r,a = specs("H2",f)
            self.assertEqual((w,r,a),(.5,2.,.5))
            for bevel in (.5,2.):
                obj = plant(f,(0.,)*5,bevel)
                for p in obj.parts[1:-1]:
                    if f.cut:
                        self.assertEqual(tuple(p.outline[-2:]),((bevel,20.),(0.,20.-bevel)))
                    else:
                        self.assertEqual(p.size[-1],bevel)
        self.assertEqual(len(stream(9,3)),50000)

    def test_visual_pairs_and_trigger_block(self):
        for job in jobs():
            v = camera(job,(0.,0.,0.))
            self.assertEqual(v,camera(job,(0.,0.,0.)))
            self.assertLessEqual(np.linalg.norm(v.camera[:2]),v.radius)
            self.assertLessEqual(abs(v.camera[2]),v.yaw_error)
        def obs(fx,fz):
            return Observation(4,40.,(fx,0.,fz,0.,0.,0.))
        self.assertFalse(triggered([obs(0.,1.)]*9+[obs(0.,3.)]))
        self.assertTrue(triggered([obs(0.,2.)]*10))
        self.assertTrue(triggered([obs(3.,0.)]*10))

    def test_native_probe_delay_reference_and_rigid_xy(self):
        from Gemini.sprint1.src.a6_protocol import reference
        s,n,v,t = setup(("H2",9,1))
        base = reference(s)[0]
        action = (-1.,1.,.5)
        result = probe(s,n,ZERO,action,v.bevel)
        self.assertFalse(result.stop)
        self.assertEqual(result.fork-result.sample,2)
        self.assertIn(result.count,(1,30))
        np.testing.assert_array_equal(s.drives[s.selected].trim,np.zeros(3))
        np.testing.assert_allclose((reference(s)[0]-base)[:2]*1000,action[:2])
        self.assertEqual(result.count,30)
