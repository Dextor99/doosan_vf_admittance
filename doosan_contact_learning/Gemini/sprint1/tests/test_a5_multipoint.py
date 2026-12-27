from dataclasses import replace
from inspect import signature
import unittest

import numpy as np

from Gemini.sprint1.src.a2_geometry import FIXTURES
from Gemini.sprint1.src.a4_baselines import inversion
from Gemini.sprint1.src.a4_protocol import Budget, CONSERVATIVE, D13, SensorInput
from Gemini.sprint1.src.a5_audit import contains
from Gemini.sprint1.src.a5_closed import plans
from Gemini.sprint1.src.a5_grid import classify, gates
from Gemini.sprint1.src.a5_multipoint import MU_MAX, decide, estimate, project, solve
from Gemini.sprint1.src.a5_protocol import (PRIOR, PURE, RADII, ANGLES, REGIMES, jobs, camera)
from Gemini.sprint1.src.continuous_fusion import project as single


def sensor(points, weights, fixture=FIXTURES[9], camera=(3.,3.,0.)):
    q = np.column_stack([points, np.full(len(points), -20.)])
    force = np.zeros_like(q)
    force[:,2] = 4*np.array(weights)
    w = (*force.sum(axis=0), *(.001*np.cross(q,force).sum(axis=0)))
    return SensorInput(fixture,None,camera,4.,.25,40.,w,Budget("ideal",0.,0.))


class MultipointTests(unittest.TestCase):
    def test_force_cancellation_and_single_bound(self):
        # Two 2 N contacts at heights -19.7 and -20.3 with opposite friction.
        f = np.array([[.5,0.,2.],[-.5,0.,2.]])
        q = np.array([[30.,-14.,-19.7],[-24.,18.,-20.3]])
        obs = replace(sensor(q[:,:2],[.5,.5]),wrench=(*f.sum(0), *(.001*np.cross(q,f).sum(0))))
        center, rho = estimate(obs,"rim")
        self.assertEqual(MU_MAX,.25)
        self.assertAlmostEqual(rho,.125)
        self.assertLessEqual(np.linalg.norm(center-q[:,:2].mean(0)),rho)
        self.assertGreater(rho,inversion(obs,"rim")[1])
        sliding = replace(obs,wrench=(2.,0.,4.,0.,0.,0.))
        self.assertEqual(estimate(sliding,"rim")[1],inversion(sliding,"rim")[1])

    def test_cross_cavity_retains_pair_and_triple_where_single_wall_fails(self):
        for poly, f in (([(30.,-14.),(-24.,18.),(25.,13.)],FIXTURES[9]),
                        ([(31.,-15.),(-24.,43.),(22.,35.)],FIXTURES[5])):
            for k in (2,3):
                obs = sensor(poly[:k], np.full(k,1/k), f)
                self.assertFalse(contains(single(obs), obs.camera))
                self.assertTrue(contains(project(obs), obs.camera))

    def test_random_convex_combinations_at_arbitrary_slab_angles(self):
        rng = np.random.default_rng(33)
        for k in (2,3):
            for _ in range(40):
                xy = rng.uniform(2.,4.,2)
                yaw = rng.uniform(-.4,.4)
                a = np.radians(yaw)
                points = np.array([[30.,-12.],[-22.,18.],[24.,14.]])[:k]
                rotated = points@np.array([[np.cos(a), np.sin(a)],[-np.sin(a),np.cos(a)]])
                obs = sensor(rotated, rng.dirichlet(np.ones(k)), camera=(3.,3.,0.))
                obs = replace(obs,yaw_error=.75)
                self.assertTrue(contains(project(obs), (*xy,yaw)))

    def test_wrong_side_rejected_despite_broad_visual_disk(self):
        obs = sensor([(30.,0.)],[1.],camera=(0.,0.,0.))
        self.assertTrue(contains(project(obs,"vision"),(-3.,0.,0.)))
        self.assertFalse(contains(project(obs),(-3.,0.,0.)))
        self.assertTrue(contains(project(obs),(3.,0.,0.)))

    def test_post_and_low_load(self):
        obs = replace(sensor([(-25.,0.)],[1.],D13),post_height=30.,z=50.)
        self.assertAlmostEqual(estimate(obs,"post")[1],.125)
        self.assertTrue(contains(project(obs),(4.,0.,0.)))
        weak = replace(obs,wrench=(0.,0.,0.,0.,0.,0.))
        self.assertEqual(estimate(weak,"post"),(None,None))
        np.testing.assert_array_equal(project(weak)[0].polygon,project(weak,"vision")[0].polygon)

    def test_only_sensor_input_and_masks(self):
        self.assertEqual(tuple(signature(decide).parameters),("obs","cap","source"))
        self.assertEqual(tuple(signature(plans).parameters),("obs",))
        self.assertEqual(tuple(SensorInput.__dataclass_fields__),
                         ("fixture","post_height","camera","radius","yaw_error","z","wrench","budget"))
        obs = sensor([(30.,-12.)],[1.])
        altered = replace(obs,camera=(-3.,-2.,-2.))
        self.assertEqual(decide(obs,.5,"force")["action"], decide(altered,.5,"force")["action"])
        one, two = dict(plans(obs)),dict(plans(altered))
        self.assertEqual(one[PURE]["action"],two[PURE]["action"])
        self.assertEqual(one[PURE]["action"][2],0.)
        self.assertEqual(one[PRIOR]["action"],decide(obs,0.,"vision")["action"])
        other = replace(obs,wrench=(0.,0.,3.5,.09,.02,0.))
        self.assertEqual(one[PRIOR]["action"],dict(plans(other))[PRIOR]["action"])


class PhaseTests(unittest.TestCase):
    def test_grid_elimination_matches_action_lp(self):
        for f in (D13, FIXTURES[4], FIXTURES[9]):
            obs = replace(sensor([(30.,0.)],[1.],f),budget=CONSERVATIVE,
                          post_height=20. if f==D13 else None)
            for radius,angle in ((.6,.25),(1.5,.5),(4.,3.)):
                sample = replace(obs,radius=radius,yaw_error=angle)
                for source in ("joint","vision","force"):
                    parts = project(sample,source)
                    flags,_ = gates(f,parts)
                    for i,cap in enumerate((0.,.5)):
                        self.assertEqual(flags[i],solve(sample,parts,cap,source)["decision"]=="execute")

    def test_phase_iv_and_empty_joint(self):
        flags = [(1,1,1),(1,0,1),(0,1,1),(0,0,1),(0,0,0)]
        self.assertEqual([classify(*t) for t in flags],["I","II","III","IV","V"])
        self.assertEqual(gates(D13,[]),([False,False],"empty_joint"))
        obs = replace(sensor([(-25.,0.)],[1.],D13,(3.,4.,0.)),post_height=30.,z=50.,
                      budget=CONSERVATIVE,radius=3.5)
        self.assertEqual(classify(*(gates(D13,project(obs,s))[0][0]
                                    for s in ("vision","force","joint"))),"IV")

    def test_reproducible_grid_and_no_out_of_bound_visual_errors(self):
        self.assertEqual(len(RADII)*len(ANGLES),42)
        self.assertEqual([sum(j[0] in inds for j in jobs()) for _,_,inds in REGIMES.values()],[128,112,48])
        pose = (2.,-1.,3.)
        for j in jobs():
            for r,a in ((.6,.25),(3.5,.5),(4.,3.)):
                img = camera(j,pose,r,a)
                self.assertEqual(img,camera(j,pose,r,a))
                self.assertLessEqual(np.linalg.norm(np.subtract(img[:2],pose[:2])),r)
                self.assertLessEqual(abs(img[2]-pose[2]),a)
