"""Boundary suite contract, geometry, replay and independent published counts."""
from collections import Counter
from dataclasses import fields
from hashlib import sha256
from inspect import signature
import unittest

import numpy as np
from scipy.stats import binomtest

from Gemini.sprint1.src.a2_geometry import Fixture
from Gemini.sprint1.src.a5_protocol import read
from Gemini.sprint1.src.a6_evidence import load
from Gemini.sprint1.src.a6_set_carving import Vision
from Gemini.sprint1.src.s1_boundary_run import (
    BLIND, G2, G4, G5, METHODS, OUT, PG, RIGID, SEED, SIMPLE, SPECS,
    initial_pose, jobs, key, routes, scalar, sensor_noise)
from Gemini.sprint1.src.s1_boundary_evidence import (
    BASES, NAMES, OUTCOMES, TAUS, audit, check_case, geometry, pairs, stats,
    strata, thresholds, yaw_counterfactual)
from Gemini.sprint1.src.s1_final_geometry import probability
from Gemini.sprint1.src.s1_final_policy import tier


def centered(g):
    _,name,c,r,h,_=SPECS[g]
    return Vision(Fixture(name,None,c),1.,(0.,0.,0.),r,h)


class Protocol(unittest.TestCase):
    def test_sizes_and_strata(self):
        self.assertEqual(SEED,270219)
        self.assertEqual(len(METHODS),6)
        self.assertEqual(len(set(map(key,jobs()))),304)
        self.assertEqual(Counter(SPECS[g][0] for g,i in jobs()),
                         {"B-Yaw":64,"B-Shape":96,"B-Band":96,"B-Comp":48})
        poses=set()
        for g,(*_,n) in SPECS.items():
            poses0=[initial_pose((g,i)) for i in range(n)]
            poses.update(poses0)
            x,y,z,u,v=np.asarray(poses0).T
            for data,lo,hi in [(np.hypot(x,y),1.5,6),(np.arctan2(y,x)%(2*np.pi),0,2*np.pi),
                               (z,-6,6),(u,-.5,.5),(v,-.5,.5)]:
                self.assertEqual(sorted(np.floor(n*(data-lo)/(hi-lo))),list(range(n)))
        self.assertEqual(len(poses),304)

    def test_noise_streams(self):
        j=jobs()[0]
        a=sensor_noise(j)
        self.assertEqual(a.shape,(50000,6))
        np.testing.assert_array_equal(a,sensor_noise(j))
        self.assertFalse(np.array_equal(a,sensor_noise(jobs()[1])))
        self.assertFalse(np.array_equal(a,sensor_noise(jobs()[32])))

    def test_scalar_only_and_no_oracle_inputs(self):
        self.assertEqual(tuple(signature(scalar).parameters),("c","w","r"))
        self.assertEqual(tuple(signature(routes).parameters),("v",))
        self.assertEqual([f.name for f in fields(Vision)],
                         ["fixture","bevel","camera","radius","yaw_error"])
        b=np.sqrt(2)*1.8
        self.assertEqual([scalar(.8,1,r) for r in (.8,.801,b,np.nextafter(b,np.inf))],[1,2,2,3])
        self.assertEqual(tier(False,.5),2)
        self.assertEqual(tier(True,.1),1)

    def test_geometry_locked_before_dynamics(self):
        geom=geometry()
        names=list(SPECS)
        np.testing.assert_allclose([geom[k]["phi_funnel"] for k in names[2:8]],
                                   [.439,.513,.503,.575,.490,.394],atol=.00051)
        self.assertLess(max(abs(g["phi_fine"]-g["phi_funnel"]) for g in geom.values()),2e-6)
        self.assertAlmostEqual(probability(Fixture(G4,None,.8),1.,2.6,.5),.528,places=3)
        self.assertAlmostEqual(geom[names[1]]["centered_signed_lp_mm"],.008,places=3)
        np.testing.assert_allclose([geom[k]["centered_signed_lp_mm"] for k in names[-3:]],
                                   [.600,.619,.628],atol=.00051)
        self.assertEqual([centered(k).fixture.name for k in names[2:5]],[G2,G4,G5])

    def test_frozen_online_controller(self):
        plans=[routes(centered(g)) for g in SPECS]
        self.assertEqual([d[PG]["tier"] for d in plans],[1,2,3,2,2,2,3,3,1,1,1])
        self.assertEqual([d[SIMPLE]["tier"] for d in plans],[1,1,2,2,2,2,3,3,2,2,2])
        self.assertTrue(all(d[RIGID]["tier"]==2 for d in plans[-3:]))
        for d in plans:
            self.assertEqual((d[RIGID]["cap"],d[PG]["cap"]),(0.,.5))
            self.assertEqual(d[RIGID]["p_hit"],d[PG]["p_hit"])


class Published(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data=read(OUT/"metrics.json")
        cls.rows=load(OUT/"summary.csv")
        cls.groups=strata(cls.rows)

    def test_complete_six_arm_audit(self):
        audit(self.rows)
        self.assertEqual(len(self.rows),1824)
        self.assertEqual(self.data["integrated"],sum(r["source"]==r["method"] for r in self.rows))
        for file,value in self.data["sha256"].items():
            self.assertEqual(sha256((OUT/file).read_bytes()).hexdigest(),value)
        for name,methods in self.groups.items():
            self.assertEqual(set(methods),set(NAMES))
            for m,block in methods.items():
                self.assertEqual(stats(block),self.data["cells"][name][m])

    def test_replay_each_geometry_and_actual_route(self):
        index={r["case"]:{} for r in self.rows}
        for r in self.rows:
            index[r["case"]][r["method"]]=r
        seen=set()
        for j in jobs():
            cell=index[key(j)]
            mark=(j[0],cell[PG]["tier"],cell[RIGID]["tier"],cell[PG]["source"])
            if mark not in seen:
                check_case(j,cell,True)
                seen.add(mark)
        self.assertGreaterEqual(len(seen),len(SPECS))

    def test_tampering_rejected(self):
        j=jobs()[0]
        block={r["method"]:r for r in self.rows if r["case"]==key(j)}
        for field,value in (("noise_hash","changed"),("load",True),("tier",3),
                            ("trajectory","changed"),("probe_count",2),("camera_x",1234.)):
            changed=dict(block)
            changed[SIMPLE]=dict(block[SIMPLE],**{field:value})
            with self.assertRaises(ValueError):
                check_case(j,changed,False)

    def test_paired_counts_and_exact_test(self):
        table=load(OUT/"pairs.csv")
        self.assertEqual(table,list(pairs(self.groups)))
        self.assertEqual(len(table),len(self.groups)*5*len(OUTCOMES))
        for r in table:
            a,b=int(r["pg_only"]),int(r["other_only"])
            self.assertEqual(r["both"]+a+b+r["neither"],r["n"])
            expected=binomtest(min(a,b),a+b).pvalue if a+b else 1.
            self.assertAlmostEqual(expected,r["mcnemar_exact_p"])

    def test_threshold_reuse_and_yaw_clipping(self):
        s=load(OUT/"threshold_sensitivity.csv")
        self.assertEqual(s,list(thresholds(self.groups)))
        for scope in ("B-Band","B-Shape"):
            self.assertEqual([r["tau"] for r in s if r["scope"]==scope],list(TAUS))
            for r in (row for row in s if row["scope"]==scope):
                chosen=[self.groups[scope]["M4" if a["phi_funnel"]>=r["tau"] else BLIND][i]
                        for i,a in enumerate(self.groups[scope][PG])]
                for k,v in stats(chosen).items():
                    self.assertEqual(r[k],v)
                if r["tau"]==.5:
                    self.assertEqual([a["trajectory"] for a in chosen],
                                     [a["trajectory"] for a in self.groups[scope][PG]])
        table=yaw_counterfactual(self.groups["BY2_G2_large_yaw"][PG])
        self.assertEqual(table,self.data["yaw_audit"])
        self.assertTrue(all(r["clipped"] or r["tier"]==r["full_span_tier"] for r in table))
        self.assertEqual({r["full_span_tier"] for r in table},{2})

    def test_comp_budget_and_size(self):
        cell=self.groups["B-Comp"]
        for m,n in [(PG,0),(SIMPLE,1),(RIGID,1)]:
            self.assertEqual([a["probe_count"] for a in cell[m]],[n]*48)
        self.assertLessEqual(sum(p.stat().st_size for p in OUT.rglob("*") if p.is_file()),5_000_000)
