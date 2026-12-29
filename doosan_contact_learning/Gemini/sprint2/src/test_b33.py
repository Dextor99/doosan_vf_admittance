import unittest
from unittest.mock import Mock, patch
import numpy as np
from b33_v21 import runner, gate


class RivalTests(unittest.TestCase):
    def check(self, order):
        calls = []
        def score(x,y,r,tau_px,subpixel):
            self.assertEqual((tau_px,subpixel),(4.,True))
            calls.append((x,y))
            return 1-np.cos(order*r)+.1
        coarse = [(1,2,np.deg2rad(a)) for a in [0,355,20,180]]
        r = runner([(.1,a) for a in [0,1,359,0]],.1,0,3,4,coarse,range(4),score)
        self.assertTrue(r["unanimous_starts"])
        self.assertEqual(calls,[(1,2),(3,4)])
        self.assertEqual(r["rival_source"],"coarse_and_180_fallback")
        good = {name:dict(r075=.98,median=.2) for name in ("all","outer","hole","chamfer")}
        return gate(good,r["gap"])

    def test_asymmetric(self):
        self.assertEqual(self.check(1),[])

    def test_symmetric(self):
        self.assertEqual(self.check(2),["ambiguous_yaw"])


import b3_grid_run as grid
import b33_analysis as analysis


def simulated():
    data=[]
    for j,(k,(x,y,z)) in enumerate(grid.PLAN):
        for i in range(10):
            values=dict(zip(analysis.INPUTS,[x,y,z,x+.1*z,y,0.,j+i/30]))
            data.append(dict(point=k,frame=i,pose=[.02*x,.01*y,179 if i%2 else -179],
                             status="ok",reasons=[],**values))
    return data


class GridTests(unittest.TestCase):
    @staticmethod
    def preflight():
        a=np.zeros(28)
        a[:6]=a[6:12]=[10,20,378,179,-180,0]
        a[16]=70
        a[23:25]=[3,2]
        return a

    def test_preflight_only_normal_idle(self):
        a=self.preflight()
        for s,m in [(3,2),(3,4),(1,4),(1,11),(1,12),(1,13),(1,14)]:
            a[23:25]=[s,m]
            grid.check(a,False)
        for s,m in [(3,3),(1,2),(5,4),(4,4),(9,2),(10,4),(3,12)]:
            a[23:25]=[s,m]
            with self.assertRaises(ValueError):
                grid.check(a,False)
        for i,x in [(26,1),(25,1),(27,.351),(22,.51),(16,29)]:
            a=self.preflight()
            a[i]=x
            with self.assertRaises(ValueError):
                grid.check(a,False)

    def test_single_confirmation(self):
        a=self.preflight()
        with patch("builtins.input",return_value="y") as ask, patch("builtins.print"):
            grid.confirm(a)
            ask.assert_called_once()
        with patch("builtins.input",return_value=""), patch("builtins.print"):
            with self.assertRaisesRegex(ValueError,"Cancelled"):
                grid.confirm(a)
        grid.recheck(a,a)
        for i,x in [(0,10.36),(23,1),(24,4),(15,20.1)]:
            b=a.copy()
            b[i]=x
            with self.assertRaises(ValueError):
                grid.recheck(a,b)

    def test_anchor_edges(self):
        for z in (378,382):
            a=self.preflight()
            a[2]=a[8]=z
            a[4]=a[10]=-178
            grid.check(a,False)
        for z in (377.99,382.01):
            a[2]=a[8]=z
            with self.assertRaises(ValueError):
                grid.check(a,False)

    def test_refused_or_stalled_step(self):
        lib=Mock()
        lib.grid_step.return_value=2
        with self.assertRaisesRegex(ValueError,"Step refused"):
            grid.move(lib,0)
        lib.grid_poll.assert_not_called()
        lib.grid_step.return_value=0
        lib.grid_poll.return_value=1
        with patch.object(grid.time,"perf_counter",side_effect=[0.,13.,20.]):
            with self.assertRaisesRegex(ValueError,"timeout"):
                grid.move(lib,0)
        self.assertEqual(lib.grid_step.call_count,2)
        self.assertEqual(lib.grid_poll.call_count,2)
        lib.grid_poll.return_value=-1
        with self.assertRaisesRegex(ValueError,"Motion guard rc=-1"):
            grid.move(lib,1)

    def test_plan(self):
        self.assertEqual([i for i,(k,_) in enumerate(grid.PLAN) if k.startswith("C")],[0,14,27])
        self.assertEqual(len({d[:2] for _,d in grid.GRID}),25)
        for line in (*grid.YAW,*zip(*grid.YAW)):
            self.assertEqual(sorted(line),[-5,-2.5,0,2.5,5])

    def test_offsets(self):
        cam=np.array(grid.cap.calibration()["cam2end"])
        p=grid.transform([0,0,0,5,0,0])
        x=analysis.inputs(p,p@cam,np.eye(4),cam,1)
        self.assertAlmostEqual(np.hypot(x["cam_x_mm"],x["cam_y_mm"]),5.93,places=2)

    def test_guards(self):
        a=np.zeros(28)
        a[2]=a[8]=380
        a[4]=a[10]=180
        a[23]=a[25]=1
        grid.check(a,True)
        off=a.copy()
        off[23]=3
        with self.assertRaisesRegex(ValueError,"SAFE_OFF"):
            grid.check(off,True)
        a[21],a[22],a[27]=1.,.5,.35
        grid.check(a,True)
        for i,x in [(27,.351),(21,1.01),(22,.51),(25,0),(26,1),(8,381),(4,176.9),(0,np.nan)]:
            b=a.copy()
            b[i]=x
            with self.assertRaises(ValueError):
                grid.check(b,True)
        with self.assertRaises(ValueError):
            grid.paired([a],.351)
        self.assertAlmostEqual(grid.paired([a],.35)["nearest_ms"],350)
        self.assertEqual(grid.paired([a],-.2)["bracket_s"],[None,0.])

    def test_feedback_skips(self):
        a=self.preflight()
        h=[]
        grid.append(h,a)
        grid.append(h,a.copy())
        self.assertEqual(len(h),1)
        b=a.copy()
        b[18:21]=[.6,.6,6]
        b[0]+=.34
        grid.append(h,b)
        self.assertEqual(grid.paired(h,.32)["seq"],6)
        with self.assertRaises(ValueError):
            grid.append(h,a)
        c=b.copy()
        c[20]=7
        c[27]=.351
        with self.assertRaises(ValueError):
            grid.append(h,c)
        c[27]=0
        c[0]+=.02
        with self.assertRaises(ValueError):
            grid.append(h,c)

    def test_camera_skips(self):
        def stamp(n):
            info=dict(number=n,timestamp_ms=33*n,domain="same")
            return dict(depth=info,color=info)
        self.assertEqual(grid.continuous(stamp(1),stamp(2)),dict(color=0,depth=0))
        self.assertEqual(grid.continuous(stamp(1),stamp(4)),dict(color=2,depth=2))
        with self.assertRaises(ValueError):
            grid.continuous(stamp(2),stamp(2))
        with self.assertRaises(ValueError):
            grid.continuous(stamp(2),stamp(1))
        cur=stamp(3)
        cur["depth"]["timestamp_ms"]=20
        with self.assertRaises(ValueError):
            grid.continuous(stamp(1),cur)

    def test_statistics(self):
        m,rows=analysis.summarize(simulated())
        self.assertEqual(len(rows),336)
        self.assertEqual(len(m["centers"]),3)
        for mode,n in [("single",250),("mean10",25),("median10",25)]:
            self.assertEqual(m[mode]["accepted"],n)
            self.assertAlmostEqual(m[mode]["drift"]["tcp_x_mm"]["dx_mm"]["slope"],.02)
            self.assertAlmostEqual(m[mode]["errors"]["dyaw_deg"]["Max"],float(n==250))

    def test_incomplete(self):
        data=simulated()
        with self.assertRaises(ValueError):
            analysis.summarize(data[:-1])
        data[10].update(status="rejected",pose=None,reasons=["ambiguous_yaw"])
        data[20].update(status="failed",pose=None,reasons=["registration_failure"])
        m,_=analysis.summarize(data)
        self.assertEqual(m["mean10"]["accepted"],23)
        self.assertEqual(m["single"]["accepted"],248)
        self.assertEqual(m["single"]["failure_rate"],1/250)
        self.assertEqual(m["single"]["rejection_rate"],1/250)


if __name__ == "__main__":
    unittest.main()
