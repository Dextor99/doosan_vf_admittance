"""Offline only. No extension import, serial enumeration or controller access."""
from contextlib import nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import builtins
from unittest.mock import Mock, patch

import numpy as np

import b12_win_cdrflex as c
import b12_cdr_export as export


class FakeArm:
    def __init__(self):
        self.q = np.array([90.,0.,90.,13.,90.,90.])
        self.events = []
        self.tcp_reads = 0

    def tmain(self,speed):
        self.events.append(("connect",speed))

    def get_current_posj(self):
        return self.q.tolist()

    def get_current_posx(self):
        self.tcp_reads += 1
        return [*c.fk(self.q)[0],0.,180.,0.]

    def movej(self,target,v,a):
        target=np.array(target)
        self.events.append(("move",self.q.copy(),target,v,a))
        self.q=target.copy()


class CdrAcquisition(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.cd = FakeArm()
        self.job = c.Session(self.cd,object(),self.root)
        self.park = self.cd.q.copy()
        self.job.park = self.park
        self.job.tcp = np.r_[c.fk(self.park)[0],0,180,0]
        self.clock = 0.
        self.ref = c.json.loads((c.OUT/"stationary_rebase.json").read_bytes())
        for scope in (patch("builtins.print"),
                      patch.object(c,"confirm",side_effect=self.cd.events.append),
                      patch.object(c,"read",return_value=np.zeros(6)),
                      patch.object(c,"stream",side_effect=self.frames),
                      patch.object(c.time,"perf_counter",side_effect=lambda:self.clock)):
            scope.start()
            self.addCleanup(scope.stop)

    def frames(self,fd,seconds,monitor):
        w = c.prediction(self.cd.q,self.ref)
        rows = []
        for i in range(1,int(20*seconds)+1):
            self.clock += .05001
            rows.append((i*.05,*w,*monitor(w)))
        return np.asarray(rows)

    def test_default_and_preview_have_no_io(self):
        with patch.object(c,"load_cdr") as driver,patch.object(c,"exclusive") as serial:
            c.main([])
            c.main(["--dry-run","--reference-joints",*map(str,self.park),"--tool-radius-mm","200"])
        driver.assert_not_called()
        serial.assert_not_called()

    def test_missing_or_misplaced_flag_before_io(self):
        with patch.object(c,"load_cdr") as driver,patch.object(c,"exclusive") as serial, \
             patch.object(c.sys.stdin,"isatty",return_value=True),patch("sys.stderr"):
            for args in (["--health"],["--allow-motion","--tool-radius-mm","190","--health-session","old"],
                         ["--hover-session","old","--height-mm","310"],
                         ["--allow-legacy-cdrflex","--xjc-only"],["--allow-legacy-cdrflex"],
                         ["--allow-legacy-cdrflex","--allow-motion","--tool-radius-mm","190",
                          "--health-session","old","--height-mm","310"]):
                with self.assertRaises(SystemExit):
                    c.main(args)
            driver.assert_not_called()
            serial.assert_not_called()
        with self.assertRaisesRegex(c.Hazard,"explicit"):
            c.review_binary(Mock())

    def test_cli_rejects_unknown_before_import(self):
        path=self.root/c.MODULE
        path.write_bytes(b"fake library")
        with patch.object(c,"RELEASE",self.root),patch.object(c.sys.stdin,"isatty",return_value=True), \
             patch.object(c,"exclusive") as serial,patch.object(c.importlib.util,"find_spec") as lookup:
            with self.assertRaisesRegex(c.Hazard,"SHA-256"):
                c.main(["--allow-legacy-cdrflex","--health"])
        serial.assert_not_called()
        lookup.assert_not_called()
        c.confirm.assert_not_called()

    def test_approved_hash_and_confirmation_precede_import(self):
        path=self.root/c.MODULE
        path.write_bytes(b"fake library")
        digest=c.hashlib.sha256(path.read_bytes()).hexdigest()
        original=builtins.__import__
        def intercept(name,*a,**kw):
            if name=="cdrflex":
                self.cd.events.append("import")
                return self.cd
            return original(name,*a,**kw)
        with patch.object(c,"RELEASE",self.root),patch.object(c,"LEGACY",digest), \
             patch.object(c.importlib.util,"find_spec",return_value=Mock(origin=str(path))), \
             patch.object(c.os,"add_dll_directory",return_value=nullcontext()), \
             patch.object(builtins,"__import__",side_effect=intercept):
            with c.load_cdr(True) as mod:
                self.assertIs(mod,self.cd)
                self.job.connect()
        self.assertEqual(self.cd.events,["LOAD LEGACY","import","CONNECT 50",("connect",50)])

    def test_recheck_file_after_prompt(self):
        path=self.root/c.MODULE
        path.write_bytes(b"reviewed mock")
        digest=c.hashlib.sha256(path.read_bytes()).hexdigest()
        c.confirm.side_effect=lambda action:path.write_bytes(b"changed")
        with patch.object(c,"RELEASE",self.root),patch.object(c,"LEGACY",digest), \
             patch.object(c.importlib.util,"find_spec",return_value=Mock(origin=str(path))), \
             patch.object(c.os,"add_dll_directory",return_value=nullcontext()):
            with self.assertRaisesRegex(c.Hazard,"SHA-256"),c.load_cdr(True):
                self.fail("changed module loaded")

    def test_decline_before_import(self):
        path=self.root/c.MODULE
        path.write_bytes(b"fake")
        c.confirm.side_effect=c.Hazard("operator declined")
        with patch.object(c,"RELEASE",self.root), \
             patch.object(c,"LEGACY",c.hashlib.sha256(path.read_bytes()).hexdigest()), \
             patch.object(c.os,"add_dll_directory") as dll:
            with self.assertRaisesRegex(c.Hazard,"declined"),c.load_cdr(True):
                self.fail("loaded after denial")
            dll.assert_not_called()

    def test_refuse_motion_without_health_or_envelope(self):
        with patch("sys.stderr"),patch.object(c,"load_cdr") as driver:
            for args in (["--allow-motion"],["--allow-motion","--health-session","missing"],
                         ["--health","--allow-motion"],["--health","--reference-joints",*map(str,self.park)],
                         ["--allow-motion","--health-session","missing","--tool-radius-mm","169"]):
                with self.assertRaises(SystemExit):
                    c.main(["--allow-legacy-cdrflex",*args])
            driver.assert_not_called()

    def test_sensor_only_never_loads_driver(self):
        with patch.object(c,"LOCAL",self.root),patch.object(c,"load_cdr") as driver, \
             patch.object(c,"exclusive",return_value=nullcontext(object())):
            c.main(["--xjc-only"])
        driver.assert_not_called()
        data=np.load(next(self.root.glob("xjc_read_*/static.npy")))
        self.assertEqual(data.shape,(200,7))

    def test_declined_before_tmain(self):
        c.confirm.side_effect=KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            self.job.connect()
        self.assertFalse(self.cd.events)

    def test_health_only_no_motion(self):
        with patch.object(c.sys.stdin,"isatty",return_value=True),patch.object(c,"LOCAL",self.root), \
             patch.object(c,"load_cdr",return_value=nullcontext(self.cd)), \
             patch.object(c,"exclusive",return_value=nullcontext(object())):
            c.main(["--allow-legacy-cdrflex","--health"])
        self.assertEqual(self.cd.events,["CONNECT 50",("connect",50)])
        self.assertEqual(self.cd.tcp_reads,1)
        d = next(self.root.glob("b12_cdr_*"))
        self.assertTrue((d/"health_complete").is_file())
        np.testing.assert_array_equal(np.load(d/"park.npy"),self.park)
        self.assertEqual(np.load(d/"static.npy")[-1,0],10.)

    def test_ten_poses_return_and_hover_roundtrip(self):
        self.job.connect()
        self.job.health()
        model = self.job.calibrate(190.)
        np.testing.assert_allclose(self.cd.q,self.park)
        prompts=[x for x in self.cd.events if isinstance(x,str)]
        self.assertEqual(prompts,["CONNECT 50"]+[f"POSE {i:02}" for i in range(1,11)]+["RETURN"])
        moves=[e for e in self.cd.events if e[0]=="move"]
        self.assertTrue(moves)
        for _,start,target,v,a in moves:
            self.assertEqual((v,a),(4,6))
            self.assertLessEqual(max(abs(target-start)),7.51)
            self.assertLessEqual(max(abs(target-self.park)),25.)
            self.assertEqual(np.count_nonzero(abs(target-start)>1e-8),1)
            self.assertLessEqual(np.count_nonzero(abs(target-self.park)>1e-8),1)
            np.testing.assert_array_equal(target[[0,1,2,5]],self.park[[0,1,2,5]])
        self.job.hover(self.job.tcp[2],model)
        self.assertEqual(self.cd.events[-1],"HOVER 60")
        self.assertEqual(self.cd.tcp_reads,2)
        blocks,noise,summary=export.load_session(self.root)
        self.assertEqual(len(blocks),10)
        self.assertEqual(noise[-1,0],60.)
        self.assertLess(summary["hover_checks"],150)
        self.assertEqual(model["held_out"]["n"],3)

    def test_interrupt_no_retry_or_automatic_return(self):
        self.cd.movej=Mock(side_effect=KeyboardInterrupt)
        with self.assertRaises(KeyboardInterrupt):
            self.job.calibrate(190.)
        self.cd.movej.assert_called_once()
        self.assertTrue((self.root/"pose0.npy").exists())
        self.assertFalse((self.root/"poses_complete").exists())

    def test_failed_arrival_prevents_next_segment(self):
        self.cd.movej=Mock(return_value=None)
        with self.assertRaisesRegex(c.Hazard,"joint error"):
            self.job.go(self.park,c.posture(self.park,(25,0)))
        self.cd.movej.assert_called_once()

    def test_interrupted_block_preserves_partial_samples(self):
        def abort(fd,seconds,observe):
            observe(np.zeros(6))
            raise KeyboardInterrupt
        c.stream.side_effect=abort
        with self.assertRaises(KeyboardInterrupt):
            self.job.collect(0,self.park)
        self.assertEqual(np.load(self.root/"settle_pose0_partial_raw.npy").shape,(1,7))
        self.assertFalse((self.root/"pose0.npy").exists())

    def test_health_outlier_aborts_and_keeps_frame(self):
        def bad(fd,seconds,observe):
            observe(np.ones(6))
            self.fail("continued after overload")
        c.stream.side_effect=bad
        with self.assertRaises(c.Hazard):
            self.job.health()
        self.assertFalse((self.root/"health_complete").exists())
        self.assertTrue((self.root/"static_partial_raw.npy").exists())

    def test_hover_rejects_wrong_height_before_sampling(self):
        with self.assertRaises(c.Hazard):
            self.job.hover(self.job.tcp[2]+5,self.ref)
        c.stream.assert_not_called()
        self.assertEqual(self.cd.events,["HOVER 60"])

    def test_pose_decline_prevents_next_move(self):
        def allow_until_second(prompt):
            if prompt=="POSE 02":
                raise c.Hazard("declined")
        c.confirm.side_effect=allow_until_second
        with self.assertRaisesRegex(c.Hazard,"declined"):
            self.job.calibrate(200.)
        self.assertEqual(self.cd.events,[])
        self.assertTrue((self.root/"pose0.npy").exists())

    def test_invalid_tcp_preserves_park(self):
        self.cd.get_current_posx = Mock(return_value=[np.nan]*6)
        with self.assertRaises(c.Hazard):
            self.job.connect()
        np.testing.assert_array_equal(np.load(self.root/"park.npy"),self.park)
        self.assertFalse((self.root/"health_complete").exists())

    def test_gripper_fault_aborts_before_stream(self):
        with patch.object(c.sys.stdin,"isatty",return_value=True),patch.object(c,"LOCAL",self.root), \
             patch.object(c,"load_cdr",return_value=nullcontext(self.cd)), \
             patch.object(c,"exclusive",return_value=nullcontext(object())), \
             patch.object(c,"gripper_status",return_value={"fault":1}),self.assertRaises(c.Hazard):
            c.main(["--allow-legacy-cdrflex","--health","--check-gripper"])
        c.stream.assert_not_called()
        self.assertEqual(self.cd.events,["CONNECT 50",("connect",50)])

    def test_raw_large_offset_stops_on_first_frame(self):
        def bad(fd,seconds,observe):
            observe(np.array([0.,0.,-167.,0.,0.,0.]))
            self.fail("continued after gross offset")
        c.stream.side_effect=bad
        with self.assertRaisesRegex(c.Hazard,"raw force"):
            c.static_check(self.root,object())
        self.assertEqual(np.load(self.root/"static_partial_raw.npy")[0,3],-167.)
        self.assertFalse((self.root/"static.npy").exists())

    def test_unscaled_tcp_speed_limit(self):
        self.job.tcp[2]+=250.
        with self.assertRaisesRegex(c.Hazard,"unscaled TCP"):
            self.job.calibrate(270.)
        self.assertFalse(self.cd.events)

    def test_fc04_short_response_no_retry(self):
        port=Mock(in_waiting=0)
        port.write.return_value=8
        port.read.return_value=b""
        link=c.FC04Counts(port)
        from b1_xjc_win import read
        with self.assertRaises(OSError):
            read(link)
        port.write.assert_called_once_with(c.REQUEST)
        port.read.assert_called_once_with(29)
        self.assertEqual((link.attempts,link.sent,link.received,link.pending),(1,8,0,0))
        with self.assertRaises(c.Hazard):
            link.write(b"other")
        port.write.assert_called_once()
