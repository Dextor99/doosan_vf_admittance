"""Offline tests of the attended Home cycle. Fake devices and temporary files only."""
from contextlib import nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

import b1_tare_win as t
import b12_cdr_export as export
from b1_analysis import design
from test_b12_win_cdrflex import FakeArm


class Port:
    in_waiting = 0

    def __init__(self):
        self.commands = []
        self.fail = None

    def write(self,request):
        fixed = t.fixed
        pairs = (fixed.ID,fixed.UNLOCK,fixed.CLEAR)
        self.pair, = [pair for pair in pairs if request==fixed.packet(pair[0])]
        self.commands.append(self.pair)
        return len(request)

    def read(self,n):
        data = t.fixed.packet(self.pair[1])
        if self.fail==self.pair:
            return data[:-1]+bytes([data[-1]^1])
        return data


class HomeCycle(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.cd = FakeArm()
        self.port = Port()
        self.job = t.arm.Session(self.cd,self.port,self.folder)
        self.job.park = self.cd.q.copy()
        self.job.tcp = np.array(self.cd.get_current_posx())
        self.args = SimpleNamespace(allow_legacy_cdrflex=True,tool_radius_mm=190.,tare="program",
                                    height_mm=t.fk(t.HOME)[0][2],port=None)
        self.clock = 0.
        self.raw = np.array([1.,34.,-167.,-.8,-.2,.25])
        self.word = Mock()
        for scope in (patch("builtins.print"),patch.object(t.time,"sleep",side_effect=self.tick),
                      patch.object(t.time,"perf_counter",side_effect=lambda:self.clock),
                      patch.object(t,"operator_word",self.word),
                      patch.object(t,"read",side_effect=lambda _:self.raw.copy()),
                      patch.object(t,"exclusive",return_value=nullcontext(self.port)),
                      patch.object(t.arm,"confirm",side_effect=self.cd.events.append),
                      patch.object(t.arm,"read",return_value=np.zeros(6)),
                      patch.object(t.arm,"stream",side_effect=self.frames),
                      patch.object(t.arm,"create_session",return_value=self.folder),
                      patch.object(t.arm,"load_cdr",return_value=nullcontext(self.cd))):
            scope.start()
            self.addCleanup(scope.stop)

    def tick(self,seconds):
        self.clock += seconds

    def frames(self,fd,seconds,monitor):
        # Subtract the new Home wrench, without using historical offsets.
        def prediction(joints):
            q=t.fk(joints)[1].as_quat()
            return design(q[None,:],[0,0,0,1])[0] @ [.54,.005,.003,.03,0.,0.,0.,0.,0.,0.]
        x=prediction(self.cd.q)-prediction(t.HOME)
        rows=[]
        for i in range(1,int(seconds*20)+1):
            self.tick(.05001)
            rows.append((i*.05,*x,*monitor(x)))
        return np.array(rows)

    def test_dry_default_and_incomplete_authorization(self):
        t.main([])
        with patch("sys.stderr"),patch.object(t.sys.stdin,"isatty",return_value=True):
            for args in (["--tare","manual"],["--allow-legacy-cdrflex","--allow-motion"],
                         ["--allow-legacy-cdrflex","--allow-motion","--tare","program","--dry-run"],
                         ["--allow-legacy-cdrflex","--allow-motion","--tare","manual",
                          "--height-mm","410","--tool-radius-mm","169"]):
                with self.assertRaises(SystemExit):
                    t.main(args)
        t.arm.load_cdr.assert_not_called()
        t.exclusive.assert_not_called()

    def test_large_delta_blocks_before_confirmation(self):
        self.job.park[5]=-130.
        with self.assertRaisesRegex(t.Hazard,"25 degrees"):
            t.move_home(self.job,190.)
        self.assertFalse(self.cd.events)

    def test_confirm_then_recheck_delta(self):
        self.cd.q[3]=self.job.park[3]=25.
        t.arm.confirm.side_effect=lambda token:self.cd.q.__setitem__(3,25.02)
        with self.assertRaisesRegex(t.Hazard,"25 degrees"):
            t.move_home(self.job,190.)
        self.assertFalse(self.cd.events)

    def test_home_arrival_error_prevents_tare(self):
        self.cd.movej=Mock(return_value=None)
        with self.assertRaisesRegex(t.Hazard,"joint error"):
            t.run_cycle(self.args)
        self.cd.movej.assert_called_once_with(t.HOME.tolist(),4,6)
        self.assertFalse(self.port.commands)

    def test_wrong_id_no_unlock(self):
        self.port.fail=t.fixed.ID
        with self.assertRaises(t.Hazard):
            t.program_once(self.port,lambda:t.HOME,self.folder)
        self.assertEqual(self.port.commands,[t.fixed.ID])
        self.word.assert_not_called()

    def test_cancel_no_write(self):
        self.word.side_effect=KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            t.program_once(self.port,lambda:t.HOME,self.folder)
        self.assertEqual(self.port.commands,[t.fixed.ID])

    def test_ambiguous_ack_no_retry(self):
        for failed in (t.fixed.UNLOCK,t.fixed.CLEAR):
            d=self.folder/failed[0][:9]
            d.mkdir()
            port=Port()
            port.fail=failed
            with self.assertRaises(t.Hazard):
                t.program_once(port,lambda:t.HOME,d)
            with self.assertRaises(FileExistsError):
                t.program_once(port,lambda:t.HOME,d)
            self.assertEqual(port.commands.count(t.fixed.UNLOCK),1)
            self.assertEqual(port.commands.count(t.fixed.CLEAR),int(failed==t.fixed.CLEAR))
            self.assertTrue((d/"cycle.log").read_text().strip().endswith("_requested"))

    def test_change_after_unlock_never_clears(self):
        def guard():
            if t.fixed.UNLOCK in self.port.commands:
                raise t.Hazard("moved")
            return t.HOME
        with self.assertRaisesRegex(t.Hazard,"moved"):
            t.program_once(self.port,guard,self.folder)
        self.assertNotIn(t.fixed.CLEAR,self.port.commands)

    def test_load_changes_during_prompt(self):
        self.word.side_effect=lambda *_:self.raw.__setitem__(0,2.)
        with self.assertRaisesRegex(t.Hazard,"load changed"):
            t.program_once(self.port,lambda:t.HOME,self.folder)
        self.assertEqual(self.port.commands,[t.fixed.ID,t.fixed.ID])

    def test_near_zero_prevents_repeated_clear(self):
        self.raw[:]=0.
        with self.assertRaisesRegex(t.Hazard,"already near zero"):
            t.program_once(self.port,lambda:t.HOME,self.folder)
        self.assertEqual(self.port.commands,[t.fixed.ID])

    def test_manual_confirmation_precedes_port_open(self):
        self.cd.q=self.job.park=t.HOME.copy()
        def prompt(token,guard,seconds):
            self.assertEqual(token,"TARED")
            t.exclusive.assert_not_called()
        self.word.side_effect=prompt
        with t.tare_port(self.job,"manual",None) as guard:
            guard()
        self.assertFalse(self.port.commands)
        t.exclusive.assert_called_once()

    def test_movement_rejects_manual_baseline(self):
        self.cd.q=self.job.park=t.HOME.copy()
        self.word.side_effect=lambda *_:setattr(self.cd,"q",t.HOME+[0,0,0,.07,0,0])
        with self.assertRaisesRegex(t.Hazard,"Home changed"),t.tare_port(self.job,"manual",None):
            self.fail("motion not detected")

    def test_reject_bad_post_tare_frame(self):
        for magnitude,axis in ((.501,0),(.051,4)):
            def bad(fd,duration,monitor):
                w=np.zeros(6)
                w[axis]=magnitude
                monitor(w)
                self.fail("bad frame accepted")
            t.arm.stream.side_effect=bad
            with self.assertRaisesRegex(t.Hazard,"post-tare"):
                t.verify_home(self.job,lambda:t.HOME)
            self.assertFalse((self.folder/"health_complete").exists())

    def test_entire_cycle_with_new_home(self):
        with patch.object(t.arm,"static_check",side_effect=AssertionError("old baseline used")):
            t.run_cycle(self.args)
        self.assertEqual(self.port.commands,[t.fixed.ID,t.fixed.ID,t.fixed.UNLOCK,t.fixed.CLEAR])
        self.assertEqual(self.word.call_args.args[0],"ZERO")
        self.assertEqual(np.load(self.folder/"before.npy").shape,(30,13))
        self.assertEqual(np.load(self.folder/"static.npy").shape,(200,11))
        np.testing.assert_allclose(np.load(self.folder/"park.npy"),t.HOME)
        np.testing.assert_allclose(self.cd.q,t.HOME)
        self.assertEqual(sum(e[0]=="connect" for e in self.cd.events),1)
        self.assertEqual(self.cd.events[-1],"HOVER 60")
        self.assertTrue((self.folder/"cycle_complete").exists())
        blocks,noise,summary=export.load_session(self.folder,require_cycle=True)
        self.assertEqual(len(blocks),10)
        self.assertEqual(noise[-1,0],60.)
        self.assertIn("home_static",summary)

    def test_no_work_height_keeps_poses_and_stops(self):
        self.args.height_mm=None
        self.args.ask_height=True
        with patch("builtins.input",return_value=""):
            t.run_cycle(self.args)
        self.assertTrue((self.folder/"poses_complete").is_file())
        self.assertFalse((self.folder/"noise.npy").exists())
        self.assertFalse((self.folder/"cycle_complete").exists())
        np.testing.assert_allclose(self.cd.q,t.HOME)
        self.assertTrue((self.folder/"cycle.log").read_text().strip().endswith("hover_deferred"))

    def test_manual_cycle_never_sends_register_write(self):
        self.args.tare="manual"
        t.run_cycle(self.args)
        self.assertEqual(self.word.call_args.args[0],"TARED")
        self.assertFalse(self.port.commands)
        self.assertTrue((self.folder/"cycle_complete").is_file())

    def test_no_automatic_descent_to_tentative_work_height(self):
        self.args.height_mm=50.
        t.run_cycle(self.args)
        self.assertTrue((self.folder/"poses_complete").is_file())
        self.assertFalse((self.folder/"hover_complete").exists())
        self.assertFalse((self.folder/"noise.npy").exists())
        np.testing.assert_allclose(self.cd.q,t.HOME)
        self.assertGreater(np.load(self.folder/"return_tcp_z.npy"),400.)

    def test_recheck_only_fc04_no_home_no_tare(self):
        self.cd.q=t.HOME.copy()
        self.args.recheck=self.folder
        self.args.tare=None
        with patch.object(t,"prior_tare",return_value=(self.folder,t.HOME)), \
             patch.object(t,"move_home",side_effect=AssertionError), \
             patch.object(t,"tare_port",side_effect=AssertionError), \
             patch.object(t.arm.Session,"calibrate",side_effect=KeyboardInterrupt),self.assertRaises(KeyboardInterrupt):
            t.run_cycle(self.args)
        self.assertTrue((self.folder/"health_complete").exists())
        self.assertFalse(self.port.commands)
        self.word.assert_not_called()
        self.assertEqual(self.cd.events[-1],"VERIFY")

    def test_recheck_rejects_changed_home(self):
        with self.assertRaises(t.Hazard),t.baseline(self.job,self.args,(self.folder,t.HOME)):
            self.fail()
        self.assertFalse(self.port.commands)
        t.exclusive.assert_not_called()

    def test_qpc_fractional_intervals(self):
        import b1_xjc_win as x
        with patch.object(x,"read",return_value=np.zeros(6)), patch.object(
                x.time,"perf_counter",side_effect=[1.,1.0001,1.00021,1.00032]):
            block=x.stream(None,.0003)
        np.testing.assert_allclose(block[:,0],[.0001,.00021,.00032])

    def test_gap_includes_actual_interval(self):
        import b1_xjc_win as x
        for dt in (0.,-.001,.251):
            with patch.object(x,"read",return_value=np.zeros(6)), patch.object(
                    x.time,"perf_counter",side_effect=[0.,dt]), self.assertRaises(OSError) as e:
                x.stream(None,1.)
            self.assertIn(f"dt={dt:.9f}s",str(e.exception))
