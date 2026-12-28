"""No serial enumeration, network access or robot commands in these tests."""
import struct
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np

import b1_xjc_win as x
import b12_run as r


class SerialTests(unittest.TestCase):
    @patch.object(x.list_ports, "comports")
    def test_unique_adapter_or_explicit_match(self, ports):
        def port(name,vid,pid,description=""):
            return SimpleNamespace(device=name,vid=vid,pid=pid,description=description)
        ports.return_value=[port("a",0x403,0x6001),port("b",0x1a86,0x7523)]
        self.assertEqual(x.discover(),"a")
        self.assertEqual(x.discover(jaw=True),"b")
        ports.return_value.append(port("c",None,None,"FTDI"))
        with self.assertRaises(RuntimeError):
            x.discover()
        self.assertEqual(x.discover("C"),"c")
        with self.assertRaises(RuntimeError):
            x.discover("b")
        ports.return_value=[]
        with self.assertRaises(RuntimeError):
            x.discover()

    @patch.object(x,"discover",return_value="dummy")
    @patch.object(x.serial,"Serial")
    def test_exclusive(self, serial, discover):
        device=serial.return_value.__enter__.return_value
        device.is_open=False
        with x.exclusive() as dev:
            self.assertTrue(serial.call_args.kwargs["exclusive"])
            self.assertEqual(dev.port,"dummy")
            self.assertFalse(dev.dtr or dev.rts)
            dev.open.assert_called_once()
        serial.return_value.__exit__.assert_called_once()

    def test_fc04_integrity(self):
        dev=Mock(in_waiting=0)
        dev.write.side_effect=len
        def packet(f):
            data=bytes([1,4,24])+struct.pack(">6f",f,0,0,0,0,0)
            return data+x.crc(data)
        dev.read.return_value=packet(.125)
        self.assertEqual(x.read(dev)[0],.125)
        dev.write.assert_called_once_with(x.REQUEST)
        self.assertEqual(x.REQUEST[1],4)
        for bad in (packet(float("nan")),packet(200),packet(-201),packet(0)[:-2]+bytes(2)):
            with self.assertRaises(ValueError):
                x.decode(bad)
        dev.read.return_value=b""
        with self.assertRaises(OSError):
            x.read(dev)

    def test_refuse_other_frames(self):
        dev=Mock(in_waiting=0)
        with self.assertRaises(ValueError):
            x.query(dev,b"unrecognized",29)
        dev.in_waiting=1
        with self.assertRaises(OSError):
            x.read(dev)
        dev.write.assert_not_called()

    def test_status_only(self):
        dev=Mock(in_waiting=0)
        dev.write.side_effect=len
        data=bytes.fromhex("ee 16 01 08 41 01 00 19 23 01 00 00")
        dev.read.return_value=data+bytes([sum(data[2:])%256])
        self.assertEqual(x.gripper_status(dev)["opening_raw"],0x123)
        dev.write.assert_called_once_with(x.STATE_QUERY)
        dev.read.return_value=data+bytes(1)
        with self.assertRaises(ValueError):
            x.gripper_status(dev)
        x.validate_limits(1,1000)
        for speed,power in ((1,1001),(1,49),(0,50),(1001,50),(1,True)):
            with self.assertRaises(ValueError):
                x.validate_limits(speed,power)


class Gates(unittest.TestCase):
    def test_dll_isolation_without_open(self):
        ro=r.Driver()
        motion=r.Driver(True)
        for name in ("movej_safe","stop_safe","request_control","servo_on","autonomous","prepare_run"):
            self.assertFalse(hasattr(ro.native,name))
            self.assertTrue(hasattr(motion.native,name))
        for lib in (ro.native,motion.native):
            self.assertEqual(lib.get_robot_state(),-1)
            self.assertEqual(lib.get_robot_mode(),-1)
            for name in ("get_current_posj","get_current_posx","get_feedback","open_connection","close_connection"):
                self.assertTrue(hasattr(lib,name))

    @patch.object(r,"exclusive")
    @patch.object(r,"Driver")
    def test_default_dry_and_bad_flags(self,driver,port):
        with patch("builtins.print"), patch("sys.stderr"), patch("sys.stdin.isatty",return_value=False):
            r.main([])
            r.main(["--dry-run"])
            for argv in (["--allow-motion"],["--allow-motion","--tool-radius-mm","250"],
                         ["--health","--allow-motion"],["--allow-servo"],["--allow-m"]):
                with self.assertRaises(SystemExit):
                    r.main(argv)
        driver.assert_not_called()
        port.assert_not_called()

    def test_off_denied_by_default(self):
        job=r.Experiment(Mock(),None)
        with self.assertRaises(r.Hazard):
            job.off_setup()
        job.lib.request_control.assert_not_called()
        job.lib.servo_on.assert_not_called()

    def test_tracking_and_exact_targets(self):
        start=r.posture(r.PARK,(.03,13))
        start[0]+=.02
        for q in r.nodes(start,r.PARK,r.PARK):
            self.assertEqual(q[0],r.PARK[0])
            self.assertEqual(q[3],r.PARK[3])
        for offset in ((25.01,0),(1,.01)):
            with self.assertRaises(r.Hazard):
                list(r.nodes(r.PARK,r.posture(r.PARK,offset),r.PARK))

    def test_tcp_is_not_flange(self):
        p=r.offline_pose()
        flange=p[10:13].copy()
        p[12]-=100
        with patch("builtins.print"):
            r.preview(p,170,flange)
        for size in (80,700):
            with self.assertRaises(r.Hazard):
                r.preview(p,size,flange)

    def test_loss_or_contact_blocks_return(self):
        for grant,fx in ((0,0),(1,8)):
            job=r.Experiment(Mock(),None)
            job.park=r.PARK
            job.active=True
            p=r.offline_pose()
            p[16:20]=[r.STANDBY,12,grant,1]
            job.pose=Mock(return_value=p)
            job.wrench=Mock(return_value=np.array([fx,0,0,0,0,0]))
            with self.assertRaises(r.Hazard):
                job.finish(False)
            job.lib.movej_safe.assert_not_called()
