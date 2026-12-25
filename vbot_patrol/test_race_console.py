import copy
import math
import subprocess
import unittest
from unittest.mock import patch

import race_console as rc
import race_reloc as rr


class TestDesk(unittest.TestCase):
    def setUp(self):
        self.d = rc.Desk()
        self.row=dict(online=True,ip=rc.IP,age=.1,log="log",segment=1,system_ok=True,
                      posture="站立",imu=True,stable=True,tracking=True,interrupted=False,
                      s=dict(map=self.d.cfg["map"],mode=3,map_status=4,seq=4,keyframes=125,loc=3,
                             odom=2,version="V1.6.0-17",stamp=200,speed=0,turn=0,charging=False,
                             fault=False,battery=40,x=-.137,y=-.275,yaw=math.radians(-3.9),lidar=9000))
        self.result=dict(ok=True,loc=3,map=self.d.cfg["map"],start_reference=self.d.start,
                         start_radius_m=.5,stamp=201,message='test')
        def read():
            self.row["s"]["stamp"]+=.5
            return copy.deepcopy(self.row)
        def mock(name,**kw):
            p=patch(name,**kw)
            self.addCleanup(p.stop)
            return p.start()
        mock('race_console.read_monitor',side_effect=read)
        mock('race_console.track.inspect',return_value=self.result)
        mock('race_console.cloud',return_value=dict(stable=True,cm=0))
        mock('race_console.terminal_busy',return_value=False)
        self.open=mock('race_console.subprocess.run')

    def test_ticket_required_and_never_launch_on_check(self):
        self.assertFalse(self.d.run("launch","a"*43)["ok"])
        token=self.d.run("check","")["ticket"]
        self.open.assert_not_called()
        self.assertTrue(self.d.run("launch",token)["ok"])
        self.open.assert_called_once_with(["/usr/bin/open","-a","Terminal",str(rc.ENTRY)],check=True,timeout=5)
        self.d.handoff=0
        self.assertFalse(self.d.run("launch",token)["ok"])
        self.assertEqual(self.open.call_count,1)

    def test_local_lidar_cannot_arm(self):
        for key,val in [('loc',0),('loc',5),('seq',7),('map','different'),('x',2.3),
                        ('charging',True),('yaw',.8),('speed',.25),('odom',1)]:
            with patch.dict(self.row["s"],{key:val}):
                self.assertFalse(self.d.state()["ready"])
                self.assertFalse(self.d.run("check","")["ok"])
        self.open.assert_not_called()

    def test_token_invalid_after_stale_or_lost(self):
        token=self.d.run("check","")["ticket"]
        self.row["age"]=10
        self.assertFalse(self.d.state()["online"])
        self.row["age"]=.1
        self.assertFalse(self.d.run("launch",token)["ok"])
        self.open.assert_not_called()

    def test_recheck_at_handoff(self):
        token=self.d.run("check","")["ticket"]
        self.row["s"]["loc"]=0
        self.assertFalse(self.d.run("launch",token)["ok"])
        self.open.assert_not_called()

    def test_unknown_ops_and_noninteractive(self):
        self.assertFalse(self.d.run("go","")["ok"])
        with patch("sys.stdin.isatty",return_value=False):
            with self.assertRaises(ValueError):
                rc.foreground()
        self.open.assert_not_called()

    def test_negative_json_cannot_arm(self):
        self.result["ok"]=False
        out=self.d.run("check","")
        self.assertFalse(out["ok"])
        self.assertIsNone(out["ticket"])
        self.open.assert_not_called()

    def test_stationary_only(self):
        self.assertFalse(self.d.run("relocate","")["ok"])
        self.open.assert_not_called()
        self.row["s"]["loc"]=0
        self.open.return_value=subprocess.CompletedProcess([],0,"LIDU_RESULT timeout","")
        self.assertFalse(self.d.run("relocate","")["ok"])
        self.assertEqual(self.open.call_count,1)
        cmd=self.open.call_args.args[0][-1]
        self.assertIn("flock -n",cmd)
        self.assertNotIn("trial-run",cmd)
        self.assertNotIn("ControlFollowing",rr.HELPER)
        self.assertNotIn("vel_cmd",rr.HELPER)
        compile(rr.HELPER,'inmemory','exec')
