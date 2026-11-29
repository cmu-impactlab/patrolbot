"""Exercise plant feedback without importing ROS or opening a socket."""
import importlib.util
import math
from pathlib import Path
import sys
import subprocess
import tempfile
import threading
import time
import types
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'ros2_ws/src/patrolbot_bridge'))
from patrolbot_bridge.scan_timing import LaserAgeResult, parse_laser_age

fake_module=types.ModuleType('test_fake_sbc_integration')
class FakeSbc:
    def __init__(self):
        self._lock=threading.Lock();self.received=[];self.odom_epoch='fixture'
        self.lidar_scan_age_ms=0
    def _reply(self,connection,line): pass
    def _telemetry(self):
        # Model the retained FakeSbc's scan and acquisition-age serialization.
        return (f'ODOM:{self.odom_pose[0]},{self.odom_pose[1]},{self.odom_pose[2]},0,0'
                f'|LASER:{self.laser_field}|LASER_AGE_MS:{self.lidar_scan_age_ms}').encode()
fake_module.FakeSbc=FakeSbc
spec=importlib.util.spec_from_file_location('fixture',Path(__file__).with_name('closed_loop_fixture.py'))
fixture=importlib.util.module_from_spec(spec)
with patch.dict(sys.modules,{'test_fake_sbc_integration':fake_module}):
    spec.loader.exec_module(fixture)

class PlantTests(unittest.TestCase):
    def test_import_restores_real_fake_sbc_module(self):
        code="""
import importlib.util, sys, types
sentinel=types.ModuleType('test_fake_sbc_integration')
sentinel.harness=object();sentinel.wait_until=object()
sys.modules['test_fake_sbc_integration']=sentinel
spec=importlib.util.spec_from_file_location('plant_test',sys.argv[1])
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
assert sys.modules['test_fake_sbc_integration'] is sentinel
from test_fake_sbc_integration import harness, wait_until
"""
        result=subprocess.run([sys.executable,'-c',code,str(Path(__file__).resolve())],capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)

    def test_drive_feedback_and_frozen_progress(self):
        with tempfile.TemporaryDirectory() as directory:
            p=Path(directory)
            pixels=bytes([0 if x in (0,19) or y in (0,19) else 255 for y in range(20) for x in range(20)])
            (p/'map.pgm').write_bytes(b'P5\n20 20\n255\n'+pixels)
            (p/'map.yaml').write_text('image: map.pgm\nresolution: 0.1\norigin: [0,0,0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
            plant=fixture.ClosedLoopFakeSbc(p/'map.yaml','test','r1',[1,1,0],beams=9)
            plant._reply(None,'DRIVE:0.2:0.1');plant.last_step=time.monotonic()-.1
            wire=plant._telemetry()
            self.assertGreater(plant.world_pose[0],1)
            self.assertIn(b',0.2,0.1|LASER:',wire)
            self.assertGreater(plant.snapshot()['distance_m'],0)
            before=plant.set_motion_frozen(True)
            plant.last_step=time.monotonic()-.1
            self.assertIn(b',0.0,0.0|LASER:',plant._telemetry())
            self.assertEqual(plant.world_pose,before)
            self.assertEqual(plant.set_motion_frozen(False), before)
            plant.last_command=time.monotonic()-1
            self.assertIn(b',0.0,0.0|LASER:',plant._telemetry())
            clock=[100.]
            original=plant.raster.raycast
            def slow_raycast(*args):
                clock[0]+=.02
                return original(*args)
            plant.last_step=100.;plant.last_command=100.;plant.velocity=(0.,.5)
            plant.history=[]
            plant.scan_cache=None  # Exercise a slow acquisition at an uncached pose.
            acquisition_yaw=plant.world_pose[2]
            with patch.object(fixture.time,'monotonic',side_effect=lambda:clock[0]), patch.object(plant.raster,'raycast',side_effect=slow_raycast):
                wire=plant._telemetry()
            self.assertEqual(plant.lidar_scan_age_ms,180)
            self.assertIn(b'LASER_AGE_MS:180',wire)
            self.assertEqual(wire.count(b'|LASER_AGE_MS:'),1)
            self.assertEqual(parse_laser_age(wire.decode('ascii')),
                LaserAgeResult(True,False,180,'age-valid'))
            self.assertAlmostEqual(plant.world_pose[2]-acquisition_yaw,.09,places=6)
            self.assertAlmostEqual(plant.samples[-1]['time'],100.18,places=6)
            scan=plant.snapshot()['scan_samples'][-1]
            self.assertEqual(scan['acquired_at'],100.)
            self.assertAlmostEqual(scan['delivered_at'],100.18,places=6)
            self.assertAlmostEqual(scan['world_pose'][2],acquisition_yaw,places=6)
            self.assertEqual(scan['odom_velocity'], [0., .5])
            plant.scan_delay=2.
            wire=plant._telemetry()
            self.assertIn(f'LASER_AGE_MS:{plant.lidar_scan_age_ms}'.encode(),wire)
            self.assertGreaterEqual(plant.lidar_scan_age_ms,2000,
                'AUX LIDAR age must agree with LASER acquisition age')
            plant.scan_delay=0.
            plant._telemetry()
            self.assertLess(plant.lidar_scan_age_ms,100)
            plant.set_motion_frozen(True)
            plant._telemetry()
            with patch.object(plant.raster, 'raycast', wraps=original) as raycast:
                previous = plant.scan_samples[-1]
                ranges = plant.laser_field
                plant._telemetry()
                raycast.assert_not_called()
                self.assertEqual(plant.laser_field, ranges)
                self.assertGreater(plant.scan_samples[-1]['acquired_at'], previous['acquired_at'])
                plant.scan_delay = 1.
                plant._telemetry()
                self.assertGreaterEqual(plant.lidar_scan_age_ms, 1000)

if __name__=='__main__':unittest.main()
