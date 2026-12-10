import math
import re
import unittest
from test_v2 import ROOT,box,packet,step
from test_grip3 import setup,near,at_z

def anchor():
    g,c,m=setup()
    g['_telemetry']['claw']='6';m.goto(g['P_PUSH'],{'lock':(.32,0)})
    for t,z in ((1000,.32),(1250,.32),(1750,.29),(2000,.25),(2250,.25)):
        step(g,c,m,t,[at_z(g,z)])
    assert m.sp==4 and not m.cam_down
    return g,c,m

class TenCmTests(unittest.TestCase):
    def test_all_five_recorded_trigger_distances_now_keep_head_up(self):
        f=next((ROOT/'标定记录/2026-12-10_grip4抓绿实跑').glob('比赛日志*'))
        ds=re.findall(r'切低头 role=normal z=([.\d]+)',f.read_text(encoding='utf8'))
        self.assertEqual(len(ds),5)
        for d in ds:
            g,c,m=setup();m.ph=g['P_PUSH'];m.sp=1;m.s=dict(lock=(.32,0),t0=1000,open0=1000)
            g['_telemetry']['claw']='6'
            self.assertEqual(step(g,c,m,1750,[at_z(g,float(d))]),'8')
            self.assertFalse(m.cam_down)

    def test_real_v2_decoder_signed_wheel_distance_then_camera_command(self):
        g,c,m=anchor()
        g['_encoder_signs']=(-1,1,1,1);count=0
        z0=m.s['anchor_z'];moved=0;low=None
        for i in range(100):
            c[0]=2300+50*i
            run=moved < z0-.10
            if i and run: count+=36
            counters=tuple(count*s & 65535 for s in g['_encoder_signs'])
            g['feed_imu'](packet(i,i*50,counters=counters,motion='8' if run else '4',claw='6'))
            moved=g['_wheel_s']
            left=z0-moved
            if i%4==0:
                cmd=m.tick([at_z(g,left)] if left>=.215 else [],c[0])
                if left>.101: self.assertFalse(m.cam_down);self.assertEqual(cmd,'8')
                if m.cam_down: low=left;break
        self.assertIsNotNone(low);self.assertGreater(low,.09);self.assertLessEqual(low,.1005)
        self.assertEqual((m.uart.claw,m.uart.camera),('6','c'))
        self.assertAlmostEqual(moved,count*g['ENC_M_PER_COUNT'],places=6)

    def test_no_new_frame_does_not_replace_target_at_anchor(self):
        g,c,m=anchor()
        for t in (2500,3000,5000):self.assertEqual(step(g,c,m,t,[at_z(g,.6)]),'4')
        self.assertFalse(m.calibration_hold);self.assertFalse(m.cam_down)
        self.assertEqual(step(g,c,m,5250,[at_z(g,.25)]),'8')

    def test_clipped_and_ambiguous_boxes_cannot_seed_a_distance(self):
        for kind in ('clip','ambiguous'):
            g,c,m=setup();m.ph=g['P_PUSH'];m.sp=1
            m.s=dict(t0=1000,open0=1000,lock=(.24,0));g['_telemetry']['claw']='6'
            b=at_z(g,.24)
            bs=[dict(b,x=0)] if kind=='clip' else [b,dict(b,cx=b['cx']+4)]
            for t in (1500,1750,2000):self.assertEqual(step(g,c,m,t,bs),'4')
            self.assertNotIn('wheel0',m.s);self.assertFalse(m.cam_down)

    def test_untrusted_motion_stops_without_time_fallback(self):
        for fault in ('yaw','reverse','odometry','stalled','unexpected_motion'):
            g,c,m=anchor();t=2500
            if fault=='yaw':g['_dr_th']=math.radians(12)
            if fault=='reverse':g['_wheel_s']-=.009
            if fault=='odometry':g['_odom_ok']=False
            if fault=='stalled':t=3800
            if fault=='unexpected_motion':g['_telemetry']['motion']='3'
            self.assertEqual(step(g,c,m,t,[at_z(g,.25)]),'4')
            self.assertTrue(m.calibration_hold,fault);self.assertFalse(m.cam_down)
            self.assertEqual(m.uart.claw,'6')

    def test_persistent_blue_at_jaw_does_not_reverse_then_clear_green_can_finish(self):
        g,c,m=near()
        good=box('normal',238,253,180,205);blue=box('danger',312,285,45,90)
        for t in (1500,1800,2400,3100):
            self.assertEqual(step(g,c,m,t,[good,blue]),'4')
            self.assertEqual(m.uart.claw,'6');self.assertEqual(m.ph,g['P_PUSH'])
        g['_telemetry']['camera']='b'
        for t in (3600,4300):self.assertEqual(step(g,c,m,t,[]),'4')
        g['_telemetry']['camera']='c'
        for t in (4900,5150,5400):step(g,c,m,t,[good])
        self.assertEqual(m.uart.claw,'7')
        g['_telemetry']['claw']='7'
        for t in (5650,6050,6300,6550):step(g,c,m,t,[good])
        self.assertTrue(m.pick['carry']);self.assertEqual(m.ph,g['P_NAV_ZONE'])

    def test_persistent_empty_scene_never_rearms_forward_or_retreat(self):
        g,c,m=near()
        for t in range(1500,47500,250):
            g['_telemetry']['camera']=m.uart.camera
            self.assertEqual(step(g,c,m,t,[]),'4')
            self.assertEqual(m.ph,g['P_PUSH'])
        self.assertFalse(m.calibration_hold);self.assertEqual(m.uart.claw,'6')

if __name__=='__main__':unittest.main()
