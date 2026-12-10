"""Exercise mixed piles and the two grip3 steering observations in real mission code."""
import math
import re
import unittest
from test_v2 import ROOT,box,step
from test_grip3 import setup,near

def obs(g,role,z,l):
    cy=min(range(85,480),key=lambda y:abs((g['ground_xy_uv'](320,y) or (999,))[0]-z))
    zx=g['ground_xy_uv'](320,cy)[0]
    dep=zx*math.cos(g['CAM_PITCH'])+g['CAM_H_M']*math.sin(g['CAM_PITCH'])
    cx=round(320-l*g['CAM_FX']/dep)
    return box(role,cx-10,cy-20,20,20)

class MixedPile(unittest.TestCase):
    @staticmethod
    def pile_frame(g,c,m,b,t):
        c[0]=g['_imu_frame_t']=t
        return m.break_cluster(b,t)
    def test_logged_pile_bearings_request_rotation(self):
        files=sorted((ROOT/'标定记录/2026-12-10_grip3两轮实跑').glob('grip3_run*_*.txt'))
        self.assertEqual(len(files),2)
        for f in files:
            match=re.search(r'检测到物块簇\(cx=\d+,cy=\d+,z=([.\d]+),l=([-+.\d]+)',f.read_text(encoding='utf8'))
            z,l=map(float,match.groups());g,c,m=setup()
            # Logs have one chosen box, not full frames. Add a synthetic neighbour.
            bs=[obs(g,'core',z,l),obs(g,'casualty',z+.04,l+.02)]
            for t in (1000,1250,1500):
                self.assertEqual(m.break_cluster(bs,t),(g['CMD_RIGHT_SLOW'],False))
            self.assertFalse(m.sp)

    def test_closed_loop_pile_heading_reacquired_and_missing_frame_stops(self):
        g,c,m=setup()
        def pile(l):return [obs(g,'core',1,l),obs(g,'casualty',1.04,l+.01)]
        bs=pile(0)
        self.assertEqual([self.pile_frame(g,c,m,bs,t)[0] for t in (1000,1250,1500)],['4','4','1'])
        self.assertEqual(self.pile_frame(g,c,m,pile(.14),1750)[0],g['CMD_LEFT_SLOW'])
        self.assertEqual(self.pile_frame(g,c,m,bs,2000)[0],'4')
        self.assertEqual(self.pile_frame(g,c,m,[],2250),('4',True))

    def test_near_push_ends_on_travel_budget(self):
        g,c,m=setup()
        bs=[obs(g,'core',.34,0),obs(g,'casualty',.36,.01)]
        for t in (1000,1250,1500): out=self.pile_frame(g,c,m,bs,t)
        self.assertEqual(out,(g['CMD_FWD_SLOW'],False))
        g['_travel']+=.105
        self.assertEqual(self.pile_frame(g,c,m,bs,1750),('4',True))

    def test_nearest_isolated_block_is_not_the_pile(self):
        g,c,m=setup()
        pts=[('core',.42,-.51),('casualty',1,0),('core',1.1,.02),('core',1.02,-.02)]
        z,l,n=m.pile_center(pts)
        self.assertEqual(n,3);self.assertLess(abs(l),.01);self.assertGreater(z,1)

    def test_green_in_mixed_pile_transfers_to_seek(self):
        g,c,m=setup()
        bs=[obs(g,'normal',.85,.06),obs(g,'core',.94,.01),obs(g,'casualty',1,.03)]
        self.assertEqual(step(g,c,m,1000,bs),'4')
        self.assertEqual(m.ph,g['P_SEEK']);self.assertEqual(m.pick['role'],'normal')

    def test_seek_prefers_clear_approach_and_near_side_target_must_align(self):
        g,c,m=setup()
        bs=[obs(g,'normal',.55,0),obs(g,'normal',.60,.17),obs(g,'danger',.35,0)]
        z,l=m.vis_pick(bs,'normal',z_hi=2.6)
        self.assertGreater(l,.14)
        m.ph=g['P_SEEK']
        b=obs(g,'normal',.25,-.208)
        self.assertEqual(step(g,c,m,1500,[b]),g['CMD_RIGHT_SLOW'])
        self.assertEqual(m.ph,g['P_SEEK'])

    def test_high_camera_danger_does_not_hold_or_abort(self):
        g,c,m=setup();g['_dr_x']=g['_dr_y']=1.5;m.ph=g['P_SEEK']
        bs=[obs(g,'normal',.42,.015),obs(g,'danger',.24,0)]
        cmd=step(g,c,m,1250,bs)
        self.assertEqual(g['drive_guard'](cmd,1250,1250,m),('8',False))
        self.assertFalse(m.calibration_hold)
        m.goto(g['P_PUSH'],{'lock':(.29,.01)});g['_telemetry']['claw']='6'
        bs[0]=obs(g,'normal',.29,0)
        for t in (1500,1750,2250):step(g,c,m,t,bs)
        self.assertFalse(m.cam_down)
        bs[0]=obs(g,'normal',.25,0)
        for t in (2500,2750):step(g,c,m,t,bs)
        self.assertEqual(m.sp,4)
        g['_wheel_s']=m.s['anchor_z']-.10
        step(g,c,m,3250,bs[1:])
        self.assertTrue(m.cam_down);self.assertEqual(m.ph,g['P_PUSH']);self.assertEqual(m.uart.claw,'6')

    def test_one_green_at_jaw_others_outside_allows_confirmation(self):
        g,c,m=near()
        bs=[box('normal',240,260,180,200),box('normal',148,130,70,85),
            box('core',450,250,80,130),box('danger',425,230,95,160)]
        for t in (1500,1750,2000):step(g,c,m,t,bs)
        self.assertEqual(m.uart.claw,'7')
        g['_telemetry']['claw']='7'
        for t in (2250,2650,2900,3150):step(g,c,m,t,bs)
        self.assertTrue(m.pick['carry']);self.assertEqual(m.ph,g['P_NAV_ZONE'])

    def test_danger_overlaps_jaw_even_if_center_outside_and_even_after_close(self):
        for post in (False,True):
            g,c,m=near()
            if post: m.sp=3;m.s['close0']=1400;g['_telemetry']['claw']='7';m.uart.send('7')
            bs=[box('normal',240,260,180,200),box('danger',375,250,270,160)]
            self.assertEqual(step(g,c,m,1500,bs),'4')
            self.assertEqual(m.uart.claw,'6');self.assertEqual(m.ph,g['P_PUSH'])
            self.assertFalse(m.calibration_hold); self.assertFalse(m.pick['carry'])

    def test_final_guard_keeps_boundary_and_stale_frame_stops(self):
        g,c,m=setup();g['_dr_x']=.01;g['_dr_y']=1
        self.assertEqual(g['drive_guard']('8',1000,1000,m),('4',True))
        self.assertEqual(m.hold_reason,'BOUNDARY')
        g['_dr_x']=1
        self.assertEqual(g['drive_guard']('8',1000,600,None),('4',False))

if __name__=='__main__':unittest.main()
