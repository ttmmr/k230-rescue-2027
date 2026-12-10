"""Race-state regressions. Pass real detector geometry through the competition code."""
import re
import unittest
from test_v2 import ROOT,env,box,step

def setup():
    g,c,m=env()
    g['_encoder_signs']=(1,1,1,1); g['_odom_ok']=True
    m.pick={'role':g['ROLE_NORMAL']}
    return g,c,m

def at_z(g,z):
    y=min(range(100,480),key=lambda y:abs((g['ground_xy_uv'](320,y) or (999,))[0]-z))
    return box(g['ROLE_NORMAL'],285,y-60,70,60)

def near():
    g,c,m=setup()
    m.goto(g['P_PUSH']);m.set_cam(True)
    m.sp=2;m.s.update(near_t=1000,travel0=0)
    g['_telemetry'].update(camera='c',claw='6',motion='4')
    return g,c,m

class GripTests(unittest.TestCase):
    def test_replay_distance_sequence_anchors_before_previous_blind_spot(self):
        log=next((ROOT/'标定记录/2026-12-10_比赛夹取复盘').glob('比赛日志_*.txt')).read_text(encoding='utf8')
        z=[float(re.search(r'最近\(z=([.\d]+)',l)[1]) for l in log.splitlines()
           if re.search(r'\[视觉\] (78\.8|79\.8|80\.9)s ',l)]
        self.assertEqual(z,[.31,.25,.20])
        g,c,m=setup();m.goto(g['P_PUSH'],{'lock':(.34,-.025)})
        g['_telemetry']['claw']='6'
        for t,d in ((1000,.34),(1250,.34),(1750,z[0]),(2000,z[1])):
            cmd=step(g,c,m,t,[at_z(g,d)])
        self.assertEqual(cmd,'4');self.assertFalse(m.cam_down)
        step(g,c,m,2250,[at_z(g,z[1])]);self.assertEqual(m.sp,4)
        g['_wheel_s']=m.s['anchor_z']-.10
        step(g,c,m,3250,[]);self.assertEqual((m.uart.camera,m.uart.claw),('c','6'))

    def test_seek_does_not_jump_from_close_to_far(self):
        g,c,m=setup();m.ph=g['P_SEEK'];m.s['lock_rel']=(.31,0)
        far=at_z(g,.72)
        self.assertIsNone(m.vis_pick([far],g['ROLE_NORMAL'],rel=(.31,0)))
        self.assertEqual(m.seek_block([far],1000),('4',False))
        self.assertEqual(m.seek_block([far],1700),('4',False))
        self.assertEqual(m.s['lock_rel'],(.31,0))
        z,l=m.vis_pick([far,at_z(g,.32)],g['ROLE_NORMAL'])
        self.assertLess(z,.35)

    def test_unreliable_far_green_not_written_to_map(self):
        g,c,m=setup();g['map_update']([at_z(g,1.5)]);self.assertFalse(g['_map_blocks'])
        g['map_update']([at_z(g,.6)]);self.assertIsNotNone(g['map_block'](g['ROLE_NORMAL']))
        c[0]+=3100;self.assertIsNone(g['map_block'](g['ROLE_NORMAL']))

    def test_missing_target_never_drives_or_closes_and_peeks_in_place(self):
        g,c,m=near()
        for t in (1500,1800,2400):self.assertEqual(step(g,c,m,t,[]),'4')
        self.assertEqual((m.ph,m.uart.claw,m.uart.camera),(g['P_PUSH'],'6','c'))
        self.assertEqual(step(g,c,m,3000),'4')
        self.assertEqual((m.sp,m.uart.camera),(5,'b'))
        g['_telemetry']['camera']='b'
        self.assertEqual(step(g,c,m,3500),'4')
        self.assertEqual(step(g,c,m,4250),'4')
        self.assertEqual((m.uart.claw,m.uart.camera),('6','c'))

    def test_low_camera_only_creeps_on_visible_single_target_with_travel_budget(self):
        g,c,m=near();b=box(g['ROLE_NORMAL'],286,160,70,76)
        self.assertEqual(step(g,c,m,1500,[b]),'8');self.assertEqual(m.motion_ttl,150)
        g['_travel']=.23
        self.assertEqual(step(g,c,m,1750,[b]),'4')
        self.assertEqual(m.ph,g['P_RETREAT'])

    def test_camera_timeout_prevents_motion(self):
        g,c,m=near();g['_telemetry']['camera']='b'
        for t in (1500,2000,3900):self.assertEqual(step(g,c,m,t),'4')
        self.assertTrue(m.calibration_hold);self.assertFalse(m.pick.get('carry'))

    def test_ambiguous_danger_and_wrong_role_do_not_close(self):
        for others in [('normal',),('danger',),('core',)]:
            g,c,m=near();b=box('normal',236,260,180,201)
            boxes=[b]+[box(r,260,260,160,160) for r in others]
            for t in (1500,1750,2000):
                self.assertNotEqual(step(g,c,m,t,boxes),'8')
                self.assertEqual(m.uart.claw,'6')
            self.assertFalse(m.pick.get('carry'))

    def test_close_requires_stopped_motion_and_postclose_evidence(self):
        g,c,m=near();b=box('normal',236,260,180,201)
        g['_telemetry']['motion']='8'
        for t in (1500,1750,2000): step(g,c,m,t,[b])
        self.assertEqual(m.uart.claw,'6')
        g['_telemetry']['motion']='4'
        for t in (2250,2500,2750):step(g,c,m,t,[b])
        self.assertEqual(m.uart.claw,'7')
        g['_telemetry']['claw']='7'
        for t in (3000,3500,5500):step(g,c,m,t,[])
        self.assertFalse(m.pick.get('carry'));self.assertEqual(m.ph,g['P_PUSH'])
        self.assertEqual(m.uart.claw,'6')

    def test_confirmed_single_green_bypasses_break_charge(self):
        g,c,m=setup();self.assertEqual(m.break_cluster([at_z(g,.65)],1000),('4',True))
        self.assertEqual([m.scan_step() for _ in range(3)],['3','3','4'])

    def test_field_update_counter_records_only_accepted_landmark(self):
        import math
        g,c,_=setup();g['dr_reset']();g['_sign_done'][0]=True
        b=at_z(g,1.0); b.update(role=g['OPP_ZONE_ROLE'])
        q=g['ground_xy'](b)
        ax,ay=g['ZONE_FRONT'][g['OPP_ZONE_ROLE']]
        g['_dr_x'],g['_dr_y'],g['_dr_th']=ax+.10,ay-q[0],math.pi/2
        g['field_correct']([],1000)
        self.assertEqual(g['_field_updates'],0);self.assertIsNone(g['_field_last'])
        g['field_correct']([b],1000)
        self.assertEqual((g['_field_updates'],g['_field_last']),(1,1000))
        self.assertAlmostEqual(g['_dr_th'],math.pi/2)
        self.assertAlmostEqual(g['_dr_x'],ax+.10*(1-g['LANDMARK_K']))

if __name__=='__main__':unittest.main()
