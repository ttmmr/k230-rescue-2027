"""对最新实跑进场位姿做回放，另外用受控输入检验送区保护。"""
import math
import re
import unittest
from test_v2 import ROOT, box, env, step


def setup():
    g,c,m=env()
    g.update(_encoder_signs=(1,1,1,1),_odom_ok=True,_dr_x=1.28,_dr_y=1.11,
             _dr_th=math.radians(-93))
    g['_sign_done'][0]=True
    m.t_last=m.t0=1000
    m.pick={'role':'normal','carry':True}
    m.goto(g['P_NAV_ZONE'])
    return g,c,m


class NavigationTests(unittest.TestCase):
    def test_logged_approach_and_sweep_past_old_deadline(self):
        log=(ROOT/'标定记录/2026-12-10_grip5导航实跑/last_race_grip5.txt').read_text(encoding='utf8')
        self.assertIn('携带物块导航超时',log)
        frames=re.findall(r'\[视觉\] ([\d.]+)s MISSION ph=3 .*?位姿\(([\d.]+),([\d.]+),(-?\d+)°\)',log)
        g,c,m=setup()
        for stamp,x,y,th in frames:
            t=1000+round((float(stamp)-float(frames[0][0]))*1000)
            # 重放实车平移位置。旧版固定朝南，新版的转向闭环不能重放旧指令的航向。
            g['_dr_x'],g['_dr_y']=float(x),float(y)
            if g['_dr_y']-.38 <= g['NAV_STANDOFF_M']:
                g['_dr_th']=math.radians(int(th))  # 用实车起扫位姿检查优先方向
            else:
                g['_dr_th']=math.atan2(.38-g['_dr_y'],1.5-g['_dr_x'])
            cmd=step(g,c,m,t)
            if m.s.get('scan_near'): break
        self.assertAlmostEqual(float(stamp),56.3)
        self.assertEqual(cmd,g['CMD_LEFT_SLOW'])  # 本队中心位于当前朝向左侧
        for n in range(1,53):  # 用实测的慢转速率延续新版发出的左转
            g['_dr_th']=g['wrap_pi'](g['_dr_th']+.26*.25)
            self.assertEqual(step(g,c,m,t+250*n),g['CMD_LEFT_SLOW'])
        self.assertGreater(c[0]-m.nav_start,25000)
        self.assertFalse(m.calibration_hold)
        z=box(g['OWN_ZONE_ROLE'],270,150,200,100)
        t=c[0]
        for i in (1,2,3): self.assertEqual(step(g,c,m,t+250*i,[z]),'4')
        self.assertEqual(m.ph,g['P_DELIVER'])
        self.assertTrue(m.pick['carry'])

    def test_no_zone_full_turn_stops_and_recovers_from_stationary(self):
        g,c,m=setup()
        g['_dr_x']=1.5;g['_dr_th']=math.radians(-89)
        bad=[box(g['OPP_ZONE_ROLE']),box(g['OWN_ZONE_ROLE'],220,140,200,27)]
        for n in range(103):
            g['_dr_th']=g['wrap_pi'](math.radians(-89)-n*.065)
            cmd=step(g,c,m,1000+250*n,bad)
            self.assertIn(cmd,('0','4'))
        self.assertTrue(m.s.get('scan_wait')); self.assertEqual(cmd,'4')
        self.assertTrue(any('可用=0' in l and '本队候选=1' in l for l in m.log))
        self.assertTrue(m.pick['carry']);self.assertEqual(m.uart.claw,'7')
        z=box(g['OWN_ZONE_ROLE'],270,150,200,100)
        for t in (30000,30250,30500): step(g,c,m,t,[z])
        self.assertEqual(m.ph,g['P_DELIVER'])
        for t in (30750,31000,31250): step(g,c,m,t,[z])
        self.assertEqual(m.hold_reason,'DROP DIST');self.assertEqual(m.delivered,0)

    def test_stalled_scan_and_wrong_direction_stop(self):
        for speed in (0,-.26):
            g,c,m=setup()
            for n in range(30):
                g['_dr_th']=g['wrap_pi'](math.radians(-93)+speed*n*.25)
                cmd=step(g,c,m,1000+250*n)
            self.assertEqual(cmd,'4');self.assertEqual(m.hold_reason,'NAV STALL')
            self.assertTrue(m.pick['carry'])

    def test_stalled_translation_stops(self):
        g,c,m=setup();g.update(_dr_x=1.50,_dr_y=1.70,_dr_th=-math.pi/2)
        self.assertEqual(step(g,c,m,1000),'8')
        self.assertEqual(step(g,c,m,8050),'4');self.assertEqual(m.hold_reason,'NAV STALL')

    def test_both_sides_standoff_including_overshoot(self):
        for role,fy in [('safe_blue',.38),('safe_red',2.62)]:
            for gap in (.73,-.2):
                g,c,m=setup(); g['OWN_ZONE_ROLE']=role
                g['_dr_y']=fy-gap*g['ZONE_SIDE'][role]
                self.assertIn(step(g,c,m,1000),('9','0'))
                self.assertTrue(m.s['scan_near'])

    def test_lost_zone_keeps_claw_and_total_deadline(self):
        g,c,m=setup();m.goto(g['P_DELIVER'])
        for t in (1000,2800): self.assertEqual(step(g,c,m,t),'4')
        self.assertEqual(m.ph,g['P_NAV_ZONE']);self.assertTrue(m.s['scan_near'])
        self.assertEqual(m.nav_start,1000)
        g['_dr_y']=2.45
        self.assertIn(step(g,c,m,3200),('9','0'))
        m.goto(g['P_DELIVER']);self.assertEqual(step(g,c,m,121000),'4')
        self.assertEqual(m.hold_reason,'NAV TIMEOUT');self.assertEqual(m.uart.claw,'7')

    def test_link_fault_while_scanning_stops_immediately(self):
        g,c,m=setup();self.assertIn(step(g,c,m,1000),('9','0'))
        self.assertEqual(m.tick([],1500),'4');self.assertTrue(m.link_fault)

    def test_unprojectable_large_box_does_not_hide_valid_blue(self):
        g,c,m=setup()
        z=box(g['OWN_ZONE_ROLE'],270,150,200,100)
        large=box(g['OWN_ZONE_ROLE'],80,0,480,65)
        self.assertIsNone(g['ground_xy'](large))
        for t in (1000,1250,1500): step(g,c,m,t,[large,z])
        self.assertEqual(m.ph,g['P_DELIVER'])

    def test_approach_closed_loop_at_four_fps(self):
        g,c,m=setup();g.update(_dr_x=1.31,_dr_y=1.83,_dr_th=math.radians(-54))
        for n in range(240):
            cmd=step(g,c,m,1000+n*250)
            if m.s.get('scan_near'): break
            dt=min(m.motion_ttl/1000,.25); h=g['_dr_th']
            if cmd=='8':
                g['_dr_x']+=.058*math.cos(h)*dt;g['_dr_y']+=.058*math.sin(h)*dt
            else:
                rate={'2':1.05,'3':-.82,'9':.26,'0':-.26,'4':0}[cmd]
                g['_dr_th']=g['wrap_pi'](h+rate*dt)
        self.assertTrue(m.s.get('scan_near')); self.assertFalse(m.calibration_hold)
        self.assertLessEqual(g['_dr_y']-.38,.75);self.assertGreater(g['_dr_y']-.38,.72)


if __name__=='__main__': unittest.main()
