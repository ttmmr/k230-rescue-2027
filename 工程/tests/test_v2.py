"""PC regression checks of actual K230 mission functions; no hardware access."""
import ast
import math
import random
import struct
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from rescue_link import ControlLink, TelemetryDecoder, crc16

class UART:
    def __init__(self): self.sent=[]
    def write(self, b): self.sent.append(b)

def packet(seq, tick, counters=(0,0,0,0), integral=0, flags=3, gz=0, motion='4', camera='b', claw='7', ack=1):
    data=b'\xa5\x5a\x02\x20'+struct.pack('<HBBIhHHHHIBBBB', seq,flags,ack,tick,gz,*counters,integral,ord(motion),ord(claw),ord(camera),0)
    return data+struct.pack('<H',crc16(data))

def env():
    tree=ast.parse((ROOT/'main.py').read_text(encoding='utf-8-sig'))
    nodes=[]
    for n in tree.body:
        if isinstance(n,ast.FunctionDef) and n.name=='detection': break
        if not isinstance(n,(ast.Import,ast.ImportFrom)): nodes.append(n)
    g=dict(math=math, struct=struct, time=time, TelemetryDecoder=TelemetryDecoder,
           ControlLink=ControlLink, ALIGN_UP=lambda x,n:(x+n-1)//n*n)
    exec(compile(ast.Module(body=nodes,type_ignores=[]), str(ROOT/'main.py'),'exec'),g)
    clock=[1000]
    g['now_ms']=lambda:clock[0]
    g['log_to_file']=lambda _:None
    g['Mission'].add_log=lambda self,msg:self.log.append(msg)
    g['Mission'].log_dets=lambda *a,**k:None
    g['_imu_valid']=True
    g['_imu_frame_t']=1000
    g['_telemetry']={'flags':3,'camera':'b','claw':'7','motion':'4'}
    m=g['Mission'](ControlLink(UART()))
    return g,clock,m

def box(role,x=220,y=100,w=200,h=80):
    return dict(role=role,x=x,y=y,w=w,h=h,cx=x+w//2,cy=y+h//2,y2=y+h,conf=.9)

def step(g,clock,m,t,boxes=()):
    clock[0]=t; g['_imu_frame_t']=t
    return m.tick(list(boxes),t)

class ProtocolTests(unittest.TestCase):
    def test_crc_reference(self): self.assertEqual(crc16(b'123456789'),0x29b1)

    def test_atomic_command_and_ttl(self):
        u=UART(); link=ControlLink(u)
        link.send('6\n'); link.send('c\n'); self.assertFalse(u.sent)
        link.drive('9',30)
        b=u.sent[-1]
        self.assertEqual(len(b),12)
        self.assertEqual(b[:4],b'\xaa\x55\x02\x0c')
        self.assertEqual((b[5],b[6],b[8],b[9]),(ord('9'),30,ord('6'),ord('c')))
        self.assertEqual(crc16(b[:10]),int.from_bytes(b[10:],'little'))
        link.send('4\n'); self.assertEqual(u.sent[-1][5],ord('4'))

    def test_stream_split_noise_and_crc(self):
        d=TelemetryDecoder(); b=packet(1,50); corrupt=bytearray(b); corrupt[12]^=1
        data=b'noise c\n'+bytes(corrupt)+b+packet(2,100,(5,6,7,8),200)
        result=[]
        for byte in data: result+=d.feed(bytes([byte]))
        self.assertEqual(len(result),2)
        self.assertEqual(result[-1]['dc'],(5,6,7,8))
        self.assertEqual(result[-1]['dg'],200)
        self.assertGreater(d.bad,0)

    def test_duplicate_loss_and_wrap(self):
        d=TelemetryDecoder()
        d.feed(packet(65535,0xfffffff0,(65530,)*4,0xfffffff0))
        r=d.feed(packet(1,84,(14,)*4,100))[0]
        self.assertEqual(r['dt_ms'],100)
        self.assertEqual(r['dc'],(20,)*4)
        self.assertEqual(r['dg'],116)
        self.assertEqual(d.lost,1)
        self.assertFalse(d.feed(packet(1,84,(14,)*4,100)))

    def test_reboot_is_reported(self):
        d=TelemetryDecoder(); d.feed(packet(1500,100000))
        self.assertTrue(d.feed(packet(1,50))[0]['reboot'])

    def test_batching_does_not_change_heading(self):
        angles=[]
        for width in (1,2,5,20):
            g,clock,m=env()
            data=[packet(i,50*i,integral=50000*i,gz=1000) for i in range(21)]
            for i in range(0,len(data),width):
                clock[0]+=80
                g['feed_imu'](b''.join(data[i:i+width]))
            angles.append(g['_dr_th'])
        for a in angles: self.assertAlmostEqual(a,1000*g['IMU_GYRO_SCALE'],places=9)

    def test_individual_encoder_signs_prevent_cancellation(self):
        g,clock,m=env()
        g['feed_imu'](packet(0,0,motion='8'))
        for i in range(1,11):
            dc=(i*20,(-i*20)&65535,i*20,(-i*20)&65535)
            g['feed_imu'](packet(i,50*i,dc,motion='8'))
        self.assertEqual(g['_encoder_signs'],(1,-1,1,-1))
        self.assertTrue(g['_odom_ok'])
        self.assertAlmostEqual(g['_dr_x'],200*g['ENC_M_PER_COUNT'],places=8)

    def test_ruler_trial_through_race_odometry(self):
        # Replay recorded four-wheel counts, including sign learning and coasting.
        log = ROOT/'标定记录/2026-12-10_普通直行_53cm/speed_cal_001.txt'
        g,clock,_ = env()
        measured = {}
        for line in log.read_text(encoding='utf8').splitlines():
            fields = line.split()
            if not fields or not fields[0].isdigit(): continue
            ms, motion, _, _, gz, yaw, *counts = fields
            raw = tuple((int(v)*s) & 65535 for v,s in zip(counts,(-1,1,1,1)))
            ms = int(ms)
            clock[0] = 1000+ms
            g['feed_imu'](packet(ms//50, ms, raw, round(float(yaw)*65500)&0xffffffff,
                                 gz=int(gz), motion=motion))
            measured[ms] = g['_travel']
        self.assertAlmostEqual(g['_travel'],0.53,places=6)
        self.assertAlmostEqual(math.hypot(g['_dr_x'],g['_dr_y']),0.53,delta=0.001)
        self.assertAlmostEqual((measured[1500]-measured[300])/1.2,0.312,delta=0.001)
        self.assertAlmostEqual(g['_travel']-measured[1550],0.0765,delta=0.001)
        self.assertTrue(g['odom_ok'](clock[0]))

    def test_missing_wheel_never_becomes_valid_odometry(self):
        g,clock,m=env()
        for i in range(15): g['feed_imu'](packet(i,i*50,(0,i*20,i*20,i*20),motion='8'))
        self.assertFalse(g['odom_ok'](clock[0]))

    def test_imu_failure_latches_stop(self):
        g,clock,m=env(); g['feed_imu'](packet(1,50)); g['feed_imu'](packet(2,100,flags=1))
        self.assertFalse(g['sensors_ok'](clock[0]))
        self.assertTrue(g['_link_fault'])

class MissionTests(unittest.TestCase):
    def test_camera_down_then_up_updates_formula(self):
        g,c,m=env(); m.ph=g['P_PUSH']; m.sp=4; m.pick={'role':g['ROLE_NORMAL']}
        g['_encoder_signs']=(1,1,1,1);g['_odom_ok']=True
        m.s=dict(anchor_z=.25,anchor_l=0,wheel0=0,anchor_th=0,drive0=500,progress=0,progress_t=500)
        g['_wheel_s']=.15; g['_telemetry']['claw']='6'
        m.uart.send('6')
        step(g,c,m,1000,[box(g['ROLE_NORMAL'],290,255,60,75)])
        self.assertTrue(m.cam_down); self.assertFalse(g['_dr_map_ok'])
        g['_telemetry']['camera']='c'
        b=box(g['ROLE_NORMAL'],210,260,185,210)
        for t in (1500,1750,2000): step(g,c,m,t,[b])
        self.assertEqual(m.uart.claw,'7'); self.assertEqual(g['CAM_PITCH'],g['CAM_PITCH_DOWN'])
        g['_telemetry']['claw']='7'
        for t in (2250,2650,2900,3150): step(g,c,m,t,[b])
        self.assertEqual(m.ph,g['P_NAV_ZONE'])
        self.assertFalse(m.cam_down)
        g['_telemetry']['camera']='b'
        step(g,c,m,3650)
        self.assertEqual(g['CAM_PITCH'],g['CAM_PITCH_UP'])
        self.assertTrue(g['_dr_map_ok'])

    def test_carry_roi_danger_and_multiple(self):
        g,c,m=env(); normal=g['ROLE_NORMAL']; danger=g['ROLE_DANGER']
        side=box(normal,0,300,60,140); center=box(normal,290,300,60,140)
        self.assertIsNone(m._carried_role([side]))
        self.assertEqual(m._carried_role([center]),normal)
        self.assertIsNone(m._carried_role([center,center]))
        self.assertEqual(m._carried_role([center,box(danger,290,330,60,140)]),danger)

    def test_zone_must_be_stable_and_subregion_is_used(self):
        g,c,m=env(); z=box(g['OWN_ZONE_ROLE'])
        for role,expected in [(g['ROLE_NORMAL'],'9'),(g['ROLE_CASUALTY'],'0')]:
            m.zone_history=None; m.pick={'role':role}
            self.assertEqual(m.nav_zone([z],1000),('4',False))
            m.nav_zone([z],1100)
            self.assertEqual(m.nav_zone([z],1200)[0],expected)

    def test_uncalibrated_drop_stops_without_counting(self):
        g,c,m=env(); m.ph=g['P_DELIVER']; m.pick={'role':g['ROLE_NORMAL'],'carry':True}
        # Material subregion is centered at cx=320.
        z=box(g['OWN_ZONE_ROLE'],270,150,200,100)
        for t in (1000,1100,1200): result=m.deliver([z],t)
        self.assertTrue(m.calibration_hold)
        self.assertEqual(result,('4',False))
        self.assertEqual(m.delivered,0)
        self.assertFalse(m.first_done)
        self.assertEqual(m.uart.claw,'7')

    def test_deliver_lost_vision_never_blind_drives(self):
        g,c,m=env(); m.ph=g['P_DELIVER']; m.pick={'role':g['ROLE_NORMAL']}
        g['_dr_x'],g['_dr_y'],g['_dr_th']=1.5,.48,-math.pi/2
        self.assertEqual(m.deliver([],1000)[0],'4')
        self.assertEqual(m.deliver([],2600)[0],'4')
        self.assertEqual(m.ph,g['P_NAV_ZONE'])

    def test_release_claw_stays_open_during_retreat(self):
        g,c,m=env(); m.pick={'role':g['ROLE_NORMAL'],'release_pending':True}
        m.goto(g['P_RETREAT'])
        self.assertEqual(m.uart.claw,'6')
        self.assertEqual(m.back(900,1000)[0],'4')
        g['_telemetry']['claw']='6'
        self.assertEqual(m.back(900,1100)[0],'4')
        self.assertEqual(m.back(900,1500)[0],'5')
        self.assertEqual(m.uart.claw,'6')

    def test_six_successes_do_not_end_mission(self):
        g,c,m=env()
        for _ in range(6): m.advance_phase()
        self.assertFalse(m.done)
        self.assertEqual(m.wraps,0)

    def test_two_empty_rounds_end_mission(self):
        g,c,m=env()
        for _ in range(6): m.advance_phase(empty=True)
        self.assertTrue(m.done)

    def test_empty_scene_advances_before_watchdog(self):
        g,c,m=env(); m.first_done=True; m.phase_i=1; m.next_target(); m.ph=g['P_SEEK']
        step(g,c,m,1000); step(g,c,m,16001)
        self.assertEqual(m.phase_i,2)
        self.assertEqual(m.ph,g['P_SEEK'])

    def test_off_axis_stage_does_not_drive_toward_wrong_wall(self):
        g,c,m=env(); g['_encoder_signs']=(1,1,1,1); g['_odom_ok']=True; g['_sign_done'][0]=True
        g['_dr_x'],g['_dr_y'],g['_dr_th']=2.5,1.1,-math.pi/2
        m.pick={'role':g['ROLE_NORMAL']}
        cmd,_=m.nav_zone([],1000)
        self.assertNotEqual(cmd,'8')
        self.assertFalse(m.s.get('at_stage'))

    def test_thin_zone_never_enters_map(self):
        g,c,m=env(); g['_encoder_signs']=(1,1,1,1); g['_odom_ok']=True
        g['map_update']([box(g['OWN_ZONE_ROLE'],220,140,200,27)])
        self.assertFalse(g['_map_zone'])

    def test_stale_sensors_stop_and_latch(self):
        g,c,m=env(); m.ph=g['P_SEEK']; m.pick={'role':g['ROLE_NORMAL']}
        g['_imu_frame_t']=0
        self.assertEqual(m.tick([],1000),'4')
        self.assertTrue(m.link_fault)

    def test_fine_turn_has_hardware_expiry(self):
        g,c,m=env(); m.dt=.5
        self.assertEqual(m.turn_slow(.02),'9')
        self.assertLessEqual(m.motion_ttl,100)

    def test_missing_target_does_not_close_by_elapsed_time(self):
        g,c,m=env(); m.ph=g['P_PUSH']; m.sp=1; m.pick={'role':g['ROLE_NORMAL']}; m.s={'t0':1000}
        self.assertEqual(m.push([],3000)[0],'4')
        self.assertEqual(m.sp,1)
        self.assertEqual(m.push([],3800),('4',False))
        self.assertFalse(m.pick.get('carry'))

if __name__=='__main__': unittest.main(verbosity=2)
