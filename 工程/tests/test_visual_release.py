"""Use actual race detector geometry and replay the SD entry with mock hardware."""
import tempfile
import types
import sys
import unittest
from pathlib import Path
from unittest.mock import patch
from test_v2 import env, box, packet
import calib_release_main as cal
from rescue_link import ControlLink, TelemetryDecoder

class Tests(unittest.TestCase):
    def setUp(self):
        self.r=types.SimpleNamespace(**env()[0])
        self.track=cal.Track()

    def zone(self,z):
        r=self.r
        y=min(range(75,465), key=lambda y:abs((r.ground_xy_uv(320,y) or (99,0))[0]-z))
        return box(r.OWN_ZONE_ROLE,270,y-60,200,60)

    def test_quality(self):
        r=self.r
        b=self.zone(.33)
        def obs(t,bs,link=True,fresh=True):
            return cal.observe(r,self.track,bs,t,link,fresh)
        self.assertEqual(obs(0,[b])[0],"STABILIZING")
        obs(150,[b])
        status,_,pt=obs(300,[b])
        self.assertEqual(status,"OK")
        self.assertEqual(pt,r.ground_xy_uv(r.zone_sub_cx(b,r.ROLE_NORMAL),b["y2"]))
        self.assertEqual(obs(400,[b,b])[0],"MULTIPLE BOXES")
        self.assertEqual(obs(500,[dict(b,x=0)])[0],"BOX CLIPPED")
        self.assertEqual(obs(600,[dict(b,h=25)])[0],"BOX SHAPE")
        self.assertEqual(obs(700,[b],False)[0],"WAIT LINK/STILL")
        self.assertEqual(obs(800,[b],True,False)[0],"STALE FRAME")
        self.assertFalse(cal.stats([(t,"OK",(.2 if t%2 else .4,0),b) for t in range(30)])[0])
        self.assertFalse(cal.stats([(t,"OK",(.3,0),b) for t in range(3)])[0])
        for a,b in ((None,.32),(.61,.61),(.30,.37)):
            self.assertIn("NO CANDIDATE",cal.release_summary([1,.5,a,b],.55))

    def test_boot_key_sampling_and_stop_only(self):
        r=self.r
        clock=[0]; stage=[0]; keydown=[False]; tx=[]; screen=[]; windows=[-1]
        class UART:
            def __init__(self): self.rx=bytearray()
            def any(self): return len(self.rx)
            def read(self,n): a=self.rx[:n]; del self.rx[:n]; return a
            def write(self,b): tx.append(bytes(b))
        uart=UART()
        def frame_boxes(_):
            clock[0]+=200
            assert clock[0]<100000
            age=clock[0]-windows[0]
            keydown[0]=1000<=age<=1800
            uart.rx.extend(packet(clock[0]//200,clock[0],camera='b'))
            return clock[0],[self.zone((1,.5,.32,.325)[stage[0]])],True
        def show(_,lines,b):
            screen.append(lines)
            if lines[0].startswith("DONE"): return
            i=int(lines[0][0])-1
            if i!=stage[0]:
                stage[0]=i; windows[0]=clock[0]
        r.now_ms=lambda:clock[0]
        r.YbUart=lambda baudrate:uart
        r.ControlLink=ControlLink; r.TelemetryDecoder=TelemetryDecoder
        r.time=types.SimpleNamespace()
        fakecam=type("Camera",(),{"__init__":lambda self,r:None,"frame_boxes":frame_boxes,"show":show})
        mods={"race_odom53":r,"ybUtils":types.ModuleType("ybUtils"),"ybUtils.YbKey":types.ModuleType("YbKey")}
        mods["ybUtils.YbKey"].YbKey=lambda:types.SimpleNamespace(is_pressed=lambda:keydown[0])
        with tempfile.TemporaryDirectory() as d, patch.dict(sys.modules,mods), patch.object(cal,"Camera",fakecam):
            # Terminate after DONE just as powering off would, without logging a false error.
            class PowerOff(BaseException): pass
            def stoploop(_): raise PowerOff
            r.time.sleep_ms=stoploop
            with self.assertRaises(PowerOff): cal.run(d)
            text=next(Path(d).glob("vision_zone_*.txt")).read_text()
            self.assertEqual(text.count("usable=1"),4)
            self.assertIn("REVIEW release_z_m=0.32",text)
            self.assertIn("DONE",screen[-1][0])
            self.assertTrue(tx and all(p[5]==ord("4") and p[8:10]==b"7b" for p in tx))

if __name__=="__main__": unittest.main()
