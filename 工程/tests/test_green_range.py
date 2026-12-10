import csv
import math
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import patch

from test_v2 import env, box, packet
import calib_green_range_main as c

class Tests(unittest.TestCase):
    def setUp(self):
        self.r=types.SimpleNamespace(**env()[0])

    def cube(self,z):
        r=self.r; z=float(z)/100; cs=math.cos(r.CAM_PITCH_UP); sn=math.sin(r.CAM_PITCH_UP)
        d=z*cs+r.CAM_H_M*sn
        y=round(r.CAM_CY-r.CAM_FY*(z*sn-r.CAM_H_M*cs)/d)
        w=round(r.CAM_FX*.04/d); h=round(r.CAM_FY*.04*z/(d*d))
        return box(r.ROLE_NORMAL,round(r.CX-w/2),y-h,w,h)

    def test_lock_rejects_reassignment_and_partial_box(self):
        a,b=self.cube(30),self.cube(60)
        self.assertIs(c.choose(self.r,[b,a],None)[0],a)
        self.assertEqual(c.choose(self.r,[b],a)[1],"LOCK_LOST")
        self.assertEqual(c.choose(self.r,[dict(a,x=0)],None)[1],"CLIPPED")
        self.assertEqual(c.choose(self.r,[a,dict(a,cx=a["cx"]+1)],None)[1],"AMBIGUOUS")
        self.assertEqual(c.choose(self.r,[a,dict(a,y2=a["y2"]-4)],None)[1],"OVERLAP")

    def test_fit_holds_out_distances_and_handles_bad_data(self):
        points=[(d,[1,1,1,1,d*.92+7,d*.83+2,d**.9,1]) for d in c.CM]
        result=c.compare(points)
        self.assertIn("loo_mae_cm=0.00",result[0]);self.assertIn("180:180.0",result[0])
        self.assertEqual(c.compare([])[-1],"NO COMPARABLE FIT")
        self.assertEqual(c.reduce_window([(1,)*8]*7,30)[1],"FEW_STABLE_FRAMES")
        self.assertEqual(c.reduce_window([(5,)*8,(20,)*8]*6,12)[1],"BOX_SIZE_UNSTABLE")

    def test_six_marks_with_and_without_uart(self):
        for online in (False,True):
            r=self.r; state=dict(ms=0,stage=0,start=0,key=False);tx=[]; screen=[]
            class UART:
                def __init__(s): s.rx=bytearray()
                def write(s,b): tx.append(bytes(b))
                def any(s):return len(s.rx)
                def read(s,n): q=s.rx[:n];del s.rx[:n];return q
            uart=UART()
            def frame(_):
                state["ms"]+=200;ms=state["ms"]; self.assertLess(ms,95000)
                state["key"]=600<=ms-state["start"]<=1500
                if online: uart.rx.extend(packet(ms//200,ms))
                cubes=[self.cube(d) for d in c.CM[state["stage"]:]]
                # Slightly stagger the farthest cube so both far faces are fully visible.
                cubes[-1]["x"]+=9;cubes[-1]["cx"]+=9
                return ms,cubes,True
            def show(_,greens,b,lines):
                screen.append(lines)
                if lines[0].startswith(("DONE","ERROR")):return
                stage=int(lines[0][0])-1
                if state["stage"]!=stage:state.update(stage=stage,start=state["ms"],key=False)
            class Off(BaseException):pass
            def off(ms): raise Off
            r.time=types.SimpleNamespace(sleep_ms=off);r.now_ms=lambda:state["ms"]
            r.YbUart=lambda baudrate:uart
            mods={"race_imu2":r,"ybUtils.YbKey":types.ModuleType("YbKey"),"ybUtils":types.ModuleType("ybUtils")}
            mods["ybUtils.YbKey"].YbKey=lambda:types.SimpleNamespace(is_pressed=lambda:state["key"])
            camera=type("C",(),dict(__init__=lambda *a:None,frame_boxes=frame,draw=show))
            with tempfile.TemporaryDirectory() as d,patch.dict(sys.modules,mods),patch.object(c,"View",camera):
                with self.assertRaises(Off): c.run(d)
                text=next(Path(d).glob("*fit.txt")).read_text()
                self.assertEqual(text.count("reason=OK"),6)
                self.assertIn("LOWEST_LOO",text);self.assertIn("DONE",screen[-1][0])
                with next(Path(d).glob("*.csv")).open() as f: rows=list(csv.DictReader(f))
                self.assertTrue(all(None not in row for row in rows))
                self.assertEqual({int(a["assigned_cm"]) for a in rows if a["assigned_cm"]},set(c.CM))
                self.assertTrue(any(a["assigned_cm"]=="" and a["n_green"]=="6" for a in rows))
                self.assertEqual({a["link"] for a in rows},{"STOP_UP" if online else "MANUAL_UP"})
                self.assertTrue(tx and all(b[5:6]==b"4" and b[8:10]==b"7b" for b in tx))

if __name__=="__main__": unittest.main()
