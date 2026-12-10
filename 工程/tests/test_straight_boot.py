"""Replay the actual SD entry with a simulated board clock, UART and LEDs."""
import io
import struct
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import calib_straight_main as entry
from rescue_link import crc16


class Board:
    def __init__(self, scenario):
        self.scenario = scenario
        self.ms = self.seq = self.ack = self.deadline = 0
        self.tx, self.rx, self.lamps = [], bytearray(), []
        self.c = [2, 65530, 65530, 65530]  # force wrap on all four channels
        self.motion, self.go, self.coast = "4", None, 0
        self.integral = 0

    def ticks_ms(self): return self.ms
    def ticks_diff(self, a,b): return a-b
    def any(self): return bool(self.rx)
    def read(self,n):
        b=self.rx[:n]; del self.rx[:n]; return b
    def show_rgb(self,rgb): self.lamps.append(rgb)

    def write(self,b):
        assert len(b)==12 and crc16(b[:10])==int.from_bytes(b[10:],"little")
        self.ack=b[4]; new=chr(b[5]); ttl=int.from_bytes(b[6:8],"little")
        self.deadline=self.ms+ttl
        if new=="1" and self.go is None: self.go=self.ms
        if new=="4" and self.motion=="1": self.coast=2
        self.motion=new; self.tx.append((self.ms,new))

    def sleep_ms(self,n):
        for _ in range(n):
            self.ms+=1
            if self.ms%50: continue
            self.seq+=1
            age=self.ms-self.go if self.go is not None else -1
            run=self.motion=="1" and self.ms<self.deadline
            step=(70 if self.scenario=="slow" else 150) if run else (25 if self.coast else 0)
            if not run and self.coast: self.coast-=1
            for i,s in enumerate(entry.SIGNS):
                self.c[i]=(self.c[i]+(0 if i==3 and self.scenario=="bad_wheel" else s*step))&65535
            if self.scenario=="silence" and age>=200: continue
            flags=3 if self.ms>=1200 else 2
            if self.scenario=="no_imu" or (self.scenario=="imu_loss" and age>=300):flags=2
            if self.scenario=="turn" and age>=250:self.integral=20*65500
            reboot=self.scenario=="restart" and age>=300
            frame=b"\xa5\x5a\x02\x20"+struct.pack("<HBBIhHHHHIBBBB", self.seq,flags,self.ack,
                   (age-300 if reboot else self.ms),0,*self.c,self.integral,ord("1" if run else "4"),55,98,0)
            self.rx.extend(frame+struct.pack("<H",crc16(frame)))


class BootTests(unittest.TestCase):
    def run_mode(self, scenario, root):
        b=Board(scenario)
        mods={k:types.ModuleType(k) for k in ("ybUtils","ybUtils.YbUart","ybUtils.YbRGB")}
        mods["ybUtils.YbUart"].YbUart=lambda baudrate:b
        mods["ybUtils.YbRGB"].YbRGB=lambda:b
        with patch.dict(sys.modules,mods), patch.object(entry,"time",b), patch("sys.stdout",new=io.StringIO()):
            entry.main(str(root))
        self.assertEqual(b.tx[-1][1],"4")
        return b

    def test_complete_run_and_disarmed_reboot(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d); (p/entry.ARM).touch()
            b=self.run_mode("normal",p)
            self.assertGreaterEqual(b.go,6200)
            log=(p/"speed_cal_001.txt").read_text()
            self.assertIn("stop_reason=nominal_distance stop_confirmed=1 drive_ack=1",log)
            self.assertIn("post_stop_request_mean_counts=50.00",log)
            self.assertIn("ruler_calibration_usable=1",log)
            self.assertFalse((p/entry.ARM).exists())
            self.assertIsNone(self.run_mode("normal",p).go)
            self.assertFalse((p/"speed_cal_002.txt").exists())

    def test_faults_and_independent_time_limit(self):
        for scenario,reason in [("no_imu","no_stationary_ready_link"),("slow","time_limit"),
                ("silence","telemetry_timeout"),("imu_loss","IMU_or_link"),
                ("restart","stm32_restarted"),("bad_wheel","encoder_disagreement_or_stall"),
                ("turn","heading_deviation")]:
            with self.subTest(scenario=scenario), tempfile.TemporaryDirectory() as d:
                p=Path(d); (p/entry.ARM).touch()
                b=self.run_mode(scenario,p)
                self.assertIn("stop_reason="+reason+" ",(p/"speed_cal_001.txt").read_text())
                if scenario=="no_imu": self.assertIsNone(b.go); continue
                cut=next(t for t,m in b.tx if t>b.go and m=="4")
                self.assertLessEqual(cut-b.go,1705)
                self.assertFalse(any(m=="1" for t,m in b.tx if t>=cut))

if __name__=="__main__":
    unittest.main()
