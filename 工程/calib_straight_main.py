"""One powered straight run for an external ruler measurement (CanMV K230).

Install as /sdcard/main.py with rescue_link.py. Touch speed_cal_armed.flag
to authorize one run. It is consumed before motion, including on power loss.
"""
import os
import time
from rescue_link import ControlLink, TelemetryDecoder, delta

STOP, FWD = "4", "1"
SIGNS = (-1, 1, 1, 1)
CPR = 880
TARGET = 4244            # nominal counts over 1 m; NOT a measured distance
DRIVE_LIMIT = 1700       # ms, independent of all encoder assumptions
STALE = 180
TTL = 140
ARM = "speed_cal_armed.flag"


class Trial:
    def __init__(self):
        self.state = "WAIT"
        self.last = None
        self.last_ms = self.still_from = None
        self.reason = ""
        self.samples = []
        self.counts = (0, 0, 0, 0)
        self.first_move = self.last_move = None
        self.stop_from = self.go_from = self.quiet = None
        self.saw_drive = False
        self.clean_stop = False
        self.final_counts_valid = True
        self.brake_counts = None

    def brake(self, now, reason):
        if self.state in ("WAIT", "RUN"):
            if self.state == "RUN": self.brake_counts = self.counts
            self.reason, self.stop_from, self.state = reason, now, "BRAKE"
            self.quiet = None

    def deadline(self, now):
        if self.state == "WAIT" and now >= 60000:
            self.brake(now, "no_stationary_ready_link")
        elif self.state == "RUN":
            if now - self.last_ms >= STALE: self.brake(now, "telemetry_timeout")
            elif now - self.go_from >= DRIVE_LIMIT: self.brake(now, "time_limit")
        elif self.state == "BRAKE" and now - self.stop_from >= 1500:
            self.state = "DONE"

    def start(self, now):
        self.base = self.last["counters"]
        self.base_tick = self.last["tick"]
        self.base_angle = self.last["integral"]
        self.go_from, self.state = now, "RUN"

    def frame(self, r, now):
        elapsed_rx = now-self.last_ms if self.last_ms is not None else 0
        self.last, self.last_ms = r, now
        healthy = (r["flags"] & 3) == 3
        gap = r["reboot"] or r["dt_ms"] > STALE or elapsed_rx >= STALE
        stopped = max(abs(x) for x in r["dc"]) <= 1
        if self.state == "WAIT":
            if not healthy or gap or not stopped or r["motion"] != STOP or r["flags"] & 4:
                self.still_from = None
            elif self.still_from is None: self.still_from = now
            return
        if self.state not in ("RUN","BRAKE") or self.go_from is None: return
        if r["reboot"]:
            self.final_counts_valid = False
            self.brake(now, "stm32_restarted")
        if not self.final_counts_valid: return
        t = (r["tick"]-self.base_tick) & 0xffffffff
        self.counts = tuple(delta(x,b,16)*s for x,b,s in zip(r["counters"],self.base,SIGNS))
        yaw = delta(r["integral"],self.base_angle,32)/65500.0
        self.samples.append((t, r["motion"], r["flags"], r["ack"], r["gz"], yaw, self.counts))
        if not stopped:
            if self.first_move is None: self.first_move = max(0, t-r["dt_ms"])
            self.last_move = t
        if self.state == "BRAKE":
            if r["motion"] == STOP and stopped and not gap:
                if self.quiet is None: self.quiet = t
                if t-self.quiet >= 300:
                    self.clean_stop, self.state = True, "DONE"
            else: self.quiet = None
            return
        self.saw_drive = self.saw_drive or r["motion"] == FWD
        if not healthy or gap or (r["flags"] & 4): self.brake(now, "IMU_or_link")
        elif r["motion"] not in (FWD, STOP): self.brake(now, "unexpected_motion")
        elif (self.saw_drive and r["motion"] != FWD) or (t >= 250 and not self.saw_drive):
            self.brake(now, "drive_not_applied")
        elif abs(yaw)>12: self.brake(now, "heading_deviation")
        elif t >= 350 and (min(self.counts)<12 or min(self.counts)<max(self.counts)*0.55):
            self.brake(now, "encoder_disagreement_or_stall")
        elif sum(self.counts) >= 4*TARGET: self.brake(now, "nominal_distance")


def read_reports(link, decoder):
    data=bytearray()
    while len(data)<256 and link.any():
        b=link.read(1)
        if not b: break
        data.extend(b)
    return decoder.feed(data) if data else ()


def new_log(root):
    names=os.listdir(root)
    i=1
    while "speed_cal_%03d.txt"%i in names: i+=1
    path=root+"/speed_cal_%03d.txt"%i
    return path, open(path,"w")


def results(f, trial):
    f.write("stop_reason=%s stop_confirmed=%d drive_ack=%d\n" %
            (trial.reason, int(trial.clean_stop), int(trial.saw_drive)))
    if trial.final_counts_valid and trial.last_move is not None:
        duration=trial.last_move-trial.first_move
        mean=sum(trial.counts)/4.0
        f.write("normalized_counts=%s mean_counts=%.2f moving_ms=%d\n" %
                (str(trial.counts),mean,duration))
        metres_per_count=3.141592653589793*0.066/CPR
        f.write("nominal_encoder_distance_m=%.4f\n" % (mean*metres_per_count))
        if trial.brake_counts is not None:
            coast=mean-sum(trial.brake_counts)/4.0
            f.write("post_stop_request_mean_counts=%.2f nominal_coast_m=%.4f\n" %
                    (coast,coast*metres_per_count))
        if duration>0:
            f.write("mean_wheel_rpm_at_880=%.2f\n" % (mean*60000/(duration*CPR)))
        f.write("ruler_calibration_usable=%d\n" % int(trial.clean_stop and trial.saw_drive and
                duration>0 and mean>0 and trial.reason in ("nominal_distance","time_limit")))
        f.write("Use ruler distance D in metres: ground_mean_mps=D/(moving_ms/1000); metres_per_count=D/mean_counts.\n")
    f.write("stm_ms_from_start motion flags ack gyro_z yaw_deg cum1 cum2 cum3 cum4\n")
    for t,m,fl,ack,gz,yaw,c in trial.samples:
        f.write("%d %s %d %d %d %.2f %d %d %d %d\n" % ((t,m,fl,ack,gz,yaw)+c))
    f.flush()


def main(root="/sdcard"):
    from ybUtils.YbUart import YbUart
    from ybUtils.YbRGB import YbRGB
    link=ControlLink(YbUart(baudrate=9600))
    led=None; f=None
    tr=Trial()
    try:
        link.drive(STOP,TTL)
        led=YbRGB()
        led.show_rgb((16,0,0))
        if ARM not in os.listdir(root):
            print("Speed test disarmed; staying stopped.")
            return
        path,f=new_log(root)
        f.write("one metre ruler test; V2 motion=1; CPR=880 nominal; nominal_target=4244; time_limit_ms=1700\n")
        f.flush()
        # Consume the one-shot request before the countdown. Slow SD writes
        # must never delay a motion heartbeat or age the launch baseline.
        os.remove(root+"/"+ARM)
        if hasattr(os,"sync"): os.sync()
        dec=TelemetryDecoder()
        ref=time.ticks_ms()
        now_ms=lambda:time.ticks_diff(time.ticks_ms(),ref)
        last_send=-1000
        prev=(None,None)
        while tr.state!="DONE":
            now=now_ms()
            tr.deadline(now)
            if tr.state=="DONE": break
            if tr.state=="BRAKE" and prev[0]=="RUN": link.drive(STOP,TTL)
            for r in read_reports(link,dec): tr.frame(r,now_ms())
            now=now_ms()
            tr.deadline(now)
            if tr.state=="WAIT" and tr.still_from is not None:
                if now-tr.last_ms>=STALE: tr.still_from=None
                elif now-tr.still_from>=5000:
                    tr.start(now)
            motion=FWD if tr.state=="RUN" else STOP
            lamp=(tr.state,tr.still_from is not None if tr.state=="WAIT" else False)
            if lamp!=prev or now-last_send>=40:
                link.drive(motion,TTL)
                last_send=now
            if lamp!=prev:
                led.show_rgb((22,12,0) if lamp==("WAIT",True) else
                             (0,20,0) if tr.state=="RUN" else (12,0,0))
                prev=lamp
            time.sleep_ms(5)
        link.drive(STOP,TTL)
        if tr.go_from is not None:
            f.write("baseline_tick=%d raw_counters=%s\n" % (tr.base_tick,str(tr.base)))
        results(f,tr)
        f.close()
        f=None
        if hasattr(os,"sync"): os.sync()
        led.show_rgb((0,0,24) if tr.clean_stop and tr.reason=="nominal_distance" else (24,0,0))
        print(path,tr.reason)
    except Exception as exc:
        link.drive(STOP,TTL)
        if f is not None:
            f.write("exception=%s\n"%str(exc))
            results(f,tr)
        if led is not None: led.show_rgb((24,0,0))
        raise
    finally:
        try:
            for _ in range(3):
                link.drive(STOP,TTL)
                time.sleep_ms(20)
        finally:
            if f is not None: f.close()
            if hasattr(os,"sync"): os.sync()

if __name__=="__main__":
    main()
