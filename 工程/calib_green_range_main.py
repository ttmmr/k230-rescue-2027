"""Stationary K230 SD entry. KEY labels a known axial distance, never starts motors."""
import gc
import math
import os
from calib_release_main import Camera, quantile, persist

CM = (30, 60, 90, 120, 150, 180)
EDGE_CM = 4.0
SAMPLE_MS = 5500
NAMES = ("width", "height", "ground")

def features(r, b):
    # Finite-box approximation for a vertical square whose face is toward the camera.
    # Optical depth -> horizontal forward depth depends on the vertical pixel offset.
    v = (b["cy"]-r.CAM_CY)/r.CAM_FY
    f = math.cos(r.CAM_PITCH_UP)-v*math.sin(r.CAM_PITCH_UP)
    dw = r.CAM_FX*EDGE_CM/b["w"]
    z_w = dw*f
    z_h = r.CAM_FY*EDGE_CM*f*f/b["h"]
    l_w = (r.CX-b["cx"])*dw/r.CAM_FX
    g = r.ground_xy(b)
    return z_w, z_h, None if g is None else 100*g[0], l_w

def overlap(a,b):
    w=max(0,min(a["x"]+a["w"],b["x"]+b["w"])-max(a["x"],b["x"]))
    h=max(0,min(a["y2"],b["y2"])-max(a["y"],b["y"]))
    return w*h/min(a["w"]*a["h"],b["w"]*b["h"])

def choose(r, items, lock):
    if not items: return None,"NO_GREEN"
    if lock is None:
        b=max(items,key=lambda x:x["y2"])
        if any(a is not b and b["y2"]-a["y2"]<=3 for a in items):
            return b,"AMBIGUOUS"
    else:
        near=[a for a in items if abs(a["cx"]-lock["cx"])<=max(5,lock["w"]*.45)
              and abs(a["y2"]-lock["y2"])<=max(5,lock["h"]*.40)
              and .65<=a["w"]/lock["w"]<=1.5 and .65<=a["h"]/lock["h"]<=1.5]
        if len(near)!=1: return None,"LOCK_LOST" if not near else "AMBIGUOUS"
        b=near[0]
    if (b["x"]<=1 or b["y"]<=1 or b["x"]+b["w"]>=r.DISPLAY_WIDTH-2 or
        b["y2"]>=r.DISPLAY_HEIGHT-2): return b,"CLIPPED"
    if b["w"]<4 or b["h"]<4: return b,"TOO_FEW_PIXELS"
    if any(a is not b and overlap(a,b)>.15 for a in items): return b,"OVERLAP"
    return b,"OK"

def med(xs):
    return quantile(xs,.5)

def reduce_window(rows,total):
    if len(rows)<8 or len(rows)<total*.65: return None,"FEW_STABLE_FRAMES"
    for i in (0,1):
        v=[a[i] for a in rows]
        if quantile(v,.9)-quantile(v,.1)>max(3,.25*med(v)):
            return None,"BOX_SIZE_UNSTABLE"
    # w,h,cx,y2, width estimate, height estimate, ground estimate, left estimate
    vals=[]
    for i in range(8):
        v=[a[i] for a in rows if a[i] is not None]
        vals.append(med(v) if len(v)>=.65*len(rows) else None)
    return vals,"OK"

def line(x,y):
    mx=sum(x)/len(x); my=sum(y)/len(y)
    den=sum((a-mx)**2 for a in x)
    if den<1e-6: return None
    k=sum((a-mx)*(b-my) for a,b in zip(x,y))/den
    return (k,my-k*mx) if k>0 else None

def compare(points):
    # Fit cm_from_mark = k * feature_cm + b. Hold out whole distances, not video frames.
    report=[]; candidates=[]
    for i,name in enumerate(NAMES):
        data=[(d,p[4+i]) for d,p in points if p[4+i] is not None]
        if len(data)<4:
            report.append(name+" INSUFFICIENT"); continue
        y=[v[0] for v in data]; x=[v[1] for v in data]
        fit=line(x,y); errors=[]; detail=[]
        if fit is not None:
            for j in range(len(y)):
                q=line(x[:j]+x[j+1:],y[:j]+y[j+1:])
                if q is None: break
                pred=q[0]*x[j]+q[1]
                errors.append(abs(pred-y[j]))
                detail.append("%d:%.1f"%(y[j],pred))
        if len(errors)!=len(y):
            report.append(name+" DEGENERATE"); continue
        mae=sum(errors)/len(y)
        report.append("%s k=%.6f b_cm=%.3f loo_mae_cm=%.2f loo_max_cm=%.2f heldout_actual:pred_cm=%s"%(
            name,fit[0],fit[1],mae,max(errors)," ".join(detail)))
        if len(data)==len(points):
            candidates.append((mae,name))
    if not candidates: return report+["NO COMPARABLE FIT"]
    best=min(candidates)
    return report+["LOWEST_LOO %s MAE %.1fcm (%d distances); check held-out errors before use"%(best[1],best[0],len(points))]

def fmt(x):
    return "" if x is None else "%.3f"%x

class StopLink:
    def __init__(self,r):
        self.r=r; self.link=None; self.last=None; self.bad=None; self.state="NO_RX"
        self.dec=r.TelemetryDecoder()
        try:
            self.link=r.ControlLink(r.YbUart(baudrate=9600))
            self.link.send(r.CMD_CAM_UP)
            self.stop()
        except Exception:
            self.link=None
    def stop(self):
        if self.link: self.link.drive(self.r.CMD_STOP,500)
    def poll(self,now):
        if self.link:
            buf=bytearray()
            while len(buf)<2048 and self.link.any():
                c=self.link.read(1)
                if not isinstance(c,(bytes,bytearray)) or not c: break
                buf.extend(c)
            for v in self.dec.feed(buf) if buf else ():
                self.last=now
                if v["motion"]!="4" or v["camera"]!="b" or max(abs(x) for x in v["dc"])>2:
                    self.bad=now
        if self.last is None: self.state="MANUAL_UP"
        elif now-self.last>600: self.state="RX_LOST"
        elif self.bad is not None and now-self.bad<600: self.state="WAIT_STOP_UP"
        else: self.state="STOP_UP"
        return self.state

class View(Camera):
    def draw(self, greens, selected, lines):
        r=self.r; osd=self.osd; osd.clear()
        for b in greens:
            osd.draw_rectangle(b["x"],b["y"],b["w"],b["h"],
                               color=(255,215,0) if b is selected else (0,190,255))
        if selected:
            x,y=selected["cx"],selected["cy"]
            osd.draw_line(x-4,y,x+4,y,color=(255,215,0))
            osd.draw_line(x,y-4,x,y+4,color=(255,215,0))
        for i,s in enumerate(lines): osd.draw_string_advanced(4,4+25*i,19,s,color=(255,255,255))
        r.Display.show_image(osd,0,0,r.Display.LAYER_OSD3)

def run(root="/sdcard"):
    import race_imu2 as r
    from ybUtils.YbKey import YbKey
    ids=os.listdir(root); n=1
    while ("green_range_%03d.csv"%n in ids or "green_range_%03d_fit.txt"%n in ids): n+=1
    base=root+"/green_range_%03d"%n; raw=base+".csv"; summary=base+"_fit.txt"
    persist(summary,"GREEN RANGE %03d race=%s size_cm=4 reference=manual_floor_marks nominal_zero=claw_tip_projection end=cube_front_face axial_cm camera=UP"%(
        n,r.RACE_BUILD))
    persist(raw,"stage_cm,attempt,ms,status,link,n_green,selected,assigned_cm,x,y,w,h,cx,cy,dx_right,dy_from_cal_cy,y2,conf,z_width_cm,z_height_cm,z_ground_cm,l_width_left_cm")
    link=None; cam=None
    try:
        link=StopLink(r); r._set_cam_pitch(False)
        key=YbKey(); cam=View(r)
        idx=attempt=0; points=[]; active=None; lock=None; rows=[]; total=0
        press=None; released=False; note="Show correct yellow box; hold KEY 1s"
        while idx<len(CM):
            link.stop()
            stamp,boxes,ok=cam.frame_boxes(); now=r.now_ms()
            mode=link.poll(now); stage=CM[idx]
            green=[b for b in boxes if b["role"]==r.ROLE_NORMAL]
            b,status=choose(r,green,lock)
            if not ok or now-stamp>r.SENSOR_STALE_MS: status="STALE_FRAME"
            if mode not in ("STOP_UP","MANUAL_UP"): status=mode
            down=key.is_pressed()
            if not down and press is None: released=True
            if down and released and press is None: press=now
            event=0
            if not down and press is not None:
                event=now-press; press=None
            if active is None and event>=2500:
                persist(summary,"SKIP %d cm"%stage); idx+=1; note="Skipped; remove tested cube"; continue
            if active is None and 0<event<2500:
                if status=="OK":
                    lock=b.copy(); active=now+800; rows=[]; total=0; attempt+=1
                    note="Sampling; do not move"
                else:
                    note="Cannot sample: "+status
                    persist(summary,"NO_CAPTURE %d cm reason=%s greens=%d link=%s"%(stage,status,len(green),mode))
            if active is not None and now>=active:
                if now-active<SAMPLE_MS:
                    total+=1
                    values=features(r,b) if b is not None else None
                    if status=="OK": rows.append((b["w"],b["h"],b["cx"],b["y2"])+values)
                    # Keep unmatched green boxes and failed frames for diagnosis; only OK locks have a label.
                    lines=[]
                    for a in green or (None,):
                        selected=a is not None and a is b
                        fields=[str(stage),str(attempt),str(now-active),status,mode,str(len(green)),
                                str(int(selected)),str(stage) if selected and status=="OK" else ""]
                        if a is not None:
                            fields += [str(a[k]) for k in ("x","y","w","h","cx","cy")]
                            fields += [str(a["cx"]-r.CX),fmt(a["cy"]-r.CAM_CY),str(a["y2"]),fmt(a["conf"])]
                            fields += [fmt(x) for x in features(r,a)]
                        else: fields+=[""]*14
                        lines.append(",".join(fields))
                    with open(raw,"a") as f: f.write("\n".join(lines)+"\n")
                else:
                    point,why=reduce_window(rows,total)
                    persist(summary,"END %d cm attempt=%d ok=%d/%d reason=%s"%(stage,attempt,len(rows),total,why))
                    if point is not None:
                        points.append((stage,point))
                        persist(summary,"MEDIAN cm=%d w,h,cx,y2,zw,zh,zground,lw=%s"%(
                            stage,",".join(fmt(x) for x in point)))
                        idx+=1; note="SAVED %dcm; remove that cube"%stage
                    else: note="RETRY %dcm: %s"%(stage,why)
                    active=None; lock=None; press=None; released=False; continue
            v=features(r,b) if b is not None else None
            est="No estimate" if v is None else ("W %.0f  H %.0f  Ground %s cm"%(v[0],v[1],fmt(v[2])))
            cam.draw(green,b,["%d/6  %d cm   %s"%(idx+1,stage,mode),
                              "%s   green=%d   %s"%(status,len(green),est),
                              note if active is None else "Collecting %d/%d ms"%(max(0,now-active),SAMPLE_MS),
                              "KEY 1s: measure   3s: skip   #%03d"%n])
            gc.collect()
        report=compare(points);persist(summary,"\n".join(report)+"\nDONE; no race parameters changed")
        cam.draw([],None,["DONE   green_range_%03d"%n,report[-1][:48],"Power off and return SD card"])
        while True: link.stop(); r.time.sleep_ms(200)
    except Exception as e:
        persist(summary,"ERROR "+str(e))
        if cam: cam.draw([],None,["ERROR: "+str(e)[:50]])
        raise
    finally:
        if link: link.stop()

if __name__=="__main__":
    run()
