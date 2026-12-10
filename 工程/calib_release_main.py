"""K230 SD entry for stationary release-position calibration. No mission loop."""
import os
import gc
import sys

STAGES = ("100 CM", "50 CM", "RELEASE A", "RELEASE B")
DURATION = 6500


def quantile(values, q):
    a = sorted(values)
    k = (len(a)-1)*q
    i = int(k)
    return a[i] + (a[min(i+1, len(a)-1)]-a[i])*(k-i)


class Still:
    def __init__(self):
        self.since = self.last = None

    def update(self, rows, now):
        for r in rows:
            valid = ((r["flags"] & 7) == 3 and r["motion"] == "4" and r["camera"] == "b"
                     and r["claw"] == "7" and not r["reboot"] and 0 < r["dt_ms"] <= 350
                     and max(abs(v) for v in r["dc"]) <= 2 and abs(r["gz"]) < 200)
            if not valid or self.last is None or now-self.last > 350: self.since = None
            if valid and self.since is None: self.since = now
            self.last = now
        return self.since is not None and now-self.since >= 500 and now-self.last <= 350


class Track:
    zone_history = None


def observe(r, track, boxes, t, ready, fresh):
    targets=[b for b in boxes if b["role"]==r.OWN_ZONE_ROLE]
    best=r.pick_zone(targets,r.OWN_ZONE_ROLE)
    raw=best if best else (max(targets,key=lambda b:b["conf"]) if targets else None)
    if not ready or not fresh:
        track.zone_history=None
        return ("WAIT LINK/STILL" if not ready else "STALE FRAME"), raw, None
    stable=r.Mission.stable_zone(track,targets,t)
    if not raw: return "NO BLUE BOX",None,None
    if best is None: return "BOX SHAPE",raw,None
    point=r.ground_xy_uv(r.zone_sub_cx(best,r.ROLE_NORMAL), best["y2"])
    if point is None: return "NO PROJECTION",best,None
    if stable is None: return "STABILIZING",best,point
    if sum(1 for b in targets if r.zone_box_ok(b))!=1: return "MULTIPLE BOXES",best,point
    if (best["x"]<=2 or best["x"]+best["w"]>=r.DISPLAY_WIDTH-2 or
            best["y"]<=2 or best["y2"]>=r.DISPLAY_HEIGHT-2): return "BOX CLIPPED",best,point
    if abs(point[1])>r.ZONE_ALIGN_TOL: return "ALIGN LEFT HALF",best,point
    return "OK",best,point


def stats(rows):
    ok=[a[2][0] for a in rows if a[1]=="OK"]
    if not ok: return False, None, None, "no_valid_samples"
    z=quantile(ok,.5)
    spread=quantile(ok,.9)-quantile(ok,.1)
    if len(ok)<12 or len(ok)<.75*len(rows): return False,z,spread,"low_detection_rate"
    if spread>max(.025,.07*z): return False,z,spread,"unstable_z"
    return True,z,spread,"ok"


def persist(path, text):
    with open(path,"a") as f: f.write(text+"\n")
    if hasattr(os,"sync"): os.sync()


def save_window(path,stage,rows):
    valid,z,spread,why=stats(rows)
    out=["BEGIN %s"%STAGES[stage],"ms status z_m l_m x y w h y2 confidence"]
    for t,status,pt,b in rows:
        xy="NA NA" if pt is None else "%.4f %.4f"%pt
        bbox="NA NA NA NA NA NA" if b is None else "%d %d %d %d %d %.3f"%(
            b["x"],b["y"],b["w"],b["h"],b["y2"],b["conf"])
        out.append("%d %s %s %s"%(t,status.replace(" ","_"),xy,bbox))
    def fmt(x): return "NA" if x is None else "%.4f"%x
    ref=(1.0,.5,None,None)[stage]
    out.append("END %s usable=%d ok=%d/%d median_z_m=%s p90_minus_p10_m=%s reference_error_m=%s reason=%s"%(
        STAGES[stage],valid,sum(a[1]=="OK" for a in rows),len(rows),fmt(z),fmt(spread),
        fmt(z-ref if z is not None and ref is not None else None),why))
    persist(path,"\n".join(out))
    return valid,z,why


def release_summary(zs, limit):
    a,b=zs[2:]
    if a is None or b is None: return "NO CANDIDATE: missing release sample"
    if abs(a-b)>.03: return "NO CANDIDATE: repeat differs >3cm"
    if not all(.08<=z<limit for z in (a,b)): return "NO CANDIDATE: outside mission range"
    return "REVIEW release_z_m=%.4f repeat_diff_m=%.4f"%((a+b)*.5,abs(a-b))


def link_rows(link,decoder):
    buf=bytearray()
    while len(buf)<2048 and link.any():
        data=link.read(1)
        if not data: break
        buf.extend(data)
    return decoder.feed(buf) if buf else ()


class Camera:
    def __init__(self,r):
        self.r=r
        cfg=r.read_deploy_config(r.config_path)
        self.labels=cfg["categories"]
        self.roles,_=r.build_role_of(self.labels,cfg)
        r.ROLE_CONF.update(cfg.get("role_confidence",{}))
        self.size=cfg["img_size"]
        self.frame=[r.OUT_RGB888P_WIDTH,r.OUT_RGB888P_HEIGH]
        self.kind=cfg["model_type"]
        self.nc=cfg["num_classes"]
        self.nms=cfg.get("nms_threshold",.45)
        self.option=cfg.get("nms_option",False)
        self.anchors=[]
        if self.kind=="AnchorBaseDet":
            for group in cfg["anchors"]: self.anchors+=list(group)
        w,h=self.frame
        tw,th=self.size
        ratio=min(tw/w,th/h)
        dx=(tw-int(ratio*w))/2
        dy=(th-int(ratio*h))/2
        self.kpu=r.nn.kpu()
        self.kpu.load_kmodel(r.root_path+cfg["kmodel_path"])
        self.ai=r.nn.ai2d()
        self.ai.set_dtype(r.nn.ai2d_format.NCHW_FMT,r.nn.ai2d_format.NCHW_FMT,r.np.uint8,r.np.uint8)
        self.ai.set_pad_param(True,[0,0,0,0,int(round(dy-.1)),int(round(dy+.1)),
                                   int(round(dx-.1)),int(round(dx+.1))],0,[114,114,114])
        self.ai.set_resize_param(True,r.nn.interp_method.tf_bilinear,r.nn.interp_mode.half_pixel)
        self.builder=self.ai.build([1,3,h,w],[1,3,th,tw])
        self.out=r.nn.from_numpy(r.np.ones((1,3,th,tw),dtype=r.np.uint8))
        self.sensor=r.Sensor()
        self.sensor.reset()
        self.sensor.set_hmirror(False)
        self.sensor.set_vflip(False)
        self.sensor.set_framesize(width=r.DISPLAY_WIDTH,height=r.DISPLAY_HEIGHT)
        self.sensor.set_pixformat(r.PIXEL_FORMAT_YUV_SEMIPLANAR_420)
        self.sensor.set_framesize(width=w,height=h,chn=r.CAM_CHN_ID_2)
        self.sensor.set_pixformat(r.PIXEL_FORMAT_RGB_888_PLANAR,chn=r.CAM_CHN_ID_2)
        bind=self.sensor.bind_info(x=0,y=0,chn=r.CAM_CHN_ID_0)
        r.Display.bind_layer(**bind,layer=r.Display.LAYER_VIDEO1)
        r.Display.init(r.Display.ST7701,to_ide=True)
        self.osd=r.image.Image(r.DISPLAY_WIDTH,r.DISPLAY_HEIGHT,r.image.ARGB8888)
        r.MediaManager.init()
        self.sensor.run()

    def frame_boxes(self):
        r=self.r
        img=self.sensor.snapshot(chn=r.CAM_CHN_ID_2)
        stamp=r.now_ms()
        if img.format()!=r.image.RGBP888: return stamp,[],False
        arr=img.to_numpy_ref()
        tensor=r.nn.from_numpy(arr)
        self.builder.run(tensor,self.out)
        self.kpu.set_input_tensor(0,self.out)
        self.kpu.run()
        raw=r.post_process(self.kpu,self.kind,self.size,self.frame,[8,16,32],self.nc,
                           min(r.ROLE_CONF.values()),self.nms,self.anchors,self.option)
        return stamp,r.to_display_boxes(raw,self.labels,self.roles),True

    def show(self,lines,box):
        r=self.r
        self.osd.clear()
        if box:
            self.osd.draw_rectangle(box["x"],box["y"],box["w"],box["h"],color=(255,220,0))
            x=int(r.zone_sub_cx(box,r.ROLE_NORMAL))
            self.osd.draw_line(x,box["y"],x,box["y2"],color=(0,255,0))
        self.osd.draw_line(r.CX,150,r.CX,310,color=(255,255,255))
        for i,line in enumerate(lines):
            self.osd.draw_string_advanced(5,5+29*i,22,line,color=(255,255,255))
        r.Display.show_image(self.osd,0,0,r.Display.LAYER_OSD3)


def run(root="/sdcard"):
    # Importing this backed-up race program loads the exact projection and
    # detection filters. Its guarded detection() entry is never called.
    import race_odom53 as r
    from ybUtils.YbKey import YbKey
    files=os.listdir(root)
    i=1
    while "vision_zone_%03d.txt"%i in files: i+=1
    name="vision_zone_%03d.txt"%i
    path=root+"/"+name
    persist(path,"release calibration; race=%s team=%s target=material_left camera=up\n"%(
        r.RACE_BUILD,r.OWN_COLOR))
    link=None
    cam=None
    try:
        link=r.ControlLink(r.YbUart(baudrate=9600))
        link.send(r.CMD_CAM_UP)
        link.drive(r.CMD_STOP,500)
        r._set_cam_pitch(False)
        key=YbKey()
        cam=Camera(r)
        dec=r.TelemetryDecoder()
        still=Still()
        track=Track()
        stage=0; pressed=None; released=False; started=None; rows=[]; zs=[None]*4
        note="Hold KEY ~1s, release to sample"
        while True:
            link.drive(r.CMD_STOP,500)
            stamp,boxes,ok_frame=cam.frame_boxes()
            reports=link_rows(link,dec)
            now=r.now_ms()
            ready=still.update(reports,now)
            status,b,pt=observe(r,track,boxes,now,ready,ok_frame and now-stamp<=r.SENSOR_STALE_MS)
            down=key.is_pressed()
            if not down and pressed is None: released=True
            if released and down and pressed is None: pressed=now
            if released and not down and pressed is not None:
                held=now-pressed; pressed=None
                if started is None:
                    if held>=2300:
                        persist(path,"SKIP "+STAGES[stage]); stage+=1; note="Skipped previous point"
                    else:
                        started=now+1000; rows=[]; track.zone_history=None
                        note="Hands clear; keep still"
            if started is not None and now>=started:
                if now-started<DURATION and len(rows)<180:
                    rows.append((now-started,status,pt,b))
                else:
                    good,z,why=save_window(path,stage,rows)
                    if good:
                        zs[stage]=z; stage+=1; note="Saved. Move to next position"
                    else: note="Retry: "+why+" / hold 3s to skip"
                    started=None
            if stage==len(STAGES):
                result=release_summary(zs,r.ZONE_APPROACH_STOP_Z)
                persist(path,result+"\nDONE; no mission settings changed")
                cam.show(["DONE - saved "+name,result[:50],"Power off and return SD card"],None)
                # Keep the final LCD result visible until power-off.
                while True:
                    link.drive(r.CMD_STOP,500); r.time.sleep_ms(200)
            measure="z=--  l=--" if pt is None else "z=%.3fm   l=%+.3fm"%pt
            hint=note if started is None else "Sampling %d/%d ms"%(max(0,now-started),DURATION)
            cam.show(["%d/4  %s    %s"%(stage+1,STAGES[stage],name),
                      status+"    "+measure,hint,
                      "KEY ~1s capture | 3s skip"],b)
            gc.collect()
    except Exception as e:
        persist(path,"ERROR "+str(e))
        if cam:
            cam.show(["ERROR - see "+name,str(e)[:48]],None)
        raise
    finally:
        if link: link.drive(r.CMD_STOP,500)


if __name__=="__main__":
    run()
