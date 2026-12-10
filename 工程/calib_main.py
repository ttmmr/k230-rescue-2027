# ================== 多物块 Z 距离标定脚本（自包含，不依赖 main.py）==================
# 用法：本地保留 main.py（比赛任务）不动；写 TF 卡时，把本文件重命名为 main.py
#       放到 sdcard 目录，上电即跑标定。标定完把任务 main.py 拷回 TF 卡即可恢复比赛。
# 车不动，按 CALIB_OBJECTS 顺序（橙→绿→蓝→黑）逐个物块，各依次放 30/90/150/180 cm，
# 每个位置摆位 GAP_SECONDS 后连续采样 SAMPLE_SECONDS，落盘日志 /sdcard/calib_z.txt。
# 每行：dist_cm,true_z | t,cx,cy,x,y,w,h,area,z,l,z_w,z_h,conf
#   z=ground_xy 前向(m,已乘 Z_SCALE)  l=左向(m)  z_w/z_h=用已知尺寸反推距离(m,交叉校验焦距)
import sys
import gc
import time
import math
import struct
import ujson
import aicube
import nncase_runtime as nn
import ulab.numpy as np
import image
from media.sensor import *
from media.display import *
from media.media import *


# ---------- 标定任务配置 ----------
DISTANCES_CM = [30, 90, 150, 180]
SAMPLE_SECONDS = 30
GAP_SECONDS = 8
LOG_FILE = "/sdcard/calib_z.txt"

# ---------- 显示 / AI 分辨率（与 main.py 一致） ----------
display_mode = "lcd"
DISPLAY_WIDTH = 640
DISPLAY_HEIGHT = 480
OUT_RGB888P_WIDTH = 1088
OUT_RGB888P_HEIGH = 720
CX = DISPLAY_WIDTH // 2
root_path = "/sdcard/mp_deployment_source/"
config_path = root_path + "deploy_config.json"

# ---------- 相机标定（与 main.py 一致） ----------
CAM_FX = 288.0
CAM_FY = CAM_FX * (DISPLAY_HEIGHT / OUT_RGB888P_HEIGH) / (DISPLAY_WIDTH / OUT_RGB888P_WIDTH)
CAM_H_M = 0.180
CAM_PITCH = -0.2459
CAM_CY = -11.33
CAM_X = 0.010
Z_SCALE = 1.0

# ---------- 角色定义（与 main.py 一致） ----------
ROLE_NORMAL = "normal"
ROLE_CORE = "core"
ROLE_CASUALTY = "casualty"
ROLE_DANGER = "danger"
ROLE_SAFE_BLUE = "safe_blue"
ROLE_SAFE_RED = "safe_red"
ROLE_IGNORE = "ignore"

DEFAULT_ROLE_LABELS = {
    ROLE_NORMAL: "green_cube",
    ROLE_CORE: "black_pyramid",
    ROLE_CASUALTY: "orange_cuboid",
    ROLE_DANGER: "blue_cube",
    ROLE_SAFE_BLUE: "blue_safe_zone",
    ROLE_SAFE_RED: "red_safe_zone",
}
DEFAULT_IGNORE_LABELS = ["black_strip"]

ROLE_COLORS = {
    ROLE_NORMAL: (0, 255, 0),
    ROLE_CORE: (0, 0, 0),
    ROLE_CASUALTY: (255, 140, 0),
    ROLE_DANGER: (0, 200, 255),
    ROLE_SAFE_BLUE: (80, 80, 255),
    ROLE_SAFE_RED: (255, 60, 60),
}

# ---------- 标定物块序列（按现场摆放顺序：橙 → 绿 → 蓝 → 黑） ----------
# w_m/h_m = 朝车方向宽度 / 垂直高度（m），仅用于 z_w/z_h 交叉校验（非核心测距）。
# 橙长方体 80x40x40（80 面朝车）；绿/蓝立方 40mm；黑三棱锥底面 40mm。实物不同改这里。
CALIB_OBJECTS = [
    {"name": "orange", "role": ROLE_CASUALTY, "w_m": 0.080, "h_m": 0.040},
    {"name": "green",  "role": ROLE_NORMAL,   "w_m": 0.040, "h_m": 0.040},
    {"name": "blue",   "role": ROLE_DANGER,   "w_m": 0.040, "h_m": 0.040},
    {"name": "black",  "role": ROLE_CORE,     "w_m": 0.040, "h_m": 0.040},
]

MODEL_TYPE_RAW3 = "RawDet3"
CLS_MARGIN = 0.1


def now_ms():
    try:
        return time.time_ns() // 1000000
    except Exception:
        pass
    try:
        return time.ticks_ms()
    except Exception:
        pass
    try:
        return int(time.time() * 1000)
    except Exception:
        return 0


def log(s):
    try:
        with open(LOG_FILE, "a") as f:
            f.write(s + "\n")
    except Exception:
        pass
    print(s)


def mean(xs):
    return sum(xs) / len(xs) if xs else 0.0


def std(xs):
    if len(xs) < 2:
        return 0.0
    m = mean(xs)
    return math.sqrt(sum((x - m) * (x - m) for x in xs) / (len(xs) - 1))


def read_deploy_config(path):
    try:
        with open(path, 'r') as f:
            return ujson.load(f)
    except Exception as e:
        print("JSON 解析错误:", e)
        return {}


def build_role_of(labels, conf):
    label_to_role = {}
    role_labels = DEFAULT_ROLE_LABELS.copy()
    ignore_labels = list(DEFAULT_IGNORE_LABELS)

    cm = conf.get("class_roles")
    if isinstance(cm, dict):
        for role in DEFAULT_ROLE_LABELS:
            v = cm.get(role)
            if isinstance(v, str):
                role_labels[role] = v
        ig = cm.get("ignore")
        if isinstance(ig, list):
            ignore_labels = ig

    for role in role_labels:
        name = role_labels[role]
        if name in labels:
            label_to_role[name] = role
    for name in labels:
        if name not in label_to_role:
            label_to_role[name] = ROLE_IGNORE
    for name in ignore_labels:
        if name in labels:
            label_to_role[name] = ROLE_IGNORE
    return label_to_role, role_labels


def _head_floats(t, channels, h, w):
    n = channels * h * w
    try:
        return struct.unpack("<%df" % n, t.tobytes())
    except Exception:
        pass
    out = [0.0] * n
    for c in range(channels):
        base_c = c * h * w
        for y in range(h):
            row = t[0, c, y]
            base = base_c + y * w
            for x in range(w):
                out[base + x] = row[x]
    return out


def _sigmoid(x):
    if x >= 0.0:
        return 1.0 / (1.0 + math.exp(-x))
    z = math.exp(x)
    return z / (1.0 + z)


def _iou(a, b):
    iw = min(a[4], b[4]) - max(a[2], b[2])
    ih = min(a[5], b[5]) - max(a[3], b[3])
    if iw <= 0 or ih <= 0:
        return 0.0
    inter = iw * ih
    union = (a[4] - a[2]) * (a[5] - a[3]) + (b[4] - b[2]) * (b[5] - b[3]) - inter
    return inter / union if union > 0 else 0.0


def _nms(cands, thresh):
    if not cands:
        return []
    cands.sort(key=lambda c: -c[1])
    keep = []
    for c in cands:
        dup = False
        for k in keep:
            if _iou(c, k) > thresh:
                dup = True
                break
        if not dup:
            keep.append(c)
    return keep


def decode_raw_heads(heads, kmodel_frame_size, frame_size, num_classes,
                     conf_thresh, nms_thresh):
    tw, th = kmodel_frame_size
    ow, oh = frame_size

    ratiow, ratioh = tw / ow, th / oh
    ratio = min(ratiow, ratioh)
    new_w, new_h = int(ratio * ow), int(ratio * oh)
    dw, dh = (tw - new_w) / 2, (th - new_h) / 2
    top = int(round(dh - 0.1))
    left = int(round(dw - 0.1))
    kx = ow / new_w
    ky = oh / new_h

    cands = []
    for hi in range(len(heads)):
        ltrb, cls, h, w = heads[hi]
        stride = tw / w
        hw = h * w
        for gy in range(h):
            ay = (gy + 0.5) * stride
            row = gy * w
            for gx in range(w):
                i = row + gx
                best = cls[i]
                cid = 0
                for c in range(1, num_classes):
                    v = cls[i + c * hw]
                    if v > best:
                        best = v
                        cid = c
                score = best
                if score < conf_thresh:
                    continue
                second = -1e30
                for c in range(num_classes):
                    if c == cid:
                        continue
                    v = cls[i + c * hw]
                    if v > second:
                        second = v
                if best - second < CLS_MARGIN:
                    continue
                ax = (gx + 0.5) * stride
                x1 = (ax - ltrb[i] * stride - left) * kx
                y1 = (ay - ltrb[i + hw] * stride - top) * ky
                x2 = (ax + ltrb[i + 2 * hw] * stride - left) * kx
                y2 = (ay + ltrb[i + 3 * hw] * stride - top) * ky
                if x2 <= 0 or y2 <= 0 or x1 >= ow or y1 >= oh:
                    continue
                if x1 < 0:
                    x1 = 0.0
                if y1 < 0:
                    y1 = 0.0
                if x2 > ow:
                    x2 = float(ow)
                if y2 > oh:
                    y2 = float(oh)
                if x2 - x1 < 2.0 or y2 - y1 < 2.0:
                    continue
                cands.append([cid, score, x1, y1, x2, y2])
    return _nms(cands, nms_thresh)


def post_process(kpu, model_type, kmodel_frame_size, frame_size, strides,
                 num_classes, conf_thresh, nms_thresh, anchors, nms_option):
    if model_type == MODEL_TYPE_RAW3:
        outs = []
        for i in range(kpu.outputs_size()):
            t = kpu.get_output_tensor(i)
            nt = t.to_numpy()
            shp = nt.shape
            if len(shp) == 4:
                ch, h, w = int(shp[1]), int(shp[2]), int(shp[3])
            else:
                ch, h, w = int(shp[0]), int(shp[1]), int(shp[2])
            outs.append((_head_floats(nt, ch, h, w), h, w))
            del nt, t
        gc.collect()
        heads = []
        for j in range(0, len(outs), 2):
            ltrb_flat, h, w = outs[j]
            cls_flat, _, _ = outs[j + 1]
            heads.append((ltrb_flat, cls_flat, h, w))
        return decode_raw_heads(heads, kmodel_frame_size, frame_size,
                                num_classes, conf_thresh, nms_thresh)

    results = []
    for i in range(kpu.outputs_size()):
        out = kpu.get_output_tensor(i)
        results.append(out.to_numpy().reshape(-1))
        del out
    gc.collect()

    if len(results) < 3:
        return []

    if model_type == "AnchorBaseDet":
        return aicube.anchorbasedet_post_process(
            results[0], results[1], results[2],
            kmodel_frame_size, frame_size, strides,
            num_classes, conf_thresh, nms_thresh, anchors, nms_option)
    elif model_type == "GFLDet":
        return aicube.gfldet_post_process(
            results[0], results[1], results[2],
            kmodel_frame_size, frame_size, strides,
            num_classes, conf_thresh, nms_thresh, nms_option)
    else:
        return aicube.anchorfreedet_post_process(
            results[0], results[1], results[2],
            kmodel_frame_size, frame_size, strides,
            num_classes, conf_thresh, nms_thresh, nms_option)


def to_display_boxes(raw_boxes, labels, label_to_role):
    boxes = []
    sx = DISPLAY_WIDTH / OUT_RGB888P_WIDTH
    sy = DISPLAY_HEIGHT / OUT_RGB888P_HEIGH
    for b in raw_boxes:
        cid = int(b[0])
        if cid < 0 or cid >= len(labels):
            continue
        role = label_to_role.get(labels[cid], ROLE_IGNORE)
        if role == ROLE_IGNORE:
            continue
        x1, y1, x2, y2 = b[2], b[3], b[4], b[5]
        x = int(x1 * sx)
        y = int(y1 * sy)
        w = int((x2 - x1) * sx)
        h = int((y2 - y1) * sy)
        if w <= 2 or h <= 2:
            continue
        boxes.append({
            "name": labels[cid],
            "role": role,
            "conf": float(b[1]),
            "x": x, "y": y, "w": w, "h": h,
            "cx": x + w // 2,
            "cy": y + h // 2,
            "y2": y + h,
        })
    return boxes


def ground_xy_uv(cx, y):
    k = CAM_CY - y
    cp, sp = math.cos(CAM_PITCH), math.sin(CAM_PITCH)
    den = CAM_FY * sp - k * cp
    if den <= 1.0:
        return None
    z = CAM_H_M * (CAM_FY * cp + k * sp) / den
    if z < 0.08 or z > 3.4:
        return None
    zc = z * cp + CAM_H_M * sp
    return z * Z_SCALE, (CX - cx) * zc / CAM_FX * Z_SCALE


def ground_xy(b):
    return ground_xy_uv(b["cx"], b["y2"])


def run():
    log("==== calib_z boot ====")
    dc = read_deploy_config(config_path)
    kmodel_name = dc["kmodel_path"]
    labels = dc["categories"]
    conf_thresh = dc.get("confidence_threshold", 0.55)
    nms_thresh = dc.get("nms_threshold", 0.45)
    img_size = dc["img_size"]
    num_classes = dc["num_classes"]
    nms_option = dc.get("nms_option", False)
    model_type = dc.get("model_type", "AnchorFreeDet")

    anchors = []
    if model_type == "AnchorBaseDet":
        for g in dc.get("anchors", []):
            anchors += list(g)

    label_to_role, _ = build_role_of(labels, dc)

    kmodel_frame_size = img_size
    frame_size = [OUT_RGB888P_WIDTH, OUT_RGB888P_HEIGH]
    strides = [8, 16, 32]

    ow, oh = OUT_RGB888P_WIDTH, OUT_RGB888P_HEIGH
    tw, th = kmodel_frame_size
    ratio = min(tw / ow, th / oh)
    new_w, new_h = int(ratio * ow), int(ratio * oh)
    dw, dh = (tw - new_w) / 2, (th - new_h) / 2
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))

    kpu = nn.kpu()
    kpu.load_kmodel(root_path + kmodel_name)

    ai2d = nn.ai2d()
    ai2d.set_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT, np.uint8, np.uint8)
    ai2d.set_pad_param(True, [0, 0, 0, 0, top, bottom, left, right], 0, [114, 114, 114])
    ai2d.set_resize_param(True, nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
    ai2d_builder = ai2d.build([1, 3, oh, ow], [1, 3, th, tw])

    sensor = Sensor()
    sensor.reset()
    sensor.set_hmirror(False)
    sensor.set_vflip(False)
    sensor.set_framesize(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
    sensor.set_pixformat(PIXEL_FORMAT_YUV_SEMIPLANAR_420)
    sensor.set_framesize(width=OUT_RGB888P_WIDTH, height=OUT_RGB888P_HEIGH, chn=CAM_CHN_ID_2)
    sensor.set_pixformat(PIXEL_FORMAT_RGB_888_PLANAR, chn=CAM_CHN_ID_2)
    sensor_bind_info = sensor.bind_info(x=0, y=0, chn=CAM_CHN_ID_0)
    Display.bind_layer(**sensor_bind_info, layer=Display.LAYER_VIDEO1)
    if display_mode == "lcd":
        Display.init(Display.ST7701, to_ide=True)
    else:
        Display.init(Display.LT9611, to_ide=True)
    osd_img = image.Image(DISPLAY_WIDTH, DISPLAY_HEIGHT, image.ARGB8888)
    MediaManager.init()
    sensor.run()

    data = np.ones((1, 3, th, tw), dtype=np.uint8)
    ai2d_output_tensor = nn.from_numpy(data)
    ai2d_input_tensor = None

    def step(txt):
        img = sensor.snapshot(chn=CAM_CHN_ID_2)
        if img.format() != image.RGBP888:
            return []
        ai2d_input_tensor = nn.from_numpy(img.to_numpy_ref())
        ai2d_builder.run(ai2d_input_tensor, ai2d_output_tensor)
        kpu.set_input_tensor(0, ai2d_output_tensor)
        kpu.run()
        raw = post_process(kpu, model_type, kmodel_frame_size, frame_size, strides,
                           num_classes, conf_thresh, nms_thresh, anchors, nms_option)
        boxes = to_display_boxes(raw, labels, label_to_role)
        try:
            osd_img.clear()
            for b in boxes:
                osd_img.draw_rectangle(b["x"], b["y"], b["w"], b["h"],
                                       color=ROLE_COLORS.get(b["role"], (255, 255, 255)))
            osd_img.draw_string_advanced(8, 8, 28, txt, color=(255, 255, 255))
            Display.show_image(osd_img, 0, 0, Display.LAYER_OSD3)
        except Exception:
            pass
        return boxes

    try:
        for obj in CALIB_OBJECTS:
            log("######## 物块 %s (%s) 开始 ########" % (obj["name"], obj["role"]))
            for dcm in DISTANCES_CM:
                true_z = dcm / 100.0
                log("---- [%s] 位置 %d cm (真值 %.2f m)：%d 秒内摆放 ----" % (obj["name"], dcm, true_z, GAP_SECONDS))
                g0 = now_ms()
                while now_ms() - g0 < GAP_SECONDS * 1000:
                    step("PLACE %s %d cm ... %d s" % (obj["name"], dcm, int((now_ms() - g0) // 1000)))

                log("---- [%s] 开始采样 %d cm，持续 %d s ----" % (obj["name"], dcm, SAMPLE_SECONDS))
                zs, areas, ws, hs, zws, zhs = [], [], [], [], [], []
                s0 = now_ms()
                no_det = 0
                while now_ms() - s0 < SAMPLE_SECONDS * 1000:
                    t = (now_ms() - s0) / 1000.0
                    boxes = step("SAMPLE %s %d cm t=%.1f s" % (obj["name"], dcm, t))
                    c = None
                    for b in boxes:
                        if b["role"] == obj["role"] and (c is None or b["w"] * b["h"] > c["w"] * c["h"]):
                            c = b
                    if c is not None:
                        tp = ground_xy(c)
                        z = l = -1.0
                        if tp is not None:
                            z, l = tp
                        zw = CAM_FX * Z_SCALE * obj["w_m"] / c["w"]
                        zh = CAM_FY * Z_SCALE * obj["h_m"] / c["h"]
                        area = c["w"] * c["h"]
                        log("%d,%.2f | %.2f,%d,%d,%d,%d,%d,%d,%d,%.2f,%.2f,%.3f,%.3f,%.2f"
                            % (dcm, true_z, t, c["cx"], c["cy"], c["x"], c["y"], c["w"], c["h"],
                               area, z, l, zw, zh, c["conf"]))
                        zs.append(z); areas.append(area); ws.append(c["w"]); hs.append(c["h"])
                        zws.append(zw); zhs.append(zh)
                        no_det = 0
                    else:
                        no_det += 1
                        if no_det % 15 == 0:
                            log("%d,%.2f | %.2f 无检测" % (dcm, true_z, t))
                log("==== [%s] %d cm 结束：%d 帧 | z mean%.3f std%.3f min%.3f max%.3f | area mean%.0f | w mean%.1f h mean%.1f | z_w mean%.3f z_h mean%.3f ===="
                    % (obj["name"], dcm, len(zs), mean(zs), std(zs), min(zs) if zs else -1, max(zs) if zs else -1,
                       mean(areas), mean(ws), mean(hs), mean(zws), mean(zhs)))
                gc.collect()
            log("######## 物块 %s (%s) 结束 ########" % (obj["name"], obj["role"]))

        # 全部位置标定完成：屏幕持续显示提示，直到断电
        log("==== 全部位置标定完成：日志 /sdcard/calib_z.txt ====")
        while True:
            osd_img.clear()
            osd_img.draw_string_advanced(0, 120, 42, "CALIB DONE!", color=(255, 255, 0))
            osd_img.draw_string_advanced(0, 190, 26, "LOG: /sdcard/calib_z.txt", color=(255, 255, 255))
            osd_img.draw_string_advanced(0, 230, 26, "COPY BACK mission main.py", color=(255, 255, 255))
            Display.show_image(osd_img, 0, 0, Display.LAYER_OSD3)
            time.sleep_ms(500)
    except Exception as e:
        log("EXC: %s" % e)
        try:
            sys.print_exception(e)
        except Exception:
            pass
        try:
            osd_img.clear()
            osd_img.draw_string_advanced(10, 10, 24, "ERR: " + str(e)[:34], color=(255, 0, 0))
            Display.show_image(osd_img, 0, 0, Display.LAYER_OSD3)
        except Exception:
            pass
    finally:
        try:
            sensor.stop()
            Display.deinit()
            MediaManager.deinit()
        except Exception:
            pass
    log("==== calib_z end ====")


if __name__ == "__main__":
    run()
