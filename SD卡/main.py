# ==========================  2027 智能救援 · K230 主控  ==========================
# 规则要点（2027）：
#   1. 先把「恰好 1 个普通物资（绿立方）」单独推入本队物资区，之后才允许转运其它目标
#   2. 每批 ≤3 个；伤员（橘色长方体）必须单独 1 个
#   3. 目标由机械爪夹取后贴地推行（指令 6 开爪 / 7 关爪），禁止把目标放到车上
#   4. 危险目标（浅蓝立方）禁止转运
#   5. 只能进入本队颜色安全区；对手安全区不做任何接近
# 详见工作目录《2027智能救援适配改造方案.md》
import os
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

from ybUtils.YbUart import YbUart
from rescue_link import ControlLink, TelemetryDecoder, VERSION


# ==========================  显示 / AI 分辨率  ==========================
display_mode = "lcd"
if display_mode == "lcd":
    DISPLAY_WIDTH = ALIGN_UP(640, 16)
    DISPLAY_HEIGHT = 480
else:
    DISPLAY_WIDTH = ALIGN_UP(1920, 16)
    DISPLAY_HEIGHT = 1080

OUT_RGB888P_WIDTH = ALIGN_UP(1080, 16)
OUT_RGB888P_HEIGH = 720

CX = DISPLAY_WIDTH // 2          # 画面中心（判定统一使用显示坐标系 640x480）

root_path = "/sdcard/mp_deployment_source/"
config_path = root_path + "deploy_config.json"
debug_mode = 0

# ==========================  串口指令（与 STM32 main.c 约定一致）  ==========================
# 机械爪舵机：6=开爪（张开，夹取姿态），7=关爪（闭合，夹住目标贴地推行）。
CMD_FWD = "1"          # 直行
CMD_LEFT = "2"         # 左转
CMD_RIGHT = "3"        # 右转
CMD_STOP = "4"         # 停止
CMD_BACK = "5"         # 后退
CMD_CLAW_OPEN = "6"    # 开爪：机械爪张开，准备夹取目标
CMD_CLAW_CLOSE = "7"   # 关爪：机械爪闭合，夹住目标
CMD_FWD_SLOW = "8"     # 低速直行（越障 / 逼近 / 推行）
CMD_LEFT_SLOW = "9"    # 低速左转
CMD_RIGHT_SLOW = "0"   # 低速右转
# 摄像头俯仰（STM32 固件 TIM9_CH1）：正常抬头看远处找块/找安全区，低头看车头近处
# 固件 main.c 中断回调：'b'(0x62) -> CCR=1050，'c'(0x63) -> CCR=1520
# 实车确认（2026-12-08，用 ST-Link 直接改写舵机值验证）：CCR=1050 是正常抬头位，CCR=1520 是低头位
CMD_CAM_UP = "b"       # 抬头（CCR=1050，正常视角，看远处找块/安全区；程序启动后立即发送）
CMD_CAM_DOWN = "c"     # 低头（CCR=1520，看车头近处；关爪后短暂确认爪前角色）

# ==========================  可调参数（现场整定区）  ==========================
STARTUP_MS = 7000              # 出发区低速越障时间（3 根减速带，实测需 7s）

# ---------- 安全区子区域（图 6/图 7：中间 20mm 隔板，物资区 / 伤员区各占一半） ----------
# 面向本队安全区时：物资区在画面左半、伤员区在右半。
# （图 6 实测：北侧安全区物资区在西、南侧安全区物资区在东，整体 180° 旋转对称，故「朝它看时左半=物资」通用）
SUB_MAT_X = 0.25               # 物资区中心 = 安全区框宽 25%
SUB_CAS_X = 0.75               # 伤员区中心 = 安全区框宽 75%

# ---------- 单目地面测距（相机标定，换相机/改安装必须重测） ----------
# K230 广角镜头装在车前二维云台上：光心离地 180mm。光心 cy / 俯仰角由 2026-11-24 四点最小二乘标定（见下方说明）。
# 注意：检测坐标已从 1088x720 的 AI 帧按 sx=640/1088、sy=480/720 缩放成 640x480，
# 两轴缩放比不同，所以「像素焦距」必须分开算，不能只用一个 288。
CAM_FX = 288.0                          # 水平：640/2 / tan(96°/2)
CAM_FY = CAM_FX * (DISPLAY_HEIGHT / OUT_RGB888P_HEIGH) / (DISPLAY_WIDTH / OUT_RGB888P_WIDTH)
CAM_H_M = 0.180                         # 光心离地高度 m（实车云台实测）
CAM_CY = -11.33                         # 光心纵坐标像素（四点最小二乘；内参，不随云台俯仰变）
CAM_PITCH_UP = -0.2459                  # 抬头档俯角 rad（上仰 14.09°，四点最小二乘；对应 CCR=1050，看远处找块）
CAM_PITCH_DOWN = 0.60                   # 【待标定】低头档俯角 rad（下俯约34°，估算；对应 CCR=1520）
                                        # 实车低头位（CCR=1520）必须按 2.5 节四点最小二乘重新标定后填入
CAM_PITCH = CAM_PITCH_UP                # 当前俯角（随云台 D/U 切换，由 set_cam 改）
CAM_X = 0.010                           # 相机光心相对车心前移 m（装车前部；实车按安装位置实测，仿真按 real 档注入）

# ---- 实车四点最小二乘标定（2026-11-24）：重标光心 cy / 俯仰角 pitch ----
# 旧 2026-11-19 单点 Z_SCALE=0.71 只是尺度兜底，且 ground_xy_uv 的分母 den
# 在框底边高于 ~y=188（约 76cm 以远）时变负，90cm+ 全部失效。改用最小二乘：
# 伤员摆 30/90/150/180cm 四个真值，用框底边 y2 的中位数拟合出
# CAM_CY=-11.33、CAM_PITCH=-0.2459（像素残差 rmse=3.9px），使 z 直接拟合真值，
# 不再需要尺度兜底。反解验证 est_z vs 真值：
#   30cm=0.301(+0%)  90cm=0.832(-8%)  150cm=1.553(+4%)  180cm=2.033(+13%)
# 剩余误差不是调参能消除的：远处 1px≈5cm，检测框底边 ±2~4px 的固有像素
# 噪声在远处必然放大成 ±10% 级，须靠多帧中值滤波压制，而非继续调参。
Z_SCALE = 1.0


def _set_cam_pitch(down):
    """切换地面反投影用的俯角（必须与实车云台 D/U 的实际位置同步，否则测距整体算错）。"""
    global CAM_PITCH, _dr_map_ok
    CAM_PITCH = CAM_PITCH_DOWN if down else CAM_PITCH_UP
    _dr_map_ok = not down                      # 低头档的俯角未标定：低头期间不更新世界坐标地图


# ---------- 基础动作标定（纯视觉只用角速度做转向占空比，不再积分线速度） ----------
RATE_TURN = 1.80               # 指令 2/3 角速度 rad/s
RATE_TURN_SLOW = 1.00          # 指令 9/0

# ==========================  角色定义  ==========================
ROLE_NORMAL = "normal"      # 普通物资（绿立方）
ROLE_CORE = "core"          # 核心物资（黑三棱锥）
ROLE_CASUALTY = "casualty"  # 伤员（橘色长方体）
ROLE_DANGER = "danger"      # 危险目标（浅蓝立方，禁止转运）
ROLE_SAFE_BLUE = "safe_blue"
ROLE_SAFE_RED = "safe_red"
ROLE_IGNORE = "ignore"

# ==========================  本队颜色（2027 规则无握手，在这里固定）  ==========================
OWN_COLOR = "blue"                # 本队颜色："red" 或 "blue"。任务只认这个颜色的安全区，物资只送到这里。
OWN_ZONE_ROLE = ROLE_SAFE_RED if OWN_COLOR == "red" else ROLE_SAFE_BLUE   # 本队安全区对应的检测角色
OPP_ZONE_ROLE = ROLE_SAFE_BLUE if OWN_COLOR == "red" else ROLE_SAFE_RED   # 对方安全区对应的检测角色

# ==========================  场地模型（规则 2027：3m×3m 正方形，见图 6）  ==========================
# 场地坐标：原点在西南角，x 向东，y 向北，单位米。两个安全区在南、北两侧边的正中段，进深 0.38m，
# 关于场地中心 180° 旋转对称（数值与树莓派版 config.py 一致）。
FIELD = 3.0                              # 场地边长 m
ZONE_DEPTH = 0.38                        # 安全区进深 m
ZONE_SIDE = {ROLE_SAFE_BLUE: -1, ROLE_SAFE_RED: +1}   # 各颜色安全区在哪一侧：-1 南侧，+1 北侧（现场按抽签结果修改）
ZONE_FRONT = {}                          # 安全区朝向场地一侧的边线中点（地面位置）
ZONE_APPROACH = {}                       # 送区途中先到达的待命点：安全区正前方 1.2m
ZONE_FACE = {}                           # 面向安全区推送时的车头方向 rad（逆时针为正）
for _r in ZONE_SIDE:
    _s = ZONE_SIDE[_r]
    ZONE_FRONT[_r] = (FIELD / 2.0, ZONE_DEPTH if _s < 0 else FIELD - ZONE_DEPTH)
    ZONE_APPROACH[_r] = (FIELD / 2.0, ZONE_DEPTH + 1.2 if _s < 0 else FIELD - ZONE_DEPTH - 1.2)
    ZONE_FACE[_r] = -math.pi / 2.0 if _s < 0 else math.pi / 2.0
# 出发位置（场地坐标 x m, y m, 车头方向 rad）。设置后，航位推算直接在场地坐标系里进行，
# 看不到本队安全区时也能按场地坐标走过去；设为 None 表示出发位置未知，只靠视觉和已记下的安全区位置。
# 下面是 2 号出发区（西北角、车头朝东）的估计值，取自树莓派版 config.py，请在现场核对。
START_POSE = (0.15, 2.85, 0.0)
LANDMARK_K = 0.15                        # 每看到一帧安全区，把推算位置向场地已知位置靠拢的比例
LANDMARK_MIN_Z = 0.8                     # 安全区离车小于这个距离（m）时检测框容易被画面边缘截断，不用于定位
LANDMARK_LOG_MS = 1000                   # 定位修正写日志的间隔 ms

TARGET_ROLES = (ROLE_NORMAL, ROLE_CORE, ROLE_CASUALTY)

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

# ==========================  状态机  ==========================
S_STARTUP = 1
S_MISSION = 2

STATE_NAMES = {
    S_STARTUP: "STARTUP",
    S_MISSION: "MISSION",
}


def read_deploy_config(path):
    try:
        with open(path, 'r') as f:
            return ujson.load(f)
    except Exception as e:
        print("JSON 解析错误:", e)
        return {}


_clock_prev = None
_clock_ms = 0

def now_ms():
    """Extended monotonic ticks; survives MicroPython ticks_ms wrap."""
    global _clock_prev, _clock_ms
    if hasattr(time, "ticks_ms"):
        t = time.ticks_ms()
        if _clock_prev is not None:
            _clock_ms += max(0, time.ticks_diff(t, _clock_prev))
        _clock_prev = t
        return _clock_ms
    return time.monotonic_ns() // 1000000


# ---------- 任务日志落盘（TF 卡） ----------
# print 只到 USB 虚拟串口：脱机跑车（不连 CanMV IDE / 电脑）时全部丢失，赛后
# 无法复盘。这里把关键事件（add_log 级别，秒级低频）追加写入 TF 卡，赛后拔卡
# 在 PC 上直接读。只在低频事件点调用，SD 卡写延迟不会拖慢主循环；卡只读 /
# 写失败一律静默（TF 卡对 main.py 有 EPERM 保护，但新建/追加其它文件可写）。
# 高频日志（[扫] 每帧、[imu] 每 0.5s）不落盘 —— 量太大且 SD 写入会卡帧，
# 那些只在连 IDE 实时调试时看。
LOG_FILE = "/sdcard/mission_log.txt"
VIS_LOG_MS = 1000             # 视觉帧摘要落盘限频（ms）。纯视觉方案下 pose 不可信，
                              # 视觉 (z,l) 是唯一可靠观测；1s 一帧不拖慢主循环


def log_to_file(s):
    try:
        with open(LOG_FILE, "a") as f:
            f.write(s + "\n")
    except Exception:
        pass


def build_role_of(labels, conf):
    """把「配置里的类别名」映射成「角色」。配置缺失/写错时回落到 DEFAULT_ROLE_LABELS。"""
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


# ---------- YOLO26 原始三头解码（不使用 aicube 后处理） ----------
MODEL_TYPE_RAW3 = "RawDet3"


def _head_floats(t, channels, h, w):
    """KPU 输出张量 -> 行优先 float 元组（(1,C,H,W) 布局）。
    优先 tobytes + struct.unpack（C 层解析），失败再逐元素读取。"""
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
            # class-agnostic NMS：跨类别也合并重叠框。同一物块被识别成多个
            # 类别（类别混淆）时，只保留置信度最高的那个，避免"一个物块被
            # 切成多个框"。相邻独立物块不重叠（IoU≈0），不会被误合并。
            if _iou(c, k) > thresh:
                dup = True
                break
        if not dup:
            keep.append(c)
    return keep


CLS_MARGIN = 0.05         # 类别区分度概率差：模型已内置 sigmoid，cls 输出是 0~1 概率。
                          # 最优概率 - 次优概率 < 0.05 判为背景。降到 0.05：1.3m 处小簇
                          # 各类概率接近，0.1 会把它们误判成背景丢弃（开局空转根因之一）。
                          # 现场可调：误检多则调大（0.3~0.5），漏检则调小（0.1）。
                          # 实测物块簇紧密排布时类别混淆、0.2 把整簇当背景丢（dets 骤降），
                          # 降到 0.1 让相邻紧贴物块也能稳定出框（boot 1732 复盘）。


def decode_raw_heads(heads, kmodel_frame_size, frame_size, num_classes,
                     conf_thresh, nms_thresh):
    """heads: [(ltrb_flat, cls_flat, h, w)]，ltrb 4 通道(格子单位)，cls 已 sigmoid(0~1)。
    返回与 aicube 一致的扁平列表: [cid, conf, x1, y1, x2, y2]（AI 帧坐标）。"""
    tw, th = kmodel_frame_size
    ow, oh = frame_size

    # letterbox 还原参数，与 ai2d 的 resize+pad 完全一致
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
                score = best          # 模型已内置 sigmoid，best 即 0~1 概率，无需再 sigmoid
                if score < conf_thresh:
                    continue
                # 背景抑制：本模型 7 类无 background，argmax 会把「无目标的背景
                # 格子」也强制分到某类（各类概率接近、无明确区分度），造成满屏
                # 误检。真实目标的最优类概率会显著高于次优类。这里加类别 margin：
                # 最优概率 - 次优概率 < CLS_MARGIN 判为背景丢弃。
                second = -1e30
                for c in range(num_classes):
                    if c == cid:
                        continue
                    v = cls[i + c * hw]
                    if v > second:
                        second = v
                if best - second < CLS_MARGIN:
                    continue
                # ltrb 为「格子单位」，先乘 stride 转回模型像素，再反 letterbox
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


_DBG_DONE = False          # 首帧打印三头输出的 dtype/数值范围，用于定位量化问题


def post_process(kpu, model_type, kmodel_frame_size, frame_size, strides,
                 num_classes, conf_thresh, nms_thresh, anchors, nms_option):
    global _DBG_DONE
    if model_type == MODEL_TYPE_RAW3:
        # 分离输出：head0_ltrb, head0_cls, head1_ltrb, head1_cls, head2_ltrb, head2_cls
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
            if not _DBG_DONE:
                # ch=4 为 ltrb，ch=7 为 cls(概率)，看各自范围确认是否被量化放大
                try:
                    print("[out%d] ch=%d shape=%s min=%.4f max=%.4f"
                          % (i, ch, str(shp),
                             float(np.min(nt)), float(np.max(nt))))
                except Exception as e:
                    print("[out%d] 打印失败: %s" % (i, e))
            del nt, t
        _DBG_DONE = True
        gc.collect()
        # 配对：每两个输出一组 (ltrb, cls)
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
    """后处理框(AI 1088x720) -> 显示坐标系(640x480)，顺便打角色标签。"""
    boxes = []
    sx = DISPLAY_WIDTH / OUT_RGB888P_WIDTH
    sy = DISPLAY_HEIGHT / OUT_RGB888P_HEIGH
    for b in raw_boxes:
        cid = int(b[0])
        if cid < 0 or cid >= len(labels):
            continue
        role = label_to_role.get(labels[cid], ROLE_IGNORE)
        if role == ROLE_IGNORE or float(b[1]) < ROLE_CONF.get(role, 0.55):
            continue
        x1, y1, x2, y2 = b[2], b[3], b[4], b[5]
        x = int(x1 * sx)
        y = int(y1 * sy)
        w = int((x2 - x1) * sx)
        h = int((y2 - y1) * sy)
        if w <= 1 or h <= 1:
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


ROLE_CONF = {ROLE_NORMAL: 0.30, ROLE_CORE: 0.30, ROLE_CASUALTY: 0.40,
             ROLE_DANGER: 0.30, ROLE_SAFE_BLUE: 0.55, ROLE_SAFE_RED: 0.55}
ZONE_MEMORY_MS = 10000
SENSOR_STALE_MS = 350
CAM_SETTLE_MS = 400
ZONE_MIN_H = 50                 # 安全区检测框的最小高度（像素）。画面上方又细又长的条状框是安全区的顶边或远处的围沿，
                                # 不能当安全区用（实测这种框只有 23~38 像素高，估算距离完全不准）


def zone_box_ok(b):
    return (b["h"] >= ZONE_MIN_H and b["h"] <= b["w"] <= 8*b["h"]
            and b.get("conf", 0) >= ROLE_CONF.get(b["role"], 0.55))


def pick_zone(boxes, role):
    zones = [b for b in boxes if b["role"] == role and zone_box_ok(b) and ground_xy(b) is not None]
    return max(zones, key=lambda b: b["w"]*b["h"]) if zones else None


def zone_sub_cx(zone, role):
    """目标该进的半区中心（显示坐标 x）。图 6：物资区在画面左半、伤员区在右半。"""
    if zone is None:
        return CX
    return zone["x"] + zone["w"] * (SUB_CAS_X if role == ROLE_CASUALTY else SUB_MAT_X)


def ground_xy_uv(cx, y):
    """像素 (cx, y) 按「地面点」反投影 -> (前向 m, 左向 m)；标定失效返回 None。

    单目地面测距：k = 光心纵坐标 CAM_CY - 像素 y（向上为正），俯角 θ、光心高 H：
        D = H*(fy*cosθ + k*sinθ) / (fy*sinθ - k*cosθ)
    横向用水平焦距：l = (CX - cx) * (D*cosθ + H*sinθ) / fx
    注意：这里的 D 是相对「相机光心地面的投影点（车心前 CAM_X）」的前向距离。
    纯视觉方案下 (z,l) 直接作为车体系相对量用于闭环，不再转换到场地坐标。
    """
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
    """检测框 -> (前向 m, 左向 m)，用框底边中点做地面接触点。"""
    return ground_xy_uv(b["cx"], b["y2"])


# ==========================  IMU + 编码器回传解析  ==========================
# V2: 每50ms回传32字节，含四路累计计数、STM32陀螺积分、时间戳及CRC。
# 只接受配套V2固件；量程±500dps，65.5 LSB/°/s。
IMU_GYRO_SCALE = math.pi / 180.0 / 65.5    # LSB -> rad/s（±500 dps 量程：每 °/s 对应 65.5 LSB）
IMU_GYRO_BIAS = 0.0    # 额外陀螺仪零偏修正（LSB）。零偏由 STM32 侧自动处理：上电后车轮未转动的
                        # 连续静止时采 300 个样本求平均（gyro_bias）并从 gyroz 中减去，此处保持 0。
IMU_DEBUG = False                           # 标定/联调时 True（串口打印）；跑车时改 False
_imu_dbg_t = 0                              # 调试打印限频用
_imu_buf = b""                              # 二进制帧累积缓冲
_imu_gyroz = 0.0                            # 最新角速度 rad/s（已标定）
_imu_pitch = 0.0                            # 最新俯仰角 °
_imu_valid = False                          # 是否收到过 IMU 帧
_imu_gz_lsb = 0                               # 最近一帧陀螺仪 Z 轴原始读数 LSB
_rx_bytes = 0                                # 诊断：累计收到的串口字节数
_rx_frames = 0                               # 诊断：累计解析出的有效帧数（STM32 正常每秒 20 帧）
_rx_drop = 0                                 # 诊断：对齐时跳过的字节数（帧头之前的杂散字节）
_rx_bad = 0                                  # 诊断：因数值超出合理范围而被丢弃的帧数
_imu_frame_t = 0                             # 最近一帧有效数据的到达时刻 ms（0 = 尚未收到过）
_rx_lost = 0                                 # 诊断：按帧序号估算的途中丢失帧数
_rx_cal_wait = 0                             # 诊断：因 STM32 还在标定而未使用的帧数
_rx_ready = 0                                # 累计可用的帧数（STM32 标定结束后才开始计数）
_rx_seq = 0                                  # 最近一帧的序号
_rx_seq_ok = False                           # 是否已收到过帧序号
_rx_ready_seen = False                       # 是否已见到“STM32 标定已结束”的状态
_rx_legacy = False                           # 是否已按“旧固件不上报状态”处理
_rx_any_n = 0                                # 诊断：串口查询函数 any() 的累计调用次数
_rx_any_sum = 0                              # 诊断：any() 返回的数值累计（用来判断它返回的是字节数还是有无数据的标志）
LEGACY_FW_FRAMES = 60                        # 收到这么多帧仍没有标定状态位，就按旧固件处理（约 3 秒）
_imu_dL = 0                                  # 最近一帧左轮编码器增量（OSD 调试显示）
_imu_dR = 0                                  # 最近一帧右轮编码器增量（OSD 调试显示）
_color_src = "fixed"                          # 队伍颜色来源：fixed=由文件开头的 OWN_COLOR 固定（2027 规则无颜色握手）
_fps = 0.0                                   # 最近一次帧率（OSD 显示用）

# ---- 4 路霍尔编码器（TIM1/3/4/8）----
ENC_CPR = 880.0                             # 每圈计数 = 11PPR × 4 倍频 × 减速比 20
                                            # （电机接线说明实测 11PPR/22 极磁环，非旧注释的 13 线）
WHEEL_D = 0.066                             # 轮径 m（实测到胎壁：6.6cm）
# 2026-12-10 普通直行档，含停车滑行；尺量 0.53 m，四轮方向归一后的平均累计 5113.5。
# 这是地面里程换算。轮径/标称 CPR 仍可用于机械参数和轮轴转速估算。
ENC_M_PER_COUNT = 0.53 / 5113.5
RACE_BUILD = "2026-12-10-nav1-10cm"
ENC_TRACK = 0.18                            # 左右轮距 m（实测胎壁中线：18cm）。差速角速度
                                            # w=(vR-vL)/B 的分母 B 是左右轮距，不是前后轴距
WHEELBASE = 0.093                           # 前后轮轴距 m（单侧前后轮轴心距：9.3cm）。差速原地转
                                            # 模型用不到，备将来阿克曼转向/车体尺寸约束
ENC_V_ALPHA = 0.35          # 编码器速度一阶低通系数（0~1）：越大越跟手、越小越平滑（第四节1）
_enc_last_t = 0                             # 上次编码器数据时刻 ms
_enc_v = 0.0                                # 编码器测得线速度 m/s
_enc_w = 0.0                                # 编码器测得角速度 rad/s
_enc_has_v = False                          # 是否已算出过速度（首拍赋值 vs 低通）
_enc_valid = False                          # 编码器是否可信（检测到增量才置 True）
_enc_zero_cnt = 0                           # 运动指令下连续零增量计数（判编码器坏）


_decoder = TelemetryDecoder()
_link_fault = ""
_telemetry = None
_encoder_signs = None
_encoder_cal = [0, 0, 0, 0]
_encoder_raw_delta = (0, 0, 0, 0)
_odom_ok = False
_odom_bad_ms = 0
_travel = 0.0
_wheel_s = 0.0                # 四轮有符号平移里程；原地转向不增加前进距离
_last_ready_t = 0

def sensors_ok(now):
    return (not _link_fault and _imu_valid and _telemetry is not None
            and (_telemetry["flags"] & 3) == 3 and now-_imu_frame_t <= SENSOR_STALE_MS)

def odom_ok(now):
    return sensors_ok(now) and _odom_ok and _encoder_signs is not None


class GyroStillWindow:
    """用 MCU 的时间和累计角度估计静止零偏。所有单位为 ms 和原始 LSB。"""
    def __init__(self):
        self.phase = 0  # 0=等待串口，1=启动细校准，2=比赛停车复核
        self.boot_bias = 0.0
        self.reset("等待停车")

    def reset(self, reason):
        self.prev = None
        self.ref = None
        self.settle = self.ms = self.n = self.area = 0
        self.sum_g = self.sum_g2 = self.first_area = self.first_ms = 0
        self.ack = None
        self.acks = 0
        self.result = None
        self.reason = reason

    def sample(self, r, bias, fault):
        if not self.phase:
            return
        prev = self.prev
        self.prev = r
        if fault or (r["flags"] & 3) != 3 or r["motion"] != CMD_STOP:
            self.reset("传感器或电机未持续停车")
            return
        if prev is None:
            return
        dt = r["dt_ms"]
        if ((r["seq"]-prev["seq"]) & 65535) != 1 or not 30 <= dt <= 75 or r["reboot"]:
            self.reset("遥测间断")
            return
        if r["camera"] != prev["camera"] or r["claw"] != prev["claw"]:
            self.reset("舵机正在换档")
            return
        if self.ref is None:
            self.ref = prev["counters"]
        for i in range(4):
            d = ((r["counters"][i]-self.ref[i]+32768) & 65535)-32768
            if abs(d) > 2 or abs(r["dc"][i]) > 2:
                self.reset("车轮仍有位移")
                return
        # 停止指令过期后电机仍停；窗口内必须至少看到两个不同的有效应答。
        if not (r["flags"] & 4) and r["ack"] != self.ack:
            self.ack = r["ack"]
            self.acks += 1
        if self.settle < 500:
            self.settle += dt
            return
        run = self.phase == 2
        limit = 24 if run else 64
        if abs(r["gz"]-bias) > limit or abs(r["dg"]-bias*dt) > limit*dt:
            self.reset("角速度超过静止范围")
            return
        target = 8000 if run else 3000
        if self.ms < target//2:
            self.first_ms += dt
            self.first_area += r["dg"]
        self.n += 1
        self.ms += dt
        self.area += r["dg"]
        self.sum_g += r["gz"]
        self.sum_g2 += r["gz"]*r["gz"]
        if self.ms < target:
            return
        mean = self.area / self.ms
        sd = math.sqrt(max(0.0, self.sum_g2/self.n-(self.sum_g/self.n)**2))
        split = abs(self.first_area/self.first_ms -
                    (self.area-self.first_area)/(self.ms-self.first_ms))
        if self.acks < 2:
            self.reset("未收到连续停车应答")
        elif sd > (6 if run else 12) or split > (3 if run else 6):
            self.reset("振动或零偏尚未稳定")
        elif abs(mean-bias) > (6 if run else 32) or (run and abs(mean-self.boot_bias)>10):
            self.reset("静止均值超限")
        else:
            self.result = (mean, sd, self.n, self.ms)

_bias_window = GyroStillWindow()
_preflight_wait = False  # 仅在比赛入口明确停车、尚未建立起步位姿时允许重新采样。

def feed_imu(data):
    global _rx_bytes, _rx_frames, _rx_bad, _rx_drop, _rx_lost, _rx_seq
    global _rx_ready, _rx_cal_wait, _rx_ready_seen, _imu_valid, _imu_frame_t
    global _imu_gz_lsb, _imu_gyroz, _imu_dL, _imu_dR, _gyro_bias_lsb
    global _enc_v, _enc_w, _enc_valid, _telemetry, _link_fault, _last_ready_t
    global _encoder_signs, _encoder_raw_delta, _odom_ok, _odom_bad_ms, _travel, _dr_cmd
    _rx_bytes += len(data)
    records = _decoder.feed(data)
    _rx_frames, _rx_bad, _rx_drop, _rx_lost = _decoder.frames, _decoder.bad, _decoder.dropped, _decoder.lost
    for r in records:
        now = now_ms()
        if r["reboot"] and _rx_ready_seen and not _preflight_wait:
            _link_fault = "STM32 restarted; restart K230 at the start pose"
        if r["dt_ms"] > SENSOR_STALE_MS and _rx_ready_seen and not _preflight_wait:
            _link_fault = "telemetry gap; pose needs reset"
        _telemetry = r
        _rx_seq = r["seq"]
        _imu_valid = (r["flags"] & 3) == 3
        _bias_window.sample(r, _gyro_bias_lsb, _link_fault)
        if not _imu_valid:
            _rx_cal_wait += 1
            if _preflight_wait:
                _rx_ready = 0
            elif _rx_ready_seen:
                _link_fault = "MPU unavailable or recalibrating"
            continue
        _rx_ready_seen = True
        _imu_frame_t = now
        _imu_gz_lsb = r["gz"]
        _rx_ready += 1
        _imu_gyroz = (r["gz"]-_gyro_bias_lsb)*IMU_GYRO_SCALE*_gyro_sign
        dt = r["dt_ms"]*0.001
        if dt <= 0 or dt > SENSOR_STALE_MS*0.001 or _link_fault:
            continue
        dc = r["dc"]
        _encoder_raw_delta = dc
        _dr_cmd = r["motion"]
        newly_calibrated = False
        if _encoder_signs is None and _dr_cmd in (CMD_FWD, CMD_FWD_SLOW) and abs(_imu_gyroz) < 0.2:
            for i in range(4): _encoder_cal[i] += dc[i]
            if min(abs(v) for v in _encoder_cal) >= 80:
                _encoder_signs = tuple(1 if v > 0 else -1 for v in _encoder_cal)
                newly_calibrated = True
                log_to_file("[标定] 四轮编码器方向=%s 原始累计=%s" % (str(_encoder_signs), str(_encoder_cal)))
        delta_counts = [dc[i]*_encoder_signs[i] for i in range(4)] if _encoder_signs else [0,0,0,0]
        moving_straight = _dr_cmd in (CMD_FWD, CMD_FWD_SLOW, CMD_BACK)
        counts = [abs(v) for v in delta_counts]
        bad = (_encoder_signs is not None and moving_straight and max(counts) > 5
               and (min(counts) < max(counts)*0.25 or min(delta_counts)*max(delta_counts) < 0))
        _odom_bad_ms = _odom_bad_ms+r["dt_ms"] if bad else max(0, _odom_bad_ms-r["dt_ms"])
        _odom_ok = _encoder_signs is not None and _odom_bad_ms < 300
        _enc_valid = _odom_ok
        dL = (delta_counts[0]+delta_counts[1])*0.5
        dR = (delta_counts[2]+delta_counts[3])*0.5
        _imu_dL, _imu_dR = int(dL), int(dR)
        _enc_v = (dL+dR)*0.5*ENC_M_PER_COUNT/dt
        _enc_w = (dR-dL)*ENC_M_PER_COUNT/(dt*ENC_TRACK)
        if newly_calibrated:
            dL = (abs(_encoder_cal[0])+abs(_encoder_cal[1]))*0.5
            dR = (abs(_encoder_cal[2])+abs(_encoder_cal[3]))*0.5
        if not _odom_ok: dL = dR = 0
        _travel += abs((dL+dR)*0.5*ENC_M_PER_COUNT)
        dr_update(r["gz"], dL, dR, r["tick"], dt, r["dg"]*IMU_GYRO_SCALE*0.001)
        if _bias_window.phase == 2 and _bias_window.result is not None:
            mean, sd, n, span = _bias_window.result
            # 只改变后续积分。每个独立长静止窗口最多调整 1 LSB。
            change = max(-1.0, min(1.0, (mean-_gyro_bias_lsb)*0.25))
            _gyro_bias_lsb += change
            _bias_window.reset("等待下个静止窗口")
            log_to_file("[IMU停车复核] %dms %d帧 均值=%.2f 噪声=%.2f 修正后零偏=%.2f LSB"
                        % (span, n, mean, sd, _gyro_bias_lsb))
    return bool(records)


# ==========================  标定 + 世界坐标系 + 航位推算  ==========================
# 世界坐标系：以出发区起步位置（R1 开始时）为原点，车头初始方向为 x 轴，y 轴指向车体左侧，
# 航向 theta 逆时针为正（左转为正）。STM32 每 50ms 回传一帧，每帧积分一次：
#   dtheta = gyroz * dt（以陀螺仪为准，符号由在线标定自动确认）
#   ds     = (dL + dR) / 2 * 每计数米数
#   x += ds*cos(theta)，y += ds*sin(theta)
# 看到的物块和安全区按当时位姿换算成世界坐标记入地图；目标暂时看不到时，用
# 「目标的世界方位角 - 当前航向」得到转向误差，先按航位推算对准，再朝它前进，直到视觉重新看到。
IMU_WAIT_FRAMES = 10          # 启动前确认 STM32 在发送数据所需的最少帧数（约 0.5 秒）；不够就停车等待
MAP_MERGE_R = 0.25            # 地图合并半径 m：世界坐标相距小于该值的同角色观测视为同一物块
MAP_BLOCK_TTL_MS = 90000      # 物块地图项有效期 ms：超过该时长没有再看到就删除
DR_ALIGN_TOL = 0.06           # 航位推算对准死区 rad（约 3.4°）
DR_APPROACH_MS = 5000         # 按记忆位置对准后盲走的最长时间 ms，超时退回视觉扫描
DR_NEAR_M = 0.30              # 盲走到距记忆位置小于该值仍看不到目标：判定地图项已过期
SIGN_DECIDE_RAD = 0.6         # 陀螺仪符号判定所需的累计转向角 rad
SIGN_DECIDE_CNT = 300         # 编码器符号判定所需的累计计数（约 7cm）

_dr_x = 0.0                   # 世界坐标 x m
_dr_y = 0.0                   # 世界坐标 y m
_dr_th = 0.0                  # 航向 rad（逆时针为正）
_dr_t = 0                     # 上一帧回传时刻 ms
_dr_cmd = CMD_STOP            # 当前下发的运动指令（在线标定按指令分段累计）
_dr_map_ok = True             # 当前画面的地面反投影是否可信（摄像头处于抬头标定档）
_gyro_bias_lsb = 0.0          # K230 侧追加扣除的陀螺仪零偏 LSB
_gyro_sign = 1                # 陀螺仪符号（+1 正常；实车左转读数为负时自动改为 -1）
_enc_sign = 1                 # 编码器符号（+1 正常；实车前进读数为负时自动改为 -1）
_sign_g = [0.0, 0.0]          # 原始陀螺仪累计转角 rad：[左转指令期间, 右转指令期间]
_sign_f = 0.0                 # 原始编码器累计计数：前进指令期间
_sign_done = [False, False]   # [陀螺仪符号已判定, 编码器符号已判定]
_rate_acc = {}                # 转向指令 -> [累计转角 rad, 累计时间 s]
_rate_meas = {}               # 转向指令 -> 实测角速度 rad/s（低通）
_speed_meas = {}              # 直行指令 -> 实测线速度 m/s（低通）
_map_blocks = []              # 物块地图：[{"role","x","y","n","t"}]
_map_zone = {}                # 安全区地图：role -> {"x","y","n","t"}


def hypot2(a, b):
    """sqrt(a*a + b*b)（MicroPython 的 math 模块没有 hypot）。"""
    return math.sqrt(a * a + b * b)


def wrap_pi(a):
    """把角度归一到 (-pi, pi]。"""
    a = (a + math.pi) % (2.0 * math.pi)
    if a <= 0.0:
        a += 2.0 * math.pi
    return a - math.pi


def dr_reset():
    """把航位推算的位置设为出发位置，并清空地图。

    START_POSE 已设置时，航位推算直接在场地坐标系里进行（之后看到的安全区、物块都是场地坐标）；
    没有设置时，以当前位置为原点、当前车头方向为 x 轴。
    """
    global _dr_x, _dr_y, _dr_th, _dr_t, _map_blocks, _map_zone, _field_updates, _field_last
    _field_updates, _field_last = 0, None
    if START_POSE is None:
        _dr_x = 0.0
        _dr_y = 0.0
        _dr_th = 0.0
    else:
        _dr_x = START_POSE[0]
        _dr_y = START_POSE[1]
        _dr_th = wrap_pi(START_POSE[2])
    _dr_t = 0
    _map_blocks = []
    _map_zone = {}


def dr_mirror_pt(x, y):
    """把一个地点关于「出发点与出发方向」所在的直线做镜像。只在陀螺仪方向被自动取反时使用。"""
    if START_POSE is None:
        return x, -y
    dx, dy = x - START_POSE[0], y - START_POSE[1]
    c, s = math.cos(START_POSE[2]), math.sin(START_POSE[2])
    u, v = dx * c + dy * s, -dx * s + dy * c       # 转到出发坐标系（x 轴沿出发方向）
    v = -v
    return START_POSE[0] + u * c - v * s, START_POSE[1] + u * s + v * c


def dr_reflect_pt(x, y):
    """把一个地点关于出发点做中心对称。只在编码器方向被自动取反时使用。"""
    if START_POSE is None:
        return -x, -y
    return 2.0 * START_POSE[0] - x, 2.0 * START_POSE[1] - y



def dr_update(gz_lsb, dL, dR, now, dt=0.05, angle=None):
    """每收到一帧回传就积分一次位姿，并按当前下发的指令做在线标定。"""
    global _dr_x, _dr_y, _dr_th, _dr_t, _gyro_sign, _enc_sign, _sign_g, _sign_f, _sign_done
    global _rate_acc, _rate_meas, _speed_meas
    global _wheel_s
    _dr_t = now
    raw_angle = gz_lsb*IMU_GYRO_SCALE*dt if angle is None else angle
    corrected_angle = raw_angle - _gyro_bias_lsb*IMU_GYRO_SCALE*dt
    dl = dL * _enc_sign
    dr = dR * _enc_sign
    ds = (dl + dr) * 0.5 * ENC_M_PER_COUNT
    _wheel_s += ds
    da = corrected_angle*_gyro_sign
    mid = _dr_th + da*0.5
    _dr_x += ds*math.cos(mid)
    _dr_y += ds*math.sin(mid)
    _dr_th = wrap_pi(_dr_th + da)

    c = _dr_cmd
    if c == CMD_LEFT or c == CMD_RIGHT or c == CMD_LEFT_SLOW or c == CMD_RIGHT_SLOW:
        _sign_g[0 if (c == CMD_LEFT or c == CMD_LEFT_SLOW) else 1] += corrected_angle
        if not _sign_done[0] and abs(_sign_g[0]) + abs(_sign_g[1]) >= SIGN_DECIDE_RAD:
            _sign_done[0] = True
            if _sign_g[0] - _sign_g[1] <= 0:      # 正常时左转累计为正、右转累计为负
                # 左转时读数反而是负的：陀螺仪 Z 轴方向与约定相反。取反，并镜像已有的航向与地图
                _gyro_sign = -1
                _dr_th = wrap_pi((0.0 if START_POSE is None else 2.0 * START_POSE[2]) - _dr_th)
                _dr_x, _dr_y = dr_mirror_pt(_dr_x, _dr_y)
                for e in _map_blocks:
                    e["x"], e["y"] = dr_mirror_pt(e["x"], e["y"])
                for k in _map_zone:
                    _map_zone[k]["x"], _map_zone[k]["y"] = dr_mirror_pt(_map_zone[k]["x"], _map_zone[k]["y"])
            log_to_file("[标定] 陀螺仪符号=%+d（左转累计 %.2f rad，右转累计 %.2f rad）"
                        % (_gyro_sign, _sign_g[0], _sign_g[1]))
        a = _rate_acc.get(c)
        if a is None:
            a = _rate_acc[c] = [0.0, 0.0]
        a[0] += corrected_angle
        a[1] += dt
        if a[1] >= 0.6:                       # 每累计 0.6s 更新一次该指令的实测角速度
            r = abs(a[0] / a[1])
            if r > 0.2:
                if c in _rate_meas:
                    _rate_meas[c] += (r - _rate_meas[c]) * 0.3
                else:
                    _rate_meas[c] = r
                    log_to_file("[标定] 指令 %s 实测角速度 %.2f rad/s" % (c, r))
            a[0] = 0.0
            a[1] = 0.0
    elif c == CMD_FWD or c == CMD_FWD_SLOW:
        v = (dL+dR)*0.5*ENC_M_PER_COUNT/dt
        if c in _speed_meas:
            _speed_meas[c] += (v - _speed_meas[c]) * 0.1
        else:
            _speed_meas[c] = v


def dr_world(z, l):
    """车体系 (前向 z, 左向 l) -> 世界坐标 (x, y)。"""
    c = math.cos(_dr_th)
    s = math.sin(_dr_th)
    return _dr_x + z * c - l * s, _dr_y + z * s + l * c


def dr_to(wx, wy):
    """世界坐标目标 -> (距离 m, 转向误差 rad)；误差为正表示目标在左侧，需要左转。"""
    dx = wx - _dr_x
    dy = wy - _dr_y
    return hypot2(dx, dy), wrap_pi(math.atan2(dy, dx) - _dr_th)


def map_update(boxes):
    """把当前画面里的目标物块和本队安全区换算成世界坐标并入地图（只在抬头标定档做）。"""
    global _map_blocks, _map_zone
    if not _dr_map_ok or not odom_ok(now_ms()):
        return
    now = now_ms()
    for role in list(_map_zone):
        if now-_map_zone[role]["t"] > ZONE_MEMORY_MS: del _map_zone[role]
    if now - _imu_frame_t > 300:
        return                                 # 传感器数据没有持续到达：位姿不可信，暂不更新地图
    for b in boxes:
        role = b["role"]
        tp = ground_xy(b)
        if tp is None:
            continue
        if role in ZONE_FRONT:                    # 两个安全区都记下：对方安全区也可以用来定位
            if not zone_box_ok(b) or not (0.3 < tp[0] < 4.0):
                continue
            wx, wy = dr_world(tp[0], tp[1])
            e = _map_zone.get(role)
            if e is None:
                e = _map_zone[role] = {"x": wx, "y": wy, "n": 0, "t": now}
            e["x"] += (wx - e["x"]) * 0.3
            e["y"] += (wy - e["y"]) * 0.3
            e["n"] += 1
            e["t"] = now
        elif role in TARGET_ROLES:
            if not (0.15 < tp[0] < 3.0):
                continue
            if role == ROLE_NORMAL and (tp[0] > GREEN_MAP_Z or b["y2"] >= DISPLAY_HEIGHT-4):
                continue
            wx, wy = dr_world(tp[0], tp[1])
            hit = None
            for e in _map_blocks:
                if e["role"] == role and hypot2(e["x"] - wx, e["y"] - wy) < MAP_MERGE_R:
                    hit = e
                    break
            if hit is None:
                if len(_map_blocks) < 24:
                    _map_blocks.append({"role": role, "x": wx, "y": wy, "n": 1, "t": now})
            else:
                hit["x"] += (wx - hit["x"]) * 0.25
                hit["y"] += (wy - hit["y"]) * 0.25
                hit["n"] += 1
                hit["t"] = now
    i = len(_map_blocks) - 1
    while i >= 0:                            # 删除过期物块
        if now - _map_blocks[i]["t"] > MAP_BLOCK_TTL_MS:
            _map_blocks.pop(i)
        i -= 1


def map_block(role):
    """地图里该角色离车最近的物块（未过期）；没有则返回 None。"""
    best = None
    bd = None
    for e in _map_blocks:
        ttl = 3000 if role == ROLE_NORMAL else MAP_BLOCK_TTL_MS
        if e["role"] != role or now_ms()-e["t"] > ttl:
            continue
        d = hypot2(e["x"] - _dr_x, e["y"] - _dr_y)
        if bd is None or d < bd:
            best = e
            bd = d
    return best


def own_zone_point():
    """本队安全区的位置：优先用看到后记下的位置；没看到过但出发位置已知时，用场地模型里的位置；
    都没有则返回 None。"""
    if START_POSE is not None:
        return ZONE_FRONT[OWN_ZONE_ROLE]
    e = _map_zone.get(OWN_ZONE_ROLE)
    if e is not None and now_ms()-e["t"] <= ZONE_MEMORY_MS:
        return e["x"], e["y"]
    if START_POSE is not None:
        return ZONE_FRONT[OWN_ZONE_ROLE]
    return None


_field_log_t = 0                             # 上一次写定位修正日志的时刻 ms
_field_updates = 0
_field_last = None


def field_correct(boxes, now):
    """用看到的安全区修正航位推算的位置（航向以陀螺仪为准，这里只修正位置）。

    安全区在场地里的位置是已知的（ZONE_FRONT）。把它在画面里的位置换算成坐标，与已知位置
    相比较，差值就是航位推算累计的位置误差。只采用完整、正对、距离合适的检测框。
    """
    global _dr_x, _dr_y, _field_log_t, _field_updates, _field_last
    if START_POSE is None or not _dr_map_ok or not odom_ok(now) or not _sign_done[0]:
        return
    for role in ZONE_FRONT:
        best = None
        for b in boxes:
            if b["role"] == role and zone_box_ok(b) and (best is None or b["w"] * b["h"] > best["w"] * best["h"]):
                best = b
        if best is None:
            continue
        if best["x"] < 10 or best["x"]+best["w"] > DISPLAY_WIDTH-10 or best["y2"] >= DISPLAY_HEIGHT-5:
            continue                        # 检测框贴着画面左右边缘：被截断，中心位置不可靠
        tp = ground_xy(best)
        if tp is None or tp[0] < LANDMARK_MIN_Z or tp[0] > 3.3:
            continue
        if abs(math.atan2(tp[1], tp[0])) > 0.8:
            continue                        # 视角太斜时，检测框中心对应的地面点偏差大
        ox, oy = dr_world(tp[0], tp[1])
        kx, ky = ZONE_FRONT[role]
        ex, ey = kx - ox, ky - oy
        if hypot2(ex, ey) > 0.8:
            continue                        # 偏差过大：多半是误识别或坐标严重出错，不采用（航位推算的误差不应有这么大）
        _dr_x += ex * LANDMARK_K
        _dr_y += ey * LANDMARK_K
        _field_updates += 1
        _field_last = now
        if now - _field_log_t >= LANDMARK_LOG_MS:
            _field_log_t = now
            log_to_file("[定位] 看到 %s：按推算它在(%.2f,%.2f)，场地已知位置(%.2f,%.2f)，本次位置修正(%+.2f,%+.2f)"
                        % (role, ox, oy, kx, ky, ex * LANDMARK_K, ey * LANDMARK_K))



# ---- 视觉任务相位（可信里程辅助导航） ----
# 推行闭环全部用 ground_xy 的车体系 (z,l) 相对量 + 本队安全区贴纸视觉锚点：
#   开局冲散 → 找目标 → 开爪抓取推行 → 找本队安全区 → 送区释放 → 回撤
P_BREAK    = 0    # 开局冲散（原地旋转找簇 → 对准 → 直行冲散，找不到跳过）
P_SEEK     = 1    # 找目标（旋转扫描 → 对准 → 逼近到抓取距离）
P_PUSH     = 2    # 抓取推行（开爪 → 慢速前进夹住目标，贴地随车）
P_NAV_ZONE = 3    # 找本队安全区（旋转扫描 → 对准对应半区中心）
P_DELIVER  = 4    # 送区（朝半区推行 → 目标越过围栏后关爪释放）
P_RETREAT  = 5    # 回撤（倒车拉开，回到找目标）

# ---- 推行闭环阈值 ----
# 找目标/逼近（P_SEEK）
SEEK_SCAN_MS = 10000         # 分段旋转并留出停车观察帧
SEEK_NEAR_Z = 0.35           # 逼近停止：目标 z<=此值判定到抓取距离
SEEK_ALIGN_TOL = 0.04        # 逼近对准死区 m（远距离像素噪声大，放宽到 4cm 减少抽动）
SEEK_BLIND_MS = 700          # 扫不到目标时盲前进时长 ms（拉开视角）
EMPTY_MS = 15000             # 本段连续扫不到目标超时：判定本段无剩余，换下一段

# 抓取推行（P_PUSH）
PUSH_ALIGN_TOL = 0.03        # 抓取对准死区 m（放宽到 3cm 减少抽动，60mm 爪仍可夹住 40mm 块）
PUSH_TIMEOUT_MS = 10000      # 抓取直进超时（超时判失败，回找目标）
GREEN_MAP_Z = 1.20           # 远于实测可靠段时只用绿块方位，不记入持久地图
LOOK_DOWN_Z = 0.10           # 最后一次完整绿框测距减去有符号前进里程
UP_ANCHOR_Z = 0.275          # 在抬头图像底边截断前，停车复核视距
ANCHOR_MIN_Z = 0.20
NEAR_TRAVEL_MAX = 0.22       # 保留原低头可见目标的行程保护，与抬头的 10 cm 切换点独立
NEAR_TIMEOUT_MS = 8500

# 安全区（P_NAV_ZONE / P_DELIVER）
NAV_BUDGET_MS = 120000       # 单次携物导航和送区共用，不因丢框重新计时
NAV_STALL_MS = 7000          # 连续执行同一动作时，距离或角误差必须改善
NAV_STANDOFF_M = 0.75        # 里程估算到达近边前即停止无视觉前进
NAV_SCAN_RAD = 2*math.pi + 0.08  # 完整一圈加少量重叠，按 IMU 净转角计算
# No verified release distance exists: stop at the approach limit for calibration.
ZONE_DROP_Z = None              # Set ONLY after measured release-position calibration (metres).
ZONE_CONFIRM_FRAMES = 3
ZONE_CONFIRM_MS = 200
ZONE_APPROACH_STOP_Z = 0.55
ZONE_NEAR_Z = 0.55           # 送区逼近停止：安全区贴纸 z<=此值判定到位（距离判断 *2.3：0.45→1.03）
ZONE_ALIGN_TOL = 0.04        # 送区对准死区 m（安全区宽，可放宽）
ZONE_FAST_MS = 1000          # 对准安全区后快速直行时长 ms（先快冲逼近，再慢速用距离判断）
ZONE_RED_MIN_AREA = 20000    # 红橙混淆回退：误识别成 casualty 的红安全区最小面积（画面 640x480 的 ~6.5%）
ZONE_RED_MIN_Y2 = 300        # 红橙混淆回退：误识别框底边 y 下限（贴地；画面高 480，>300 表示底边在下 3/8 以下）

# 回撤（P_RETREAT）
RETREAT_MS = 900             # 释放后倒车时长 ms

# ---- 开局冲散（纯视觉：不按世界坐标过滤，位姿漂移会把已识别物块算到界外） ----
BREAK_GROUP_M = .40         # 同一物块堆成员间的地面距离上限
BREAK_ALIGN_RAD = .07       # 启动前约 4 度，并同时限制横向偏差
BREAK_NUDGE_M = .10         # 地面点进入近景后，有视觉时继续短推的里程上限
BREAK_SKIP_MS = 12000        # 分段寻找物块簇；超时转入找绿块

# ---- 慢转控制（纯视觉只按像素/角误差闭环，不再积分线速度） ----
SLOW_TURN_CMD_OK = True      # STM32 是否已烧录 9/0 慢转固件（True=用平滑慢转；False=用 2/3 占空比脉冲）
TURN_FINE_TOL = 0.008        # 慢转收敛死区 rad（≈0.46°）
TURN_DUTY_MAX = 6            # 慢转脉冲最大占空比 1/6（30fps 下停 5 帧≈0.17s）


class Mission:
    def __init__(self, uart):
        self.uart = uart
        self.t_last = 0.0               # 最近一次 tick 的时刻（日志用）
        self.t0 = 0.0                   # 首次 tick 的时刻（日志从 0 计时）
        self.dt = 0.033                 # 上一帧主循环周期 s（转向占空比用）
        self.duty_i = 0                 # 慢转脉冲计数器
        self.i = 0
        self.pc = 0
        self.delivered = 0
        self.first_done = False
        self.pick = None
        self.done = False
        self.t_ph = 0.0
        self.log = []
        self.ph = P_BREAK
        self.sp = 0
        self.s = {}
        self.cam_down = False           # 相机当前是否低头（push 低头确认爪前目标）
        self.cam_t0 = 0                 # 俯仰切换时刻（延迟 250ms 再切公式，等舵机走完）
        self.cam_target = False
        self.own_zone_role = OWN_ZONE_ROLE   # 本队安全区角色（由 OWN_COLOR 决定）
        # 作业顺序：先绿→物资区（规则：先送 1 绿），再黑→物资区，最后橘→伤员区。
        # 纯视觉下「半区」由 zone_sub_cx(zone, role) 用安全区贴纸画面左右判断，不用世界 x。
        self.PHASES = [
            {"roles": (ROLE_NORMAL,)},
            {"roles": (ROLE_CORE,)},
            {"roles": (ROLE_CASUALTY,)},
        ]
        self.phase_i = 0
        self.wraps = 0                  # 已空扫绕场轮数（连续 2 轮无目标才结束）
        self.calibration_hold = False
        self.hold_reason = ""
        self.last_reject = None
        self.link_fault = False
        self.motion_ttl = 300
        self.zone_history = None
        self.nav_start = None
        self.release_attempts = 0
        self.round_had_target = False
        self.fail_streak = 0            # 连续推行/送区失败计数（超过阈值换段兜底）

    # ---------- 基础动作 ----------
    def turn(self, err):
        """原地转：大误差用快转（2/3），小误差走占空比微调。

        实车主循环 ~30fps，快转单帧 ~3.4°，对准死区只有 0.5~2.3°，一步就跨过
        死区；所以小误差必须减速，不能一直满速发转向指令。
        """
        self.pc += 1
        if abs(err) < 0.12:
            return self.turn_slow(err)
        self.duty_i = 0
        return CMD_LEFT if err > 0 else CMD_RIGHT

    def turn_slow(self, err):
        if abs(err) <= TURN_FINE_TOL:
            return CMD_STOP
        cl, cr = (CMD_LEFT_SLOW, CMD_RIGHT_SLOW) if SLOW_TURN_CMD_OK else (CMD_LEFT, CMD_RIGHT)
        c = cl if err > 0 else cr
        rate = _rate_meas.get(c, RATE_TURN_SLOW if SLOW_TURN_CMD_OK else RATE_TURN)
        # STM32 ends the pulse, even if the next inference frame is late.
        self.motion_ttl = max(20, min(150, int(abs(err)/max(rate, 0.2)*700)))
        return c

    def scan_step(self):
        n=self.s.get("scan_step",0)
        self.s["scan_step"]=(n+1)%3
        self.motion_ttl=180
        return CMD_STOP if n==2 else CMD_RIGHT

    def pile_center(self, pts):
        # 只用可转运物组成局部密集组；一个孤立的近块不代表整堆。
        best=None; rank=None
        for _,z,l in pts:
            neighbors=[p for p in pts if (p[1]-z)**2+(p[2]-l)**2 <= BREAK_GROUP_M**2]
            if len(neighbors)<2: continue
            n=len(neighbors)
            cz=sum(p[1] for p in neighbors)/n; cl=sum(p[2] for p in neighbors)/n
            score=(-n,cz+.4*abs(cl))
            if rank is None or score<rank: best=(cz,cl,n);rank=score
        return best

    def break_cluster(self, boxes, now):
        pts=[]
        for b in boxes:
            if b["role"] in TARGET_ROLES:
                p=ground_xy(b)
                if p is not None and .15<p[0]<2.6: pts.append((b["role"],p[0],p[1]))
        pts.sort(key=lambda p:p[1])
        pts=pts[:24]
        group=self.pile_center(pts)
        greens=[p for p in pts if p[0]==ROLE_NORMAL]
        edge_green=any(gz<=GREEN_MAP_Z and gz<=pts[0][1]+.12 and
                       not any(oz<gz-.025 and abs(ol-gl*oz/gz)<.09 for _,oz,ol in pts)
                       for _,gz,gl in greens)
        if greens and (not group or greens[0][1]<=.60 or edge_green):
            self.add_log("堆区可见绿块 z=%.2f，转找绿块"%greens[0][1])
            return CMD_STOP,True
        if now-self.s.setdefault("break0",now)>=BREAK_SKIP_MS:
            self.add_log("开局搜索或逼近到时，转找绿块")
            return CMD_STOP,True
        if group is None:
            self.s["aligned"]=0
            if self.sp: self.add_log("物块堆跟踪中断，停止冲散"); return CMD_STOP,True
            return self.scan_step(),False
        z,l,n=group
        angle=math.atan2(l,z)
        last=self.s.get("pile")
        gap=now-self.s.get("pile_t",now)
        jump=last is not None and (abs(last[0]-z)>.30 or abs(last[1]-l)>.20 or gap>500)
        self.s["pile"]=(z,l);self.s["pile_t"]=now
        if jump:
            self.s["aligned"]=0
            if self.sp: self.add_log("物块堆位置跳变，停止冲散"); return CMD_STOP,True
        # 用当前帧重新瞄准。停车复核后才前进。
        if abs(angle)>BREAK_ALIGN_RAD or abs(l)>.07:
            self.s["aligned"]=0
            if now-self.s.get("aim_log",-1000)>=900:
                self.s["aim_log"]=now
                self.add_log("冲堆纠偏 n=%d z=%.2f l=%+.2f 角=%+.1f度"%(n,z,l,math.degrees(angle)))
            return self.turn_slow(angle),False
        if self.s.get("aligned",0)<3:
            if _telemetry.get("motion")==CMD_STOP:
                self.s["aligned"]=self.s.get("aligned",0)+1
            else: self.s["aligned"]=0
            if self.s["aligned"]<3: return CMD_STOP,False
        if not self.sp:
            self.sp=1
            self.s["start_travel"]=_travel; self.s["limit"]=min(z+.05,1.4)
            self.add_log("冲堆已对准 n=%d z=%.2f l=%+.2f，按视觉逼近"%(n,z,l))
        if not odom_ok(now) or _travel-self.s["start_travel"]>=self.s["limit"]:
            self.add_log("冲堆里程到限或不可用，转找绿块");return CMD_STOP,True
        if z<=.36 and "nudge" not in self.s: self.s["nudge"]=_travel
        if "nudge" in self.s and _travel-self.s["nudge"]>=BREAK_NUDGE_M:
            self.add_log("堆前短推完成，转找绿块");return CMD_STOP,True
        self.motion_ttl=180
        return (CMD_FWD_SLOW if z<=.60 or "nudge" in self.s else CMD_FWD),False

    def vis_pick(self, boxes, role, z_lo=0.10, z_hi=0.95, rel=None, full=False):
        """在视野里挑「目标块」-> (z, l)（车体系，ground_xy，纯视觉不依赖 pose）。

        已锁定时排除横向或纵向跳变过大的候选。首次选择兼顾前向距离与横向偏移。
        """
        best = None
        best_k = None
        second = None
        pts=[]
        for b in boxes:
            if b["role"] not in TARGET_ROLES+(ROLE_DANGER,): continue
            xy=ground_xy(b)
            if xy is not None: pts.append((b,xy))
        for b,tp in pts:
            if b["role"] != role:
                continue
            if full and (b["x"]<=2 or b["x"]+b["w"]>=DISPLAY_WIDTH-2 or
                         b["y"]<=2 or b["y2"]>=DISPLAY_HEIGHT-3): continue
            z, l = tp
            if not (z_lo < z < z_hi):
                continue
            if rel is not None:
                if (abs(z-rel[0]) > max(0.11,0.25*rel[0]) or
                        abs(l-rel[1]) > max(0.07,0.24*rel[0])):
                    continue
                key = (abs(l - rel[1]) + 0.5 * abs(z - rel[0]),)
            else:
                # 多块时优先选前方较空的一块。只有一个目标时，挡路不构成停车条件。
                score=z+.75*abs(l)
                if role==ROLE_NORMAL and len(pts)>1:
                    if any(o is not b and oz<=z+.02 and abs(ol-l*oz/z)<.075
                           for o,(oz,ol) in pts): score+=.40
                    reject=self.last_reject
                    if reject and 0<=now_ms()-reject[2]<5000 and odom_ok(now_ms()):
                        x,y=dr_world(z,l)
                        if hypot2(x-reject[0],y-reject[1])<.16: score+=.50
                key = (score, abs(l))
            if best_k is None or key < best_k:
                second=best_k
                best_k = key
                best = (z, l)
            elif second is None or key<second:
                second=key
        if (rel is not None and second is not None and (full or (role==ROLE_NORMAL and not self.first_done))
                and second[0]-best_k[0]<.012): return None
        return best

    def _carried_role(self, boxes):
        candidates = []
        for b in boxes:
            # ROI is deliberately explicit and must be checked with the actual claw image.
            if not (DISPLAY_WIDTH*0.35 <= b["cx"] <= DISPLAY_WIDTH*0.65 and
                    b["y2"] >= DISPLAY_HEIGHT*0.60):
                continue
            if b["role"] == ROLE_DANGER:
                return ROLE_DANGER
            if b["role"] in TARGET_ROLES:
                candidates.append(b)
        return candidates[0]["role"] if len(candidates) == 1 else None

    # ---------- 纯视觉推行闭环（放弃航位推算/世界坐标） ----------
    def next_target(self):
        """选当前段目标角色写入 self.pick（只记角色，不记世界坐标）。"""
        role = self.PHASES[self.phase_i]["roles"][0]
        self.pick = {"role": role}
        return role

    def advance_phase(self, empty=False):
        self.t_ph = self.t_last
        if not empty:
            self.round_had_target = True
            self.wraps = 0
        self.phase_i += 1
        if self.phase_i >= len(self.PHASES):
            self.phase_i = 0
            self.wraps = 0 if self.round_had_target else self.wraps+1
            self.round_had_target = False
            if self.wraps >= 2: self.done = True
        self.fail_streak = 0

    def seek_block(self, boxes, now):
        """找目标块（P_SEEK）：原地旋转扫描 → 对准（l→0）→ 快速直行逼近到抓取距离。

        纯视觉不依赖 pose。找不到持续右转扫全场，超 SEEK_SCAN_MS 盲前进拉开视角；
        本段连续扫不到超 EMPTY_MS 判定无剩余，自动换下一段。
        """
        role = self.pick["role"]
        # 需求③：首次找绿锁定一个绿块跨帧追踪（只追一个，不因画面多个绿块来回跳）；
        # 二次及以后不锁定，每帧追最近的。
        rel = None
        if role == ROLE_NORMAL and not self.first_done:
            rel = self.s.get("lock_rel")
        tp = self.vis_pick(boxes, role, z_lo=0.12, z_hi=2.6, rel=rel)
        if tp is None and rel is not None:
            if now-self.s.get("lost_log",-2500)>=2500:
                self.s["lost_log"]=now
                self.add_log("首块暂时丢失或有歧义，原地复看原锁定")
            self.t_ph=now
            return CMD_STOP, False
        if tp is not None:
            self.s.pop("lost_lock", None)
            self.s.pop("t_dr", None)
            self.round_had_target = True
            self.wraps = 0
            self.s.pop("empty0", None)
            self.s.pop("fwd0", None)
            z, l = tp
            self.s["lock_rel"] = (z, l)
            self.s["z_seen"] = z
            if role == ROLE_NORMAL and not self.first_done and rel is None:
                self.s["lock_rel"] = (z, l)      # 首次锁定唯一绿块
            if z <= SEEK_NEAR_Z and abs(l)<=PUSH_ALIGN_TOL:
                self.s["lock"] = (z, l)          # 锁定相对量，供 push 跨帧匹配
                self.add_log("逼近到位 %s z=%.2f l=%+.3f" % (role, z, l))
                return CMD_STOP, True
            if abs(l) > (PUSH_ALIGN_TOL if z<=SEEK_NEAR_Z else SEEK_ALIGN_TOL):
                return self.turn_slow(math.atan2(l, z)), False
            if z <= 0.55 or (role==ROLE_NORMAL and z>GREEN_MAP_Z):
                return CMD_FWD_SLOW, False
            return CMD_FWD, False
        # 航位推算对准：目标暂时看不到，但地图里记有最近见过的同类物块 -> 先转向它的世界方位，再慢速靠近
        lm = map_block(role) if odom_ok(now) else None
        if lm is not None:
            dist, err = dr_to(lm["x"], lm["y"])
            if "t_dr" not in self.s:
                self.s["t_dr"] = now
            if dist < DR_NEAR_M or now - self.s["t_dr"] > DR_APPROACH_MS:
                _map_blocks.remove(lm)               # 到了记忆位置仍看不到：地图项过期，退回视觉扫描
                self.s.pop("t_dr", None)
            else:
                if abs(err) > DR_ALIGN_TOL:
                    return self.turn(err), False
                return CMD_FWD_SLOW, False
        self.s.pop("t_dr", None)
        # 没扫到：原地旋转扫描；超时盲前进拉开视角再继续扫
        t0 = self.s.get("scan0", now)
        self.s["scan0"] = t0
        empty0 = self.s.get("empty0", now)
        self.s["empty0"] = empty0
        if now - empty0 > EMPTY_MS:
            if not self.first_done:
                # 首运未完成：规则要求必须先转运 1 个绿块，本段无目标也不换段，持续找
                self.add_log("首运未完成，持续找绿块（不换段）")
                self.s["empty0"] = now
            else:
                self.add_log("本段无 %s 目标，换下一段" % role)
                self.advance_phase(empty=True)
                if self.done:
                    return CMD_STOP, True
                self.next_target()
                self.s.pop("empty0", None)
                self.s.pop("scan0", None)
                self.s.pop("fwd0", None)
        if now - t0 > SEEK_SCAN_MS:
            if self.s.get("fwd0") is None:
                self.s["fwd0"] = now
            if now - self.s["fwd0"] < SEEK_BLIND_MS:
                return CMD_FWD_SLOW, False
            self.s.pop("fwd0", None)
            self.s["scan0"] = now
        # 无物块：快转扫全场（需求②先快后慢：出现物块后由对准逻辑切慢转）
        return self.scan_step(), False

    # ---------- 相机俯仰 ----------
    def set_cam(self, down):
        global _dr_map_ok
        if self.cam_down != down:
            self.cam_down = down
            self.cam_target = down
            self.cam_t0 = now_ms()
            _dr_map_ok = False
            self.add_log("[相机] " + ("低头" if down else "抬头"))
        self.uart.send((CMD_CAM_DOWN if down else CMD_CAM_UP)+"\n")

    def update_cam(self, now):
        global _dr_map_ok
        self.uart.send((CMD_CAM_DOWN if self.cam_down else CMD_CAM_UP)+"\n")
        expected = CMD_CAM_DOWN if self.cam_down else CMD_CAM_UP
        if _telemetry is None or _telemetry["camera"] != expected:
            self.cam_t0 = now
            _dr_map_ok = False
            return False
        if now-self.cam_t0 < CAM_SETTLE_MS:
            _dr_map_ok = False
            return False
        _set_cam_pitch(self.cam_down)
        return True

    def stable_zone(self, boxes, now):
        zone = pick_zone(boxes, OWN_ZONE_ROLE)
        if zone is None:
            self.zone_history = None
            return None
        h = self.zone_history
        if (h is None or now-h["t"] > 500 or abs(zone["cx"]-h["cx"]) > 60
                or abs(zone["y2"]-h["y2"]) > 50):
            h = {"n": 0, "start": now}
        h.update(n=h["n"]+1, t=now, cx=zone["cx"], y2=zone["y2"])
        self.zone_history = h
        return zone if h["n"] >= ZONE_CONFIRM_FRAMES and now-h["start"] >= ZONE_CONFIRM_MS else None

    def grip_fail(self, reason):
        self.pick["carry"] = False
        if self.cam_down and "up_world" in self.s:
            x,y=self.s["up_world"]
            self.last_reject=(x,y,now_ms())
        self.fail_streak += 1
        self.uart.send(CMD_CLAW_OPEN+"\n")
        self.add_log("抓取放弃：%s，开爪后回撤" % reason)
        return CMD_STOP, True

    def near_box(self, boxes, role):
        # 低头俯角未做米制标定。按真实像素跟踪，不用低头估距判断接触。
        local = [b for b in boxes if DISPLAY_WIDTH*.20 < b["cx"] < DISPLAY_WIDTH*.80
                 and b["y2"] > DISPLAY_HEIGHT*.12 and b["role"] in TARGET_ROLES+(ROLE_DANGER,)]
        # 危险或其他块的大框即使中心在画面侧方，也可能跨入爪口。
        jaw=[b for b in boxes if b["role"] in TARGET_ROLES+(ROLE_DANGER,) and
             b["x"]<CX+64 and b["x"]+b["w"]>CX-64 and b["y2"]>=DISPLAY_HEIGHT*.60]
        if any(b["role"]==ROLE_DANGER for b in jaw):return None,"危险块"
        if any(b["role"]!=role for b in jaw):return None,"爪前异物"
        if len(jaw)>1:return None,"爪前多个物块"
        targets=[b for b in local if b["role"]==role]
        if not targets:return None,"未见目标"
        prior=self.s.get("near_box")
        if jaw:
            b=jaw[0]
            if not any(b is t for t in targets):return None,"目标偏出跟踪区"
        elif prior:
            score=lambda t:abs(t["cx"]-prior[0])+abs(t["cy"]-prior[1])
            targets.sort(key=score)
            if len(targets)>1 and score(targets[1])-score(targets[0])<12: return None,"近景目标不明确"
            b=targets[0]
        else:
            score=lambda t:abs(t["cx"]-CX)-.22*t["y2"]
            targets.sort(key=score)
            if len(targets)>1 and score(targets[1])-score(targets[0])<12: return None,"近景目标不明确"
            b=targets[0]
        if b["x"]<=2 or b["x"]+b["w"]>=DISPLAY_WIDTH-2: return None,"框侧边截断"
        prior=self.s.get("near_box")
        if prior and (abs(b["cx"]-prior[0])>75 or abs(b["cy"]-prior[1])>85 or
                      not .55<=b["w"]/max(1,prior[2])<=1.8):
            return None,"近景框跳变"
        self.s["near_box"]=(b["cx"],b["cy"],b["w"])
        return b,"OK"

    def at_jaw(self,b):
        # 初值参考旧实车低头画面。框底允许贴底，外侧或远处的小框不能触发闭爪。
        w_min,h_min=(110,100) if b["role"]==ROLE_NORMAL else (64,58)
        return (abs(b["cx"]-CX)<=64 and b["cy"]>=DISPLAY_HEIGHT*.58 and
                b["y2"]>=DISPLAY_HEIGHT*.82 and b["w"]>=w_min and b["h"]>=h_min)

    def stop_near_odom(self,reason):
        self.calibration_hold=True
        self.hold_reason="NEAR ODOM"
        self.add_log("10cm 接近中止，停车：%s"%reason)
        return CMD_STOP,False

    def approach_10cm(self,boxes,now):
        # 抬头图像覆盖不到 10 cm。起点在停车时用完整框确定，此段不给其他绿框重新定距。
        s=self.s
        moved=_wheel_s-s["wheel0"]
        left=s["anchor_z"]-moved
        s["left_z"]=left
        if (not odom_ok(now) or _telemetry["claw"]!=CMD_CLAW_OPEN or
                _telemetry["motion"] not in (CMD_STOP,CMD_FWD_SLOW)):
            return self.stop_near_odom("里程或底盘/爪回报异常")
        if abs(wrap_pi(_dr_th-s["anchor_th"]))>.14 or moved < -.005:
            return self.stop_near_odom("偏航或反向位移")
        if left<LOOK_DOWN_Z-.04: return self.stop_near_odom("超出预定行程")
        if left<=LOOK_DOWN_Z+.0005 or s.get("arrived"):
            s["arrived"]=True
            if now-s.setdefault("at10_t",now)>1500: return self.stop_near_odom("到点后停车未确认")
            if _telemetry["motion"]!=CMD_STOP or abs(_enc_v)>.025: return CMD_STOP,False
            self.sp=2; s["near_t"]=now; s["travel0"]=_travel
            self.set_cam(True)
            self.add_log("开爪停车切低头 role=%s 基准=%.3f 前进=%.3f 剩余估算=%.3f m"%
                         (self.pick["role"],s["anchor_z"],moved,left))
            return CMD_STOP,False
        if left>=.225:
            p=self.vis_pick(boxes,self.pick["role"],.08,1.2,(left,s["anchor_l"]),full=True)
            if p is None or abs(p[0]-left)>.045 or abs(p[1]-s["anchor_l"])>.035:
                s.setdefault("vis_wait",now)
                self.t_ph=now
                return CMD_STOP,False
        if "vis_wait" in s:
            s["drive0"]+=now-s.pop("vis_wait");s["progress_t"]=now
        if now-s["drive0"]>6500: return self.stop_near_odom("短程超时")
        if moved-s["progress"]>=.002:
            s["progress"]=moved; s["progress_t"]=now
        elif now-s["progress_t"]>1200: return self.stop_near_odom("无可用前进增量")
        speed=max(.075,abs(_enc_v))
        self.motion_ttl=max(55,min(180,int(750*(left-LOOK_DOWN_Z)/speed)))
        return CMD_FWD_SLOW,False

    def review_here(self,now,why):
        # 已经到达近点。复看时不开车，不重新累计一段 10 cm 接近里程。
        s=self.s
        self.uart.send(CMD_CLAW_OPEN+"\n")
        self.pick["carry"]=False
        s["jaw_n"]=s["carry_n"]=0
        s.pop("echo0",None)
        s["near_t"]=self.t_ph=now
        if self.sp==3:
            s["reopen_t"]=now
            self.sp=2
        if now-s.get("review_log",-2500)>=2500:
            s["review_log"]=now
            self.add_log("停车开爪原地复看：%s"%why)
        if now-s.setdefault("miss0",now)>=1500 and not s.get("peek_used"):
            self.set_cam(False)
            self.sp=5
            s["peek_used"]=True
        return CMD_STOP,False

    def push(self, boxes, now):
        role=self.pick["role"]
        if self.sp==4: return self.approach_10cm(boxes,now)
        if self.sp==5:
            # update_cam 已确认抬头档。只观测，不采用别的绿框重新出发。
            if now-self.s.setdefault("peek_t",now)>=650:
                self.set_cam(True);self.sp=2;self.s["near_t"]=now
            return CMD_STOP,False
        if self.sp in (0,1):
            lock=self.s.get("lock")
            tp=self.vis_pick(boxes,role,z_lo=.08,z_hi=1.2,rel=lock)
            if tp is None:
                self.s["anchor_n"]=0
                if now-self.s.get("lost_log",-2500)>=2500:
                    self.s["lost_log"]=now
                    self.add_log("抬头锁定不清，停车等原目标")
                self.t_ph=now
                self.s["t0"]=now
                return CMD_STOP,False
            self.s.pop("miss0",None)
            self.s["lock"]=tp
            z,l=tp
            if self.sp==0:
                self.uart.send(CMD_CLAW_OPEN+"\n")
                self.s["t0"]=now
                self.sp=1
                return CMD_STOP,False
            if now-self.s.get("t0",now)>PUSH_TIMEOUT_MS:
                return self.grip_fail("抬头逼近超时")
            if _telemetry["claw"]!=CMD_CLAW_OPEN:
                self.s.pop("open0",None)
                if now-self.s["t0"]>1800: return self.grip_fail("未收到开爪回报")
                return CMD_STOP,False
            if now-self.s.setdefault("open0",now)<350: return CMD_STOP,False
            if abs(l)>(.020 if z<=UP_ANCHOR_Z else PUSH_ALIGN_TOL):
                self.s["anchor_n"]=0
                return self.turn_slow(math.atan2(l,z)),False
            if z>UP_ANCHOR_Z:
                self.s["anchor_n"]=0
                return CMD_FWD_SLOW,False
            full=self.vis_pick(boxes,role,.08,1.2,lock,full=True)
            if (not odom_ok(now) or full is None or full!=tp or z<ANCHOR_MIN_Z or
                    _telemetry["motion"]!=CMD_STOP or abs(_enc_v)>.025):
                self.s["anchor_n"]=0
                return CMD_STOP,False
            if (now-self.s.get("anchor_t",now)>500 or
                    abs(z-self.s.get("sample_z",z))>.015 or abs(l-self.s.get("sample_l",l))>.012):
                self.s["anchor_n"]=0
            self.s["anchor_n"]=self.s.get("anchor_n",0)+1
            self.s["anchor_t"]=now;self.s["sample_z"]=z;self.s["sample_l"]=l
            if self.s["anchor_n"]<2: return CMD_STOP,False
            self.s.update(anchor_z=z,anchor_l=l,anchor_th=_dr_th,wheel0=_wheel_s,
                          drive0=now,progress=0,progress_t=now,up_world=dr_world(z,l))
            self.sp=4
            self.add_log("锁定近距基准 z=%.3f l=%+.3f 目标剩余=%.2f m"%(z,l,LOOK_DOWN_Z))
            return CMD_STOP,False

        # tick 已核对云台回报并等待稳定。换档后的第一个有效画面从这里使用。
        if not self.cam_down or _telemetry["camera"]!=CMD_CAM_DOWN: return CMD_STOP,False
        b,why=self.near_box(boxes,role)
        self.log_dets("低头夹取",boxes,now,"步骤=%d 候选=%s 回报爪=%s" %
                      (self.sp,why,_telemetry["claw"]),ms=900)
        stopped=_telemetry.get("motion")==CMD_STOP
        if self.sp==2:
            if "reopen_t" in self.s:
                if _telemetry["claw"]!=CMD_CLAW_OPEN:
                    if now-self.s["reopen_t"]>2000:
                        self.calibration_hold=True;self.hold_reason="CLAW ACK"
                    return CMD_STOP,False
                if now-self.s.setdefault("open_again",now)<350: return CMD_STOP,False
                self.s.pop("reopen_t");self.s.pop("open_again")
            if _telemetry["claw"]!=CMD_CLAW_OPEN: return self.grip_fail("开爪回报丢失")
            if b is None: return self.review_here(now,why)
            if now-self.s["near_t"]>NEAR_TIMEOUT_MS: return self.grip_fail("低头逼近超时")
            self.s.pop("miss0",None)
            if self.at_jaw(b):
                if now-self.s.get("jaw_t",now)>500: self.s["jaw_n"]=0
                self.s["jaw_t"]=now
                self.s["jaw_n"]=self.s.get("jaw_n",0)+1 if stopped else 0
                if self.s["jaw_n"]>=3:
                    self.uart.send(CMD_CLAW_CLOSE+"\n")
                    self.sp=3; self.s["close0"]=now
                    self.add_log("低头爪口连续确认，开始闭爪 %s 框=(%d,%d,%d,%d)" %
                                 (role,b["cx"],b["cy"],b["w"],b["h"]))
                return CMD_STOP,False
            self.s["jaw_n"]=0
            if abs(b["cx"]-CX)>45:
                return self.turn_slow(math.atan2(CX-b["cx"],CAM_FX)),False
            if not odom_ok(now) or _travel-self.s["travel0"]>=NEAR_TRAVEL_MAX:
                return self.grip_fail("低头里程无效或行程到限")
            self.motion_ttl=150
            return CMD_FWD_SLOW,False

        # 只在低头、停车且闭爪已回报后开始新的计数；不复用闭爪前的三帧。
        if why in ("危险块","爪前异物","爪前多个物块"): return self.review_here(now,why)
        if _telemetry["claw"]!=CMD_CLAW_CLOSE or not stopped:
            self.s.pop("echo0",None); self.s["carry_n"]=0
        else:
            t=self.s.setdefault("echo0",now)
            if now-t>=400:
                if now-self.s.get("carry_t",now)>500: self.s["carry_n"]=0
                self.s["carry_t"]=now
                self.s["carry_n"]=self.s.get("carry_n",0)+1 if b and self.at_jaw(b) else 0
                if self.s["carry_n"]>=3:
                    self.pick["carry"]=True
                    self.add_log("闭爪后低头连续确认 %s，转送区" % role)
                    self.set_cam(False)
                    return CMD_STOP,True
        if now-self.s["close0"]>=2600: return self.review_here(now,"闭爪后未确认同类物块或未收到回报")
        return CMD_STOP,False

    def log_dets(self, tag, boxes, now, note="", ms=500):
        """限频（默认 0.5 秒一次）记录当前画面里的全部检测框：角色、尺寸、位置。

        用来排查「识别到了却不对准」和误识别（例如把机械爪当成安全区或物块）。
        """
        if now - self.s.get("log_t", 0) < ms:
            return
        self.s["log_t"] = now
        parts = []
        for b in boxes:
            parts.append("%s:%dx%d@(%d,%d)" % (b["role"], b["w"], b["h"], b["cx"], b["cy"]))
        self.add_log("[%s] %s  检测框: %s" % (tag, note, " ".join(parts) if parts else "无"))

    def nav_trace(self, mode, boxes, now):
        s = self.s
        if now-s.get("trace_t",-3000) < (800 if s.get("trace_mode") != mode else 2000):
            return
        s["trace_t"], s["trace_mode"] = now, mode
        raw = [b for b in boxes if b["role"] == OWN_ZONE_ROLE]
        b = max(raw, key=lambda item:item["w"]*item["h"]) if raw else None
        shape = ("%dx%d@%d,%d/%.2f" % (b["w"], b["h"], b["cx"], b["y2"], b["conf"])) if b else "-"
        valid = sum(1 for b in raw if zone_box_ok(b) and ground_xy(b) is not None)
        n = self.zone_history["n"] if self.zone_history else 0
        self.add_log("[送区导航] %s 位姿=(%.2f,%.2f,%.0f度) 扫描=%.0f度 本队候选=%d 最大框=%s 可用=%d 连续=%d" %
                     (mode,_dr_x,_dr_y,math.degrees(_dr_th),math.degrees(s.get("sweep",0)),len(raw),shape,valid,n))

    def nav_move(self, mode, remain, eps, cmd, now):
        # 只累计向目标的净进展。来回摆动不能不断刷新进展时间。
        s = self.s
        if s.get("watch") != mode or remain <= s["best"]-eps:
            s.update(watch=mode,best=remain,progress_t=now)
        elif now-s["progress_t"] >= NAV_STALL_MS:
            self.calibration_hold=True
            self.hold_reason="NAV STALL"
            self.add_log("携物导航无进展，停车保留物块 动作=%s 剩余=%.3f" % (mode,remain))
            return CMD_STOP,False
        return cmd, False

    def nav_turn(self, err):
        # 实跑推理约 4 帧/秒，中小角误差使用有期限的慢转脉冲。
        return self.turn_slow(err) if abs(err)<0.45 else self.turn(err)

    def nav_zone(self, boxes, now):
        s = self.s
        zone = self.stable_zone(boxes, now)
        if zone is not None:
            z, l = ground_xy_uv(zone_sub_cx(zone, self.pick["role"]), zone["y2"])
            self.nav_trace("视觉对准",boxes,now)
            s.pop("scan_th",None)
            if abs(l) > ZONE_ALIGN_TOL:
                return self.nav_move("半区对准",abs(l),.012,self.nav_turn(math.atan2(l,z)),now)
            self.add_log("安全区半区确认 z=%.2f l=%+.2f" % (z, l))
            return CMD_STOP, True
        if self.zone_history is not None:
            self.nav_trace("停车确认候选",boxes,now)
            # 这一帧本来就必须停车，不能把等待识别计为电机堵转。
            s.pop("watch",None)
            return CMD_STOP, False
        if not s.get("scan_near") and START_POSE is not None and odom_ok(now) and _sign_done[0]:
            ax, ay = ZONE_APPROACH[OWN_ZONE_ROLE]
            dist, err = dr_to(ax, ay)
            fx, fy = ZONE_FRONT[OWN_ZONE_ROLE]
            lateral = abs(_dr_x-fx)
            gap = (fy-_dr_y)*ZONE_SIDE[OWN_ZONE_ROLE]
            if lateral > .30: s.pop("at_stage",None)
            if lateral <= .20 and gap <= 1.55: s["at_stage"] = True
            if lateral <= .30 and gap <= NAV_STANDOFF_M:
                s["scan_near"] = True
            elif not s.get("at_stage"):
                s.pop("scan_th",None)
                self.nav_trace("去待命点",boxes,now)
                if abs(err) > .12:
                    return self.nav_move("待命点转向",abs(err),.04,self.nav_turn(err),now)
                return self.nav_move("去待命点",dist,.035,CMD_FWD_SLOW,now)
            else:
                # 从当前位姿看向本队近边中点，补偿横向偏移。
                s.pop("scan_th",None)
                _, err = dr_to(fx,fy)
                self.nav_trace("沿通道接近",boxes,now)
                if abs(err) > .12:
                    return self.nav_move("通道转向",abs(err),.04,self.nav_turn(err),now)
                return self.nav_move("接近近边",gap,.035,CMD_FWD_SLOW,now)
        # 丢失送区视觉或到达近边后只在原地搜区。正向角度跨越 ±π 也不会丢失累计值。
        if s.get("scan_wait"):
            self.nav_trace("一圈未见，停车复看",boxes,now)
            return CMD_STOP,False
        if "scan_th" not in s or s.get("signed_scan") != _sign_done[0]:
            s.update(scan_th=_dr_th,sweep=0.0,signed_scan=_sign_done[0])
            # 起扫方向优先转向估算的本队安全区。没有绝对位姿时默认右扫。
            e = dr_to(*ZONE_FRONT[OWN_ZONE_ROLE])[1] if START_POSE is not None and odom_ok(now) and _sign_done[0] else -1
            s["scan_sign"] = 1 if e > .02 else -1
            s.pop("watch",None)
        s["sweep"] += s["scan_sign"]*wrap_pi(_dr_th-s["scan_th"])
        s["scan_th"] = _dr_th
        self.nav_trace("原地搜区",boxes,now)
        if s["sweep"] >= NAV_SCAN_RAD:
            s["scan_wait"] = s["scan_near"] = True
            self.add_log("本队安全区完整扫过一圈仍未确认，停车闭爪，继续原地复看")
            return CMD_STOP,False
        cmd = CMD_LEFT_SLOW if s["scan_sign"]>0 else CMD_RIGHT_SLOW
        return self.nav_move("原地搜区",NAV_SCAN_RAD-s["sweep"],.09,cmd,now)

    def deliver(self, boxes, now):
        if self.sp == 0:
            zone = self.stable_zone(boxes, now)
            if zone is None:
                self.s["lost0"] = self.s.get("lost0", now)
                if now-self.s["lost0"] > 1500:
                    self.goto(P_NAV_ZONE, {"scan_near":True})
                return CMD_STOP, False
            self.s.pop("lost0", None)
            z, l = ground_xy_uv(zone_sub_cx(zone, self.pick["role"]), zone["y2"])
            self.log_dets("送区", boxes, now, "z=%.2f l=%+.2f" % (z, l))
            if abs(l) > ZONE_ALIGN_TOL:
                return self.turn(math.atan2(l, z)), False
            if ZONE_DROP_Z is None:
                if z <= ZONE_APPROACH_STOP_Z:
                    self.calibration_hold=True
                    self.hold_reason="DROP DIST"
                    self.add_log("投放距离未标定：停车等待，不开爪、不计成功。z=%.3f" % z)
                    return CMD_STOP, False
                return CMD_FWD_SLOW, False
            if not (0.08 <= ZONE_DROP_Z < ZONE_APPROACH_STOP_Z):
                self.calibration_hold=True
                self.hold_reason="DROP CONFIG"
                self.add_log("投放距离设置无效：停车")
                return CMD_STOP, False
            if z > ZONE_DROP_Z: return CMD_FWD_SLOW, False
            self.sp = 1
            self.s = {"drop_t": now}
            return CMD_STOP, False
        if self.sp == 1:
            self.uart.send(CMD_CLAW_OPEN+"\n")
            if _telemetry["claw"] != CMD_CLAW_OPEN: return CMD_STOP, False
            self.s["open_ack"] = self.s.get("open_ack", now)
            if now-self.s["open_ack"] < 600: return CMD_STOP, False
            self.release_attempts += 1
            self.pick["release_pending"] = True
            self.pick["carry"] = False
            return CMD_STOP, True
        return CMD_STOP, False

    def verify_release(self, boxes, now):
        zone = self.stable_zone(boxes, now)
        inside = []
        if zone is not None:
            tp = ground_xy(zone)
            cx = zone_sub_cx(zone, self.pick["role"])
            for b in boxes:
                if b["role"] != self.pick["role"]: continue
                bp = ground_xy(b)
                if (bp is not None and tp is not None and bp[0] >= tp[0]+0.02
                        and abs(b["cx"]-cx) <= zone["w"]*0.20):
                    inside.append(b)
        good = len(inside) == 1
        self.s["verify_n"] = self.s.get("verify_n", 0)+1 if good else 0
        if self.s["verify_n"] >= 3:
            self.delivered += 1
            if self.pick["role"] == ROLE_NORMAL: self.first_done = True
            self.fail_streak = 0
            self.pick["release_pending"] = False
            self.wraps = 0
            self.round_had_target = True
            _map_blocks[:] = []
            self.add_log("视觉确认投放 %s，累计%d" % (self.pick["role"], self.delivered))
            return True
        if now-self.s.setdefault("verify0", now) > 3000:
            self.calibration_hold=True
            self.hold_reason="RELEASE CHECK"
            self.add_log("释放后未确认物块入区：停车，不计成功")
        return False

    def back(self, dist_ms, now):
        self.uart.send(CMD_CLAW_OPEN+"\n")
        if _telemetry["claw"]!=CMD_CLAW_OPEN:
            self.s.pop("open_stable",None)
            if now-self.s.setdefault("open_wait",now)>1800:
                self.calibration_hold=True
                self.hold_reason="CLAW ACK"
                self.add_log("回撤未收到开爪回报，停车")
            return CMD_STOP,False
        self.s.pop("open_wait",None)
        if now-self.s.setdefault("open_stable",now)<350: return CMD_STOP,False
        if self.sp == 0:
            self.add_log("开爪回报稳定，开始回撤")
            self.s["t"] = now
            self.s["travel0"] = _travel
            self.sp = 1
        if odom_ok(now):
            if _travel-self.s["travel0"] >= 0.18: return CMD_STOP, True
        if now-self.s["t"] < dist_ms: return CMD_BACK, False
        return CMD_STOP, True

    def add_log(self, s):
        self.log.append(s)
        if len(self.log) > 32: self.log.pop(0)
        msg = "[任务 %6.1fs] %s" % ((now_ms()-self.t0)*0.001 if self.t0 else 0, s)
        log_to_file(msg)                 # 落盘：脱机跑车赛后复盘（低频，不卡帧）
        if debug_mode: print(msg)

    def goto(self, ph, s=None):
        """切换作业相位：必须同时清掉上一相位遗留的 sp / 子状态。

        曾经只改 self.ph、忘了清 sp，导致直接跳到上一轮遗留的 sp=2，读到空的
        self.s["p0"] 抛 KeyError；相位内 sp 语义各不相同，复用危险，必须清零。
        """
        if ph not in (P_NAV_ZONE, P_DELIVER):
            self.nav_start = None
        elif self.nav_start is None:
            self.nav_start = self.t_last
        self.ph = ph
        self.sp = 0
        self.duty_i = 0                  # 转向占空比重新计
        self.s = {} if s is None else s
        self.t_ph = self.t_last          # 相位进入时刻（tick 里做超时看门狗）
        # 进夹取或回撤时张爪，已确认携带物块进入送区时保持关爪。
        if ph in (P_PUSH, P_RETREAT):
            self.uart.send(CMD_CLAW_OPEN+"\n")
        else:
            self.uart.send(CMD_CLAW_CLOSE+"\n")
        # 相位切换默认抬头；夹取的开爪逼近和闭爪复核共用低头档。
        self.set_cam(False)
        self.zone_history = None

    # ---------- 逐步执行 ----------
    def _phase_limit(self):
        """各相位超时看门狗（ms）。超时=卡住脱困，不计入目标失败链。"""
        if self.ph == P_PUSH: return 30000
        if self.ph == P_SEEK:
            return 60000
        if self.ph == P_DELIVER:
            return 45000        # 送区：长距离推行
        if self.ph == P_BREAK:
            # 开局冲散：扫描找簇可能拖 10s+（簇小识别断续），15s 看门狗会把
            # 直行冲散打断并 fail_streak+1，再叠加找绿块失败就误跳黑段。给足时间。
            return 25000
        if self.ph == P_NAV_ZONE:
            return NAV_BUDGET_MS
        return 15000

    def tick(self, boxes, now):
        """视觉任务相位机（V2 传感器健康检查）。

        推行闭环：冲散 → 找目标 → 开爪推行 → 找本队安全区 → 送区释放 → 回撤。
        导航 = 对准(l→0) + 前进逼近，绝对方向靠本队安全区贴纸视觉锚点。
        """
        self.motion_ttl = 300
        if not sensors_ok(now):
            if not self.link_fault:
                self.add_log("传感器/通信异常：停车，需重新启动 age=%dms seq=%d flags=%s reason=%s" %
                             (now-_imu_frame_t,_rx_seq,_telemetry["flags"] if _telemetry else "-",_link_fault or "stale/unready"))
            self.link_fault = True
        if self.done or self.link_fault or self.calibration_hold:
            return CMD_STOP
        if not self.update_cam(now):
            if now-self.s.setdefault("cam_wait",now)>2300:
                self.calibration_hold=True
                self.hold_reason="CAM ACK"
                self.add_log("云台换档未确认，停车，目标=%s 回报=%s" %
                             (self.cam_down,_telemetry["camera"]))
            return CMD_STOP
        self.s.pop("cam_wait",None)
        if not self.t0:
            self.t0 = now
            self.t_ph = now
        if self.t_last:
            d = (now - self.t_last) / 1000.0
            if 0.001 < d < 0.25:
                self.dt = d
        self.t_last = now

        # 携物送区有跨相位的总上限，失去视觉重新搜区不能刷新它。
        nav_expired = self.nav_start is not None and now-self.nav_start >= NAV_BUDGET_MS
        if nav_expired or now - self.t_ph > self._phase_limit():
            self.add_log("相位 %d 超时，停止当前动作" % self.ph)
            self.fail_streak += 1
            if self.ph in (P_NAV_ZONE, P_DELIVER) and self.pick and self.pick.get("carry"):
                self.calibration_hold=True
                self.hold_reason="NAV TIMEOUT"
                self.add_log("携带物块导航超时，停车保留目标 阶段=%s 送区累计=%.1fs" %
                             (self.s.get("trace_mode","送区"),(now-self.nav_start)*.001 if self.nav_start is not None else 0))
                return CMD_STOP
            self.goto(P_RETREAT)
            return CMD_STOP

        if self.ph == P_BREAK:
            c, ok = self.break_cluster(boxes, now)
            if ok:
                self.next_target()
                self.goto(P_SEEK)
            return c

        if self.ph == P_SEEK:
            c, ok = self.seek_block(boxes, now)
            if ok:
                if not self.done:
                    self.goto(P_PUSH, {"lock": self.s.get("lock")})
            return c

        if self.ph == P_PUSH:
            c, ok = self.push(boxes, now)
            if ok:
                if self.pick.get("carry"):
                    self.goto(P_NAV_ZONE)
                else:
                    self.goto(P_RETREAT)
            return c

        if self.ph == P_NAV_ZONE:
            c, ok = self.nav_zone(boxes, now)
            if ok:
                self.goto(P_DELIVER)
            return c

        if self.ph == P_DELIVER:
            c, ok = self.deliver(boxes, now)
            if ok:
                self.goto(P_RETREAT)
            return c

        if self.ph == P_RETREAT:
            c, ok = self.back(RETREAT_MS, now)
            if ok:
                if self.pick and self.pick.get("release_pending"):
                    if not self.verify_release(boxes, now): return CMD_STOP
                if self.fail_streak == 0 or (self.first_done and self.fail_streak >= 3):
                    self.advance_phase()   # 投放成功换段 / 连续失败换段兜底（首运未完成不换段）
                # 1~2 次失败：同段重找
                if self.done:
                    self.add_log("任务完成，累计投放 %d" % self.delivered)
                    return CMD_STOP
                self.next_target()
                self.goto(P_SEEK)
            return c

        return CMD_STOP


def drive_guard(cmd, now, frame_capture_t, msn):
    """下发前检查数据新鲜度及场地边界；物块类别由任务状态机处理。"""
    if not sensors_ok(now) or now-frame_capture_t>SENSOR_STALE_MS:
        return CMD_STOP,False
    boundary=(cmd in (CMD_FWD,CMD_FWD_SLOW,CMD_BACK) and odom_ok(now)
              and START_POSE is not None and not (.05<=_dr_x<=FIELD-.05 and .05<=_dr_y<=FIELD-.05))
    if boundary:
        if msn is not None:
            msn.calibration_hold=True
            msn.hold_reason="BOUNDARY"
        return CMD_STOP,True
    return cmd,False

# ==========================  主流程  ==========================
def detection():
    global _preflight_wait
    global _color_src, _fps, _dr_cmd, _gyro_bias_lsb, _rx_any_n, _rx_any_sum
    print("rescue2027 start", RACE_BUILD, VERSION)
    try:
        if os.stat(LOG_FILE)[6] > 1048576:
            try: os.remove(LOG_FILE+".previous")
            except OSError: pass
            os.rename(LOG_FILE, LOG_FILE+".previous")
    except OSError:
        pass
    log_to_file("==== boot %d version=%s link=%s ====" % (now_ms(), RACE_BUILD, VERSION))
    log_to_file("[里程] 实测换算 %.7f mm/count" % (1000.0 * ENC_M_PER_COUNT))
    deploy_conf = read_deploy_config(config_path)

    kmodel_name = deploy_conf["kmodel_path"]
    labels = deploy_conf["categories"]
    conf_thresh = deploy_conf.get("confidence_threshold", 0.55)
    # 开局物块簇在 1.3m 处画面面积很小，0.55 会把它们全部过滤 → 开局空转找不到簇。
    # 放低阈值；误检（如红安全区被识成橙色块）由选块逻辑按 |l|/z 优先压制，不靠置信度硬卡。
    ROLE_CONF.update(deploy_conf.get("role_confidence", {}))
    conf_thresh = min(ROLE_CONF.values())
    nms_thresh = deploy_conf.get("nms_threshold", 0.45)
    img_size = deploy_conf["img_size"]
    num_classes = deploy_conf["num_classes"]
    nms_option = deploy_conf.get("nms_option", False)
    model_type = deploy_conf.get("model_type", "AnchorFreeDet")

    # P0-1：anchors 只在 AnchorBaseDet 下有效，且必须初始化，避免 NameError
    anchors = []
    if model_type == "AnchorBaseDet":
        anchor_cfg = deploy_conf.get("anchors", [])
        for group in anchor_cfg:
            anchors += list(group)

    label_to_role, role_labels = build_role_of(labels, deploy_conf)
    print("角色映射:", label_to_role)
    print("模型:", kmodel_name, model_type, "类别数:", num_classes)

    kmodel_frame_size = img_size
    frame_size = [OUT_RGB888P_WIDTH, OUT_RGB888P_HEIGH]
    strides = [8, 16, 32]

    # ---------- 计算 padding ----------
    ow, oh = OUT_RGB888P_WIDTH, OUT_RGB888P_HEIGH
    tw, th = kmodel_frame_size
    ratiow, ratioh = tw / ow, th / oh
    ratio = min(ratiow, ratioh)
    new_w, new_h = int(ratio * ow), int(ratio * oh)
    dw, dh = (tw - new_w) / 2, (th - new_h) / 2
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))

    # ---------- 初始化 KPU / ai2d ----------
    kpu = nn.kpu()
    kpu.load_kmodel(root_path + kmodel_name)

    ai2d = nn.ai2d()
    ai2d.set_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT, np.uint8, np.uint8)
    ai2d.set_pad_param(True, [0, 0, 0, 0, top, bottom, left, right], 0, [114, 114, 114])
    ai2d.set_resize_param(True, nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
    ai2d_builder = ai2d.build([1, 3, oh, ow], [1, 3, th, tw])

    # ---------- 初始化摄像头 & 显示 ----------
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

    # 上电自检：显示初始化成功就先画一帧（放在 MediaManager/sensor 启动之后，
    # 避免 OSD 在媒体子系统未就绪时调用）。这样"黑屏"与"主循环异常"可区分：
    # 仍黑说明卡在模型/摄像头初始化之前；看到 BOOT OK 不刷新则看串口堆栈。
    try:
        osd_img.clear()
        osd_img.draw_string_advanced(24, 24, 32, "BOOT OK", color=(0, 255, 0))
        Display.show_image(osd_img, 0, 0, Display.LAYER_OSD3)
        print("display ok")
    except Exception as e:
        print("display fail:", e)

    uart = ControlLink(YbUart(baudrate=9600))
    uart.drive(CMD_STOP)

    # 丢弃串口里积压的旧数据：STM32 从上电起就一直在发送，程序开始运行时缓冲里可能已经有
    # 几秒前的数据。这些数据不代表小车当前的状态，全部丢掉，之后只处理新到的数据。
    _flushed = 0
    try:
        while _flushed < 65536 and uart.any():
            _c = uart.read(1)
            if not _c:
                break
            _flushed += 1
    except Exception:
        pass
    log_to_file("[启动] 丢弃串口中积压的旧数据 %d 字节" % _flushed)

    # 启动即抬头：先发一次抬头指令（1050），确保摄像头处于正常视角；
    # 出发区前进阶段每帧补发，之后由任务相位的 set_cam(False) 持续保持抬头。
    try:
        uart.send(CMD_CAM_UP + "\n")
    except Exception:
        pass

    # ---------- 运行变量（全部非阻塞） ----------
    # 2027 规则没有队伍颜色握手：本队颜色由文件开头的 OWN_COLOR 固定，上电直接进入任务状态机。
    state = S_STARTUP
    boundary_logged = False
    state_t0 = -1                # 第一个状态机周期才置为当前时刻（R1 的 7s 从首帧推理完成起算）
    cmd = CMD_STOP
    uart_rx_bytes = 0            # 累计收到的串口字节数（OSD 串口通断诊断）
    uart_rx_t = 0                # 最近一次收到串口字节的时刻 ms（0=上电后从未收到）

    own_color = OWN_COLOR        # 本队颜色（文件开头的 OWN_COLOR）
    own_zone_role = OWN_ZONE_ROLE   # 本队安全区角色：只找这个颜色的安全区
    _color_src = "fixed"
    print("队伍颜色(固定):", own_color, "本队安全区角色:", own_zone_role)
    log_to_file("color=%s src=fixed" % own_color)

    msn = None

    frame_cnt = 0
    tick_t0 = now_ms()
    vis_log_t = 0                 # 视觉帧摘要上次落盘时刻（限频用）
    _bias_window.phase = 0
    _preflight_wait = True
    _bias_window.reset("等待停车")
    imu_cal = {"done": False, "wait_t0": 0, "wait_ok": False, "wait_logged": 0, "msg_t": 0}
    rx_prev_t = 0                             # 串口接收统计：上次写日志的时刻 ms
    rx_prev_b = 0                             # 串口接收统计：上次写日志时的累计字节数
    rx_prev_f = 0                             # 串口接收统计：上次写日志时的累计帧数
    rx_tick = 0                               # 串口接收统计：视觉日志的计数（每 3 次写一条串口统计）
    rx_prev_an = 0                            # 串口接收统计：上次写日志时 any() 的累计调用次数
    rx_prev_as = 0                            # 串口接收统计：上次写日志时 any() 返回值的累计

    failed = False
    try:
        ai2d_input_tensor = None
        data = np.ones((1, 3, th, tw), dtype=np.uint8)
        ai2d_output_tensor = nn.from_numpy(data)

        # 分段计时（自诊断）：定位主循环卡点，含义见 OSD 底部 "s/a/k/p/l/o/g" 行
        _t_snap = _t_ai2d = _t_kpu = _t_post = _t_logic = _t_osd = _t_gc = 0
        while True:
            _ts = now_ms()
            rgb888p_img = sensor.snapshot(chn=CAM_CHN_ID_2)
            _t_snap = now_ms() - _ts
            if rgb888p_img.format() != image.RGBP888:
                continue
            frame_capture_t = now_ms()

            _ts = now_ms()
            ai2d_input = rgb888p_img.to_numpy_ref()
            ai2d_input_tensor = nn.from_numpy(ai2d_input)
            ai2d_builder.run(ai2d_input_tensor, ai2d_output_tensor)
            _t_ai2d = now_ms() - _ts
            if not _DBG_DONE:
                # 打印真实送进模型的像素统计：全 0/全常数说明预处理链路有问题，
                # 而不是模型没训练好。优先读 ai2d 输出张量，读不到再退回 data。
                try:
                    _a = ai2d_output_tensor.to_numpy()
                except Exception:
                    _a = data
                try:
                    print("[ai2d] shape=%s min=%d max=%d mean=%.1f"
                          % (str(_a.shape), int(_a.min()), int(_a.max()), float(_a.mean())))
                except Exception as e:
                    print("[ai2d] 统计失败: %s" % e)

            _ts = now_ms()
            kpu.set_input_tensor(0, ai2d_output_tensor)
            kpu.run()
            _t_kpu = now_ms() - _ts

            _ts = now_ms()
            raw_boxes = post_process(
                kpu, model_type, kmodel_frame_size, frame_size, strides,
                num_classes, conf_thresh, nms_thresh, anchors, nms_option)
            boxes = to_display_boxes(raw_boxes, labels, label_to_role)
            _t_post = now_ms() - _ts

            # ---------- 串口：接收 STM32 的 IMU/编码器帧 ----------
            # V2 每帧 32 字节、每秒约 20 帧；部分驱动的 any() 只报告有无数据。
            _ts = now_ms()
            _rx = bytearray()
            _any_n = 0
            _any_sum = 0
            while len(_rx) < 2048:
                _na = uart.any()
                if not _na:
                    break
                _any_n += 1
                if isinstance(_na, int) and _na > 0:
                    _any_sum += _na
                _c = uart.read(1)
                if not isinstance(_c, (bytes, bytearray, str)) or not _c:
                    break
                if isinstance(_c, str):
                    _c = _c.encode()
                _rx += _c
            _rx_any_n += _any_n
            _rx_any_sum += _any_sum
            if _rx:
                uart_rx_bytes += len(_rx)   # OSD 串口通断诊断：累计收到字节
                uart_rx_t = now_ms()
                feed_imu(bytes(_rx))
            # 其它返回（None / 状态码 int）一律忽略，绝不参与 bytes() 转换：
            # UART.read() 在部分 CanMV 固件上无数据会返回 -1，bytes(-1) 会抛
            # ValueError 把第一帧打断 → 屏幕还没画就退出，表现为"开机黑屏"。
            now = now_ms()
            if msn is not None: msn.update_cam(now)

            # ---------- 任务状态机 ----------
            vision_fresh = now-frame_capture_t <= SENSOR_STALE_MS
            if not vision_fresh:
                cmd = CMD_STOP
            elif state == S_STARTUP:
                uart.send(CMD_CAM_UP + "\n")    # 出发区前进阶段持续保持抬头（1050）
                if not imu_cal["wait_ok"]:
                    # 启动前先确认 STM32 在发送传感器数据：没有数据说明 STM32 还没上电，或者串口不通。
                    # 这时保持停车等待（电机由 STM32 驱动，此时发前进指令也不会被执行）；
                    # 等数据到达后再做零偏细校准并开始前进，保证世界坐标系从起步位置开始累计。
                    if imu_cal["wait_t0"] == 0:
                        imu_cal["wait_t0"] = now
                        log_to_file("[启动] 等待 STM32 数据")
                    if _rx_ready >= IMU_WAIT_FRAMES and sensors_ok(now):
                        imu_cal["wait_ok"] = True
                        _bias_window.phase = 1
                        _bias_window.reset("开始静止采样")
                        imu_cal["msg_t"] = now
                        log_to_file("[启动] 已收到 STM32 数据（等待 %.1fs，其中 %d 帧因 STM32 标定中被忽略），开始零偏细校准"
                                    % ((now - imu_cal["wait_t0"]) * 0.001, _rx_cal_wait))
                    else:
                        if now - imu_cal["wait_t0"] >= imu_cal["wait_logged"] + 5000:
                            imu_cal["wait_logged"] = now - imu_cal["wait_t0"]
                            log_to_file("[启动] 仍在等待 STM32 数据（已等待 %.0fs，累计收到 %d 字节、%d 帧）"
                                        % ((now - imu_cal["wait_t0"]) * 0.001, _rx_bytes, _rx_frames))
                        cmd = CMD_STOP
                elif not sensors_ok(now):
                    cmd = CMD_STOP
                elif not imu_cal["done"]:
                    if _bias_window.result is not None:
                        m, sd, n, span = _bias_window.result
                        _gyro_bias_lsb = _bias_window.boot_bias = m
                        _preflight_wait = False
                        imu_cal["done"] = True
                        _bias_window.phase = 2
                        _bias_window.reset("比赛中停车复核")
                        log_to_file("[IMU起步标定] %dms %d帧 零偏=%.2f LSB (%.4f deg/s) 噪声=%.2f LSB"
                                    % (span, n, m, m/65.5, sd))
                        dr_reset()
                    elif now-imu_cal["msg_t"] >= 5000:
                        imu_cal["msg_t"] = now
                        log_to_file("[IMU等待静止] 窗口=%dms 最近状态=%s" % (_bias_window.ms, _bias_window.reason))
                    cmd = CMD_STOP
                else:
                    # R1：出发区前 3 根减速带，低速通过
                    if state_t0 < 0:
                        state_t0 = now              # R1 计时起点：校准结束后的第一个状态机周期
                    if now - state_t0 < STARTUP_MS:
                        cmd = CMD_FWD_SLOW
                    else:
                        msn = Mission(uart)
                        state = S_MISSION
                        state_t0 = now
                        cmd = CMD_STOP

            else:
                cmd = msn.tick(boxes, now)
                if msn.done:
                    cmd = CMD_STOP

            # ---------- 视觉帧摘要落盘（TF 卡，限频） ----------
            # 纯视觉方案下航位推算 pose 不可信，视觉检测/相对定位 (z,l) 是唯一
            # 可靠观测；脱机跑车 print 只走 USB REPL 看不到，这里每 1s 把视觉
            # 摘要追加写 TF 卡，赛后拔卡即可复盘「车每个时刻看到了什么」。
            if now - vis_log_t >= VIS_LOG_MS:
                vis_log_t = now
                _n_tgt = 0
                _n_green = 0
                _n_dng = 0
                _bz = _bl = None
                for _b in boxes:
                    if _b["role"] in TARGET_ROLES:
                        _n_tgt += 1
                        if _b["role"]==ROLE_NORMAL: _n_green+=1
                        _tp = ground_xy(_b)
                        if _tp is not None and (_bl is None or abs(_tp[1]) < abs(_bl)):
                            _bz, _bl = _tp
                    elif _b["role"] == ROLE_DANGER:
                        _n_dng += 1
                _ph = msn.ph if (msn is not None and state == S_MISSION) else -1
                _zl = "无" if _bl is None else "z=%.2f l=%+.2f" % (_bz, _bl)
                track=(msn.s.get("lock") or msn.s.get("lock_rel")) if msn else None
                obs=("z=%.2f l=%+.2f"%track) if track and not msn.cam_down else "-"
                if msn and msn.ph==P_PUSH and msn.sp==4:
                    obs+=" 里程剩余估算=%.3fm"%msn.s.get("left_z",msn.s["anchor_z"])
                log_to_file("[视觉] %.1fs %s ph=%d dets=%d 目标=%d 危险=%d 中线目标(%s) cmd=%s 位姿(%.2f,%.2f,%.0f°) 主循环=%.1f次/秒 绿=%d 步骤=%d 抬头锁记忆=%s 地标修正=%d 距上次=%dms"
                            % ((now - tick_t0) * 0.001, STATE_NAMES.get(state, "?"),
                               _ph, len(boxes), _n_tgt, _n_dng, _zl, cmd, _dr_x, _dr_y, math.degrees(_dr_th), _fps,
                               _n_green, msn.sp if msn else -1, obs, _field_updates, now-_field_last if _field_last is not None else -1))
                rx_tick += 1
                _dt = (now - rx_prev_t) * 0.001
                if _dt > 0.2 and rx_tick % 3 == 1:   # 每 3 秒记录一次接收质量：STM32 正常每秒发 20 帧、180 字节
                    log_to_file("[串口] 每秒 %.0f 字节 %.1f 帧 | any()每秒 %.0f 次、返回值合计每秒 %.0f | 累计 %d 字节 %d 帧（可用 %d，丢失约 %d，标定中忽略 %d）跳过 %d 无效 %d | 最近一帧 陀螺=%d 左轮=%d 右轮=%d 序号=%d"
                                % ((_rx_bytes - rx_prev_b) / _dt, (_rx_frames - rx_prev_f) / _dt,
                                   (_rx_any_n - rx_prev_an) / _dt, (_rx_any_sum - rx_prev_as) / _dt,
                                   _rx_bytes, _rx_frames, _rx_ready, _rx_lost, _rx_cal_wait, _rx_drop, _rx_bad,
                                   _imu_gz_lsb, _imu_dL, _imu_dR, _rx_seq))
                    log_to_file("[V2] 四轮增量=%s 方向=%s 里程可信=%d 状态=%s 故障=%s" % (
                        str(_encoder_raw_delta), str(_encoder_signs), int(_odom_ok),
                        str((_telemetry["flags"], _telemetry["ack"], _telemetry["motion"], _telemetry["errors"], _telemetry["camera"], _telemetry["claw"])) if _telemetry else "无",
                        _link_fault or "无"))
                rx_prev_t = now
                rx_prev_b = _rx_bytes
                rx_prev_f = _rx_frames
                rx_prev_an = _rx_any_n
                rx_prev_as = _rx_any_sum

            # ---------- 串口下发（每帧重发，不阻塞） ----------
            _dr_cmd = cmd                         # 供在线标定按指令分段累计
            if imu_cal["done"] and vision_fresh:
                map_update(boxes)                 # 把看到的物块/安全区记入坐标地图
                field_correct(boxes, now)         # 用看到的安全区修正推算位置
            send_now = now_ms()
            cmd,boundary_stop=drive_guard(cmd,send_now,frame_capture_t,msn)
            if cmd != CMD_STOP and _bias_window.phase == 2:
                _bias_window.reset("已下发运动指令")
            uart.drive(cmd, msn.motion_ttl if msn is not None else 300)
            if boundary_stop and not boundary_logged:
                log_to_file("[边界停车] 推算坐标 x=%.3f y=%.3f 航向=%.1f° 阶段=%d" %
                            (_dr_x, _dr_y, math.degrees(_dr_th), msn.ph if msn is not None else -1))
            boundary_logged = boundary_stop
            _t_logic = now_ms() - _ts

            # ---------- OSD ----------
            _ts = now_ms()
            osd_img.clear()
            if msn and msn.ph==P_PUSH and msn.cam_down:
                osd_img.draw_rectangle(CX-64, int(DISPLAY_HEIGHT*.58), 128, int(DISPLAY_HEIGHT*.42)-1, color=(0,255,255))
            if msn and msn.ph==P_PUSH and msn.sp==4:
                osd_img.draw_string_advanced(8,310,22,"EST %.1f cm / 10 cm"%(
                    100*msn.s.get("left_z",msn.s["anchor_z"])),color=(0,255,255))
            for b in boxes:
                color = ROLE_COLORS.get(b["role"], (255, 255, 255))
                osd_img.draw_rectangle(b["x"], b["y"], b["w"], b["h"], color=color)
                osd_img.draw_string_advanced(
                    b["x"], max(0, b["y"] - 30), 24,
                    "%s %.2f" % (b["name"], b["conf"]), color=color)

            osd_img.draw_string_advanced(
                8, 8, 28,
                "S:%s  C:%s(%s)" % (STATE_NAMES[state], own_color if own_color else "-", _color_src),
                color=(255, 255, 255))
            n_del = 0 if msn is None else msn.delivered
            first_ok = 0 if msn is None else (1 if msn.first_done else 0)
            osd_img.draw_string_advanced(
                8, 44, 24,
                "DELIVER %d  FIRST %d  STAGE %d" % (n_del, first_ok,
                                                    0 if msn is None else msn.ph),
                color=(0, 255, 255))
            osd_img.draw_string_advanced(
                8, 74, 24,
                (("IMU CAL %.1f/3.0s" % (_bias_window.ms/1000.0))
                 if _preflight_wait and sensors_ok(now) and imu_cal["wait_ok"] else
                 "IMU WAIT LINK" if _preflight_wait else "CMD:%s  IDX:%d" % (cmd, 0 if msn is None else msn.i)),
                color=(255, 255, 0))
            osd_img.draw_string_advanced(
                8, 104, 24,
                "PH:%d %s CAM:%s" % (0 if msn is None else msn.ph,
                                     "" if msn is None else str((msn.pick or {}).get("role", "")),
                                     "DN" if (msn is not None and msn.cam_down) else "UP"),
                color=(180, 180, 255))
            osd_img.draw_string_advanced(
                8, 134, 22,
                "ENC dL=%d dR=%d ok=%d v=%.3f w=%.3f"
                % (_imu_dL, _imu_dR, 1 if _enc_valid else 0, _enc_v, _enc_w),
                color=(0, 255, 0) if _enc_valid else (255, 120, 120))
            osd_img.draw_string_advanced(
                8, 162, 22,
                "IMU gyroz=%.3f pose(%.2f,%.2f,%.0f)" % (_imu_gyroz, _dr_x, _dr_y, math.degrees(_dr_th)),
                color=(255, 200, 100))
            osd_img.draw_string_advanced(
                8, 190, 22,
                "FPS %.1f F%d dets=%d" % (_fps, frame_cnt, len(boxes)),
                color=(200, 200, 200))
            # 分段耗时（ms）：s=snapshot a=ai2d预处理 k=kpu推理 p=后处理 l=逻辑+串口 o=OSD显示 g=GC
            osd_img.draw_string_advanced(
                8, 218, 20,
                "s%d a%d k%d p%d l%d o%d g%d"
                % (_t_snap, _t_ai2d, _t_kpu, _t_post, _t_logic, _t_osd, _t_gc),
                color=(150, 150, 150))
            # 串口通断诊断：看屏即可判断 K230<->STM32 是否还在通信
            _uart_silent = (now_ms() - uart_rx_t) * 0.001
            if uart_rx_bytes == 0:
                _uart_str = "UART OFF 0B"
                _uart_col = (255, 60, 60)
            elif _uart_silent < 1.0:
                _uart_str = "UART OK %dB" % uart_rx_bytes
                _uart_col = (0, 255, 0)
            elif _uart_silent < 3.0:
                _uart_str = "UART slow %.1fs %dB" % (_uart_silent, uart_rx_bytes)
                _uart_col = (255, 200, 0)
            else:
                _uart_str = "UART OFF %.1fs %dB" % (_uart_silent, uart_rx_bytes)
                _uart_col = (255, 60, 60)
            osd_img.draw_string_advanced(8, 246, 24, _uart_str, color=_uart_col)
            if msn is not None and (msn.calibration_hold or msn.link_fault):
                osd_img.draw_string_advanced(8, 280, 24, "STOP: "+("LINK" if msn.link_fault else msn.hold_reason or "HOLD"), color=(255,60,60))
            Display.show_image(osd_img, 0, 0, Display.LAYER_OSD3)
            _t_osd = now_ms() - _ts

            _ts = now_ms()
            frame_cnt += 1
            if frame_cnt % 15 == 1:
                # GC 降频：post_process 内部每帧已 gc 一次，这里若再每帧全量 GC，
                # 大内存下两次全量回收可达秒级。改为每 15 帧兜底一次。
                gc.collect()
            _t_gc = now_ms() - _ts

            # 实时帧率（原每 15 帧才算一次，卡点定位时根本等不到第一次更新）
            _frame_ms = _t_snap + _t_ai2d + _t_kpu + _t_post + _t_logic + _t_osd + _t_gc
            if _frame_ms > 0:
                _fps = 1000.0 / _frame_ms

            if debug_mode > 0 and frame_cnt % 15 == 0:
                print("fps=%.1f dets=%d state=%s color=%s cmd=%s tgt=%s"
                      % (_fps, len(boxes), STATE_NAMES[state], own_color or "-", cmd,
                         "deliver=%d stage=%d" % (
                             0 if msn is None else msn.delivered,
                             0 if msn is None else msn.ph)))
                # Keep the boot timestamp stable for all log messages.

    except Exception as e:
        try: uart.drive(CMD_STOP)
        except Exception: pass
        failed = True
        print("运行异常:", e)
        # 完整 traceback 落盘：实车拔线跑看不到 REPL，赛后读 mission_log.txt
        # 才能定位到具体哪一行、哪个函数解包失败（否则屏上只有最后一句报错，
        # 只能看到 "need more than 1 values to unpack" 却不知道死在哪一行）。
        try:
            class _Buf:
                def __init__(self):
                    self.s = ""

                def write(self, x):
                    self.s += x

            _buf = _Buf()
            sys.print_exception(e, _buf)      # 把完整 traceback 写进缓冲区
            _tb = _buf.s
            print(_tb)
            log_to_file("EXC: " + _tb.replace("\r", "").replace("\n", " | "))
        except Exception:
            try:
                import traceback
                traceback.print_exc()
            except Exception:
                pass
        # 把异常直接画在屏上，拔掉 IDE 也能看到死在哪一行
        try:
            osd_img.clear()
            osd_img.draw_string_advanced(10, 10, 24, "ERR: " + str(e)[:34],
                                         color=(255, 60, 60))
            Display.show_image(osd_img, 0, 0, Display.LAYER_OSD3)
        except Exception:
            pass
    finally:
        # 退出前必须显式刹车：STM32 是"锁存最后一条指令"的执行方式，
        # 主程序异常/中断时若最后一条是 8（出发区慢速越障），车会一直
        # 慢速直行走完全场且不再理会任何视觉决策。连发两次防止丢包。
        try:
            uart.send(CMD_STOP + "\n")
            uart.send(CMD_STOP + "\n")
        except Exception:
            pass
        # 退出摘要落盘：正常/异常退出都留档（deliver / first / 最后相位），
        # 赛后拔卡读 mission_log.txt 即知这场跑到哪一步、死在哪个相位
        log_to_file("==== exit %s deliver=%d first=%d stage=%d ===="
                    % ("FAIL" if failed else "OK",
                       0 if msn is None else msn.delivered,
                       1 if (msn is not None and msn.first_done) else 0,
                       -1 if msn is None else msn.ph))
        try:
            os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        except Exception:
            pass
        try:
            del ai2d_input_tensor, ai2d_output_tensor
        except Exception:
            pass
        # 异常时不要 deinit：保留屏幕上的 ERR 信息，否则一崩就黑屏、无法定位
        if not failed:
            sensor.stop()
            Display.deinit()
            MediaManager.deinit()
        gc.collect()
        time.sleep(1)
        nn.shrink_memory_pool()
    print("rescue2027 end")
    return 0


# ==========================  入口  ==========================
if __name__ == "__main__":
    try:
        detection()
    except Exception as _e:
        print("fatal:", _e)
        try:
            sys.print_exception(_e)
        except Exception:
            pass
