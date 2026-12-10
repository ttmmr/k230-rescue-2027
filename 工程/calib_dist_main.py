# ================== 直走距离标定（自包含，不依赖比赛 main.py）==================
# 用途：标定「慢速直走 / 快速直走」各 5s 实际走多远，用于整定过障碍物、逼近距离。
#
# 部署（保留本地比赛 main.py 不动）：
#   写 TF 卡时，把本文件重命名为 main.py，放到 TF 卡根目录（K230 里挂载为 /sdcard），
#   覆盖原 main.py 即可；上电即自动跑标定，标定完把备份的比赛 main.py 拷回恢复。
#
# 流程（全自动，无需视觉/摄像头）：
#   1) 慢速直走 5s（指令 8）→ 累计编码器 → 输出距离
#   2) 停 2s
#   3) 快速直走 5s（指令 1）→ 累计编码器 → 输出距离
#   4) 停止，循环打印结果（断电结束）
#
# 结果：print 到串口（CanMV IDE 可见）+ 落盘 /sdcard/calib_dist.txt
import time
import math
from ybUtils.YbUart import YbUart

# ---- 编码器参数（与比赛 main.py 一致；换轮/换电机只改这里）----
ENC_CPR = 880.0                          # 每圈计数 = 11PPR × 4 倍频 × 减速比 20
WHEEL_D = 0.066                          # 轮径 m（实测胎壁 6.6cm）
ENC_M_PER_COUNT = math.pi * WHEEL_D / ENC_CPR   # 每计数前进米数

# ---- 串口指令（与 STM32 main.c 接收回调一致）----
CMD_FWD = "1"                            # 快速直走（state=1）
CMD_STOP = "4"                           # 停止（state=4）
CMD_FWD_SLOW = "8"                       # 慢速直走（state=8）

# ---- 标定参数 ----
RUN_MS = 5000                            # 每次直走时长（单位 5s）
GAP_MS = 2000                            # 两次测试之间停顿
LOG_FILE = "/sdcard/calib_dist.txt"      # 结果日志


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


class Enc:
    """0xAA 编码器帧解析 + 累计。
    帧(9B)：0xAA gyroz(2) pitch(2) dL(int16) dR(int16)；STM32 每 50ms 主动发一帧。"""
    def __init__(self):
        self.buf = b""
        self.sumL = 0
        self.sumR = 0
        self.frames = 0

    def reset(self):
        self.buf = b""
        self.sumL = 0
        self.sumR = 0
        self.frames = 0

    def feed(self, data):
        self.buf = (self.buf + bytes(data))[-32:]
        while len(self.buf) >= 9:
            if self.buf[0] != 0xAA:
                self.buf = self.buf[1:]
                continue
            dL = self.buf[5] | (self.buf[6] << 8)
            if dL >= 0x8000:
                dL -= 0x10000
            dR = self.buf[7] | (self.buf[8] << 8)
            if dR >= 0x8000:
                dR -= 0x10000
            # 单帧增量超 3 圈(3276)判为误对齐，滑过一个字节重新找头
            if abs(dL) > 3276 or abs(dR) > 3276:
                self.buf = self.buf[1:]
                continue
            self.sumL += dL
            self.sumR += dR
            self.frames += 1
            self.buf = self.buf[9:]


def uart_read(uart, enc):
    """非阻塞读串口并喂给编码器解析器。"""
    na = uart.any()
    if not na:
        return
    rx = uart.read(na)
    if isinstance(rx, (bytes, bytearray)):
        enc.feed(rx)
    elif isinstance(rx, str):
        enc.feed(rx.encode())
    # 其它返回（None / -1）忽略


def run():
    log("==== calib_dist boot ====")
    uart = YbUart(baudrate=9600)
    enc = Enc()

    # 上电先确保静止（多次发停止，防止中途丢字节）
    for _ in range(3):
        uart.send(CMD_STOP + "\n")
        time.sleep_ms(80)

    results = []
    for name, cmd in (("SLOW", CMD_FWD_SLOW), ("FAST", CMD_FWD)):
        log(">> %s 直走 %d ms（指令 %s）开始" % (name, RUN_MS, cmd))
        enc.reset()
        t0 = now_ms()
        while now_ms() - t0 < RUN_MS:
            uart.send(cmd + "\n")        # 持续重发，防 9600 丢字节导致中途停
            uart_read(uart, enc)
            time.sleep_ms(20)
        # 停止 + 读空尾部编码器帧
        for _ in range(5):
            uart.send(CMD_STOP + "\n")
            time.sleep_ms(50)
        t1 = now_ms()
        while now_ms() - t1 < 300:
            uart_read(uart, enc)
            time.sleep_ms(10)

        avg = (enc.sumL + enc.sumR) / 2.0
        dist = avg * ENC_M_PER_COUNT
        spd = dist / (RUN_MS / 1000.0)
        results.append((name, enc.sumL, enc.sumR, avg, dist, spd, enc.frames))
        log("<< %s 完成：L=%d R=%d 平均=%.0f 计数（帧%d） 距离=%.3f m 速度=%.3f m/s"
            % (name, enc.sumL, enc.sumR, avg, enc.frames, dist, spd))
        time.sleep_ms(GAP_MS)

    log("==== 结果汇总（RUN=%d ms，每计数=%.5f m）====" % (RUN_MS, ENC_M_PER_COUNT))
    for name, sl, sr, avg, dist, spd, fr in results:
        log("%s 5s：L=%d R=%d 平均=%d 计数 -> %.3f m（平均 %.3f m/s）"
            % (name, sl, sr, int(avg), dist, spd))
    log("==== 标定完成，可断电。日志 /sdcard/calib_dist.txt ====")

    # 循环打印，方便断电前一直看结果
    while True:
        for name, sl, sr, avg, dist, spd, fr in results:
            print("[%s] %.3f m / %d ms  (%.3f m/s)" % (name, dist, RUN_MS, spd))
        time.sleep_ms(1000)


if __name__ == "__main__":
    run()
