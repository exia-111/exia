import serial
import struct
import time
import math
import os

# =========================================================
# XY双轴直线插补运动 —— 心形轨迹 (3D打印机式连续运动)
#
# 运动规划原理 (参考 Marlin/Grbl):
#   1. Junction Deviation 算法: 按转角大小计算每个节点的最大通过速度
#   2. 双向速度遍历: 正向受加速度限制, 反向受减速度限制
#   3. DS402 PP模式 + Change Set Immediately (bit5): 在当前段到位前
#      提前下发下一段目标, 驱动器平滑切换, 电机不停机
# =========================================================

# ================= 配置 =================
SERIAL_PORT = 'COM5'
BAUDRATE    = 115200

X_MOTOR = 0x01
Y_MOTOR = 0x02

UNITS_FACTOR = 1000

X_MAX = 340
Y_MAX = 380

BASE_SPEED = 60    # mm/s  (最大巡航速度)
BASE_ACC   = 300   # mm/s² (加速度 = 减速度, 高值减少加速段时间)

FAST_SLEEP = 0.008  # s, 连续模式帧间隔

# Junction Deviation (同 Marlin junction_deviation_mm)
# 含义: 允许电机在转角处偏离理想路径的最大距离
# 越大 → 转角速度越高, 路径偏差略增
JUNCTION_DEVIATION  = 2.0   # mm
MIN_JUNCTION_SPEED  = 5.0   # mm/s

POS_KP = 8
VEL_KP = 320
VEL_TI = 2000

HEART_PATH_FILE = os.path.join(os.path.dirname(__file__), 'circle_path.txt')
LOOP_COUNT = 1   # 0 = 无限循环

# ========================================

# ================= 寄存器 =================
REG_CTRL_WORD  = 0x0380
REG_STAT_WORD  = 0x0381
REG_MODE       = 0x03C2
REG_TARGET_POS = 0x03E7
REG_PROF_VEL   = 0x03F8
REG_PROF_ACC   = 0x03FC
REG_PROF_DEC   = 0x03FE
REG_VEL_KP     = 0x0178
REG_VEL_KI     = 0x0179
REG_POS_KP     = 0x017A

current_x = 0.0
current_y = 0.0

# ================= CRC16 ==================
def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc

# ================= Modbus =================
def fc06(dev, reg, val16):
    raw = struct.pack('>BBHH', dev, 0x06, reg, val16)
    return raw + struct.pack('<H', crc16(raw))

def fc10_u32(dev, reg, val32):
    raw = struct.pack('>BBHHB', dev, 0x10, reg, 2, 4) + struct.pack('>i', val32)
    return raw + struct.pack('<H', crc16(raw))

def fc03(dev, reg, count=1):
    raw = struct.pack('>BBHH', dev, 0x03, reg, count)
    return raw + struct.pack('<H', crc16(raw))

# ================= 通信 ===================
def send(ser, frame, desc=''):
    """带打印的标准发送, 用于初始化阶段"""
    print(f"[{desc}] TX► {frame.hex(' ').upper()}")
    ser.write(frame)
    time.sleep(0.02)
    rx = ser.read(ser.in_waiting or 8)
    if rx:
        print(f"[{desc}] RX◄ {rx.hex(' ').upper()}")
    return rx

def fast_send(ser, frame):
    """无打印低延迟发送, 专用于连续运动"""
    ser.write(frame)
    time.sleep(FAST_SLEEP)
    ser.read(ser.in_waiting or 8)

def read_reg16(ser, dev, reg):
    ser.write(fc03(dev, reg, 1))
    time.sleep(0.01)
    rx = ser.read(7)
    if len(rx) >= 5 and rx[1] == 0x03:
        return struct.unpack('>H', rx[3:5])[0]
    return None

# ================= 初始化 =================
def init_motor(ser, dev):
    print(f"\n====== 初始化电机 {dev} ======")
    send(ser, fc06(dev, REG_MODE,    0x0001),                              f"M{dev} PP模式")
    send(ser, fc06(dev, REG_POS_KP,  POS_KP),                             f"M{dev} 位置Kp")
    send(ser, fc06(dev, REG_VEL_KP,  VEL_KP),                             f"M{dev} 速度Kp")
    send(ser, fc06(dev, REG_VEL_KI,  VEL_TI),                             f"M{dev} 速度Ti")
    send(ser, fc10_u32(dev, REG_PROF_VEL, int(BASE_SPEED * UNITS_FACTOR)), f"M{dev} 速度")
    send(ser, fc10_u32(dev, REG_PROF_ACC, int(BASE_ACC   * UNITS_FACTOR)), f"M{dev} 加速度")
    send(ser, fc10_u32(dev, REG_PROF_DEC, int(BASE_ACC   * UNITS_FACTOR)), f"M{dev} 减速度")
    send(ser, fc06(dev, REG_CTRL_WORD, 0x0006), f"M{dev} Shutdown")
    time.sleep(0.05)
    send(ser, fc06(dev, REG_CTRL_WORD, 0x0007), f"M{dev} Switch On")
    time.sleep(0.05)
    send(ser, fc06(dev, REG_CTRL_WORD, 0x000F), f"M{dev} Enable")
    time.sleep(0.2)

# ================= 精确定位到起点 ==========
def move_to_start(ser, tx, ty):
    """轮询到位信号的精确定位, 仅用于运动前的归位"""
    global current_x, current_y

    print(f"\n定位到心形起点 ({tx:.1f}, {ty:.1f}) ...")
    dx   = tx - current_x
    dy   = ty - current_y
    dist = math.sqrt(dx**2 + dy**2)

    if dist < 0.1:
        print("已在起点")
        return

    vx    = abs(dx) / dist
    vy    = abs(dy) / dist
    vel_x = max(1, int(BASE_SPEED * vx * UNITS_FACTOR))
    vel_y = max(1, int(BASE_SPEED * vy * UNITS_FACTOR))
    acc   = int(BASE_ACC * UNITS_FACTOR)

    send(ser, fc10_u32(X_MOTOR, REG_PROF_VEL, vel_x), "X速度")
    send(ser, fc10_u32(Y_MOTOR, REG_PROF_VEL, vel_y), "Y速度")
    send(ser, fc10_u32(X_MOTOR, REG_PROF_ACC, acc),   "X加速度")
    send(ser, fc10_u32(Y_MOTOR, REG_PROF_ACC, acc),   "Y加速度")
    send(ser, fc10_u32(X_MOTOR, REG_PROF_DEC, acc),   "X减速度")
    send(ser, fc10_u32(Y_MOTOR, REG_PROF_DEC, acc),   "Y减速度")
    send(ser, fc10_u32(X_MOTOR, REG_TARGET_POS, int(dx * UNITS_FACTOR)), "X目标")
    send(ser, fc10_u32(Y_MOTOR, REG_TARGET_POS, int(dy * UNITS_FACTOR)), "Y目标")

    send(ser, fc06(X_MOTOR, REG_CTRL_WORD, 0x000F), "X准备")
    send(ser, fc06(Y_MOTOR, REG_CTRL_WORD, 0x000F), "Y准备")
    time.sleep(0.02)
    send(ser, fc06(X_MOTOR, REG_CTRL_WORD, 0x007F), "X启动")
    send(ser, fc06(Y_MOTOR, REG_CTRL_WORD, 0x007F), "Y启动")
    time.sleep(0.02)
    send(ser, fc06(X_MOTOR, REG_CTRL_WORD, 0x006F), "X复位")
    send(ser, fc06(Y_MOTOR, REG_CTRL_WORD, 0x006F), "Y复位")

    okx = oky = 0
    while True:
        swx = read_reg16(ser, X_MOTOR, REG_STAT_WORD)
        swy = read_reg16(ser, Y_MOTOR, REG_STAT_WORD)
        rx = bool(swx & 0x0400) if swx is not None else False
        ry = bool(swy & 0x0400) if swy is not None else False
        okx = okx + 1 if rx else 0
        oky = oky + 1 if ry else 0
        if okx >= 3 and oky >= 3:
            break
        time.sleep(0.05)

    current_x = tx
    current_y = ty
    print("起点到位, 进入连续运动")

# =========================================================
# 3D打印机式运动规划
# =========================================================

def build_segments(points):
    """将点序列转换为线段列表, 过滤零长度段"""
    segs = []
    for i in range(len(points) - 1):
        dx   = points[i+1][0] - points[i][0]
        dy   = points[i+1][1] - points[i][1]
        dist = math.sqrt(dx**2 + dy**2)
        if dist < 0.01:
            continue
        segs.append({
            'dx': dx,  'dy': dy,  'dist': dist,
            'nx': dx / dist,      'ny': dy / dist,
            'tx': points[i+1][0], 'ty': points[i+1][1],
        })
    return segs


def calc_junction_speed(s1, s2, cruise, acc):
    """
    Junction Deviation 算法 (同 Marlin junction_deviation_mm).

    原理: 设允许电机在转角处偏离理想路径 JUNCTION_DEVIATION mm,
    由此几何关系推导无需停机的最大通过速度.

    公式: v_j = sqrt(acc * JD * sin(θ/2) / (1 - sin(θ/2)))
    其中 θ 为转角 (0°=直线, 90°=垂直转弯, 180°=折返)
    sin(θ/2) = sqrt((1 + cos_forward) / 2)  (半角公式)
    """
    cos_t = s1['nx'] * s2['nx'] + s1['ny'] * s2['ny']
    cos_t = max(-1.0, min(1.0, cos_t))

    if cos_t >= 0.9999:           # 共线, 全速通过
        return cruise
    if cos_t <= -0.9999:          # 折返, 降至最低速
        return MIN_JUNCTION_SPEED

    sin_half = math.sqrt(0.5 * (1.0 + cos_t))   # = cos(forward_angle/2)
    if sin_half >= 1.0 - 1e-9:
        return cruise

    jv = math.sqrt(acc * JUNCTION_DEVIATION * sin_half / (1.0 - sin_half))
    return max(MIN_JUNCTION_SPEED, min(cruise, jv))


def plan_velocities(segs, cruise, acc):
    """
    双向速度规划 (参考 Grbl planner):

    正向遍历: 从静止出发, 每段 exit_v 受加速度和节点速度双重约束
    反向遍历: 从终点静止反推, 确保每段 entry_v 能在段内减速到 exit_v
    peak_v  : 梯形轮廓可达的最高速 = min(cruise, 由 entry/exit 和 acc 决定的三角顶点)

    返回 (entry_v, exit_v, peak_v) 三个等长列表
    """
    n = len(segs)
    entry_v = [0.0] * n
    exit_v  = [0.0] * n

    # 计算各节点的最大通过速度
    junctions = [0.0] * (n + 1)   # 首尾固定为 0 (启停)
    for i in range(1, n):
        junctions[i] = calc_junction_speed(segs[i-1], segs[i], cruise, acc)

    # 正向遍历
    entry_v[0] = junctions[0]
    for i in range(n):
        reachable = math.sqrt(max(0.0, entry_v[i]**2 + 2 * acc * segs[i]['dist']))
        exit_v[i] = min(cruise, reachable, junctions[i + 1])
        if i + 1 < n:
            entry_v[i + 1] = exit_v[i]

    # 反向遍历: 保证每段能从 entry_v 减速到 exit_v
    for i in range(n - 1, 0, -1):
        max_entry = math.sqrt(max(0.0, exit_v[i]**2 + 2 * acc * segs[i]['dist']))
        if entry_v[i] > max_entry:
            entry_v[i] = max_entry
        exit_v[i - 1] = min(exit_v[i - 1], entry_v[i])

    # peak_v: 梯形/三角形轮廓实际能达到的最高速
    # 公式: peak² = acc*dist + (entry²+exit²)/2  (三角顶点, acc=dec 时)
    peak_v = []
    for i in range(n):
        peak_tri = math.sqrt(
            max(0.0, acc * segs[i]['dist'] + (entry_v[i]**2 + exit_v[i]**2) / 2.0)
        )
        peak_v.append(max(MIN_JUNCTION_SPEED, min(cruise, peak_tri)))

    return entry_v, exit_v, peak_v


def trapezoid_time(dist, entry, peak, exit_v, acc):
    """估算梯形(或三角形)速度曲线的段运行时间"""
    acc_d = max(0.0, (peak**2 - entry**2)  / (2.0 * acc))
    dec_d = max(0.0, (peak**2 - exit_v**2) / (2.0 * acc))

    if acc_d + dec_d >= dist:
        # 三角形轮廓: 达不到 peak, 重新算顶点
        peak_r = math.sqrt(max(1e-6, acc * dist + (entry**2 + exit_v**2) / 2.0))
        return (peak_r - entry) / acc + (peak_r - exit_v) / acc
    else:
        t_acc    = (peak - entry)  / acc
        t_dec    = (peak - exit_v) / acc
        t_cruise = (dist - acc_d - dec_d) / peak
        return t_acc + t_dec + t_cruise

# =========================================================
# 连续运动执行
# =========================================================

# 每段命令帧数: vel_x, vel_y, tgt_x, tgt_y, ctrl×4 = 8 帧
_CMD_OVERHEAD = 8 * FAST_SLEEP


def _trigger_csi(ser):
    """
    Change Set Immediately 触发序列: bit4 0→1→0
    保持 bit5=CSI(1), bit6=Relative(1)
      0x007F = 0111_1111  (bit4=1 新目标触发)
      0x006F = 0110_1111  (bit4=0 清除, 等待下次触发)
    """
    fast_send(ser, fc06(X_MOTOR, REG_CTRL_WORD, 0x007F))
    fast_send(ser, fc06(Y_MOTOR, REG_CTRL_WORD, 0x007F))
    fast_send(ser, fc06(X_MOTOR, REG_CTRL_WORD, 0x006F))
    fast_send(ser, fc06(Y_MOTOR, REG_CTRL_WORD, 0x006F))


def run_continuous(ser, segs, entry_v, exit_v, peak_v):
    """
    3D打印机式路径流式执行.

    对每段:
      1. 写各轴速度 (按插补比例分配, 保证 X/Y 同时到达)
      2. 写相对目标位置
      3. CSI 触发 (bit4 脉冲)
      4. 等待 = 预估段时间 - 下一段命令开销 - 余量
         → 下一段命令在电机到位前到达, CSI 平滑切换, 不停机
    """
    global current_x, current_y

    for i, seg in enumerate(segs):
        ev = entry_v[i]
        pv = peak_v[i]
        xv = exit_v[i]

        # 各轴速度按位移比例分配 (直线插补同步到达)
        vel_x = max(1, int(pv * abs(seg['nx']) * UNITS_FACTOR))
        vel_y = max(1, int(pv * abs(seg['ny']) * UNITS_FACTOR))

        fast_send(ser, fc10_u32(X_MOTOR, REG_PROF_VEL, vel_x))
        fast_send(ser, fc10_u32(Y_MOTOR, REG_PROF_VEL, vel_y))
        fast_send(ser, fc10_u32(X_MOTOR, REG_TARGET_POS, int(seg['dx'] * UNITS_FACTOR)))
        fast_send(ser, fc10_u32(Y_MOTOR, REG_TARGET_POS, int(seg['dy'] * UNITS_FACTOR)))
        _trigger_csi(ser)

        # 在电机到位前 _CMD_OVERHEAD 秒发出下一段命令
        est  = trapezoid_time(seg['dist'], ev, pv, xv, BASE_ACC)
        wait = max(0.005, est - _CMD_OVERHEAD - 0.006)
        time.sleep(wait)

        current_x = seg['tx']
        current_y = seg['ty']

        if i % 10 == 0:
            print('.', end='', flush=True)

# =========================================================

def load_heart_path(filename):
    points = []
    with open(filename, 'r', encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split(',')
            if len(parts) != 2:
                continue
            points.append((float(parts[0]), float(parts[1])))
    return points


def main():
    print("====================================")
    print("XY双轴 —— 心形轨迹 (3D打印机式连续运动)")
    print("====================================")

    print(f"\n读取轨迹: {HEART_PATH_FILE}")
    points = load_heart_path(HEART_PATH_FILE)
    print(f"共 {len(points)} 个点")

    # 离线速度规划
    segs = build_segments(points)
    entry_v, exit_v, peak_v = plan_velocities(segs, BASE_SPEED, BASE_ACC)
    print(f"规划完成: {len(segs)} 段  "
          f"速度范围 {min(peak_v):.1f}~{max(peak_v):.1f} mm/s")

    ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.3)
    time.sleep(0.1)
    print("串口连接成功")

    init_motor(ser, X_MOTOR)
    init_motor(ser, Y_MOTOR)

    move_to_start(ser, points[0][0], points[0][1])

    print(f"\n循环: {'无限' if LOOP_COUNT == 0 else LOOP_COUNT}  Ctrl+C 停止\n")

    loop = 0
    try:
        while LOOP_COUNT == 0 or loop < LOOP_COUNT:
            loop += 1
            print(f"第 {loop} 圈 ", end='', flush=True)
            run_continuous(ser, segs, entry_v, exit_v, peak_v)
            # 等待最后一段完全到位再开始下一圈
            time.sleep(0.5)
            print(" 完成")
    except KeyboardInterrupt:
        print("\n\n用户中断")

    ser.close()
    print("程序已退出")


if __name__ == '__main__':
    main()
