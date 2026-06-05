import serial
import struct
import time
import math

# =========================================================
# XY双轴直线插补运动
# =========================================================

# ================= 配置 =================
SERIAL_PORT = 'COM5'
BAUDRATE    = 115200

X_MOTOR = 0x01
Y_MOTOR = 0x02

UNITS_FACTOR = 1000

# 坐标极限
X_MAX = 340
Y_MAX = 380

# 默认速度
BASE_SPEED = 80
BASE_ACC   = 80
BASE_DEC   = 120

# PID固定参数
POS_KP = 8
VEL_KP = 320
VEL_TI = 2000

# ========================================

# ================= 寄存器 =================
REG_CTRL_WORD  = 0x0380
REG_STAT_WORD  = 0x0381
REG_MODE       = 0x03C2
REG_TARGET_POS = 0x03E7
REG_PROF_VEL   = 0x03F8
REG_PROF_ACC   = 0x03FC
REG_PROF_DEC   = 0x03FE
REG_CUR_POS    = 0x03C8

REG_VEL_KP = 0x0178
REG_VEL_KI = 0x0179
REG_POS_KP = 0x017A

# ==========================================

# 当前逻辑坐标
current_x = 0.0
current_y = 0.0

# ==========================================

# ================= CRC16 ==================
def crc16(data: bytes) -> int:

    crc = 0xFFFF

    for byte in data:

        crc ^= byte

        for _ in range(8):

            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1

    return crc

# ==========================================

# ================= Modbus =================
def fc06(dev, reg, val16):

    raw = struct.pack('>BBHH',
                      dev,
                      0x06,
                      reg,
                      val16)

    return raw + struct.pack('<H', crc16(raw))


def fc10_u32(dev, reg, val32):

    raw = (
        struct.pack('>BBHHB',
                    dev,
                    0x10,
                    reg,
                    2,
                    4)
        +
        struct.pack('>i', val32)
    )

    return raw + struct.pack('<H', crc16(raw))


def fc03(dev, reg, count=1):

    raw = struct.pack('>BBHH',
                      dev,
                      0x03,
                      reg,
                      count)

    return raw + struct.pack('<H', crc16(raw))

# ==========================================

# ================= 通信 ===================
def send(ser, frame, desc=''):

    print(f"\n[{desc}]")
    print(f"TX ► {frame.hex(' ').upper()}")

    ser.write(frame)

    time.sleep(0.02)

    rx = ser.read(ser.in_waiting or 8)

    if rx:
        print(f"RX ◄ {rx.hex(' ').upper()}")

    return rx


def read_reg16(ser, dev, reg):

    ser.write(fc03(dev, reg, 1))

    time.sleep(0.01)

    rx = ser.read(7)

    if len(rx) >= 5 and rx[1] == 0x03:
        return struct.unpack('>H', rx[3:5])[0]

    return None

# ==========================================

# ================= 初始化 =================
def init_motor(ser, dev):

    print(f"\n====== 初始化电机 {dev} ======")

    # PP模式
    send(ser,
         fc06(dev, REG_MODE, 0x0001),
         f"M{dev} PP模式")

    # PID
    send(ser,
         fc06(dev, REG_POS_KP, POS_KP),
         f"M{dev} 位置Kp")

    send(ser,
         fc06(dev, REG_VEL_KP, VEL_KP),
         f"M{dev} 速度Kp")

    send(ser,
         fc06(dev, REG_VEL_KI, VEL_TI),
         f"M{dev} 速度Ti")

    # 默认速度
    send(ser,
         fc10_u32(dev,
                  REG_PROF_VEL,
                  int(BASE_SPEED * UNITS_FACTOR)),
         f"M{dev} 默认速度")

    send(ser,
         fc10_u32(dev,
                  REG_PROF_ACC,
                  int(BASE_ACC * UNITS_FACTOR)),
         f"M{dev} 默认加速度")

    send(ser,
         fc10_u32(dev,
                  REG_PROF_DEC,
                  int(BASE_DEC * UNITS_FACTOR)),
         f"M{dev} 默认减速度")

    # 使能流程
    send(ser,
         fc06(dev, REG_CTRL_WORD, 0x0006),
         f"M{dev} Shutdown")

    time.sleep(0.05)

    send(ser,
         fc06(dev, REG_CTRL_WORD, 0x0007),
         f"M{dev} Switch On")

    time.sleep(0.05)

    send(ser,
         fc06(dev, REG_CTRL_WORD, 0x000F),
         f"M{dev} Enable")

    time.sleep(0.2)

# ==========================================

# ================= 直线运动 =================
def move_linear(ser, target_x, target_y):

    global current_x
    global current_y

    print("\n====================================")
    print("XY直线插补运动")
    print("====================================")

    print(f"当前坐标: ({current_x}, {current_y})")
    print(f"目标坐标: ({target_x}, {target_y})")

    # ========= 坐标检查 =========
    if target_x < 0 or target_x > X_MAX:
        print("❌ X超出范围")
        return

    if target_y < 0 or target_y > Y_MAX:
        print("❌ Y超出范围")
        return

    # ========= 位移 =========
    dx = target_x - current_x
    dy = target_y - current_y

    print(f"dx = {dx}")
    print(f"dy = {dy}")

    # ========= 距离 =========
    distance = math.sqrt(dx**2 + dy**2)

    print(f"直线距离 = {distance:.3f}")

    if distance == 0:
        print("已经在目标点")
        return

    # ========= 速度比例 =========
    vx = abs(dx) / distance
    vy = abs(dy) / distance

    # ========= 各轴速度 =========
    speed_x = max(1, BASE_SPEED * vx)
    speed_y = max(1, BASE_SPEED * vy)

    print(f"X轴速度 = {speed_x:.3f}")
    print(f"Y轴速度 = {speed_y:.3f}")

    # ========= 转脉冲 =========
    pulse_x = int(dx * UNITS_FACTOR)
    pulse_y = int(dy * UNITS_FACTOR)

    vel_x = int(speed_x * UNITS_FACTOR)
    vel_y = int(speed_y * UNITS_FACTOR)

    acc_x = int(BASE_ACC * UNITS_FACTOR)
    acc_y = int(BASE_ACC * UNITS_FACTOR)

    dec_x = int(BASE_DEC * UNITS_FACTOR)
    dec_y = int(BASE_DEC * UNITS_FACTOR)

    # ========= 写速度 =========
    send(ser,
         fc10_u32(X_MOTOR, REG_PROF_VEL, vel_x),
         "X速度")

    send(ser,
         fc10_u32(Y_MOTOR, REG_PROF_VEL, vel_y),
         "Y速度")

    # ========= 写加速度 =========
    send(ser,
         fc10_u32(X_MOTOR, REG_PROF_ACC, acc_x),
         "X加速度")

    send(ser,
         fc10_u32(Y_MOTOR, REG_PROF_ACC, acc_y),
         "Y加速度")

    # ========= 写减速度 =========
    send(ser,
         fc10_u32(X_MOTOR, REG_PROF_DEC, dec_x),
         "X减速度")

    send(ser,
         fc10_u32(Y_MOTOR, REG_PROF_DEC, dec_y),
         "Y减速度")

    # ========= 写目标 =========
    send(ser,
         fc10_u32(X_MOTOR, REG_TARGET_POS, pulse_x),
         "X目标")

    send(ser,
         fc10_u32(Y_MOTOR, REG_TARGET_POS, pulse_y),
         "Y目标")

    # ========= 准备 =========
    send(ser,
         fc06(X_MOTOR, REG_CTRL_WORD, 0x000F),
         "X准备")

    send(ser,
         fc06(Y_MOTOR, REG_CTRL_WORD, 0x000F),
         "Y准备")

    time.sleep(0.02)

    # ========= 同步启动 =========
    send(ser,
         fc06(X_MOTOR, REG_CTRL_WORD, 0x007F),
         "X启动")

    send(ser,
         fc06(Y_MOTOR, REG_CTRL_WORD, 0x007F),
         "Y启动")

    time.sleep(0.02)

    # ========= 清bit4 =========
    send(ser,
         fc06(X_MOTOR, REG_CTRL_WORD, 0x006F),
         "X复位")

    send(ser,
         fc06(Y_MOTOR, REG_CTRL_WORD, 0x006F),
         "Y复位")

    print("\n运动中...")

    okx = 0
    oky = 0

    while True:

        swx = read_reg16(ser, X_MOTOR, REG_STAT_WORD)
        swy = read_reg16(ser, Y_MOTOR, REG_STAT_WORD)

        rx = False
        ry = False

        if swx is not None:
            rx = bool(swx & 0x0400)

        if swy is not None:
            ry = bool(swy & 0x0400)

        if rx:
            okx += 1
        else:
            okx = 0

        if ry:
            oky += 1
        else:
            oky = 0

        print(
            f"X:{'✓' if rx else '运动中'}  "
            f"Y:{'✓' if ry else '运动中'}"
        )

        if okx >= 3 and oky >= 3:
            break

        time.sleep(0.05)

    # ========= 更新逻辑坐标 =========
    current_x = target_x
    current_y = target_y

    print("\n====================================")
    print("运动完成")
    print(f"当前坐标: ({current_x}, {current_y})")
    print("====================================")

# ==========================================

# ================= 主程序 =================
def main():

    print("====================================")
    print("XY直线插补运动系统")
    print("====================================")

    ser = serial.Serial(
        SERIAL_PORT,
        BAUDRATE,
        timeout=0.3
    )

    time.sleep(0.1)

    print("\n✅ 串口连接成功")

    # 初始化两个轴
    init_motor(ser, X_MOTOR)
    init_motor(ser, Y_MOTOR)

    print("\n坐标系建立完成")
    print(f"X范围: 0 ~ {X_MAX}")
    print(f"Y范围: 0 ~ {Y_MAX}")
    print("当前坐标: (0, 0)")

    while True:

        print("\n====================================")
        print("输入目标坐标")
        print("格式: x,y")
        print("例如: 100,200")
        print("输入 q 退出")
        print("====================================")

        cmd = input("\n请输入目标坐标: ")

        if cmd.lower() == 'q':
            break

        try:

            x_str, y_str = cmd.split(',')

            tx = float(x_str)
            ty = float(y_str)

        except:

            print("❌ 输入格式错误")
            print("正确格式: 100,200")
            continue

        move_linear(ser, tx, ty)

    ser.close()

    print("\n程序已退出")

# ==========================================

if __name__ == '__main__':
    main()
