# -*- coding: utf-8 -*-
#!/usr/bin/env python

import serial
import struct
import time

# ============ 配置区 ============
SERIAL_PORT  = 'COM5'
BAUDRATE     = 115200
DEVICE_ID    = 0x01
UNITS_FACTOR = 1000

DEFAULT_VEL = 10 * UNITS_FACTOR
DEFAULT_ACC = int(12.5 * UNITS_FACTOR)
DEFAULT_DEC = int(12.5 * UNITS_FACTOR)
# ================================

# ─── 寄存器地址 ─────────────────
REG_CTRL_WORD  = 0x0380
REG_STAT_WORD  = 0x0381
REG_MODE       = 0x03C2
REG_TARGET_POS = 0x03E7
REG_PROF_VEL   = 0x03F8
REG_PROF_ACC   = 0x03FC
REG_PROF_DEC   = 0x03FE
REG_CUR_POS    = 0x03C8

# ===== 正确的增益参数（从 Modbus.db 提取）=====
REG_VEL_KP = 0x0178   # 速度环增益 (单位: 0.1Hz)
REG_VEL_KI = 0x0179   # 速度环积分时间常数 (单位: 0.01ms)
REG_POS_KP = 0x017A   # 位置环增益 (单位: 1/s)

# ─── CRC16 ─────────────────────
def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc

# ─── Modbus 帧 ─────────────────
def fc06(dev, reg, val16):
    raw = struct.pack('>BBHH', dev, 0x06, reg, val16)
    return raw + struct.pack('<H', crc16(raw))

def fc10_u32(dev, reg, val32):
    raw = struct.pack('>BBHHB', dev, 0x10, reg, 2, 4) + struct.pack('>i', val32)
    return raw + struct.pack('<H', crc16(raw))

def fc03(dev, reg, count=1):
    raw = struct.pack('>BBHH', dev, 0x03, reg, count)
    return raw + struct.pack('<H', crc16(raw))

# ─── 收发 ─────────────────────
def send(ser, frame, desc=''):
    print(f"  [{desc}]")
    print(f"    TX ► {frame.hex(' ').upper()}")
    ser.write(frame)
    time.sleep(0.05)
    rx = ser.read(ser.in_waiting or 8)
    if rx:
        print(f"    RX ◄ {rx.hex(' ').upper()}")
    return rx

def read_reg16(ser, dev, reg):
    ser.write(fc03(dev, reg, 1))
    time.sleep(0.05)
    rx = ser.read(7)
    if len(rx) >= 5 and rx[1] == 0x03:
        return struct.unpack('>H', rx[3:5])[0]
    return None

def read_reg32(ser, dev, reg):
    ser.write(fc03(dev, reg, 2))
    time.sleep(0.05)
    rx = ser.read(9)
    if len(rx) >= 7 and rx[1] == 0x03:
        return struct.unpack('>i', rx[3:7])[0]
    return None

# ─── 初始化电机 ─────────────────
def init_motor(ser, D):
    send(ser, fc06(D, REG_MODE, 0x0001), "PP模式")

    send(ser, fc10_u32(D, REG_PROF_VEL, DEFAULT_VEL), "默认速度")
    send(ser, fc10_u32(D, REG_PROF_ACC, DEFAULT_ACC), "默认加速度")
    send(ser, fc10_u32(D, REG_PROF_DEC, DEFAULT_DEC), "默认减速度")

    send(ser, fc06(D, REG_CTRL_WORD, 0x0006), "Shutdown")
    time.sleep(0.05)
    send(ser, fc06(D, REG_CTRL_WORD, 0x0007), "Switch On")
    time.sleep(0.05)
    send(ser, fc06(D, REG_CTRL_WORD, 0x000F), "Enable")
    time.sleep(0.2)

# ─── 增益调参 ─────────────────
def tune_gain(ser, D):
    print("\n⚙️ 增益调参（直接回车则跳过不修改）")
    
    pos_kp = input("位置环增益 Kp (建议 20-100): ")
    vel_kp = input("速度环增益 Kp (建议 100-800): ")
    vel_ki = input("速度环积分时间 Ti (建议 500-2000，越小积分越强): ")

    if pos_kp != "":
        send(ser, fc06(D, REG_POS_KP, int(pos_kp)), f"位置Kp={pos_kp}")
    if vel_kp != "":
        send(ser, fc06(D, REG_VEL_KP, int(vel_kp)), f"速度Kp={vel_kp}")
    if vel_ki != "":
        send(ser, fc06(D, REG_VEL_KI, int(vel_ki)), f"速度Ti={vel_ki}")

# ─── 执行一次运动 ─────────────────
def move_once(ser, D, target_units, vel, acc, dec):
    target_pulses = int(target_units * UNITS_FACTOR)

    print(f"\n🎯 位移: {target_units} → {target_pulses} 脉冲")

    if target_units > 0:
        print("➡️ 正转")
    elif target_units < 0:
        print("⬅️ 反转")
    else:
        print("⏹ 不运动")
        return

    send(ser, fc10_u32(D, REG_PROF_VEL, vel), f"速度={vel}")
    send(ser, fc10_u32(D, REG_PROF_ACC, acc), f"加速度={acc}")
    send(ser, fc10_u32(D, REG_PROF_DEC, dec), f"减速度={dec}")

    send(ser, fc10_u32(D, REG_TARGET_POS, target_pulses), f"目标位置={target_pulses}")

    send(ser, fc06(D, REG_CTRL_WORD, 0x005F), "启动")
    t_start = time.time()
    time.sleep(0.02)
    send(ser, fc06(D, REG_CTRL_WORD, 0x004F), "复位bit4")

    print("  等待到位...")
    while True:
        sw = read_reg16(ser, D, REG_STAT_WORD)
        pos = read_reg32(ser, D, REG_CUR_POS)

        if sw is not None:
            reached = bool(sw & 0x0400)
            print(f"    SW=0x{sw:04X}  Pos={pos}  {'✓到位' if reached else '运动中'}")
            if reached:
                break

        time.sleep(0.1)

    t_elapsed = time.time() - t_start
    print(f"  ⏱ 本次运动耗时: {t_elapsed:.3f} 秒")

# ─── 主程序 ─────────────────────
def main():
    D = DEVICE_ID
    ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.3)
    time.sleep(0.1)

    print("✅ 串口连接成功")

    init_motor(ser, D)

    while True:
        cmd = input("\n按回车执行测试运动（q退出）: ")
        if cmd.lower() == 'q':
            break

        # 增益调参
        tune_gain(ser, D)

        # 快速往返：速度200，加速度200
        print("\n--- 快速往返 vel=200 acc=200 ---")
        move_once(ser, D,  100, int(200 * UNITS_FACTOR), int(200 * UNITS_FACTOR), int(200 * UNITS_FACTOR))
        move_once(ser, D, -100, int(200 * UNITS_FACTOR), int(200 * UNITS_FACTOR), int(200 * UNITS_FACTOR))

        # 慢速往返：速度50，加速度100
        print("\n--- 慢速往返 vel=50 acc=100 ---")
        move_once(ser, D,  100, int(50 * UNITS_FACTOR), int(100 * UNITS_FACTOR), int(100 * UNITS_FACTOR))
        move_once(ser, D, -100, int(50 * UNITS_FACTOR), int(100 * UNITS_FACTOR), int(100 * UNITS_FACTOR))

        print("\n✅ 所有运动已完成")

    ser.close()
    print("已退出")

if __name__ == '__main__':
    main()