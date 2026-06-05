"""
Xbox 蓝牙手柄输入读取
依赖: pip install pygame
"""

import pygame
import sys
import time

# 按键名称映射
BUTTON_NAMES = {
    0: "A",
    1: "B",
    2: "X",
    3: "Y",
    4: "LB (左肩键)",
    5: "RB (右肩键)",
    6: "Back / View",
    7: "Start / Menu",
    8: "Xbox",
    9: "LS (左摇杆按下)",
    10: "RS (右摇杆按下)",
}

AXIS_NAMES = {
    0: "左摇杆 X",
    1: "左摇杆 Y",
    2: "右摇杆 X",
    3: "右摇杆 Y",
    4: "LT (左扳机)",
    5: "RT (右扳机)",
}

HAT_NAMES = {
    (0, 1):  "D-Pad 上",
    (0, -1): "D-Pad 下",
    (-1, 0): "D-Pad 左",
    (1, 0):  "D-Pad 右",
    (0, 0):  "D-Pad 松开",
}

DEADZONE = 0.1  # 摇杆死区，过滤轻微漂移


def apply_deadzone(value: float, deadzone: float = DEADZONE) -> float:
    return value if abs(value) > deadzone else 0.0


def print_controller_info(joystick: pygame.joystick.JoystickType) -> None:
    print(f"\n已连接手柄: {joystick.get_name()}")
    print(f"  按键数量: {joystick.get_numbuttons()}")
    print(f"  轴数量:   {joystick.get_numaxes()}")
    print(f"  Hat 数量: {joystick.get_numhats()}")
    print("-" * 50)


def main() -> None:
    pygame.init()
    pygame.joystick.init()

    print("Xbox 手柄输入读取器")
    print("按 Ctrl+C 退出\n")

    joystick = None

    try:
        while True:
            pygame.event.pump()

            # 动态检测手柄连接/断开
            count = pygame.joystick.get_count()
            if count == 0:
                if joystick is not None:
                    print("\n手柄已断开，等待重新连接...")
                    joystick = None
                time.sleep(1)
                continue

            if joystick is None:
                joystick = pygame.joystick.Joystick(0)
                joystick.init()
                print_controller_info(joystick)
                print("开始读取输入（仅显示有变化的值）:\n")

            for event in pygame.event.get():
                if event.type == pygame.JOYBUTTONDOWN:
                    name = BUTTON_NAMES.get(event.button, f"按键 {event.button}")
                    print(f"[按下] {name}")

                elif event.type == pygame.JOYBUTTONUP:
                    name = BUTTON_NAMES.get(event.button, f"按键 {event.button}")
                    print(f"[松开] {name}")

                elif event.type == pygame.JOYAXISMOTION:
                    value = apply_deadzone(event.value)
                    name = AXIS_NAMES.get(event.axis, f"轴 {event.axis}")
                    if value != 0.0:
                        print(f"[轴]   {name}: {value:+.3f}")

                elif event.type == pygame.JOYHATMOTION:
                    name = HAT_NAMES.get(event.value, f"Hat {event.value}")
                    print(f"[Hat]  {name}")

                elif event.type == pygame.JOYDEVICEREMOVED:
                    print("\n手柄已断开")
                    joystick = None

                elif event.type == pygame.JOYDEVICEADDED:
                    joystick = pygame.joystick.Joystick(0)
                    joystick.init()
                    print_controller_info(joystick)

            time.sleep(0.001)  # 避免占用 100% CPU

    except KeyboardInterrupt:
        print("\n\n已退出。")
    finally:
        pygame.quit()


if __name__ == "__main__":
    main()
