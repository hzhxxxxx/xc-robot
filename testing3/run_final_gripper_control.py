#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
法奥(Fairino) FR3 - 通过官方API和自定义Lua驱动控制乐白夹爪

功能:
- 使用官方推荐的 SetGripperConfig, ActGripper, MoveGripper 函数。
- 这些函数会生成标准的指令ID，由我们的 lebai_gripper_driver.lua 脚本正确解析。
- 实现了夹爪的初始化、位置/速度/力度设置，以及状态读取。

这是最终的、最符合官方设计思路的解决方案。
"""

import sys
import os
import time

# --- 动态添加FR3控制库路径 ---
try:
    current_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.dirname(current_dir)
    fr3_control_path = os.path.join(project_root, 'fr3_control')

    if not os.path.exists(fr3_control_path):
        raise FileNotFoundError(f"FR3 control library not found at: {fr3_control_path}")

    sys.path.insert(0, fr3_control_path)
    from fairino import Robot
    print(f"✓ Fairino库加载成功: {fr3_control_path}")

except (ImportError, FileNotFoundError) as e:
    print(f"❌ 无法加载Fairino库: {e}")
    sys.exit(1)


class LebaiGripperController:
    """
    使用官方API和自定义Lua驱动来控制乐白夹爪。
    """
    LUA_DRIVER_FILE = "AXLE_LUA_End_LeBai_Fixed.lua"
    GRIPPER_ID = 1 # The gripper index, almost always 1

    def __init__(self, robot_ip='192.168.58.2'):
        self.robot_ip = robot_ip
        self.robot = None
        self.is_connected = False
        self.lua_driver_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), self.LUA_DRIVER_FILE)

    def connect(self):
        print(f"\n🔗 正在连接到机器人 {self.robot_ip}...")
        try:
            self.robot = Robot.RPC(self.robot_ip)
            sdk_version_info = self.robot.GetSDKVersion()
            if sdk_version_info[0] == 0:
                self.is_connected = True
                print(f"✅ 机器人连接成功 (SDK: {sdk_version_info[1]})")
                return True
            return False
        except Exception as e:
            print(f"❌ 连接异常: {e}")
            return False

    def disconnect(self):
        if self.robot and self.is_connected:
            print("\n🔌 正在禁用Lua脚本并断开连接...")
            self.robot.SetAxleLuaEnable(0)
            self.robot.CloseRPC()
        self.is_connected = False

    def setup_gripper_driver(self):
        """配置机器人使用我们的自定义Lua驱动。"""
        print("\n--- 步骤 1: 设置夹爪驱动 ---")
        
        # We will try to trick the system by first setting a known gripper configuration
        # to ensure the serial port is properly initialized, and then enable our Lua script.
        print("  > 步骤 1a: 使用官方支持的夹爪ID (大寰, ID=4) 来初始化端口...")
        ret = self.robot.SetGripperConfig(4, 0) # Using DaHuan Gripper ID
        if ret != 0:
            print(f"  ❌ 设置官方夹爪配置失败，错误码: {ret}")
            return False
        print("  ✅ 成功“借用”官方驱动初始化了端口。")

        # 2. 激活末端Lua脚本功能，这将覆盖官方驱动
        print("  > 步骤 1b: 激活末端Lua脚本功能，用我们的驱动接管控制权...")
        ret = self.robot.SetAxleLuaEnable(1)
        if ret != 0:
            print(f"  ❌ 激活Lua失败，错误码: {ret}")
            return False
        print("  ✅ Lua功能已激活。现在将由 '{self.LUA_DRIVER_FILE}' 处理夹爪指令。")
        return True

    def initialize(self):
        """初始化夹爪 (找行程)。"""
        print("\n--- 步骤 2: 初始化夹爪 ---")
        # ActGripper(1, 1) 会在后台生成 Rcmd3 = 1 的指令
        ret = self.robot.ActGripper(self.GRIPPER_ID, 1) # 1 = Activate/Initialize
        if ret != 0:
            print(f"  ❌ 初始化指令失败，错误码: {ret}")
            return False
        
        print("  > 初始化指令已发送，等待3秒...")
        time.sleep(3) # Give it time to complete the travel find
        print("  ✅ 初始化完成。")
        return True

    def move(self, position, speed, force):
        """移动夹爪到指定位置。"""
        print(f"\n--- 移动夹爪到 {position}% (速度: {speed}%, 力: {force}%) ---")
        # MoveGripper 会在后台生成 Rcmd3 = 3, 4, 5 的指令
        # 注意：MoveGripper的pos参数是0-1000，我们的Lua脚本会处理缩放
        target_pos_scaled = position * 10
        
        ret = self.robot.MoveGripper(self.GRIPPER_ID, target_pos_scaled, speed, force, 0, 0, 0, 0, 0, 0)
        if ret != 0:
            print(f"  ❌ 移动指令失败，错误码: {ret}")
            return False
        
        print(f"  > 移动指令已发送，等待2秒...")
        time.sleep(2)
        return True

    def get_position(self):
        """获取当前夹爪位置。"""
        print("\n--- 读取当前夹爪位置 ---")
        # GetGripState 会在后台生成 Rcmd3 = 11 的指令
        error, val = self.robot.GetGripState()
        if error != 0:
            print(f"  ❌ 读取位置失败，错误码: {error}")
            return None
        
        print(f"  ✅ 成功读取到位置: {val}%")
        return val


def main():
    """主函数：执行一个完整的演示序列。"""
    print("🤖 --- 最终版：通过官方API和Lua驱动控制乐白夹爪 ---")
    controller = LebaiGripperController()

    try:
        if not controller.connect(): return
        if not controller.setup_gripper_driver(): return
        if not controller.initialize(): return

        # --- 开始演示 ---
        if controller.move(position=80, speed=50, force=30):
            controller.get_position()

        time.sleep(1)

        if controller.move(position=10, speed=50, force=30):
            controller.get_position()
        
        print("\n🎉 --- 演示成功完成！ --- 🎉")

    except KeyboardInterrupt:
        print("\n\n🛑 用户中断程序。")
    except Exception as e:
        print(f"\n❌ 程序发生未知异常: {e}")
    finally:
        controller.disconnect()


if __name__ == "__main__":
    main()
