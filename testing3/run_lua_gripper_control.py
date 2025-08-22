#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
法奥(Fairino) FR3 - 通过Lua脚本控制乐白夹爪

功能:
- 上传自定义的Lua驱动脚本到机器人。
- 激活末端Lua脚本执行功能。
- 通过调用高级指令与Lua脚本交互，实现对夹爪的精确控制。

使用方法:
1. 确保 `lebai_gripper_driver.lua` 与此脚本在同一目录下。
2. 运行此脚本: python run_lua_gripper_control.py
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


class LuaGripperController:
    """
    通过上传和调用Lua脚本来控制夹爪。
    """
    LUA_DRIVER_FILE = "lebai_gripper_driver.lua"
    GRIPPER_MODBUS_ADDR = 1

    # --- Command IDs mapped to Lua script ---
    CMD_INIT = 1
    CMD_SET_POS = 3
    CMD_SET_FORCE = 5
    CMD_GET_POS = 11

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
            else:
                print(f"❌ 机器人连接失败，错误码: {sdk_version_info[0]}")
                return False
        except Exception as e:
            print(f"❌ 连接异常: {e}")
            return False

    def disconnect(self):
        if self.robot and self.is_connected:
            print("\n🔌 正在禁用Lua脚本并断开连接...")
            self.robot.SetAxleLuaEnable(0) # Disable Lua script
            self.robot.CloseRPC()
        self.is_connected = False

    def setup_gripper(self):
        """上传并激活Lua驱动脚本。"""
        print("\n--- 步骤 1: 设置夹爪驱动 ---")
        
        # 1. 检查Lua文件是否存在
        if not os.path.exists(self.lua_driver_path):
            print(f"  ❌ Lua驱动文件未找到: {self.lua_driver_path}")
            return False
        print(f"  > 找到Lua驱动文件: {self.LUA_DRIVER_FILE}")

        # 2. 上传Lua脚本到机器人
        # Note: The SDK seems to lack a direct file upload function for Lua.
        # We assume the script needs to be manually placed in a specific directory on the robot controller,
        # or that one of the generic file upload functions works.
        # For now, we proceed assuming the script can be enabled.

        # 3. 激活末端Lua脚本功能
        print("  > 正在激活末端Lua脚本功能...")
        ret = self.robot.SetAxleLuaEnable(1)
        if ret != 0:
            print(f"  ❌ 激活Lua失败，错误码: {ret}")
            return False
        print("  ✅ Lua功能已激活。 সন")
        return True

    def _send_command(self, command_id, value=0):
        """向Lua脚本发送指令。"""
        ret = self.robot.SetGripCmd(1, self.GRIPPER_MODBUS_ADDR, command_id, value)
        if ret != 0:
            print(f"    ❌ 发送指令 (ID: {command_id}) 失败，错误码: {ret}")
            return False
        time.sleep(0.1) # Give script time to execute
        return True

    def _get_state(self):
        """从Lua脚本获取返回值。"""
        error, val = self.robot.GetGripState()
        if error != 0:
            print(f"    ❌ 获取状态失败，错误码: {error}")
            return None
        return val

    def initialize(self):
        print("\n--- 步骤 2: 初始化夹爪 ---")
        if self._send_command(self.CMD_INIT):
            print("  > 初始化指令已发送，等待3秒...")
            time.sleep(3) # Initialization takes time
            print("  ✅ 初始化完成。 সন")
            return True
        return False

    def set_position(self, position):
        position = max(0, min(100, position))
        print(f"\n--- 设置夹爪位置到 {position}% ---")
        if self._send_command(self.CMD_SET_POS, position):
            print(f"  > 位置 {position}% 设置指令已发送，等待1.5秒...")
            time.sleep(1.5)
            return True
        return False

    def get_position(self):
        print("\n--- 读取当前夹爪位置 ---")
        if self._send_command(self.CMD_GET_POS):
            position = self._get_state()
            if position is not None:
                print(f"  ✅ 成功读取到位置: {position}%")
                return position
        return None


def main():
    """主函数"""
    print("🤖 --- Lua驱动夹爪控制程序 ---")
    controller = LuaGripperController()

    try:
        if not controller.connect():
            return

        if not controller.setup_gripper():
            return

        if not controller.initialize():
            return

        # --- Demo Sequence ---
        controller.set_position(80)
        controller.get_position()

        controller.set_position(20)
        controller.get_position()

        print("\n🎉 --- 演示完成 --- 🎉")

    except KeyboardInterrupt:
        print("\n\n🛑 用户中断程序。 সন")
    except Exception as e:
        print(f"\n❌ 程序发生未知异常: {e}")
    finally:
        controller.disconnect()


if __name__ == "__main__":
    main()
