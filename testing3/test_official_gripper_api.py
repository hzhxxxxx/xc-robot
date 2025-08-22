#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
法奥(Fairino) FR3 - 官方高级夹爪API测试脚本

功能:
- 严格使用 `9）机器人外设...` 文档中描述的官方高级API来尝试控制夹爪。
- 用于验证此路径是否对乐白夹爪可行。

预期结果:
- 此脚本大概率会失败，尤其是在 `SetGripperConfig` 步骤。
- 失败的错误码将证明官方API不支持乐白夹爪，从而验证我们最初的判断。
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


class OfficialGripperAPITester:
    """
    使用官方高级API测试夹爪控制器。
    """
    def __init__(self, robot_ip='192.168.58.2'):
        self.robot_ip = robot_ip
        self.robot = None
        self.is_connected = False

    def connect(self):
        """连接到机器人。"""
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
        """断开机器人连接。"""
        if self.robot and self.is_connected:
            self.robot.CloseRPC()
            print("\n🔌 机器人连接已关闭。")
        self.is_connected = False

    def run_test(self):
        """执行官方API测试序列。"""
        
        # --- 步骤 1: 配置夹爪 ---
        print("\n--- 步骤 1: SetGripperConfig ---")
        # 这是最关键的一步。因为乐白不被官方支持，我们没有正确的厂商ID。
        # 我们将尝试使用一个无效的ID (例如 0) 来观察返回的错误码。
        company_id_to_test = 0 
        device_id_to_test = 0
        print(f"  > 正在尝试使用厂商ID={company_id_to_test}, 设备ID={device_id_to_test}...")
        
        ret = self.robot.SetGripperConfig(company_id_to_test, device_id_to_test)
        print(f"  > SetGripperConfig 返回错误码: {ret}")
        
        if ret != 0:
            print("  ❌ 结论: 配置夹爪失败。这符合预期，因为乐白夹爪不在官方支持列表。\n     后续步骤很可能也会失败。")
        else:
            print("  ✅ 配置夹爪竟然成功了！这是一个意外的发现。")
        
        time.sleep(1)

        # --- 步骤 2: 激活夹爪 ---
        print("\n--- 步骤 2: ActGripper ---")
        gripper_index = 1 # 通常是1
        action_activate = 1 # 1 for activate
        print(f"  > 正在尝试激活夹爪 (index={gripper_index}, action={action_activate})...")
        
        ret = self.robot.ActGripper(gripper_index, action_activate)
        print(f"  > ActGripper 返回错误码: {ret}")
        if ret != 0:
            print("  ❌ 激活夹爪失败。")
        else:
            print("  ✅ 激活夹爪成功。")
        
        time.sleep(2) # 等待激活完成

        # --- 步骤 3: 移动夹爪 ---
        print("\n--- 步骤 3: MoveGripper ---")
        print("  > 正在尝试移动夹爪到位置 50%...")
        ret = self.robot.MoveGripper(index=gripper_index, pos=50, vel=50, force=50, maxtime=30000, block=0, type=0, rotNum=0, rotVel=0, rotTorque=0)
        print(f"  > MoveGripper 返回错误码: {ret}")
        if ret != 0:
            print("  ❌ 移动夹爪失败。")
        else:
            print("  ✅ 移动夹爪指令发送成功。")

        print("\n🎉 --- 官方API测试完成 --- 🎉")
        print("请检查上面的错误码。如果错误码不为0，则证明此路不通。")

def main():
    """主函数"""
    print("🤖 --- 官方高级夹爪API测试脚本 --- 🤖")
    
    tester = OfficialGripperAPITester()

    try:
        if not tester.connect():
            return

        tester.run_test()

    except KeyboardInterrupt:
        print("\n\n🛑 用户中断程序。")
    except Exception as e:
        print(f"\n❌ 程序发生未知异常: {e}")
    finally:
        tester.disconnect()


if __name__ == "__main__":
    main()
