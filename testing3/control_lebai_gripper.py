#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
法奥(Fairino) FR3 机械臂控制乐白(LeBai)夹爪脚本

功能:
- 通过Modbus RTU协议直接控制乐白夹爪。
- 绕过WebApp和高级SDK的限制。
- 实现夹爪的初始化、位置控制和力度控制。

使用方法:
1. 确保乐白夹爪的RS485线已正确连接到法奥机械臂的末端或控制箱。
2. 确保夹爪已通电 (24V)。
3. 运行此脚本: python control_lebai_gripper.py
"""

import sys
import os
import time

# 添加FR3控制库路径
try:
    current_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.dirname(current_dir) # Corrected path
    fr3_control_path = os.path.join(project_root, 'fr3_control')

    if not os.path.exists(fr3_control_path):
        raise FileNotFoundError(f"FR3 control library not found at: {fr3_control_path}")

    sys.path.insert(0, fr3_control_path)
    from fairino import Robot
    print(f"✓ Fairino库加载成功: {fr3_control_path}")

except (ImportError, FileNotFoundError) as e:
    print(f"❌ 无法加载Fairino库: {e}")
    print("请确保 'fr3_control' 文件夹在项目根目录中。")
    sys.exit(1)


class LebaiGripperController:
    """
    通过法奥机械臂的Modbus RTU功能控制乐白夹爪。
    """
    # 乐白夹爪Modbus配置
    GRIPPER_MODBUS_ADDR = 1

    # 寄存器地址 (十六进制)
    REG_POSITION = 0x9C40      # 幅度控制 (0-100)
    REG_FORCE = 0x9C41         # 力度控制 (0-100)
    REG_STATUS = 0x9C47        # 指令执行状态 (可读)
    REG_INIT = 0x9C48          # 找行程指令 (可写)

    def __init__(self, robot_ip='192.168.58.2'):
        """
        初始化控制器。
        :param robot_ip: 机器人控制器IP地址。
        """
        self.robot_ip = robot_ip
        self.robot = None
        self.is_connected = False

    def connect(self):
        """连接到机器人。"""
        print(f"🔗 正在连接到机器人 {self.robot_ip}...")
        try:
            self.robot = Robot.RPC(self.robot_ip)
            # 简单的连接检查
            if self.robot.GetSDKVersion()[0] == 0:
                self.is_connected = True
                print(f"✅ 机器人连接成功 (SDK版本: {self.robot.GetSDKVersion()[1]})")
                return True
            else:
                print("❌ 机器人连接失败。")
                return False
        except Exception as e:
            print(f"❌ 连接异常: {e}")
            return False

    def disconnect(self):
        """断开机器人连接。"""
        if self.robot and self.is_connected:
            self.robot.CloseRPC()
            print("🔌 机器人连接已关闭。")
        self.is_connected = False

    def _write_gripper_reg(self, reg_addr, value):
        """
        向夹爪的Modbus寄存器写入数据。
        使用 AxleSensorRegWrite 函数。
        """
        if not self.is_connected:
            print("❌ 机器人未连接，无法写入寄存器。")
            return -1

        # AxleSensorRegWrite(devAddr, regHAddr, regLAddr, regNum, data1, data2, isNoBlock)
        # regHAddr: 高8位, regLAddr: 低8位
        reg_h = (reg_addr >> 8) & 0xFF
        reg_l = reg_addr & 0xFF
        
        print(f"  > 正在写入: 设备地址={self.GRIPPER_MODBUS_ADDR}, 寄存器=0x{reg_addr:X}, 值={value}")
        
        # data1是写入的值, regNum=1表示只写一个寄存器
        # data2和isNoBlock根据文档设为0
        ret = self.robot.AxleSensorRegWrite(self.GRIPPER_MODBUS_ADDR, reg_h, reg_l, 1, value, 0, 0)
        if ret != 0:
            print(f"  ❌ 写入失败，错误码: {ret}")
        else:
            print("  ✅ 写入成功。")
        return ret

    def setup_modbus(self):
        """
        配置机器人末端通讯为Modbus RTU模式。
        """
        print("\n--- 步骤 1: 配置Modbus通讯 ---")
        
        # 1. 设置外设协议为Modbus主站模式 (协议号 4098)
        print("  > 设置外设协议为 Modbus RTU 主站 (4098)...")
        ret = self.robot.SetExDevProtocol(4098)
        if ret != 0:
            print(f"  ❌ 设置协议失败，错误码: {ret}")
            return False
        print("  ✅ 协议设置成功。")
        time.sleep(0.5)

        # 2. 配置通讯参数: 115200, 8N1
        # baudRate: 7 -> 115200, dataBit: 8, stopBit: 1, verify: 0 -> None
        print("  > 配置通讯参数 (115200, 8N1)...")
        ret = self.robot.SetAxleCommunicationParam(7, 8, 1, 0, 100, 3, 100)
        if ret != 0:
            print(f"  ❌ 配置通讯参数失败，错误码: {ret}")
            return False
        print("  ✅ 通讯参数设置成功。")
        time.sleep(0.5)
        return True

    def wait_with_delay(self, action_name, delay_seconds):
        """
        通过固定延时等待指令完成。
        :param action_name: 正在执行的动作名称，用于打印信息。
        :param delay_seconds: 固定的等待秒数。
        """
        print(f"  > 正在执行 '{action_name}'，固定等待 {delay_seconds} 秒...")
        time.sleep(delay_seconds)
        print(f"  ✅ 假设 '{action_name}' 已完成。")
        return True

    def initialize_gripper(self):
        """
        初始化夹爪，执行找行程操作。
        """
        print("\n--- 步骤 2: 初始化夹爪 (找行程) ---")
        ret = self._write_gripper_reg(self.REG_INIT, 1)
        if ret == 0:
            # 初始化需要较长时间
            return self.wait_with_delay("初始化", 3.0)
        return False

    def set_position(self, position):
        """
        设置夹爪的开合幅度。
        :param position: 0 (全闭合) 到 100 (全张开)。
        """
        position = max(0, min(100, position))
        print(f"\n--- 设置夹爪位置为 {position}% ---")
        ret = self._write_gripper_reg(self.REG_POSITION, position)
        if ret == 0:
            # 普通移动等待时间可以短一些
            return self.wait_with_delay(f"移动到{position}%", 1.5)
        return False

    def set_force(self, force):
        """
        设置夹爪的力度。
        :param force: 0 到 100。
        """
        force = max(0, min(100, force))
        print(f"设置夹爪力度为 {force}% ---")
        ret = self._write_gripper_reg(self.REG_FORCE, force)
        # 设置力度的指令通常不需要等待完成状态
        if ret == 0:
            print("  ✅ 力度设置指令已发送。")
            return True
        return False

    def run_demo_sequence(self):
        """
        执行一个完整的夹爪控制演示序列。
        """
        print("=== 开始执行乐白夹爪控制演示 ===")
        
        if not self.initialize_gripper():
            print("❌ 夹爪初始化失败，演示中止。")
            return

        time.sleep(1)
        if not self.set_force(50):
            print("⚠️ 设置力度失败。")
        
        time.sleep(1)
        if not self.set_position(100):
            print("❌ 打开夹爪失败。")
            return
            
        time.sleep(2)
        if not self.set_position(20):
            print("❌ 闭合夹爪失败。")
            return

        time.sleep(2)
        if not self.set_position(80):
            print("❌ 再次打开夹爪失败。")
            return
            
        print(" === 夹爪控制演示完成! ===")


def main():
    """主函数"""
    controller = LebaiGripperController()

    try:
        if not controller.connect():
            return

        if not controller.setup_modbus():
            return

        # 执行演示
        controller.run_demo_sequence()

    except KeyboardInterrupt:
        print("🛑 用户中断程序。")
    except Exception as e:
        print(f"❌ 程序发生未知异常: {e}")
    finally:
        controller.disconnect()


if __name__ == "__main__":
    main()
