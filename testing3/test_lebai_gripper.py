#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乐白夹爪连接测试脚本
用于验证FR3机械臂与乐白夹爪的通信连接

使用方法：
1. 确保夹爪已正确连接到机械臂末端RS485接口
2. 确保夹爪已接通24V电源
3. 运行此脚本进行连接测试

作者：基于FR3机械臂SDK和乐白夹爪通信协议
日期：2025-08-06
"""

import sys
import os
import time

# 添加FR3控制库路径
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = current_dir  # 当前文件在项目根目录
fr3_control_path = os.path.join(project_root, 'fr3_control')

if os.path.exists(fr3_control_path):
    sys.path.insert(0, fr3_control_path)
    print(f"✓ 已添加fr3_control路径: {fr3_control_path}")
else:
    print(f"✗ 未找到fr3_control文件夹: {fr3_control_path}")
    sys.exit(1)

try:
    from fairino import Robot
    print("✅ fairino库导入成功")
except ImportError as e:
    print(f"❌ fairino库导入失败: {e}")
    sys.exit(1)

def test_robot_connection(robot_ip='192.168.58.2'):
    """测试机械臂连接"""
    print("=== 测试机械臂连接 ===")
    try:
        robot = Robot.RPC(robot_ip)
        print(f"✓ 成功连接到机械臂: {robot_ip}")
        return robot
    except Exception as e:
        print(f"✗ 连接机械臂失败: {e}")
        return None

def test_modbus_setup(robot):
    """测试Modbus协议设置"""
    print("\n=== 测试Modbus协议设置 ===")
    
    try:
        # 设置为Modbus主站
        error = robot.SetExDevProtocol(4098)
        if error != 0:
            print(f"✗ 设置Modbus主站失败，错误码: {error}")
            return False
        print("✓ 成功设置机械臂为Modbus主站")
        
        # 验证协议设置
        error, protocol = robot.GetExDevProtocol()
        if error != 0:
            print(f"✗ 获取协议设置失败，错误码: {error}")
            return False
        if protocol != 4098:
            print(f"✗ 协议设置不正确，当前协议: {protocol}")
            return False
        print(f"✓ 协议设置验证成功: {protocol}")
        
        return True
    except Exception as e:
        print(f"✗ Modbus协议设置失败: {e}")
        return False

def test_communication_params(robot):
    """测试通信参数设置"""
    print("\n=== 测试通信参数设置 ===")
    
    try:
        # 设置通信参数（乐白夹爪：115200, 8N1）
        error = robot.SetAxleCommunicationParam(7, 8, 1, 0, 100, 3, 100)
        if error != 0:
            print(f"✗ 设置通信参数失败，错误码: {error}")
            return False
        print("✓ 成功设置通信参数")
        
        # 验证通信参数
        result = robot.GetAxleCommunicationParam()
        if result[0] != 0:
            print(f"✗ 获取通信参数失败，错误码: {result[0]}")
            return False
        
        params = result[1:]
        print(f"✓ 通信参数验证:")
        print(f"  - 波特率代码: {params[0]} (7=115200)")
        print(f"  - 数据位: {params[1]}")
        print(f"  - 停止位: {params[2]}")
        print(f"  - 校验位: {params[3]} (0=无校验)")
        print(f"  - 超时时间: {params[4]}ms")
        print(f"  - 超时次数: {params[5]}")
        print(f"  - 周期间隔: {params[6]}ms")
        
        return True
    except Exception as e:
        print(f"✗ 通信参数设置失败: {e}")
        return False

def test_gripper_write(robot):
    """测试夹爪写入功能"""
    print("\n=== 测试夹爪写入功能 ===")
    
    try:
        # 测试写入找行程指令
        print("测试1: 发送找行程指令...")
        error = robot.AxleSensorRegWrite(1, 0x9C, 0x48, 1, 1, 0, 0)
        if error != 0:
            print(f"✗ 发送找行程指令失败，错误码: {error}")
            return False
        print("✓ 找行程指令发送成功")
        time.sleep(2)
        
        # 测试设置力度
        print("测试2: 设置夹爪力度为30%...")
        error = robot.AxleSensorRegWrite(1, 0x9C, 0x41, 1, 30, 0, 0)
        if error != 0:
            print(f"✗ 设置力度失败，错误码: {error}")
            return False
        print("✓ 力度设置成功")
        time.sleep(0.5)
        
        # 测试设置位置（打开）
        print("测试3: 打开夹爪到80%...")
        error = robot.AxleSensorRegWrite(1, 0x9C, 0x40, 1, 80, 0, 0)
        if error != 0:
            print(f"✗ 设置位置失败，错误码: {error}")
            return False
        print("✓ 夹爪打开指令发送成功")
        time.sleep(2)
        
        # 测试设置位置（关闭）
        print("测试4: 关闭夹爪到20%...")
        error = robot.AxleSensorRegWrite(1, 0x9C, 0x40, 1, 20, 0, 0)
        if error != 0:
            print(f"✗ 设置位置失败，错误码: {error}")
            return False
        print("✓ 夹爪关闭指令发送成功")
        time.sleep(2)
        
        return True
    except Exception as e:
        print(f"✗ 夹爪写入测试失败: {e}")
        return False

def test_gripper_read(robot):
    """测试夹爪读取功能（如果支持）"""
    print("\n=== 测试夹爪读取功能 ===")
    
    # 检查是否有读取函数
    if hasattr(robot, 'AxleSensorRegRead'):
        try:
            print("发现AxleSensorRegRead函数，尝试读取夹爪状态...")
            # 尝试读取当前位置
            result = robot.AxleSensorRegRead(1, 0x9C, 0x45, 1)
            if result[0] == 0:
                position = result[1]
                print(f"✓ 当前夹爪位置: {position}%")
            else:
                print(f"✗ 读取位置失败，错误码: {result[0]}")
            
            # 尝试读取当前力矩
            result = robot.AxleSensorRegRead(1, 0x9C, 0x46, 1)
            if result[0] == 0:
                force = result[1]
                print(f"✓ 当前夹爪力矩: {force}%")
            else:
                print(f"✗ 读取力矩失败，错误码: {result[0]}")
                
            return True
        except Exception as e:
            print(f"✗ 读取功能测试失败: {e}")
            return False
    else:
        print("⚠ 未发现AxleSensorRegRead函数")
        print("⚠ 当前SDK版本可能不支持寄存器读取功能")
        print("⚠ 建议联系法奥意威技术支持获取完整的读取函数")
        return False

def main():
    """主测试函数"""
    print("乐白夹爪连接测试程序")
    print("=" * 50)
    
    # 获取机械臂IP地址
    robot_ip = input("请输入机械臂IP地址 (默认: 192.168.58.2): ").strip()
    if not robot_ip:
        robot_ip = '192.168.58.2'
    
    # 测试步骤
    robot = test_robot_connection(robot_ip)
    if not robot:
        print("\n❌ 测试失败：无法连接到机械臂")
        return
    
    if not test_modbus_setup(robot):
        print("\n❌ 测试失败：Modbus协议设置失败")
        return
    
    if not test_communication_params(robot):
        print("\n❌ 测试失败：通信参数设置失败")
        return
    
    # 询问是否进行夹爪测试
    print("\n" + "=" * 50)
    response = input("是否进行夹爪动作测试？(y/n): ").strip().lower()
    if response in ['y', 'yes', '是']:
        print("\n⚠ 注意：夹爪即将开始动作，请确保安全！")
        input("按回车键继续...")
        
        if test_gripper_write(robot):
            print("\n✓ 夹爪写入功能测试成功")
        else:
            print("\n❌ 夹爪写入功能测试失败")
        
        test_gripper_read(robot)
    
    # 断开连接
    try:
        robot.CloseRPC()
        print("\n✓ 已断开机械臂连接")
    except:
        pass
    
    print("\n" + "=" * 50)
    print("测试完成！")
    
    # 总结
    print("\n=== 测试总结 ===")
    print("如果所有测试都通过，说明：")
    print("1. ✓ 机械臂连接正常")
    print("2. ✓ Modbus协议配置正确")
    print("3. ✓ 通信参数设置正确")
    print("4. ✓ 夹爪控制指令可以发送")
    print("\n您现在可以使用 lebai_gripper_control.py 进行完整的夹爪控制")

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n\n用户中断测试")
    except Exception as e:
        print(f"\n\n测试过程中发生未预期的错误: {e}")
        sys.exit(1)
