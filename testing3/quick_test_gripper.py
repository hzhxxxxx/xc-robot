#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乐白夹爪快速测试脚本
"""

import time
import sys
from lebai_gripper_modbus_control import LeBaiGripperController

def test_connection():
    """测试连接"""
    print("=== 连接测试 ===")
    gripper = LeBaiGripperController()
    
    if gripper.connect():
        print("✅ 连接成功")
        
        # 读取当前状态
        status = gripper.get_status()
        print(f"当前状态: {status}")
        
        gripper.disconnect()
        return True
    else:
        print("❌ 连接失败")
        return False

def test_basic_control():
    """测试基本控制"""
    print("\n=== 基本控制测试 ===")
    gripper = LeBaiGripperController()
    
    try:
        if not gripper.connect():
            print("❌ 连接失败")
            return False
        
        # 1. 设置参数
        print("1. 设置基本参数...")
        gripper.set_force(50)
        gripper.set_speed(30)
        time.sleep(0.5)
        
        # 2. 张开夹爪
        print("2. 张开夹爪...")
        gripper.set_amplitude(100)
        gripper.wait_for_completion(5)
        
        position = gripper.get_position()
        print(f"   当前位置: {position}%")
        
        time.sleep(2)
        
        # 3. 闭合夹爪
        print("3. 闭合夹爪...")
        gripper.set_amplitude(0)
        gripper.wait_for_completion(5)
        
        position = gripper.get_position()
        print(f"   当前位置: {position}%")
        
        print("✅ 基本控制测试完成")
        return True
        
    except Exception as e:
        print(f"❌ 测试异常: {e}")
        return False
    finally:
        gripper.disconnect()

def test_find_stroke():
    """测试找行程"""
    print("\n=== 找行程测试 ===")
    gripper = LeBaiGripperController()
    
    try:
        if not gripper.connect():
            print("❌ 连接失败")
            return False
        
        # 关闭自动找行程
        print("1. 关闭自动找行程...")
        gripper.close_auto_stroke(1)
        time.sleep(1)
        
        # 执行找行程
        print("2. 执行找行程...")
        gripper.find_stroke()
        
        # 等待完成
        print("3. 等待找行程完成...")
        for i in range(30):
            if gripper.is_stroke_found():
                print("✅ 找行程完成")
                return True
            print(f"   等待中... {i+1}/30")
            time.sleep(1)
        
        print("⚠️ 找行程超时")
        return False
        
    except Exception as e:
        print(f"❌ 找行程测试异常: {e}")
        return False
    finally:
        gripper.disconnect()

def interactive_control():
    """交互式控制"""
    print("\n=== 交互式控制 ===")
    gripper = LeBaiGripperController()
    
    try:
        if not gripper.connect():
            print("❌ 连接失败")
            return
        
        print("夹爪已连接，可以进行交互控制")
        print("命令:")
        print("  o <幅度> - 张开夹爪到指定幅度 (0-100)")
        print("  c <幅度> - 闭合夹爪到指定幅度 (0-100)")
        print("  f <力度> - 设置力度 (0-100)")
        print("  s <速度> - 设置速度 (0-100)")
        print("  status - 查看状态")
        print("  find - 执行找行程")
        print("  quit - 退出")
        
        while True:
            try:
                cmd = input("\n请输入命令: ").strip().lower()
                
                if cmd == 'quit':
                    break
                elif cmd == 'status':
                    status = gripper.get_status()
                    print(f"状态: {status}")
                elif cmd == 'find':
                    print("执行找行程...")
                    gripper.find_stroke()
                    for i in range(10):
                        if gripper.is_stroke_found():
                            print("找行程完成")
                            break
                        time.sleep(1)
                elif cmd.startswith('o '):
                    try:
                        amplitude = int(cmd.split()[1])
                        print(f"张开夹爪到 {amplitude}%")
                        gripper.set_amplitude(amplitude)
                        gripper.wait_for_completion()
                    except:
                        print("格式错误，请使用: o <幅度>")
                elif cmd.startswith('c '):
                    try:
                        amplitude = int(cmd.split()[1])
                        print(f"闭合夹爪到 {amplitude}%")
                        gripper.set_amplitude(amplitude)
                        gripper.wait_for_completion()
                    except:
                        print("格式错误，请使用: c <幅度>")
                elif cmd.startswith('f '):
                    try:
                        force = int(cmd.split()[1])
                        print(f"设置力度到 {force}%")
                        gripper.set_force(force)
                    except:
                        print("格式错误，请使用: f <力度>")
                elif cmd.startswith('s '):
                    try:
                        speed = int(cmd.split()[1])
                        print(f"设置速度到 {speed}%")
                        gripper.set_speed(speed)
                    except:
                        print("格式错误，请使用: s <速度>")
                else:
                    print("未知命令")
                    
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"命令执行错误: {e}")
        
    finally:
        gripper.disconnect()
        print("已断开连接")

def main():
    """主程序"""
    print("乐白夹爪快速测试程序")
    print("确保夹爪已连接到 COM4 端口")
    
    # 菜单选择
    while True:
        print("\n请选择测试项目:")
        print("1. 连接测试")
        print("2. 基本控制测试")
        print("3. 找行程测试")
        print("4. 交互式控制")
        print("5. 完整测试流程")
        print("0. 退出")
        
        try:
            choice = input("请选择 (0-5): ").strip()
            
            if choice == '0':
                break
            elif choice == '1':
                test_connection()
            elif choice == '2':
                test_basic_control()
            elif choice == '3':
                test_find_stroke()
            elif choice == '4':
                interactive_control()
            elif choice == '5':
                # 完整测试流程
                print("\n开始完整测试流程...")
                if test_connection():
                    test_find_stroke()
                    test_basic_control()
                print("完整测试流程结束")
            else:
                print("无效选择")
                
        except KeyboardInterrupt:
            print("\n程序被中断")
            break
        except Exception as e:
            print(f"程序异常: {e}")
    
    print("程序结束")

if __name__ == "__main__":
    main()