#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乐白夹爪简单测试脚本
"""

import time
from lebai_gripper_modbus_control import LebaiGripperController

def test_basic_functions():
    """测试基本功能"""
    print("=== 乐白夹爪基本功能测试 ===")
    
    # 创建控制器
    gripper = LebaiGripperController(port='COM4')
    
    try:
        # 1. 连接测试
        print("1. 连接测试...")
        if not gripper.connect():
            print("❌ 连接失败")
            return False
        print("✅ 连接成功")
        
        # 2. 读取当前状态
        print("\n2. 读取当前状态...")
        status = gripper.get_status()
        if status['position'] is not None:
            print("✅ 状态读取成功")
            print(f"   当前位置: {status['position']}")
            print(f"   当前力矩: {status['torque']}")
            print(f"   指令完成: {status['command_complete']}")
            print(f"   行程状态: {status['stroke_found']}")
        else:
            print("❌ 状态读取失败")
        
        # 3. 关闭自动找行程
        print("\n3. 关闭自动找行程...")
        if gripper.disable_auto_stroke(1):
            print("✅ 关闭自动找行程成功")
        else:
            print("❌ 关闭自动找行程失败")
        
        # 4. 设置力度
        print("\n4. 设置力度为50%...")
        if gripper.set_force(50):
            print("✅ 力度设置成功")
        else:
            print("❌ 力度设置失败")
        
        # 5. 张开夹爪
        print("\n5. 张开夹爪到100%...")
        if gripper.set_position(100):
            print("✅ 位置指令发送成功")
            print("   等待执行完成...")
            if gripper.wait_for_completion(10):
                print("✅ 张开完成")
            else:
                print("⚠️ 张开超时")
        else:
            print("❌ 张开指令失败")
        
        time.sleep(2)
        
        # 6. 关闭夹爪
        print("\n6. 关闭夹爪到0%...")
        if gripper.set_position(0):
            print("✅ 位置指令发送成功")
            print("   等待执行完成...")
            if gripper.wait_for_completion(10):
                print("✅ 关闭完成")
            else:
                print("⚠️ 关闭超时")
        else:
            print("❌ 关闭指令失败")
        
        # 7. 最终状态
        print("\n7. 最终状态...")
        final_status = gripper.get_status()
        if final_status['position'] is not None:
            print(f"   最终位置: {final_status['position']}")
            print(f"   最终力矩: {final_status['torque']}")
        
        print("\n✅ 测试完成")
        return True
        
    except Exception as e:
        print(f"❌ 测试异常: {e}")
        return False
        
    finally:
        gripper.disconnect()

def test_find_stroke():
    """测试找行程功能"""
    print("\n=== 找行程功能测试 ===")
    
    gripper = LebaiGripperController(port='COM4')
    
    try:
        if not gripper.connect():
            print("❌ 连接失败")
            return False
        
        print("1. 关闭自动找行程...")
        gripper.disable_auto_stroke(1)
        time.sleep(0.5)
        
        print("2. 执行找行程指令...")
        if gripper.find_stroke():
            print("✅ 找行程指令发送成功")
            
            print("3. 等待找行程完成...")
            start_time = time.time()
            while time.time() - start_time < 30:
                if gripper.is_stroke_found():
                    print("✅ 找行程完成")
                    return True
                print("   找行程中...")
                time.sleep(1)
            
            print("⚠️ 找行程超时")
            return False
        else:
            print("❌ 找行程指令失败")
            return False
            
    except Exception as e:
        print(f"❌ 找行程测试异常: {e}")
        return False
        
    finally:
        gripper.disconnect()

def test_speed_control():
    """测试速度控制"""
    print("\n=== 速度控制测试 ===")
    
    gripper = LebaiGripperController(port='COM4')
    
    try:
        if not gripper.connect():
            print("❌ 连接失败")
            return False
        
        # 测试不同速度
        speeds = [20, 50, 80]
        
        for speed in speeds:
            print(f"\n测试速度: {speed}%")
            
            # 设置速度
            if gripper.set_speed(speed):
                print(f"✅ 速度设置为 {speed}%")
                
                # 设置力度
                gripper.set_force(50)
                
                # 张开
                print("   张开夹爪...")
                gripper.set_position(100)
                gripper.wait_for_completion()
                
                time.sleep(1)
                
                # 关闭
                print("   关闭夹爪...")
                gripper.set_position(0)
                gripper.wait_for_completion()
                
                time.sleep(1)
            else:
                print(f"❌ 速度设置失败: {speed}%")
        
        print("\n✅ 速度控制测试完成")
        return True
        
    except Exception as e:
        print(f"❌ 速度控制测试异常: {e}")
        return False
        
    finally:
        gripper.disconnect()

def main():
    """主测试程序"""
    print("乐白夹爪 Modbus RTU 测试程序")
    print("请确保夹爪已连接到 COM4 端口")
    input("按回车键开始测试...")
    
    # 基本功能测试
    test_basic_functions()
    
    # 询问是否继续
    response = input("\n是否继续进行找行程测试? (y/n): ")
    if response.lower() == 'y':
        test_find_stroke()
    
    # 询问是否进行速度测试
    response = input("\n是否继续进行速度控制测试? (y/n): ")
    if response.lower() == 'y':
        test_speed_control()
    
    print("\n所有测试完成!")

if __name__ == "__main__":
    main()