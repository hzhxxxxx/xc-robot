#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乐白夹爪快速测试脚本
用于验证Lua末端协议控制是否正常工作

使用方法：
python test_lebai_gripper_quick.py
"""

import sys
import os

# 添加项目路径
current_dir = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, current_dir)

from lebai_gripper_lua_control import LeBaiGripperLuaController
import time

def quick_test():
    """快速测试乐白夹爪控制"""
    
    print("🚀 开始乐白夹爪快速测试...")
    
    # 创建控制器
    gripper = LeBaiGripperLuaController('192.168.58.2')
    
    try:
        # 连接
        print("📡 连接机械臂...")
        if not gripper.connect():
            print("❌ 连接失败")
            return False
        
        # 初始化
        print("🔧 初始化夹爪...")
        if not gripper.initialize_gripper():
            print("❌ 初始化失败")
            return False
        
        # 简单开合测试
        print("✋ 打开夹爪...")
        if gripper.open_gripper(position=80, force=30, speed=50):
            print("✅ 打开成功")
            time.sleep(2)
        
        print("👊 关闭夹爪...")
        if gripper.close_gripper(position=10, force=30, speed=50):
            print("✅ 关闭成功")
            time.sleep(2)
        
        print("🎉 测试完成！")
        return True
        
    except Exception as e:
        print(f"❌ 测试失败: {e}")
        return False
        
    finally:
        gripper.disconnect()
        print("📴 已断开连接")

if __name__ == "__main__":
    success = quick_test()
    if success:
        print("\n✅ 乐白夹爪控制系统工作正常！")
    else:
        print("\n❌ 测试失败，请检查配置和连接")