#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
简化的FR3机械臂连接测试工具
测试 Robot.RPC(ip) 连接
"""

import sys
import os

# 添加FR3 SDK路径
project_root = os.path.dirname(os.path.abspath(__file__))
fr3_control_path = os.path.join(project_root, 'fr3_control')

if os.path.exists(fr3_control_path):
    sys.path.insert(0, fr3_control_path)
    print(f"✅ 已添加FR3 SDK路径")
else:
    print(f"❌ 未找到FR3 SDK路径")
    sys.exit(1)

def test_arm_connection(ip):
    """测试指定IP的机械臂连接"""
    print(f"\n🔗 测试IP: {ip}")
    try:
        from fairino import Robot
        
        # 这就是你要测试的核心代码
        robot = Robot.RPC(ip)
        
        # 检查连接状态
        if hasattr(robot, 'is_conect') and robot.is_conect:
            print(f"✅ {ip} - 机械臂连接成功！")
            
            # 尝试获取基本信息验证连接
            try:
                error, pose = robot.GetActualToolFlangePose()
                if error == 0:
                    print(f"   📍 TCP位置: X={pose[0]:.1f}, Y={pose[1]:.1f}, Z={pose[2]:.1f}")
                    print(f"   🎯 连接状态: 完全正常")
                else:
                    print(f"   ⚠️ 连接成功但API错误码: {error}")
            except Exception as e:
                print(f"   ⚠️ 连接成功但API异常: {str(e)[:50]}")
            finally:
                robot.CloseRPC()
            
            return True
        else:
            print(f"❌ {ip} - Robot.RPC连接失败")
            return False
            
    except ImportError as e:
        print(f"❌ {ip} - fairino库导入失败: {e}")
        return False
    except Exception as e:
        print(f"❌ {ip} - Robot.RPC异常: {e}")
        return False

def main():
    """主函数"""
    print("🤖 简化的FR3机械臂连接测试工具")
    print("=" * 50)
    print("测试 Robot.RPC(ip) 连接状态")
    print()
    
    # 已知机械臂IP
    known_arm = "192.168.58.2"
    
    # 常见的机械臂IP地址
    test_ips = [
        "192.168.58.1",
        "192.168.58.2",  # 已知
        "192.168.58.3", 
        "192.168.58.4",
        "192.168.58.5",
        "192.168.58.10",
        "192.168.58.100"
    ]
    
    print(f"📋 将测试以下IP地址:")
    for i, ip in enumerate(test_ips, 1):
        status = " (已知)" if ip == known_arm else ""
        print(f"   {i}. {ip}{status}")
    
    print(f"\n🚀 开始连接测试...")
    print("=" * 50)
    
    successful_connections = []
    
    # 逐个测试IP
    for ip in test_ips:
        if test_arm_connection(ip):
            successful_connections.append(ip)
    
    # 总结结果
    print(f"\n" + "=" * 50)
    print(f"📊 测试结果总结:")
    print(f"✅ 成功连接的机械臂: {len(successful_connections)}台")
    
    if successful_connections:
        print(f"\n🎯 可用的机械臂IP:")
        for i, ip in enumerate(successful_connections, 1):
            if ip == known_arm:
                print(f"   {i}. {ip} ✨ (第一台机械臂)")
            else:
                print(f"   {i}. {ip} 🆕 (第二台机械臂)")
        
        if len(successful_connections) >= 2:
            print(f"\n💡 双臂控制配置建议:")
            print(f"   第一台机械臂: {successful_connections[0]}")
            print(f"   第二台机械臂: {successful_connections[1]}")
    else:
        print(f"\n❌ 没有发现可连接的机械臂")
        print(f"💡 建议:")
        print(f"   1. 检查机械臂是否开机")
        print(f"   2. 检查网络连接")
        print(f"   3. 确认IP地址配置")
    
    print("=" * 50)

if __name__ == "__main__":
    main()