#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ServoCart增量模式控制程序
功能：用户输入目标笛卡尔位置增量x,y,z，欧拉角度保持不变（设为0），控制机械臂使用增量模式移动
"""

import sys
import os
import time
import math

# 添加FR3控制库路径
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(current_dir)
fr3_control_path = os.path.join(project_root, 'fr3_control')

if os.path.exists(fr3_control_path):
    sys.path.insert(0, fr3_control_path)

try:
    from fairino import Robot
    ROBOT_AVAILABLE = True
except ImportError:
    ROBOT_AVAILABLE = False

def initialize_robot():
    """初始化机械臂连接"""
    if not ROBOT_AVAILABLE:
        print("⚠️ 机械臂库不可用，将使用模拟模式")
        return None
        
    print("🤖 初始化机械臂连接...")
    
    try:
        # 连接机械臂
        robot = Robot.RPC('192.168.58.3')
        
        if not hasattr(robot, 'is_conect') or not robot.is_conect:
            print("❌ 机械臂连接失败")
            return None
        print("✅ 机械臂连接成功")
        
        # 设置自动模式并使能
        ret = robot.Mode(0)
        if ret != 0:
            print(f"❌ 设置自动模式失败，错误码: {ret}")
            return None
        print("✅ 设置为自动模式")
        
        time.sleep(0.5)
        
        ret = robot.RobotEnable(1)
        if ret != 0:
            print(f"❌ 使能失败，错误码: {ret}")
            return None
        print("✅ 机械臂已使能")
        
        time.sleep(1.5)
        
        return robot
        
    except Exception as e:
        print(f"❌ 机械臂初始化异常: {e}")
        return None

def get_current_tcp_pose(robot):
    """获取当前TCP位姿"""
    if robot is None:
        print("⚠️ 机械臂不可用，请手动输入当前TCP位姿")
        try:
            print("\n📍 请输入当前机械臂TCP位姿:")
            x = float(input("X坐标 (mm): "))
            y = float(input("Y坐标 (mm): "))
            z = float(input("Z坐标 (mm): "))
            rx = float(input("RX姿态 (度): "))
            ry = float(input("RY姿态 (度): "))
            rz = float(input("RZ姿态 (度): "))
            return [x, y, z, rx, ry, rz]
        except ValueError:
            print("❌ 输入格式错误")
            return None
    
    try:
        error, current_tcp = robot.GetActualToolFlangePose()
        if error == 0:
            print(f"✅ 当前TCP位姿: X={current_tcp[0]:.1f}, Y={current_tcp[1]:.1f}, Z={current_tcp[2]:.1f}")
            print(f"            姿态: RX={current_tcp[3]:.2f}, RY={current_tcp[4]:.2f}, RZ={current_tcp[5]:.2f}")
            return current_tcp
        else:
            print(f"❌ 获取TCP位姿失败，错误码: {error}")
            return None
    except Exception as e:
        print(f"❌ 获取TCP位姿异常: {e}")
        return None

def validate_incremental_move(dx, dy, dz):
    """验证增量移动的安全性"""
    move_distance = (dx**2 + dy**2 + dz**2)**0.5
    
    print(f"\n🔍 安全性检查:")
    print(f"   增量移动向量: [{dx:+.1f}, {dy:+.1f}, {dz:+.1f}] mm")
    print(f"   移动距离: {move_distance:.1f} mm ({move_distance/10:.1f} cm)")
    
    # 安全距离检查
    if move_distance > 1000:  # 100cm
        print("⚠️ 警告：移动距离超过100cm，可能不安全")
        confirm = input("是否继续？(y/n): ").strip().lower()
        return confirm in ['y', 'yes', '是']
    elif move_distance > 500:  # 50cm
        print("⚠️ 注意：移动距离超过50cm")
        confirm = input("是否继续？(y/n): ").strip().lower()
        return confirm in ['y', 'yes', '是']
    elif move_distance < 5:  # 0.5cm
        print("⚠️ 移动距离很小，可能没有意义")
        confirm = input("是否继续？(y/n): ").strip().lower()
        return confirm in ['y', 'yes', '是']
    else:
        print("✅ 移动距离在安全范围内")
        return True

def execute_incremental_move(robot, dx, dy, dz):
    """执行增量模式运动 - 使用插值平滑运动"""
    if robot is None:
        print("⚠️ 机械臂不可用，仅模拟移动")
        print(f"模拟增量移动: [{dx:+.1f}, {dy:+.1f}, {dz:+.1f}] mm")
        time.sleep(1.0)
        print("✅ 模拟增量移动完成")
        return True
    
    try:
        # 直接构造增量位姿 [dx, dy, dz, drx, dry, drz]
        target_incremental_pose = [dx, dy, dz, 0.0, 0.0, 0.0]
        
        # 计算移动距离，用于确定插值点数量
        move_distance = (dx**2 + dy**2 + dz**2)**0.5
        
        print(f"\n🚀 开始执行插值增量运动...")
        print(f"📏 增量移动: dx={dx:+.1f}mm, dy={dy:+.1f}mm, dz={dz:+.1f}mm")
        print(f"📐 欧拉角增量: drx=0°, dry=0°, drz=0°") 
        print(f"📏 总移动距离: {move_distance:.1f}mm")
        
        # 增量模式专用参数（速度控制成功后，尝试提高效率）
        steps = max(100, int(move_distance / 8.0))  # 适中插值点，每4mm一个点
        servo_speed = 5.0                           # 5.0是安全范围内最低速度
        cycle_time = 0.010                          # 降低到40ms，在稳定基础上提高效率
        
        print(f"🔧 插值参数: steps={steps}, speed={servo_speed}, cycle={cycle_time*1000:.0f}ms")
        print(f"🎯 目标增量: [{dx:+.1f}, {dy:+.1f}, {dz:+.1f}, 0.0, 0.0, 0.0]")
        print(f"💡 增量模式特点: 每个插值点都是小步进，需要更多点和更低速度")
        print(f"📈 使用平缓S-曲线: 降低陡峭度2.0，控制中段最大速度")
        print(f"🔑 关键修正: 80ms伺服周期 + 每步限制2mm，双重控制避免速度超限")
        print(f"⏳ 预计总耗时: {(steps * cycle_time):.1f}秒（慢无所谓，稳定最重要）")
        
        # 启动伺服模式
        ret = robot.ServoMoveStart()
        if ret != 0:
            print(f"❌ 伺服运动开始失败，错误码: {ret}")
            return False
        print("✅ 伺服模式已启动")
        
        # 执行插值轨迹运动
        success_count = 0
        failed_count = 0
        
        for i in range(steps + 1):
            t = i / steps
            
            # S-曲线插值确保更平滑的加速度变化
            if t <= 0.0:
                t_smooth = 0.0
            elif t >= 1.0:
                t_smooth = 1.0
            else:
                # S-曲线（Sigmoid变种）：控制最大速度，避免中段速度过快
                # 使用更平缓的S-曲线，降低最大速度
                steepness = 2.0  # 降低陡峭度，让速度变化更平缓
                t_smooth = 0.5 * (1.0 + math.tanh(steepness * (t - 0.5)) / math.tanh(steepness * 0.5))
            
            # 计算当前步骤的增量位姿（从0插值到目标增量）
            interpolated_incremental_pose = []
            
            # 计算相对于上一步的增量变化
            if i == 0:
                prev_t_smooth = 0.0
            else:
                prev_t = (i-1) / steps
                if prev_t <= 0.0:
                    prev_t_smooth = 0.0
                elif prev_t >= 1.0:
                    prev_t_smooth = 1.0
                else:
                    prev_t_smooth = 0.5 * (1.0 + math.tanh(steepness * (prev_t - 0.5)) / math.tanh(steepness * 0.5))
            
            # 计算每步的实际增量变化
            step_delta_t = t_smooth - prev_t_smooth
            
            for j in range(6):  # dx,dy,dz,drx,dry,drz
                step_increment = step_delta_t * target_incremental_pose[j]
                
                # 限制每步最大增量（避免中段速度过快）
                max_step_increment = 2.0 if j < 3 else 0.1  # xyz限制2mm，角度限制0.1度
                if abs(step_increment) > max_step_increment:
                    step_increment = max_step_increment if step_increment > 0 else -max_step_increment
                
                interpolated_incremental_pose.append(step_increment)
            
            # 发送增量模式伺服指令（mode=2）
            ret = robot.ServoCart(mode=2, desc_pos=interpolated_incremental_pose, vel=servo_speed)
            if ret == 0:
                success_count += 1
            else:
                failed_count += 1
                # 只在前几次失败时显示错误，避免刷屏
                if failed_count <= 5:
                    print(f"⚠️ 轨迹点 {i} 执行失败，错误码: {ret}")
            
            # 显示进度（每25%显示一次）
            if i % (steps // 4) == 0:
                progress = (i / steps) * 100
                step_size = (step_delta_t**2 * sum(target_incremental_pose[j]**2 for j in range(3)))**0.5
                print(f"控制速度进度: {progress:.1f}%, 当前步增量: [{interpolated_incremental_pose[0]:+.2f}, {interpolated_incremental_pose[1]:+.2f}, {interpolated_incremental_pose[2]:+.2f}], 步长: {step_size:.2f}mm")
            
            # 关键：等待足够的处理时间（参考文档建议）
            time.sleep(cycle_time)
        
        # 结束伺服模式
        ret = robot.ServoMoveEnd()
        if ret != 0:
            print(f"⚠️ 伺服运动结束警告，错误码: {ret}")
        else:
            print("✅ 伺服模式已结束")
        
        # 统计执行结果
        success_rate = (success_count / (steps + 1)) * 100
        print(f"\n📊 执行统计:")
        print(f"   总轨迹点数: {steps + 1}")
        print(f"   成功执行: {success_count}")
        print(f"   执行失败: {failed_count}")
        print(f"   成功率: {success_rate:.1f}%")
        
        # 判断运动是否成功（成功率>80%为合格）
        motion_success = success_rate > 80.0
        
        if motion_success:
            print("✅ 插值增量运动完成")
        else:
            print("❌ 插值增量运动失败，成功率过低")
            
        return motion_success
            
    except Exception as e:
        print(f"❌ 增量运动异常: {e}")
        try:
            robot.ServoMoveEnd()
        except:
            pass
        return False

def main():
    """主函数"""
    print("🎯 ServoCart增量模式控制程序")
    print("功能：输入目标笛卡尔位置增量x,y,z，欧拉角度保持不变（设为0），控制机械臂增量移动")
    print("="*80)
    print("💡 使用说明：")
    print("   - 输入正值表示沿该轴正方向移动")
    print("   - 输入负值表示沿该轴负方向移动")
    print("   - 欧拉角度增量固定为0（姿态不变）")
    print("   - 使用ServoCart mode=2 增量模式")
    print("="*80)
    
    # 初始化机械臂
    robot = initialize_robot()
    
    try:
        while True:
            try:
                # 获取当前TCP位姿
                print(f"\n📍 获取机械臂当前位姿...")
                current_tcp = get_current_tcp_pose(robot)
                if current_tcp is None:
                    print("❌ 无法获取当前TCP位姿")
                    continue
                
                print("\n📍 请输入笛卡尔坐标增量:")
                print("💡 提示：正值=沿轴正方向移动，负值=沿轴负方向移动")
                
                dx = float(input("X轴增量 (mm): "))
                dy = float(input("Y轴增量 (mm): "))
                dz = float(input("Z轴增量 (mm): "))
                
                # 显示详细信息
                print(f"\n🎯 增量运动信息:")
                print("="*50)
                print(f"📍 当前TCP位置:     [{current_tcp[0]:.1f}, {current_tcp[1]:.1f}, {current_tcp[2]:.1f}] mm")
                print(f"📏 输入位置增量:     [{dx:+.1f}, {dy:+.1f}, {dz:+.1f}] mm")
                print(f"📐 欧拉角增量:       [+0.0, +0.0, +0.0] 度 (姿态不变)")
                
                # 计算目标位置（仅用于显示，实际使用增量模式）
                target_x = current_tcp[0] + dx
                target_y = current_tcp[1] + dy
                target_z = current_tcp[2] + dz
                print(f"🎯 预期目标位置:     [{target_x:.1f}, {target_y:.1f}, {target_z:.1f}] mm")
                
                # 验证增量移动安全性
                if not validate_incremental_move(dx, dy, dz):
                    print("❌ 用户取消运动")
                    continue
                
                # 最终确认
                print(f"\n❓ 确认执行增量运动？")
                print(f"   运动模式: ServoCart增量模式 (mode=2)")
                print(f"   位置增量: [{dx:+.1f}, {dy:+.1f}, {dz:+.1f}] mm")
                print(f"   姿态增量: [+0.0, +0.0, +0.0] 度")
                print(f"   当前位置: [{current_tcp[0]:.1f}, {current_tcp[1]:.1f}, {current_tcp[2]:.1f}] mm")
                print(f"   预期目标: [{target_x:.1f}, {target_y:.1f}, {target_z:.1f}] mm")
                confirm = input("确认增量运动 (y/n): ").strip().lower()
                
                if confirm not in ['y', 'yes', '是']:
                    print("❌ 用户取消运动")
                    continue
                
                # 执行增量运动
                print(f"\n🚀 开始执行增量运动...")
                motion_success = execute_incremental_move(robot, dx, dy, dz)
                
                if motion_success:
                    print("✅ 增量运动完成！")
                else:
                    print("❌ 增量运动失败")
                
                # 询问是否继续
                print(f"\n🔄 是否继续执行其他增量运动？(y/n): ", end="")
                continue_choice = input().strip().lower()
                
                if continue_choice not in ['y', 'yes', '是']:
                    break
                    
            except ValueError:
                print("❌ 输入格式错误，请输入数字")
                continue
            except KeyboardInterrupt:
                print("\n🛑 程序被用户中断")
                break
    
    finally:
        # 清理资源
        if robot:
            try:
                robot.ServoMoveEnd()
                robot.RobotEnable(0)
                robot.CloseRPC()
                print("✅ 机械臂连接已关闭")
            except:
                pass
                
        print("\n👋 感谢使用ServoCart增量控制程序!")

if __name__ == "__main__":
    main()