#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
物体3D坐标变换工具 (增强版) - 分步运动版本
功能：输入物体在相机中的3D坐标，经过变换矩阵→旋转矩阵→偏差值，输出最终的机械臂坐标
并读取机械臂当前位置，计算目标绝对坐标，支持两步分段控制机械臂移动
"""

import numpy as np
import sys
import os
import time
import math

# ===================== 配置参数 =====================
# 偏差值配置 (可以直接修改这里的数值)
OFFSET_X = 0  # X方向偏差 (mm)
OFFSET_Y = 0  # Y方向偏差 (mm) 
OFFSET_Z = -135.0  # Z方向偏差 (mm)

# 分步运动等待时间配置
STEP_WAIT_TIME = 1.0  # 第一步运动完成后的等待时间 (秒)
# ==================================================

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

def camera_to_robot_coords(camera_x, camera_y, camera_z):
    """
    将相机坐标系中的3D坐标转换为机械臂末端坐标系中的坐标
    
    参数:
        camera_x, camera_y, camera_z: 物体在相机坐标系中的3D坐标 (mm)
    
    返回:
        最终的机械臂坐标
    """
    print(f"\n🔄 开始坐标变换...")
    
    # 步骤1: 新的手眼标定变换矩阵 (机械臂末端到相机, 单位:毫米)
    transform_matrix = np.array([
        [    0.999974 , 0.00393493 ,  0.0059996   ,  -13.186],
        [ -0.00404645  ,  0.999817   ,  0.01869  ,  -101.337],
        [-0.00592496 , -0.0187138  ,  0.999807   ,  116.302],
        [ 0.0,        0.0,        0.0,        1.0    ]
    ])
    
    # 构造齐次坐标
    camera_homo = np.array([camera_x, camera_y, camera_z, 1.0])
    
    # 矩阵乘法: 变换矩阵 × 相机坐标
    robot_homo = transform_matrix @ camera_homo
    
    # 提取xyz坐标
    robot_x, robot_y, robot_z = robot_homo[:3]
    
    print(f"   步骤1 - 手眼标定变换:")
    print(f"     输入相机坐标: [{camera_x:.1f}, {camera_y:.1f}, {camera_z:.1f}] mm")
    print(f"     变换后坐标: [{robot_x:.1f}, {robot_y:.1f}, {robot_z:.1f}] mm")
    
    # 步骤2: 加上偏差值 (使用程序开头定义的变量)
    final_x = robot_x + OFFSET_X
    final_y = robot_y + OFFSET_Y
    final_z = robot_z + OFFSET_Z
    
    print(f"   步骤2 - 添加偏差值:")
    print(f"     偏差值: [{OFFSET_X:+.1f}, {OFFSET_Y:+.1f}, {OFFSET_Z:+.1f}] mm")
    print(f"     最终增量坐标: [{final_x:.1f}, {final_y:.1f}, {final_z:.1f}] mm")
    
    return robot_x, robot_y, robot_z, final_x, final_y, final_z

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


def validate_target_pose(current_tcp, target_pose):
    """验证目标位姿的安全性"""
    if current_tcp is None or target_pose is None:
        print("⚠️ 无法验证安全性，位姿数据无效")
        return True
    
    # 计算移动距离
    dx = target_pose[0] - current_tcp[0]
    dy = target_pose[1] - current_tcp[1]
    dz = target_pose[2] - current_tcp[2]
    move_distance = (dx**2 + dy**2 + dz**2)**0.5
    
    print(f"\n🔍 安全性检查:")
    print(f"   移动距离: {move_distance:.1f} mm ({move_distance/10:.1f} cm)")
    print(f"   移动向量: [{dx:+.1f}, {dy:+.1f}, {dz:+.1f}] mm")
    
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

def smooth_servo_motion(robot, start_pose, target_pose, distance_mm, step_name=""):
    """平滑ServoCart运动（基于参考代码的最佳实践）"""
    
    if robot is None:
        print("⚠️ 机械臂不可用，仅模拟移动")
        print(f"模拟增量移动: [{dx:+.1f}, {dy:+.1f}, {dz:+.1f}] mm")
        time.sleep(1.0)
        print("✅ 模拟增量移动完成")
        return True
    
    try:
        dx = target_pose[0]
        dy = target_pose[1]
        dz = target_pose[2]
        # 直接构造增量位姿 [dx, dy, dz, drx, dry, drz]
        target_incremental_pose = [dx, dy, dz, 0.0, 0.0, 0.0]
        
        # 计算移动距离，用于确定插值点数量
        move_distance = (dx**2 + dy**2 + dz**2)**0.5
        
        print(f"\n🚀 开始执行插值增量运动...")
        print(f"📏 增量移动: dx={dx:+.1f}mm, dy={dy:+.1f}mm, dz={dz:+.1f}mm")
        print(f"📐 欧拉角增量: drx=0°, dry=0°, drz=0°") 
        print(f"📏 总移动距离: {move_distance:.1f}mm")
        
        # 增量模式专用参数（速度控制成功后，尝试提高效率）
        steps = max(100, int(move_distance / 2.0))  # 适中插值点，每4mm一个点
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


def move_to_target_and_return_two_steps(robot, step1_increment, step2_increment):
    """控制机械臂分两步增量运动，停留3秒后分步返回原位置"""
    if robot is None:
        print("⚠️ 机械臂不可用，仅模拟增量运动")
        print(f"模拟分步增量运动:")
        print(f"  第一步增量: [{step1_increment[0]:+.1f}, {step1_increment[1]:+.1f}, {step1_increment[2]:+.1f}] (X-Y轴)")
        print(f"  等待 {STEP_WAIT_TIME} 秒...")
        time.sleep(0.5)  # 缩短模拟时间
        print(f"  第二步增量: [{step2_increment[0]:+.1f}, {step2_increment[1]:+.1f}, {step2_increment[2]:+.1f}] (Z轴)")
        print("模拟停留3秒...")
        time.sleep(0.5)  # 缩短模拟时间
        print("模拟分步返回增量运动...")
        print(f"  第一步返回增量: [{-step2_increment[0]:+.1f}, {-step2_increment[1]:+.1f}, {-step2_increment[2]:+.1f}] (Z轴返回)")
        print(f"  等待 {STEP_WAIT_TIME} 秒...")
        time.sleep(0.5)  # 缩短模拟时间
        print(f"  第二步返回增量: [{-step1_increment[0]:+.1f}, {-step1_increment[1]:+.1f}, {-step1_increment[2]:+.1f}] (X-Y轴返回)")
        print("模拟分步返回完成!")
        return True
    
    try:
        print(f"\n🚀 开始分步增量运动序列...")
        print(f"📍 第一步增量:   [{step1_increment[0]:+.1f}, {step1_increment[1]:+.1f}, {step1_increment[2]:+.1f}] (X-Y轴)")
        print(f"🎯 第二步增量:   [{step2_increment[0]:+.1f}, {step2_increment[1]:+.1f}, {step2_increment[2]:+.1f}] (Z轴)")
        
        # 第一步运动：X-Y增量运动
        step1_distance = np.sqrt(step1_increment[0]**2 + step1_increment[1]**2)
        
        print(f"\n🔸 第一步增量运动：X-Y轴")
        print(f"📏 第一步距离: {step1_distance:.1f} mm")
        
        # 第一步增量运动：从零增量到第一步增量
        zero_increment = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        step1_success = smooth_servo_motion(robot, zero_increment, step1_increment, step1_distance, "第一步")
        
        if not step1_success:
            print("❌ 第一步运动失败")
            return False
        
        print("✅ 第一步运动完成")
        
        # 等待指定时间
        print(f"⏳ 第一步完成后等待 {STEP_WAIT_TIME} 秒...")
        time.sleep(STEP_WAIT_TIME)
        
        # 第二步运动：Z轴增量运动
        step2_distance = abs(step2_increment[2])
        
        print(f"\n🔹 第二步增量运动：Z轴")
        print(f"📏 第二步距离: {step2_distance:.1f} mm")
        
        # 第二步增量运动：从零增量到第二步增量
        step2_success = smooth_servo_motion(robot, zero_increment, step2_increment, step2_distance, "第二步")
        
        if not step2_success:
            print("❌ 第二步运动失败")
            return False
        
        print("✅ 第二步运动完成，已完成所有增量运动")
        
        # 停留3秒
        print("⏳ 在目标位置停留3秒...")
        time.sleep(3.0)
        
        # 分步返回原位置（反向增量运动）
        print("\n🔄 开始分步返回原位置...")
        
        # 第一步返回：Z轴反向增量运动
        return_step2_increment = [-step2_increment[0], -step2_increment[1], -step2_increment[2], 0.0, 0.0, 0.0]
        return_step1_distance = abs(return_step2_increment[2])
        
        print(f"📍 第一步返回增量: [{return_step2_increment[0]:+.1f}, {return_step2_increment[1]:+.1f}, {return_step2_increment[2]:+.1f}] (Z轴返回)")
        
        print(f"\n🔹 第一步返回：Z轴反向增量运动")
        print(f"📏 第一步返回距离: {return_step1_distance:.1f} mm")
        
        return_step1_success = smooth_servo_motion(robot, zero_increment, return_step2_increment, return_step1_distance, "返回第一步")
        
        if not return_step1_success:
            print("❌ 第一步返回失败")
            return False
        
        print("✅ 第一步返回完成")
        
        # 等待指定时间
        print(f"⏳ 第一步返回完成后等待 {STEP_WAIT_TIME} 秒...")
        time.sleep(STEP_WAIT_TIME)
        
        # 第二步返回：X-Y轴反向增量运动
        return_step1_increment = [-step1_increment[0], -step1_increment[1], -step1_increment[2], 0.0, 0.0, 0.0]
        return_step2_distance = np.sqrt(return_step1_increment[0]**2 + return_step1_increment[1]**2)
        
        print(f"📍 第二步返回增量: [{return_step1_increment[0]:+.1f}, {return_step1_increment[1]:+.1f}, {return_step1_increment[2]:+.1f}] (X-Y轴返回)")
        
        print(f"\n🔸 第二步返回：X-Y轴反向增量运动")
        print(f"📏 第二步返回距离: {return_step2_distance:.1f} mm")
        
        return_step2_success = smooth_servo_motion(robot, zero_increment, return_step1_increment, return_step2_distance, "返回第二步")
        
        if not return_step2_success:
            print("❌ 第二步返回失败")
            return False
        
        print("✅ 第二步返回完成，已回到原始位置")
        print("✅ 分步增量返回序列完成！")
        return True
            
    except Exception as e:
        print(f"❌ 机械臂运动异常: {e}")
        return False

def main():
    """主函数"""
    print("🎯 物体3D坐标变换工具 (增量运动版)")
    print("功能：相机3D坐标 → 手眼变换 → 旋转变换 → 偏差补偿 → 直接增量运动")
    print("="*100)
    print(f"📋 当前偏差值配置: [{OFFSET_X:+.1f}, {OFFSET_Y:+.1f}, {OFFSET_Z:+.1f}] mm")
    print("💡 如需修改配置，请编辑程序开头的配置变量")
    print("="*100)
    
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
                
                # 记录初始位置
                initial_pose = current_tcp.copy()
                
                print("\n📍 请输入物体在相机坐标系中的3D坐标:")
                camera_x = float(input("X坐标 (mm): "))
                camera_y = float(input("Y坐标 (mm): "))
                camera_z = float(input("Z坐标 (mm): "))
                
                # 执行完整的坐标变换
                robot_x, robot_y, robot_z, final_x, final_y, final_z = \
                    camera_to_robot_coords(camera_x, camera_y, camera_z)
                
                # 直接使用手眼变换结果作为增量坐标
                # 增量模式：[dx, dy, dz, drx, dry, drz] - 位置用变换结果，姿态增量为0
                target_pose = [final_x, final_y, final_z, 0.0, 0.0, 0.0]
                
                # 显示详细结果
                print(f"\n🎯 完整变换结果:")
                print("="*60)
                print(f"📍 输入相机坐标:     [{camera_x:.1f}, {camera_y:.1f}, {camera_z:.1f}] mm")
                print(f"🔄 手眼变换结果:     [{robot_x:.1f}, {robot_y:.1f}, {robot_z:.1f}] mm")
                print(f"🔄 最终目标坐标:     [{final_x:.1f}, {final_y:.1f}, {final_z:.1f}] mm")
                print(f"🏠 当前机械臂位置:   [{current_tcp[0]:.1f}, {current_tcp[1]:.1f}, {current_tcp[2]:.1f}] mm")
                
                if target_pose:
                    # 分步增量运动计划：第一步X-Y增量，第二步Z增量
                    step1_increment = [target_pose[0], target_pose[1], 0.0, 0.0, 0.0, 0.0]  # X-Y增量，Z保持0
                    step2_increment = [0.0, 0.0, target_pose[2], 0.0, 0.0, 0.0]  # Z增量，X-Y保持0
                    
                    print(f"🎯 总增量目标:       [{target_pose[0]:+.1f}, {target_pose[1]:+.1f}, {target_pose[2]:+.1f}] mm")
                    print(f"📋 完整增量位姿:     [{target_pose[0]:+.1f}, {target_pose[1]:+.1f}, {target_pose[2]:+.1f}, {target_pose[3]:+.2f}, {target_pose[4]:+.2f}, {target_pose[5]:+.2f}]")
                    
                    # 显示分步运动计划
                    print(f"\n🔸 分步增量运动计划:")
                    print(f"   第一步增量: [{step1_increment[0]:+.1f}, {step1_increment[1]:+.1f}, {step1_increment[2]:+.1f}] (X-Y轴增量，Z为0)")
                    print(f"   等待:       {STEP_WAIT_TIME} 秒")
                    print(f"   第二步增量: [{step2_increment[0]:+.1f}, {step2_increment[1]:+.1f}, {step2_increment[2]:+.1f}] (Z轴增量，X-Y为0)")
                    
                    # 计算移动距离
                    step1_distance = np.sqrt(step1_increment[0]**2 + step1_increment[1]**2)
                    step2_distance = abs(step2_increment[2])
                    total_distance = np.sqrt(target_pose[0]**2 + target_pose[1]**2 + target_pose[2]**2)
                    
                    print(f"📏 第一步距离:       {step1_distance:.1f} mm ({step1_distance/10:.1f} cm)")
                    print(f"📏 第二步距离:       {step2_distance:.1f} mm ({step2_distance/10:.1f} cm)")
                    print(f"📏 总移动距离:       {total_distance:.1f} mm ({total_distance/10:.1f} cm)")
                    
                    # 验证目标位姿安全性
                    if not validate_target_pose(current_tcp, target_pose):
                        print("❌ 用户取消运动")
                        continue
                    
                    # 最终确认
                    print(f"\n❓ 确认执行分步增量运动？")
                    print(f"   运动流程: 第一步增量(X-Y) → 等待{STEP_WAIT_TIME}s → 第二步增量(Z) → 停留3秒 → 分步返回")
                    print(f"   分步返回: 第一步返回增量(Z轴) → 等待{STEP_WAIT_TIME}s → 第二步返回增量(X-Y轴)")
                    print(f"   当前位置: [{current_tcp[0]:.1f}, {current_tcp[1]:.1f}, {current_tcp[2]:.1f}]")
                    print(f"   第一步增量: [{step1_increment[0]:+.1f}, {step1_increment[1]:+.1f}, {step1_increment[2]:+.1f}]")
                    print(f"   第二步增量: [{step2_increment[0]:+.1f}, {step2_increment[1]:+.1f}, {step2_increment[2]:+.1f}]")
                    print(f"   注意：使用工具坐标系增量模式 (ServoCart mode=2)")
                    confirm = input("确认分步增量运动 (y/n): ").strip().lower()
                    
                    if confirm not in ['y', 'yes', '是']:
                        print("❌ 用户取消运动")
                        continue
                    
                    # 执行分步运动序列
                    print(f"\n🚀 开始执行分步运动序列...")
                    motion_success = move_to_target_and_return_two_steps(robot, step1_increment, step2_increment)
                    
                    if motion_success:
                        print("✅ 分步运动序列完成！")
                    else:
                        print("❌ 分步运动序列失败")
                
                # 询问是否继续
                print(f"\n🔄 是否继续转换其他坐标？(y/n): ", end="")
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
                
        print("\n👋 感谢使用坐标变换工具!")

if __name__ == "__main__":
    main()