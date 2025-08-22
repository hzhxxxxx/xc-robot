#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机械臂运动控制工具
功能：输入目标TCP坐标，记录当前位置，控制机械臂移动到目标位置并返回
"""

import sys
import os
import time
import numpy as np

# 添加FR3控制库路径
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(current_dir)
fr3_control_path = os.path.join(project_root, 'fr3_control')

if os.path.exists(fr3_control_path):
    sys.path.insert(0, fr3_control_path)
    print(f"✓ 已添加fr3_control路径: {fr3_control_path}")
else:
    print(f"✗ 未找到fr3_control文件夹: {fr3_control_path}")

try:
    from fairino import Robot
    print("✅ fairino库导入成功")
    ROBOT_AVAILABLE = True
except ImportError as e:
    print(f"⚠️ fairino库导入失败: {e}")
    ROBOT_AVAILABLE = False

class RobotMotionController:
    def __init__(self):
        self.robot = None
        self.current_tcp_pose = None
        self.initial_tcp_pose = None
        self.target_tcp_pose = None
        
        print("✅ 机械臂运动控制工具初始化完成")
    
    def initialize_robot(self):
        """初始化机械臂连接"""
        if not ROBOT_AVAILABLE:
            print("❌ 机械臂库不可用")
            return False
            
        print("🤖 初始化机械臂连接...")
        
        try:
            # 连接机械臂
            self.robot = Robot.RPC('192.168.58.2')
            
            if not hasattr(self.robot, 'is_conect') or not self.robot.is_conect:
                print("❌ 机械臂连接失败")
                return False
            print("✅ 机械臂连接成功")
            
            # 设置自动模式并使能
            ret = self.robot.Mode(0)
            if ret != 0:
                print(f"❌ 设置自动模式失败，错误码: {ret}")
                return False
            print("✅ 设置为自动模式")
            
            time.sleep(0.5)
            
            ret = self.robot.RobotEnable(1)
            if ret != 0:
                print(f"❌ 使能失败，错误码: {ret}")
                return False
            print("✅ 机械臂已使能")
            
            time.sleep(1.5)
            
            return True
            
        except Exception as e:
            print(f"❌ 机械臂初始化异常: {e}")
            return False
    
    def get_current_tcp_pose(self):
        """获取当前TCP位姿"""
        if not ROBOT_AVAILABLE or self.robot is None:
            print("❌ 机械臂不可用")
            return False
        
        try:
            error, current_tcp = self.robot.GetActualToolFlangePose()
            if error == 0:
                self.current_tcp_pose = current_tcp.copy()
                print(f"✅ 当前TCP位姿: X={current_tcp[0]:.1f}, Y={current_tcp[1]:.1f}, Z={current_tcp[2]:.1f}")
                print(f"            姿态: RX={current_tcp[3]:.2f}, RY={current_tcp[4]:.2f}, RZ={current_tcp[5]:.2f}")
                return True
            else:
                print(f"❌ 获取TCP位姿失败，错误码: {error}")
                return False
        except Exception as e:
            print(f"❌ 获取TCP位姿异常: {e}")
            return False
    
    def get_user_target_input(self):
        """获取用户输入的目标TCP坐标"""
        print("\n" + "="*60)
        print("🎯 机械臂运动控制工具")
        print("="*60)
        
        try:
            print("\n📍 请选择输入方式:")
            print("1. 输入绝对TCP坐标")
            print("2. 输入相对偏移量")
            
            input_mode = input("请选择 (1 或 2): ").strip()
            
            if input_mode == "1":
                return self._get_absolute_coordinates()
            elif input_mode == "2":
                return self._get_relative_offset()
            else:
                print("❌ 无效选择，默认使用相对偏移模式")
                return self._get_relative_offset()
                
        except ValueError:
            print("❌ 输入格式错误，请输入数字")
            return None
        except KeyboardInterrupt:
            print("\n🛑 用户取消操作")
            return None
    
    def _get_absolute_coordinates(self):
        """获取绝对TCP坐标"""
        print("\n📍 请输入目标TCP绝对坐标:")
        x = float(input("X坐标 (mm): "))
        y = float(input("Y坐标 (mm): "))
        z = float(input("Z坐标 (mm): "))
        
        # 姿态保持当前不变，或者用户可以选择
        print("\n🔄 姿态设置:")
        print("1. 保持当前姿态")
        print("2. 手动输入姿态")
        
        attitude_choice = input("请选择 (1 或 2): ").strip()
        
        if attitude_choice == "2":
            rx = float(input("RX (度): "))
            ry = float(input("RY (度): "))
            rz = float(input("RZ (度): "))
        else:
            # 使用当前姿态
            if self.current_tcp_pose is not None:
                rx, ry, rz = self.current_tcp_pose[3], self.current_tcp_pose[4], self.current_tcp_pose[5]
                print(f"✅ 保持当前姿态: RX={rx:.2f}, RY={ry:.2f}, RZ={rz:.2f}")
            else:
                rx, ry, rz = 0.0, 0.0, 0.0
                print("⚠️ 未获取当前姿态，使用默认值")
        
        target_pose = [x, y, z, rx, ry, rz]
        print(f"✅ 目标绝对坐标: [{x:.1f}, {y:.1f}, {z:.1f}, {rx:.2f}, {ry:.2f}, {rz:.2f}]")
        return target_pose
    
    def _get_relative_offset(self):
        """获取相对偏移量"""
        if self.current_tcp_pose is None:
            print("❌ 未获取当前TCP位姿，无法使用相对偏移模式")
            return None
        
        print("\n📍 请输入相对于当前位置的偏移量:")
        dx = float(input("X方向偏移 (mm): "))
        dy = float(input("Y方向偏移 (mm): "))
        dz = float(input("Z方向偏移 (mm): "))
        
        print("\n🔄 姿态偏移 (通常保持为0):")
        drx = float(input("RX偏移 (度) [0]: ") or "0")
        dry = float(input("RY偏移 (度) [0]: ") or "0")
        drz = float(input("RZ偏移 (度) [0]: ") or "0")
        
        # 计算目标位姿
        target_pose = [
            self.current_tcp_pose[0] + dx,
            self.current_tcp_pose[1] + dy,
            self.current_tcp_pose[2] + dz,
            self.current_tcp_pose[3] + drx,
            self.current_tcp_pose[4] + dry,
            self.current_tcp_pose[5] + drz
        ]
        
        print(f"✅ 偏移量: [{dx:+.1f}, {dy:+.1f}, {dz:+.1f}, {drx:+.2f}, {dry:+.2f}, {drz:+.2f}]")
        print(f"✅ 目标坐标: [{target_pose[0]:.1f}, {target_pose[1]:.1f}, {target_pose[2]:.1f}, {target_pose[3]:.2f}, {target_pose[4]:.2f}, {target_pose[5]:.2f}]")
        
        return target_pose
    
    def validate_target_pose(self, target_pose):
        """验证目标位姿的安全性"""
        if self.current_tcp_pose is None:
            print("⚠️ 无法验证安全性，未获取当前位姿")
            return True
        
        # 计算移动距离
        dx = target_pose[0] - self.current_tcp_pose[0]
        dy = target_pose[1] - self.current_tcp_pose[1]
        dz = target_pose[2] - self.current_tcp_pose[2]
        move_distance = (dx**2 + dy**2 + dz**2)**0.5
        
        print(f"\n🔍 安全性检查:")
        print(f"   移动距离: {move_distance:.1f} mm")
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
    
    def move_to_target(self, target_pose):
        """控制机械臂移动到目标位置"""
        if not ROBOT_AVAILABLE or self.robot is None:
            print("⚠️ 机械臂不可用，仅模拟移动")
            print(f"模拟移动到: {target_pose}")
            return True
        
        print(f"\n🚀 开始移动到目标位置...")
        self.target_tcp_pose = target_pose.copy()
        
        try:
            # 计算移动距离以确定合适的运动参数
            current_pos = np.array(self.current_tcp_pose[:3])
            target_pos = np.array(target_pose[:3])
            move_distance = np.linalg.norm(target_pos - current_pos)
            
            print(f"🎯 目标位姿: [{target_pose[0]:.1f}, {target_pose[1]:.1f}, {target_pose[2]:.1f}, {target_pose[3]:.2f}, {target_pose[4]:.2f}, {target_pose[5]:.2f}]")
            print(f"📏 移动距离: {move_distance:.1f} mm")
            
            # 使用平滑伺服运动
            return self._smooth_servo_motion(self.current_tcp_pose, target_pose, move_distance)
            
        except Exception as e:
            print(f"❌ 机械臂移动异常: {e}")
            return False
    
    def _smooth_servo_motion(self, start_pose, target_pose, distance_mm):
        """平滑ServoCart运动（基于参考代码的最佳实践）"""
        
        # 基于参考代码的最佳参数
        steps = max(100, int(distance_mm / 2.0))  # 每2mm一个点
        servo_speed = 5.0                         # 最低安全速度
        cycle_time = 0.020                        # 20ms周期给足处理时间
        
        print(f"🔧 运动参数：steps={steps}, speed={servo_speed}, cycle={cycle_time*1000:.0f}ms")
        
        # 启动伺服模式
        ret = self.robot.ServoMoveStart()
        if ret != 0:
            print(f"❌ 伺服运动开始失败，错误码: {ret}")
            return False
        print("✅ 伺服模式已启动")
        
        # 执行平滑轨迹
        success_count = 0
        for i in range(steps + 1):
            t = i / steps
            
            # 五次多项式插值确保运动平滑（参考代码的方法）
            if t <= 0.0:
                t_smooth = 0.0
            elif t >= 1.0:
                t_smooth = 1.0
            else:
                t_smooth = 6 * t**5 - 15 * t**4 + 10 * t**3
            
            # 计算插值位置
            interpolated_pose = []
            for j in range(6):
                value = start_pose[j] + t_smooth * (target_pose[j] - start_pose[j])
                interpolated_pose.append(value)
            
            # 发送伺服指令
            ret = self.robot.ServoCart(mode=0, desc_pos=interpolated_pose, vel=servo_speed)
            if ret == 0:
                success_count += 1
            elif i % 20 == 0:
                print(f"⚠️ 轨迹点 {i} 执行失败，错误码: {ret}")
            
            # 显示进度
            if i % (steps // 4) == 0:
                progress = (i / steps) * 100
                print(f"进度: {progress:.1f}%")
            
            # 关键：等待足够的处理时间
            time.sleep(cycle_time)
        
        # 结束伺服模式
        ret = self.robot.ServoMoveEnd()
        if ret != 0:
            print(f"⚠️ 伺服运动结束警告，错误码: {ret}")
        else:
            print("✅ 伺服模式已结束")
        
        # 统计结果
        success_rate = success_count / (steps + 1) * 100
        print(f"轨迹执行成功率: {success_rate:.1f}%")
        
        # 验证最终位置
        time.sleep(0.5)
        error, final_tcp = self.robot.GetActualToolFlangePose()
        if error == 0:
            print(f"✅ 最终TCP位置: X={final_tcp[0]:.1f}, Y={final_tcp[1]:.1f}, Z={final_tcp[2]:.1f}")
            
            # 计算位置误差
            position_error = ((final_tcp[0] - target_pose[0])**2 + 
                            (final_tcp[1] - target_pose[1])**2 + 
                            (final_tcp[2] - target_pose[2])**2)**0.5
            
            print(f"📏 位置误差: {position_error:.1f}mm")
            
            if position_error < 5.0:
                print("✅ 运动完成，精度良好！")
                return True
            elif position_error < 20.0:
                print("✅ 运动完成，精度可接受")
                return True
            else:
                print("⚠️ 运动完成，但精度有待改善")
                return True
        
        return success_rate > 80  # 成功率阈值
    
    def return_to_initial_position(self):
        """返回到记录的初始位置"""
        if self.current_tcp_pose is None:
            print("❌ 未记录初始位置")
            return False
        
        print(f"\n🔄 返回初始位置...")
        print(f"初始位置: [{self.current_tcp_pose[0]:.1f}, {self.current_tcp_pose[1]:.1f}, {self.current_tcp_pose[2]:.1f}]")
        
        if not ROBOT_AVAILABLE or self.robot is None:
            print("⚠️ 机械臂不可用，仅模拟返回")
            return True
        
        try:
            # 获取当前位置
            error, current_tcp = self.robot.GetActualToolFlangePose()
            if error != 0:
                print(f"❌ 获取当前位置失败，错误码: {error}")
                return False
            
            # 计算返回距离
            return_distance = ((current_tcp[0] - self.current_tcp_pose[0])**2 + 
                             (current_tcp[1] - self.current_tcp_pose[1])**2 + 
                             (current_tcp[2] - self.current_tcp_pose[2])**2)**0.5
            
            print(f"返回距离: {return_distance:.1f}mm")
            
            # 执行返回运动
            return self._smooth_servo_motion(current_tcp, self.current_tcp_pose, return_distance)
            
        except Exception as e:
            print(f"❌ 返回初始位置异常: {e}")
            return False
    
    def cleanup(self):
        """清理资源"""
        if self.robot:
            try:
                self.robot.ServoMoveEnd()
                self.robot.RobotEnable(0)
                self.robot.CloseRPC()
                print("✅ 机械臂连接已关闭")
            except:
                pass
    
    def run(self):
        """运行主程序"""
        try:
            print("🚀 启动机械臂运动控制工具")
            
            # 初始化机械臂
            if not self.initialize_robot():
                print("❌ 机械臂初始化失败")
                return False
            
            while True:
                print("\n" + "="*60)
                
                # 获取当前TCP位姿（作为初始位置记录）
                if not self.get_current_tcp_pose():
                    print("❌ 无法获取当前TCP位姿")
                    break
                
                # 第一次获取时记录为初始位置
                if self.initial_tcp_pose is None:
                    self.initial_tcp_pose = self.current_tcp_pose.copy()
                    print(f"✅ 记录初始位姿")
                
                # 获取目标位姿输入
                target_pose = self.get_user_target_input()
                if target_pose is None:
                    break
                
                # 验证目标位姿安全性
                if not self.validate_target_pose(target_pose):
                    print("❌ 用户取消移动")
                    continue
                
                # 最终确认
                print(f"\n❓ 确认执行移动？")
                print(f"   当前位置: [{self.current_tcp_pose[0]:.1f}, {self.current_tcp_pose[1]:.1f}, {self.current_tcp_pose[2]:.1f}]")
                print(f"   目标位置: [{target_pose[0]:.1f}, {target_pose[1]:.1f}, {target_pose[2]:.1f}]")
                confirm = input("确认移动 (y/n): ").strip().lower()
                
                if confirm not in ['y', 'yes', '是']:
                    print("❌ 用户取消移动")
                    continue
                
                # 执行移动
                print(f"\n🚀 开始执行移动...")
                move_success = self.move_to_target(target_pose)
                
                if move_success:
                    print("✅ 移动完成！")
                    
                    # 询问是否返回初始位置
                    print(f"\n❓ 是否返回初始位置？(y/n): ", end="")
                    return_choice = input().strip().lower()
                    
                    if return_choice in ['y', 'yes', '是']:
                        print("⏳ 等待3秒...")
                        time.sleep(3.0)
                        
                        return_success = self.return_to_initial_position()
                        if return_success:
                            print("✅ 已返回初始位置")
                        else:
                            print("❌ 返回初始位置失败")
                else:
                    print("❌ 移动失败")
                
                # 询问是否继续
                print(f"\n🔄 是否继续控制机械臂？(y/n): ", end="")
                continue_choice = input().strip().lower()
                
                if continue_choice not in ['y', 'yes', '是']:
                    break
            
            print("\n👋 感谢使用机械臂运动控制工具!")
            return True
                
        except KeyboardInterrupt:
            print("\n🛑 程序被用户中断")
            return False
        except Exception as e:
            print(f"\n❌ 程序异常: {e}")
            import traceback
            traceback.print_exc()
            return False
        finally:
            self.cleanup()

def main():
    """主函数"""
    controller = RobotMotionController()
    controller.run()

if __name__ == "__main__":
    main()