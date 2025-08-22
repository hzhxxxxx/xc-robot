#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
增强型梯形加速控制器 + IMU反馈
基于已验证的梯形加速曲线，集成IMU实时反馈修正
使用第4个曲线（梯形加速曲线）作为基础控制逻辑
"""
import asyncio
import httpx
import time
import math
from datetime import datetime
from typing import Dict, Optional, List
from collections import deque


class IMUBuffer:
    """IMU数据缓冲器"""
    
    def __init__(self, buffer_size: int = 5):
        self.buffer_size = buffer_size
        self.acc_x_buffer = deque(maxlen=buffer_size)
        self.acc_y_buffer = deque(maxlen=buffer_size)
        self.gyro_z_buffer = deque(maxlen=buffer_size)
        self.timestamp_buffer = deque(maxlen=buffer_size)
        
        # 速度积分
        self.velocity_x = 0.0
        self.velocity_y = 0.0
        self.last_timestamp = None
    
    def add_imu_data(self, acc_x: float, acc_y: float, gyro_z: float, timestamp: float):
        """添加IMU数据"""
        self.acc_x_buffer.append(acc_x)
        self.acc_y_buffer.append(acc_y) 
        self.gyro_z_buffer.append(gyro_z)
        self.timestamp_buffer.append(timestamp)
        
        # 更新速度估计
        if self.last_timestamp is not None:
            dt = timestamp - self.last_timestamp
            if 0 < dt < 0.2:  # 合理的时间间隔
                # 简单积分估算速度
                self.velocity_x += acc_x * dt
                self.velocity_y += acc_y * dt
        
        self.last_timestamp = timestamp
    
    def get_average_acceleration(self) -> tuple:
        """获取平均加速度"""
        if len(self.acc_x_buffer) == 0:
            return 0.0, 0.0
        
        avg_acc_x = sum(self.acc_x_buffer) / len(self.acc_x_buffer)
        avg_acc_y = sum(self.acc_y_buffer) / len(self.acc_y_buffer)
        return avg_acc_x, avg_acc_y
    
    def get_linear_velocity_estimate(self) -> float:
        """获取线速度估计"""
        return math.sqrt(self.velocity_x**2 + self.velocity_y**2)
    
    def reset_velocity(self):
        """重置速度积分"""
        self.velocity_x = 0.0
        self.velocity_y = 0.0
        self.last_timestamp = None


class EnhancedTrapezoidalController:
    """增强型梯形加速控制器"""
    
    def __init__(self, ip="192.168.31.211", port=1448):
        self.ip = ip
        self.port = port
        self.base_url = f"http://{ip}:{port}"
        self.client = None
        self.connected = False
        
        # IMU反馈系统
        self.imu_buffer = IMUBuffer(buffer_size=8)
        self.imu_enabled = True
        self.feedback_enabled = True
        
        # 反馈控制参数
        self.speed_correction_factor = 0.3  # 速度修正强度
        self.velocity_threshold = 0.05      # 速度阈值，低于此值认为未有效移动
        
        print(f"[增强梯形控制器] 初始化: {self.base_url}")
        print(f"[IMU反馈] 启用IMU反馈修正，修正强度: {self.speed_correction_factor}")
    
    async def connect(self):
        """连接底盘"""
        try:
            self.client = httpx.AsyncClient(timeout=15.0)
            response = await self.client.get(f"{self.base_url}/api/core/system/v1/capabilities")
            
            if response.status_code == 200:
                print("[SUCCESS] ✅ 底盘连接成功")
                self.connected = True
                return True
            else:
                print(f"[ERROR] 连接失败: {response.status_code}")
                return False
        except Exception as e:
            print(f"[ERROR] 连接异常: {e}")
            return False
    
    async def disconnect(self):
        """断开连接"""
        if self.client:
            await self.client.aclose()
            self.connected = False
            print("[SUCCESS] 已断开连接")
    
    async def get_current_pose(self):
        """获取当前位姿"""
        if not self.connected:
            return None
        
        try:
            response = await self.client.get(f"{self.base_url}/api/core/slam/v1/localization/pose")
            if response.status_code == 200:
                pose = response.json()
                return {
                    'x': pose['x'],
                    'y': pose['y'],
                    'yaw': pose['yaw'],
                    'timestamp': time.time()
                }
        except Exception as e:
            print(f"[ERROR] 获取位姿失败: {e}")
        return None
    
    async def get_imu_data(self):
        """获取IMU数据"""
        if not self.connected or not self.imu_enabled:
            return None
        
        try:
            response = await self.client.get(f"{self.base_url}/api/core/slam/v1/imu")
            if response.status_code == 200:
                imu = response.json()
                return {
                    'acc_x': imu['acc']['x'],
                    'acc_y': imu['acc']['y'], 
                    'gyro_z': imu['gyro']['z'],
                    'timestamp': time.time()
                }
        except Exception as e:
            print(f"[WARN] 获取IMU数据失败: {e}")
        return None
    
    async def set_max_speed(self, speed: float) -> bool:
        """设置最大线速度"""
        if not self.connected:
            return False
        
        try:
            speed = max(0.05, min(0.7, speed))
            
            payload = {
                "param": "base.max_moving_speed",
                "value": str(speed)
            }
            
            response = await self.client.put(
                f"{self.base_url}/api/core/system/v1/parameter",
                json=payload
            )
            
            return response.status_code == 200
        except Exception as e:
            print(f"[ERROR] 速度设置异常: {e}")
            return False
    
    async def execute_move_forward(self, duration_ms: int) -> bool:
        """执行前进动作"""
        if not self.connected:
            return False
        
        try:
            payload = {
                "action_name": "slamtec.agent.actions.MoveByAction",
                "options": {
                    "direction": 0,
                    "duration": duration_ms
                }
            }
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            return response.status_code == 200
        except Exception as e:
            print(f"[ERROR] 前进动作异常: {e}")
            return False
    
    def generate_trapezoidal_curve(self, steps: int, speed_min: float, speed_max: float, accel_ratio: float = 0.4):
        """生成梯形加速曲线 (第4个曲线)"""
        speeds = []
        accel_steps = int(steps * accel_ratio)
        decel_steps = accel_steps
        cruise_steps = steps - accel_steps - decel_steps
        
        # 确保至少有1步
        if accel_steps < 1:
            accel_steps = 1
        if decel_steps < 1:
            decel_steps = 1
        if cruise_steps < 0:
            cruise_steps = 0
        
        # 加速阶段
        for i in range(accel_steps):
            progress = i / (accel_steps - 1) if accel_steps > 1 else 1
            speed = speed_min + (speed_max - speed_min) * progress
            speeds.append(speed)
        
        # 匀速阶段
        for i in range(cruise_steps):
            speeds.append(speed_max)
        
        # 减速阶段
        for i in range(decel_steps):
            progress = 1 - (i / (decel_steps - 1)) if decel_steps > 1 else 0
            speed = speed_min + (speed_max - speed_min) * progress
            speeds.append(speed)
        
        return speeds
    
    async def execute_step_with_feedback(self, target_speed: float, duration_ms: int, step_index: int, total_steps: int):
        """执行单步控制，包含IMU反馈修正"""
        
        # 1. 设置目标速度
        actual_speed = target_speed
        
        # 2. 获取IMU反馈（如果启用）
        if self.feedback_enabled:
            imu_data = await self.get_imu_data()
            if imu_data:
                # 添加IMU数据到缓冲器
                self.imu_buffer.add_imu_data(
                    imu_data['acc_x'], imu_data['acc_y'], 
                    imu_data['gyro_z'], imu_data['timestamp']
                )
                
                # 获取速度估计
                estimated_velocity = self.imu_buffer.get_linear_velocity_estimate()
                
                # 速度反馈修正
                if estimated_velocity < self.velocity_threshold and target_speed > 0.2:
                    # 检测到速度过低，增加设定速度
                    speed_boost = (target_speed - estimated_velocity) * self.speed_correction_factor
                    actual_speed = min(0.7, target_speed + speed_boost)
                    
                    print(f"  [反馈修正] 估计速度:{estimated_velocity:.3f} < 阈值:{self.velocity_threshold:.3f}")
                    print(f"  [反馈修正] 目标:{target_speed:.3f} → 修正:{actual_speed:.3f} (+{speed_boost:.3f})")
                
                # 显示IMU状态
                avg_acc_x, avg_acc_y = self.imu_buffer.get_average_acceleration()
                if step_index % 3 == 0:  # 每3步显示一次
                    print(f"  [IMU] 加速度:({avg_acc_x:.3f},{avg_acc_y:.3f}) 估计速度:{estimated_velocity:.3f}")
        
        # 3. 设置速度并执行动作
        await self.set_max_speed(actual_speed)
        await asyncio.sleep(0.02)  # 等待速度设置生效
        
        success = await self.execute_move_forward(duration_ms)
        
        return success, actual_speed
    
    async def enhanced_trapezoidal_motion(self, target_distance: float = 0.6):
        """
        增强型梯形加速运动控制
        集成IMU反馈修正
        """
        print(f"\n{'='*70}")
        print(f"🚀 增强型梯形加速控制 + IMU反馈")
        print(f"目标距离: {target_distance:.1f}米")
        print(f"IMU反馈: {'启用' if self.feedback_enabled else '禁用'}")
        print(f"{'='*70}")
        
        # 梯形加速曲线参数（第4个曲线的优化版本）
        steps = 24               # 增加步数以适应0.6米
        speed_min = 0.25        # 起始速度
        speed_max = 0.65        # 最大速度
        accel_ratio = 0.35      # 加速阶段比例
        duration_ms = 300       # 每步持续时间
        
        # 生成梯形加速曲线
        speeds = self.generate_trapezoidal_curve(steps, speed_min, speed_max, accel_ratio)
        
        print(f"[曲线参数] 步数:{len(speeds)}, 速度:{speed_min:.2f}-{speed_max:.2f}m/s, 每步:{duration_ms}ms")
        print(f"[加速模式] 加速:{int(steps*accel_ratio)}步, 匀速:{steps-2*int(steps*accel_ratio)}步, 减速:{int(steps*accel_ratio)}步")
        
        # 获取起始位姿
        start_pose = await self.get_current_pose()
        if not start_pose:
            print("[ERROR] 无法获取起始位姿")
            return False
        
        start_x, start_y = start_pose['x'], start_pose['y']
        start_time = time.time()
        
        # 重置IMU缓冲器
        self.imu_buffer.reset_velocity()
        
        print(f"[起始位置] ({start_x:.3f}, {start_y:.3f})")
        input("按回车键开始增强型梯形加速控制...")
        
        # 执行梯形加速曲线
        total_corrections = 0
        
        for i, target_speed in enumerate(speeds):
            print(f"\n--- 步骤 {i+1}/{len(speeds)}: 目标速度 {target_speed:.3f}m/s ---")
            
            # 执行单步控制（包含IMU反馈）
            success, actual_speed = await self.execute_step_with_feedback(
                target_speed, duration_ms, i, len(speeds)
            )
            
            if actual_speed != target_speed:
                total_corrections += 1
            
            if not success:
                print(f"[WARN] 步骤 {i+1} 执行失败")
            
            # 获取当前位置状态
            if i % 4 == 0 or i == len(speeds) - 1:
                current_pose = await self.get_current_pose()
                if current_pose:
                    distance_moved = math.hypot(current_pose['x'] - start_x, current_pose['y'] - start_y)
                    print(f"  [位置更新] 已移动: {distance_moved:.3f}m")
            
            await asyncio.sleep(0.03)  # 步骤间隔
        
        # 计算最终结果
        end_time = time.time()
        final_pose = await self.get_current_pose()
        
        if final_pose:
            total_distance = math.hypot(final_pose['x'] - start_x, final_pose['y'] - start_y)
            total_time = end_time - start_time
            avg_speed = total_distance / total_time if total_time > 0 else 0
            
            print(f"\n🎯 增强型梯形加速控制结果:")
            print(f"   实际距离: {total_distance:.3f}m (目标: {target_distance:.1f}m)")
            print(f"   耗时: {total_time:.1f}s")
            print(f"   平均速度: {avg_speed:.3f}m/s") 
            print(f"   距离误差: {abs(total_distance - target_distance):.3f}m")
            print(f"   误差率: {abs(total_distance - target_distance)/target_distance*100:.1f}%")
            print(f"   IMU修正次数: {total_corrections}/{len(speeds)} ({total_corrections/len(speeds)*100:.1f}%)")
            
            # 评估结果
            error_rate = abs(total_distance - target_distance) / target_distance * 100
            if error_rate < 10:
                print(f"   ✅ 控制精度优秀！")
            elif error_rate < 20:
                print(f"   ⚠️ 控制精度良好")
            else:
                print(f"   ❌ 控制精度需要改进")
            
            return total_distance
        
        return 0
    
    async def run_test(self):
        """运行测试"""
        print("🚀 增强型梯形加速控制器 + IMU反馈测试")
        print("基于已验证的梯形加速曲线，集成实时IMU反馈修正")
        
        if not await self.connect():
            print("❌ 无法连接底盘，测试终止")
            return
        
        try:
            # 获取用户输入
            print(f"\n配置测试参数:")
            
            distance_input = input("目标距离 (默认0.6米): ").strip()
            target_distance = float(distance_input) if distance_input else 0.6
            
            feedback_input = input("启用IMU反馈? (y/n, 默认y): ").strip().lower()
            self.feedback_enabled = feedback_input != 'n'
            
            if self.feedback_enabled:
                correction_input = input("修正强度 (0.1-1.0, 默认0.3): ").strip()
                if correction_input:
                    self.speed_correction_factor = max(0.1, min(1.0, float(correction_input)))
            
            print(f"\n📋 测试配置:")
            print(f"   目标距离: {target_distance:.1f}m")
            print(f"   IMU反馈: {'启用' if self.feedback_enabled else '禁用'}")
            if self.feedback_enabled:
                print(f"   修正强度: {self.speed_correction_factor:.1f}")
            
            # 执行增强型梯形控制
            result = await self.enhanced_trapezoidal_motion(target_distance)
            
            if result > 0:
                print(f"\n🎉 增强型控制测试完成！")
            else:
                print(f"\n❌ 增强型控制测试失败")
                
        except KeyboardInterrupt:
            print(f"\n⚠️ 用户中断测试")
        except Exception as e:
            print(f"❌ 测试错误: {e}")
            import traceback
            traceback.print_exc()
        finally:
            await self.disconnect()


async def main():
    """主函数"""
    import sys
    
    # 解析IP参数
    ip = "192.168.31.211"
    if len(sys.argv) > 1:
        if sys.argv[1].replace('.', '').replace(':', '').isdigit():
            ip = sys.argv[1]
    
    # 创建并运行控制器
    controller = EnhancedTrapezoidalController(ip)
    await controller.run_test()


if __name__ == "__main__":
    print("⚡ 增强型梯形加速控制器")
    print("结合已验证的梯形加速曲线与实时IMU反馈修正")
    
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n程序被用户中断")
    except Exception as e:
        print(f"程序错误: {e}")
        import traceback
        traceback.print_exc()