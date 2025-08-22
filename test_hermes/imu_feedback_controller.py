#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
基于IMU反馈的闭环运动控制器
实时读取IMU数据，进行速度和加速度反馈修正
解决底盘加速度控制不稳定的问题
"""
import asyncio
import httpx
import time
import math
import numpy as np
from datetime import datetime
from typing import Dict, Optional, Tuple, List
from collections import deque


class IMUData:
    """IMU数据结构"""
    def __init__(self, gyro_z: float, acc_x: float, acc_y: float, timestamp: float):
        self.gyro_z = gyro_z          # 角速度 (rad/s)
        self.acc_x = acc_x            # X轴加速度 (m/s²)
        self.acc_y = acc_y            # Y轴加速度 (m/s²)
        self.timestamp = timestamp    # 时间戳


class VelocityEstimator:
    """基于IMU的速度估计器"""
    
    def __init__(self, window_size: int = 10):
        self.window_size = window_size
        self.imu_history = deque(maxlen=window_size)
        self.velocity_x = 0.0
        self.velocity_y = 0.0
        self.last_update_time = None
        
        # 滤波参数
        self.alpha = 0.8  # 低通滤波系数
        
    def add_imu_data(self, imu_data: IMUData):
        """添加IMU数据"""
        self.imu_history.append(imu_data)
        
        # 更新速度估计
        if len(self.imu_history) >= 2:
            self._update_velocity_estimate()
    
    def _update_velocity_estimate(self):
        """更新速度估计"""
        if len(self.imu_history) < 2:
            return
        
        current = self.imu_history[-1]
        previous = self.imu_history[-2]
        
        dt = current.timestamp - previous.timestamp
        if dt <= 0:
            return
        
        # 积分加速度得到速度变化
        dv_x = current.acc_x * dt
        dv_y = current.acc_y * dt
        
        # 低通滤波更新速度
        self.velocity_x = self.alpha * self.velocity_x + (1 - self.alpha) * (self.velocity_x + dv_x)
        self.velocity_y = self.alpha * self.velocity_y + (1 - self.alpha) * (self.velocity_y + dv_y)
    
    def get_linear_velocity(self) -> float:
        """获取线速度大小"""
        return math.sqrt(self.velocity_x**2 + self.velocity_y**2)
    
    def get_velocity_vector(self) -> Tuple[float, float]:
        """获取速度向量"""
        return self.velocity_x, self.velocity_y
    
    def reset(self):
        """重置估计器"""
        self.imu_history.clear()
        self.velocity_x = 0.0
        self.velocity_y = 0.0
        self.last_update_time = None


class PIDController:
    """PID控制器"""
    
    def __init__(self, kp: float, ki: float, kd: float, integral_limit: float = 1.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = integral_limit
        
        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = None
    
    def update(self, error: float, dt: float) -> float:
        """更新PID控制器"""
        if dt <= 0:
            return 0.0
        
        # 比例项
        p_term = self.kp * error
        
        # 积分项
        self.integral += error * dt
        self.integral = max(-self.integral_limit, min(self.integral_limit, self.integral))
        i_term = self.ki * self.integral
        
        # 微分项
        d_term = 0.0
        if self.last_error is not None:
            d_term = self.kd * (error - self.last_error) / dt
        
        self.last_error = error
        
        return p_term + i_term + d_term
    
    def reset(self):
        """重置PID控制器"""
        self.integral = 0.0
        self.last_error = 0.0


class IMUFeedbackController:
    """基于IMU反馈的运动控制器"""
    
    def __init__(self, ip="192.168.31.211", port=1448):
        self.ip = ip
        self.port = port
        self.base_url = f"http://{ip}:{port}"
        self.client = None
        self.connected = False
        
        # IMU采样参数
        self.imu_sampling_rate = 20    # 20Hz IMU采样
        self.imu_dt = 1.0 / self.imu_sampling_rate
        
        # 控制参数
        self.control_frequency = 10    # 10Hz控制频率
        self.control_dt = 1.0 / self.control_frequency
        
        # 速度估计器
        self.velocity_estimator = VelocityEstimator(window_size=15)
        
        # PID控制器
        self.speed_pid = PIDController(kp=2.0, ki=0.5, kd=0.1, integral_limit=0.5)
        self.acceleration_pid = PIDController(kp=1.5, ki=0.3, kd=0.05, integral_limit=0.3)
        
        # 目标参数
        self.target_velocity = 0.0
        self.target_acceleration = 0.0
        
        # 控制状态
        self.current_speed_setting = 0.2
        self.is_moving = False
        self.control_active = False
        
        print(f"[IMU反馈控制器] 初始化: {self.base_url}")
        print(f"[参数] IMU采样: {self.imu_sampling_rate}Hz, 控制频率: {self.control_frequency}Hz")
    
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
    
    async def get_imu_data(self) -> Optional[IMUData]:
        """获取IMU数据"""
        if not self.connected:
            return None
        
        try:
            response = await self.client.get(f"{self.base_url}/api/core/slam/v1/imu")
            if response.status_code == 200:
                imu = response.json()
                return IMUData(
                    gyro_z=imu['gyro']['z'],
                    acc_x=imu['acc']['x'], 
                    acc_y=imu['acc']['y'],
                    timestamp=time.time()
                )
        except Exception as e:
            print(f"[ERROR] 获取IMU数据失败: {e}")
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
            
            success = response.status_code == 200
            if success:
                self.current_speed_setting = speed
            
            return success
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
    
    async def stop_movement(self) -> bool:
        """停止运动"""
        try:
            # 设置低速并停止动作
            await self.set_max_speed(0.05)
            self.is_moving = False
            self.control_active = False
            
            print("[控制] 🛑 停止运动")
            return True
        except Exception as e:
            print(f"[ERROR] 停止运动异常: {e}")
            return False
    
    async def imu_feedback_loop(self):
        """IMU反馈控制循环"""
        print("[IMU反馈] 🔄 启动反馈控制循环")
        
        last_control_time = time.time()
        
        while self.control_active:
            try:
                # 获取IMU数据
                imu_data = await self.get_imu_data()
                if not imu_data:
                    await asyncio.sleep(self.imu_dt)
                    continue
                
                # 更新速度估计
                self.velocity_estimator.add_imu_data(imu_data)
                current_velocity = self.velocity_estimator.get_linear_velocity()
                
                # 控制周期检查
                current_time = time.time()
                if current_time - last_control_time >= self.control_dt:
                    dt = current_time - last_control_time
                    last_control_time = current_time
                    
                    # 速度误差
                    velocity_error = self.target_velocity - current_velocity
                    
                    # PID控制计算速度调整
                    speed_adjustment = self.speed_pid.update(velocity_error, dt)
                    
                    # 更新目标速度设置
                    new_speed = self.current_speed_setting + speed_adjustment
                    new_speed = max(0.1, min(0.7, new_speed))  # 限制范围
                    
                    # 应用速度调整
                    if abs(new_speed - self.current_speed_setting) > 0.02:  # 避免频繁调整
                        await self.set_max_speed(new_speed)
                    
                    # 显示反馈信息
                    print(f"[反馈] 目标:{self.target_velocity:.3f} 实际:{current_velocity:.3f} "
                          f"误差:{velocity_error:.3f} 调整:{speed_adjustment:.3f} "
                          f"新速度:{new_speed:.3f}")
                
                await asyncio.sleep(self.imu_dt)
                
            except Exception as e:
                print(f"[ERROR] 反馈循环异常: {e}")
                await asyncio.sleep(0.1)
        
        print("[IMU反馈] ⏹️ 反馈控制循环结束")
    
    async def controlled_forward_motion(self, target_distance: float, target_velocity: float):
        """
        基于IMU反馈的精确前进控制
        
        参数:
            target_distance: 目标距离 (米)
            target_velocity: 目标速度 (m/s)
        """
        print(f"\n{'='*60}")
        print(f"🎯 IMU反馈精确前进控制")
        print(f"目标距离: {target_distance:.2f}m, 目标速度: {target_velocity:.2f}m/s")
        print(f"{'='*60}")
        
        # 获取起始位姿
        start_pose = await self.get_current_pose()
        if not start_pose:
            print("[ERROR] 无法获取起始位姿")
            return False
        
        start_x, start_y = start_pose['x'], start_pose['y']
        start_time = time.time()
        
        # 设置目标参数
        self.target_velocity = target_velocity
        
        # 重置控制器
        self.velocity_estimator.reset()
        self.speed_pid.reset()
        
        # 启动控制
        self.control_active = True
        self.is_moving = True
        
        # 启动IMU反馈循环
        feedback_task = asyncio.create_task(self.imu_feedback_loop())
        
        try:
            # 初始速度设置
            await self.set_max_speed(target_velocity)
            
            # 控制循环
            while self.is_moving:
                # 获取当前位置
                current_pose = await self.get_current_pose()
                if not current_pose:
                    break
                
                # 计算已移动距离
                distance_moved = math.hypot(
                    current_pose['x'] - start_x,
                    current_pose['y'] - start_y
                )
                
                # 检查是否到达目标
                if distance_moved >= target_distance:
                    print(f"✅ 到达目标距离: {distance_moved:.3f}m")
                    break
                
                # 剩余距离
                remaining_distance = target_distance - distance_moved
                
                # 动态调整目标速度（减速策略）
                if remaining_distance < 0.1:
                    # 接近目标时减速
                    self.target_velocity = max(0.1, target_velocity * (remaining_distance / 0.1))
                else:
                    self.target_velocity = target_velocity
                
                # 执行前进动作
                duration = int(self.control_dt * 1000)  # 转换为毫秒
                await self.execute_move_forward(duration)
                
                # 定期显示状态
                elapsed_time = time.time() - start_time
                if int(elapsed_time * 4) % 2 == 0:  # 每0.5秒显示一次
                    current_vel = self.velocity_estimator.get_linear_velocity()
                    print(f"[{elapsed_time:.1f}s] 已移动:{distance_moved:.3f}m "
                          f"剩余:{remaining_distance:.3f}m 速度:{current_vel:.3f}m/s")
                
                await asyncio.sleep(self.control_dt)
            
            # 停止运动
            await self.stop_movement()
            
            # 计算最终结果
            final_pose = await self.get_current_pose()
            if final_pose:
                total_distance = math.hypot(final_pose['x'] - start_x, final_pose['y'] - start_y)
                total_time = time.time() - start_time
                avg_speed = total_distance / total_time if total_time > 0 else 0
                
                print(f"\n🎯 IMU反馈控制结果:")
                print(f"   实际距离: {total_distance:.3f}m (目标: {target_distance:.2f}m)")
                print(f"   耗时: {total_time:.1f}s")
                print(f"   平均速度: {avg_speed:.3f}m/s")
                print(f"   距离误差: {abs(total_distance - target_distance):.3f}m")
                print(f"   误差率: {abs(total_distance - target_distance)/target_distance*100:.1f}%")
                
                return total_distance
            
        except Exception as e:
            print(f"[ERROR] 控制异常: {e}")
        finally:
            # 确保停止控制
            self.control_active = False
            await self.stop_movement()
            
            # 等待反馈任务结束
            if not feedback_task.done():
                feedback_task.cancel()
                try:
                    await feedback_task
                except asyncio.CancelledError:
                    pass
        
        return 0
    
    async def run_test(self):
        """运行测试"""
        print("🚀 IMU反馈闭环控制测试")
        print("基于实时IMU数据进行速度反馈修正")
        
        if not await self.connect():
            print("❌ 无法连接底盘，测试终止")
            return
        
        try:
            # 获取用户输入
            print(f"\n请输入测试参数:")
            
            distance_input = input("目标距离 (默认0.6米): ").strip()
            target_distance = float(distance_input) if distance_input else 0.6
            
            velocity_input = input("目标速度 (默认0.4m/s): ").strip()
            target_velocity = float(velocity_input) if velocity_input else 0.4
            
            # 执行IMU反馈控制
            result = await self.controlled_forward_motion(target_distance, target_velocity)
            
            if result > 0:
                print(f"\n🎉 IMU反馈控制测试完成！")
            else:
                print(f"\n❌ IMU反馈控制测试失败")
                
        except KeyboardInterrupt:
            print(f"\n⚠️ 用户中断测试")
            await self.stop_movement()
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
    controller = IMUFeedbackController(ip)
    await controller.run_test()


if __name__ == "__main__":
    print("🔄 基于IMU反馈的闭环运动控制器")
    print("实时监控IMU数据，动态修正速度控制")
    
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n程序被用户中断")
    except Exception as e:
        print(f"程序错误: {e}")
        import traceback
        traceback.print_exc()