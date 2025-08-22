#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
连续运动控制器
基于动态速度调整 + movebyaction 实现类似参考代码 move() 方法的连续控制
模拟 PythonRobotics 中的连续控制效果
"""
import asyncio
import httpx
import math
import time
import numpy as np
from datetime import datetime
from typing import Dict, Optional, Tuple


class Pose:
    """2D位姿类 - 参考 move_to_pose_robot.py"""
    
    def __init__(self, x: float, y: float, theta: float):
        self.x = x
        self.y = y
        self.theta = theta


class ContinuousMotionController:
    """连续运动控制器 - 模拟标准 move() 方法的连续控制"""
    
    def __init__(self, ip="192.168.31.211", port=1448):
        self.ip = ip
        self.port = port
        self.base_url = f"http://{ip}:{port}"
        self.client = None
        self.connected = False
        
        # 控制参数 - 模拟连续控制
        self.control_frequency = 10       # 10Hz控制频率，类似参考代码的TIME_STEP
        self.dt = 1.0 / self.control_frequency  # 时间步长 (0.1s)
        
        # 速度限制 - 对应底盘API参数
        self.max_linear_speed = 0.3       # 最大线速度 (m/s)
        self.min_linear_speed = 0.05      # 最小线速度 (m/s)  
        self.max_angular_speed = 1.0      # 最大角速度 (rad/s)
        
        # movebyaction 参数
        self.theta_efficiency = 2.3       # theta参数效率倍数
        self.default_duration = 100       # 默认动作时长(ms)
        
        # 位姿估计
        self.pose_estimate = Pose(0, 0, 0)
        self.last_pose_update = None
        
        print(f"[连续控制器] 初始化: {self.base_url}")
        print(f"[参数] 控制频率: {self.control_frequency}Hz, dt: {self.dt}s")
        print(f"[参数] 速度范围: {self.min_linear_speed}-{self.max_linear_speed} m/s")
        print(f"[参数] 角速度范围: {self.max_angular_speed} rad/s")
    
    async def connect(self):
        """连接底盘"""
        try:
            self.client = httpx.AsyncClient(timeout=15.0)
            response = await self.client.get(f"{self.base_url}/api/core/system/v1/capabilities")
            
            if response.status_code == 200:
                print("[SUCCESS] ✅ 底盘连接成功")
                self.connected = True
                # 初始化位姿
                await self.update_pose_estimate()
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
    
    async def get_current_pose(self) -> Optional[Dict]:
        """获取当前真实位姿"""
        if not self.connected:
            return None
        
        try:
            response = await self.client.get(f"{self.base_url}/api/core/slam/v1/localization/pose")
            if response.status_code == 200:
                return response.json()
        except Exception as e:
            print(f"[ERROR] 获取位姿失败: {e}")
        return None
    
    async def update_pose_estimate(self):
        """更新位姿估计"""
        real_pose = await self.get_current_pose()
        if real_pose:
            self.pose_estimate.x = real_pose['x']
            self.pose_estimate.y = real_pose['y']
            self.pose_estimate.theta = real_pose['yaw']
            self.last_pose_update = time.time()
    
    async def set_max_speed(self, speed: float) -> bool:
        """动态设置最大线速度"""
        if not self.connected:
            return False
        
        try:
            # 限制在API允许范围内
            speed = max(self.min_linear_speed, min(self.max_linear_speed, speed))
            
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
            print(f"[ERROR] 设置线速度失败: {e}")
            return False
    
    async def set_max_angular_speed(self, angular_speed: float) -> bool:
        """动态设置最大角速度"""
        if not self.connected:
            return False
        
        try:
            # 限制角速度
            angular_speed = max(0.1, min(self.max_angular_speed, abs(angular_speed)))
            
            payload = {
                "param": "base.max_angular_speed",
                "value": str(angular_speed)
            }
            
            response = await self.client.put(
                f"{self.base_url}/api/core/system/v1/parameter",
                json=payload
            )
            
            return response.status_code == 200
        except Exception as e:
            print(f"[ERROR] 设置角速度失败: {e}")
            return False
    
    async def execute_move_action(self, options: Dict, description: str = "") -> bool:
        """执行movebyaction指令"""
        if not self.connected:
            return False
        
        try:
            payload = {
                "action_name": "slamtec.agent.actions.MoveByAction",
                "options": options
            }
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            success = response.status_code == 200
            if success and description:
                print(f"[执行] {description}")
            
            return success
        except Exception as e:
            print(f"[ERROR] 动作执行异常: {e}")
            return False
    
    def predict_pose_update(self, linear_velocity: float, angular_velocity: float, dt: float):
        """预测位姿更新 - 模拟参考代码的 move() 方法"""
        # 完全参照 move_to_pose_robot.py 的位姿更新公式
        self.pose_estimate.theta = self.pose_estimate.theta + angular_velocity * dt
        self.pose_estimate.x = self.pose_estimate.x + linear_velocity * np.cos(self.pose_estimate.theta) * dt
        self.pose_estimate.y = self.pose_estimate.y + linear_velocity * np.sin(self.pose_estimate.theta) * dt
        
        # 角度归一化
        while self.pose_estimate.theta > math.pi:
            self.pose_estimate.theta -= 2 * math.pi
        while self.pose_estimate.theta < -math.pi:
            self.pose_estimate.theta += 2 * math.pi
    
    async def move(self, linear_velocity: float, angular_velocity: float) -> bool:
        """
        连续控制核心方法 - 模拟参考代码的 move() 方法
        
        参数:
            linear_velocity: 期望线速度 (m/s)
            angular_velocity: 期望角速度 (rad/s)
            
        返回:
            bool: 是否执行成功
        """
        # 限制速度在合理范围内
        linear_velocity = max(-self.max_linear_speed, min(self.max_linear_speed, linear_velocity))
        angular_velocity = max(-self.max_angular_speed, min(self.max_angular_speed, angular_velocity))
        
        # 1. 动态设置底盘最大速度
        speed_set_success = await self.set_max_speed(abs(linear_velocity))
        angular_set_success = await self.set_max_angular_speed(abs(angular_velocity))
        
        if not (speed_set_success and angular_set_success):
            print(f"[WARN] 速度设置失败")
        
        # 2. 计算动作持续时间 (将dt转换为毫秒)
        duration = int(self.dt * 1000)  # 100ms 对应 10Hz 控制频率
        
        # 3. 判断主要动作类型并执行movebyaction
        action_success = False
        
        if abs(angular_velocity) > 0.01:  # 有显著角速度
            if abs(linear_velocity) > 0.01:  # 边转边走
                # 使用theta参数实现转向+移动
                commanded_theta = angular_velocity / self.theta_efficiency
                action_success = await self.execute_move_action(
                    {"theta": commanded_theta, "duration": duration},
                    f"边转边走: θ={commanded_theta:.3f}, v={linear_velocity:.2f}m/s"
                )
            else:  # 纯转向
                commanded_theta = angular_velocity / self.theta_efficiency
                action_success = await self.execute_move_action(
                    {"theta": commanded_theta, "duration": duration},
                    f"纯转向: θ={commanded_theta:.3f}"
                )
        else:  # 无角速度，纯直线运动
            if abs(linear_velocity) > 0.01:
                direction = 0 if linear_velocity > 0 else 1
                action_success = await self.execute_move_action(
                    {"direction": direction, "duration": duration},
                    f"直线运动: v={linear_velocity:.2f}m/s"
                )
            else:
                # 静止状态，无需执行动作
                action_success = True
        
        # 4. 更新位姿估计 (模拟参考代码的位姿更新)
        self.predict_pose_update(linear_velocity, angular_velocity, self.dt)
        
        # 5. 定期同步真实位姿 (每1秒同步一次，避免累积误差)
        if (self.last_pose_update is None or 
            time.time() - self.last_pose_update > 1.0):
            await self.update_pose_estimate()
        
        return action_success
    
    def get_pose_estimate(self) -> Pose:
        """获取当前位姿估计"""
        return self.pose_estimate
    
    def get_position_error(self, target_x: float, target_y: float) -> float:
        """计算到目标的距离误差"""
        return math.hypot(target_x - self.pose_estimate.x, target_y - self.pose_estimate.y)
    
    def get_angle_error(self, target_theta: float) -> float:
        """计算角度误差"""
        error = target_theta - self.pose_estimate.theta
        
        # 角度归一化到[-π, π]
        while error > math.pi:
            error -= 2 * math.pi
        while error < -math.pi:
            error += 2 * math.pi
            
        return error


class SimpleMotionPlanner:
    """简单运动规划器 - 模拟参考代码的路径规划"""
    
    def __init__(self, controller: ContinuousMotionController):
        self.controller = controller
        
        # 控制参数 - 参考 PythonRobotics 标准参数
        self.max_linear_speed = 0.15      # 最大线速度
        self.max_angular_speed = 0.8      # 最大角速度
        self.position_tolerance = 0.05    # 位置容忍度
        self.angle_tolerance = 0.1        # 角度容忍度 (约5.7度)
        
        # PID控制参数
        self.kp_linear = 1.0
        self.kp_angular = 2.0
    
    def calc_control_command(self, target_x: float, target_y: float, target_theta: Optional[float] = None) -> Tuple[float, float]:
        """
        计算控制指令 - 参考 move_to_pose_robot.py 的控制算法
        
        返回:
            (linear_velocity, angular_velocity)
        """
        pose = self.controller.get_pose_estimate()
        
        # 计算位置误差
        dx = target_x - pose.x
        dy = target_y - pose.y
        distance_error = math.hypot(dx, dy)
        
        # 计算角度误差
        if target_theta is not None:
            angle_error = self.controller.get_angle_error(target_theta)
        else:
            # 朝向目标点的角度
            target_angle = math.atan2(dy, dx)
            angle_error = self.controller.get_angle_error(target_angle)
        
        # PID控制计算速度指令
        linear_velocity = self.kp_linear * distance_error
        angular_velocity = self.kp_angular * angle_error
        
        # 限制速度
        linear_velocity = max(-self.max_linear_speed, min(self.max_linear_speed, linear_velocity))
        angular_velocity = max(-self.max_angular_speed, min(self.max_angular_speed, angular_velocity))
        
        return linear_velocity, angular_velocity
    
    async def move_to_pose(self, target_x: float, target_y: float, target_theta: Optional[float] = None, max_iterations: int = 1000) -> bool:
        """
        移动到目标位姿 - 模拟参考代码的导航逻辑
        
        参数:
            target_x: 目标X坐标
            target_y: 目标Y坐标  
            target_theta: 目标角度 (可选)
            max_iterations: 最大迭代次数
            
        返回:
            bool: 是否成功到达
        """
        print(f"\n{'='*60}")
        print(f"🎯 开始移动到目标位姿")
        print(f"目标位置: ({target_x:.3f}, {target_y:.3f})")
        if target_theta is not None:
            print(f"目标角度: {math.degrees(target_theta):.1f}°")
        print(f"{'='*60}")
        
        start_time = time.time()
        iteration = 0
        
        try:
            while iteration < max_iterations:
                iteration += 1
                loop_start = time.time()
                
                # 检查是否到达目标
                distance_error = self.controller.get_position_error(target_x, target_y)
                angle_error = 0
                
                if target_theta is not None:
                    angle_error = abs(self.controller.get_angle_error(target_theta))
                
                # 到达判断
                position_reached = distance_error < self.position_tolerance
                angle_reached = target_theta is None or angle_error < self.angle_tolerance
                
                if position_reached and angle_reached:
                    elapsed = time.time() - start_time
                    pose = self.controller.get_pose_estimate()
                    
                    print(f"\n🎉 成功到达目标！")
                    print(f"📍 最终位置: ({pose.x:.3f}, {pose.y:.3f}, {math.degrees(pose.theta):.1f}°)")
                    print(f"📏 位置误差: {distance_error:.4f}m")
                    if target_theta is not None:
                        print(f"📐 角度误差: {math.degrees(angle_error):.2f}°")
                    print(f"🕐 耗时: {elapsed:.1f}s, 迭代: {iteration}")
                    return True
                
                # 计算控制指令
                linear_vel, angular_vel = self.calc_control_command(target_x, target_y, target_theta)
                
                # 执行连续控制
                success = await self.controller.move(linear_vel, angular_vel)
                
                # 定期显示状态
                if iteration % 10 == 0:
                    pose = self.controller.get_pose_estimate()
                    print(f"[{iteration:3d}] 位置:({pose.x:.3f},{pose.y:.3f},{math.degrees(pose.theta):.1f}°) "
                          f"误差:{distance_error:.3f}m 速度:({linear_vel:.2f},{angular_vel:.2f})")
                
                # 控制频率
                elapsed = time.time() - loop_start
                sleep_time = max(0.01, self.controller.dt - elapsed)
                await asyncio.sleep(sleep_time)
                
        except KeyboardInterrupt:
            print("\n⚠️ 用户中断")
            return False
        
        print(f"\n❌ 超时未到达目标")
        return False


async def test_continuous_controller():
    """测试连续控制器"""
    # 创建控制器
    controller = ContinuousMotionController()
    
    # 连接底盘
    if not await controller.connect():
        print("连接失败，退出测试")
        return
    
    try:
        # 创建规划器
        planner = SimpleMotionPlanner(controller)
        
        # 获取用户输入
        print("\n请输入目标位置:")
        x = float(input("X坐标 (m): "))
        y = float(input("Y坐标 (m): "))
        
        # 可选角度
        angle_input = input("目标角度 (度，直接回车跳过): ").strip()
        target_theta = None
        if angle_input:
            target_theta = math.radians(float(angle_input))
        
        # 执行导航
        success = await planner.move_to_pose(x, y, target_theta)
        
        if success:
            print("🎉 导航测试完成！")
        else:
            print("❌ 导航测试失败")
            
    except KeyboardInterrupt:
        print("\n⚠️ 测试中断")
    except Exception as e:
        print(f"❌ 测试出错: {e}")
    finally:
        await controller.disconnect()


if __name__ == "__main__":
    print("🚀 连续运动控制器测试")
    print("基于动态速度调整 + movebyaction 实现连续控制")
    
    try:
        asyncio.run(test_continuous_controller())
    except KeyboardInterrupt:
        print("\n程序被用户中断")
    except Exception as e:
        print(f"程序错误: {e}")