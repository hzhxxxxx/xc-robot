#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Pure Pursuit路径跟踪控制器
基于MoveByAction时间切片实现精确路径跟踪
使用实测运动模型数据进行运动预测和控制
"""
import asyncio
import httpx
import json
import math
import time
from datetime import datetime
from typing import List, Dict, Tuple, Optional


class MotionModel:
    """运动模型 - 基于实测数据"""
    
    def __init__(self):
        # 基于测试数据的运动参数
        self.forward_speed = 0.12      # m/s - 前进速度
        self.backward_speed = 0.12     # m/s - 后退速度  
        self.theta_efficiency = 2.3    # theta参数实际效率倍数
        self.theta_drift_speed = 0.11  # m/s - theta运动时的位移速度
        
        # 控制参数 - 优化连贯性
        self.time_slice_ms = 200       # 时间切片(ms) - 增加到200ms确保有效移动
        self.control_frequency = 8     # 控制频率(Hz) - 降低到8Hz平衡响应性
    
    def predict_forward_motion(self, duration_ms: int) -> Dict:
        """预测前进运动结果"""
        time_s = duration_ms / 1000.0
        distance = self.forward_speed * time_s
        return {
            'distance': distance,
            'dx': distance,  # 假设沿当前朝向前进
            'dy': 0.0,
            'angle_change': 0.0
        }
    
    def predict_theta_motion(self, theta: float, duration_ms: int) -> Dict:
        """预测角速度运动结果"""
        time_s = duration_ms / 1000.0
        actual_angular_vel = theta * self.theta_efficiency
        angle_change = actual_angular_vel * time_s
        drift_distance = self.theta_drift_speed * time_s
        
        return {
            'distance': drift_distance,
            'angle_change': angle_change,
            'dx': drift_distance * 0.7,  # 估算的位移分量
            'dy': drift_distance * 0.3
        }


class PurePursuitController:
    """Pure Pursuit路径跟踪控制器"""
    
    def __init__(self, ip="192.168.31.211", port=1448):
        self.ip = ip
        self.port = port
        self.base_url = f"http://{ip}:{port}"
        self.client = None
        self.connected = False
        
        # 运动模型
        self.motion_model = MotionModel()
        
        # Pure Pursuit参数 - 参考PythonRobotics优化
        self.base_look_ahead_distance = 0.3  # 基础前瞻距离(m) - Lfc参数
        self.k_lookahead_gain = 0.1          # 前瞻增益k - 参考PythonRobotics
        self.dynamic_lookahead = True        # 启用动态前瞻距离
        self.goal_tolerance = 0.05           # 目标容忍距离(m)
        self.max_iterations = 1000           # 最大迭代次数
        
        # 速度控制参数 - 参考PythonRobotics
        self.target_speed = 0.08             # 目标线速度 (m/s) - 保守设置
        self.speed_kp = 1.0                  # 速度PID比例增益
        self.current_speed = 0.0             # 当前速度估计
        
        # 差分机器人参数 - 适配我们的底盘
        self.wheelbase = 0.3                 # 轮距估计 (m)
        
        # PID控制器参数 - 用于角速度平滑控制
        self.angular_pid_kp = 1.5
        self.angular_pid_ki = 0.1
        self.angular_pid_kd = 0.05
        self.angular_integral = 0.0
        self.angular_last_error = 0.0
        
        print(f"[Pure Pursuit] 初始化控制器: {self.base_url}")
        print(f"[参数] 基础前瞻距离: {self.base_look_ahead_distance}m")
        print(f"[参数] 前瞻增益: {self.k_lookahead_gain}")
        print(f"[参数] 动态前瞻: {'启用' if self.dynamic_lookahead else '禁用'}")
        print(f"[参数] 时间切片: {self.motion_model.time_slice_ms}ms")
        print(f"[参数] 控制频率: {self.motion_model.control_frequency}Hz")
        print(f"[参数] 目标容忍: {self.goal_tolerance}m")
    
    async def connect(self):
        """连接底盘"""
        try:
            self.client = httpx.AsyncClient(timeout=15.0)
            
            # 测试连接
            print("[连接] 正在连接底盘...")
            response = await self.client.get(f"{self.base_url}/api/core/system/v1/capabilities")
            
            if response.status_code == 200:
                print("[SUCCESS] ✅ 底盘连接成功!")
                self.connected = True
                return True
            else:
                print(f"[ERROR] 连接失败，状态码: {response.status_code}")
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
                    'timestamp': datetime.now()
                }
        except Exception as e:
            print(f"[ERROR] 获取位姿失败: {e}")
        return None
    
    async def get_imu_data(self) -> Optional[Dict]:
        """获取IMU数据"""
        if not self.connected:
            return None
        
        try:
            response = await self.client.get(f"{self.base_url}/api/core/slam/v1/imu")
            if response.status_code == 200:
                imu = response.json()
                return {
                    'gyro_z': imu['gyro']['z'],  # 角速度
                    'acc_x': imu['acc']['x'],    # 线加速度X
                    'acc_y': imu['acc']['y'],    # 线加速度Y
                    'timestamp': datetime.now()
                }
        except Exception as e:
            print(f"[ERROR] 获取IMU数据失败: {e}")
        return None
    
    async def get_planned_path(self, target_x: float, target_y: float, timeout: int = 10) -> Optional[List[List[float]]]:
        """获取规划路径"""
        if not self.connected:
            return None
        
        try:
            payload = {
                "target": {
                    "x": target_x,
                    "y": target_y
                },
                "timeout": timeout
            }
            
            print(f"[路径规划] 请求目标: ({target_x:.3f}, {target_y:.3f})")
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/:search_path",
                json=payload
            )
            
            if response.status_code == 200:
                result = response.json()
                path_points = result.get('path_points', [])
                print(f"[SUCCESS] 获取到 {len(path_points)} 个路径点")
                
                # 显示路径点摘要
                if len(path_points) > 0:
                    start_point = path_points[0]
                    end_point = path_points[-1]
                    print(f"[路径] 起点: ({start_point[0]:.3f}, {start_point[1]:.3f})")
                    print(f"[路径] 终点: ({end_point[0]:.3f}, {end_point[1]:.3f})")
                
                # 路径平滑处理
                if len(path_points) > 3:
                    smoothed_path = self.smooth_path(path_points)
                    print(f"[路径] 路径平滑处理完成")
                    return smoothed_path
                
                return path_points
            else:
                print(f"[ERROR] 路径规划失败: {response.status_code}")
                if response.text:
                    print(f"[ERROR] 错误详情: {response.text}")
                return None
                
        except Exception as e:
            print(f"[ERROR] 路径规划异常: {e}")
            return None
    
    def smooth_path(self, path_points: List[List[float]], window_size: int = 3) -> List[List[float]]:
        """路径平滑处理 - 使用移动平均"""
        if len(path_points) <= window_size:
            return path_points
        
        smoothed = []
        half_window = window_size // 2
        
        # 保留起点
        smoothed.append(path_points[0])
        
        # 对中间点进行平滑
        for i in range(half_window, len(path_points) - half_window):
            sum_x = sum(path_points[j][0] for j in range(i - half_window, i + half_window + 1))
            sum_y = sum(path_points[j][1] for j in range(i - half_window, i + half_window + 1))
            avg_x = sum_x / window_size
            avg_y = sum_y / window_size
            smoothed.append([avg_x, avg_y])
        
        # 保留终点
        smoothed.append(path_points[-1])
        
        return smoothed
    
    def calculate_dynamic_lookahead_distance(self, current_speed: float) -> float:
        """计算动态前瞻距离 - 参考PythonRobotics公式"""
        if not self.dynamic_lookahead:
            return self.base_look_ahead_distance
        
        # PythonRobotics公式: Lf = k * v + Lfc
        # 其中k=0.1, Lfc=2.0, 我们按比例调整
        dynamic_distance = self.k_lookahead_gain * current_speed + self.base_look_ahead_distance
        
        # 确保在合理范围内
        return max(0.2, min(1.0, dynamic_distance))  # 0.2-1.0m范围
    
    def calculate_dynamic_duration(self, distance_to_goal: float, current_speed: float = 0.12) -> int:
        """根据到目标距离计算动态duration - 更合理的减速曲线"""
        
        # 参考PythonRobotics，使用更平缓的减速策略
        # 只在很接近目标时才显著减速
        
        if distance_to_goal > 0.3:
            # 距离大于30cm：保持较高速度 - 80%速度
            return int(self.motion_model.time_slice_ms * 0.8)  # 160ms
        elif distance_to_goal > 0.15:
            # 距离15-30cm：适度减速 - 65%速度
            return int(self.motion_model.time_slice_ms * 0.65)  # 130ms
        elif distance_to_goal > 0.08:
            # 距离8-15cm：明显减速 - 45%速度
            return int(self.motion_model.time_slice_ms * 0.45)  # 90ms
        elif distance_to_goal > 0.04:
            # 距离4-8cm：慢速接近 - 25%速度
            return int(self.motion_model.time_slice_ms * 0.25)  # 50ms
        else:
            # 距离小于4cm：微调模式 - 15%速度
            return max(30, int(self.motion_model.time_slice_ms * 0.15))  # 30ms
    
    def predict_overshoot_risk(self, current_pos: Tuple[float, float], target_pos: Tuple[float, float], current_speed: float) -> bool:
        """预测是否有超调风险 - 只在极近距离触发"""
        distance_to_goal = math.hypot(target_pos[0] - current_pos[0], target_pos[1] - current_pos[1])
        
        # 基于当前速度预测下一步位移
        next_displacement = current_speed * (self.motion_model.time_slice_ms / 1000.0)
        
        # 只在很近的距离(<6cm)且下一步可能超调时才触发
        return distance_to_goal < 0.06 and next_displacement > (distance_to_goal * 0.8)
    
    def detect_overshoot(self, current_pos: Tuple[float, float], target_pos: Tuple[float, float], 
                        previous_distance: float) -> bool:
        """检测是否已经超调 - 距离开始增加"""
        current_distance = math.hypot(target_pos[0] - current_pos[0], target_pos[1] - current_pos[1])
        
        # 如果距离开始增加，说明已经超调了
        return current_distance > previous_distance + 0.005  # 0.5cm容忍度
    
    def find_lookahead_point(self, current_pos: Tuple[float, float], path_points: List[List[float]], current_speed: float = 0.1) -> Optional[Tuple[float, float, int]]:
        """寻找前瞻点 - 使用动态前瞻距离"""
        current_x, current_y = current_pos
        
        # 计算动态前瞻距离
        lookahead_distance = self.calculate_dynamic_lookahead_distance(current_speed)
        
        # 寻找距离当前位置最近的路径点作为起点
        min_dist = float('inf')
        closest_idx = 0
        
        for i, point in enumerate(path_points):
            dist = math.hypot(point[0] - current_x, point[1] - current_y)
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
        
        # 从最近点开始向前寻找前瞻点
        for i in range(closest_idx, len(path_points)):
            point = path_points[i]
            dist = math.hypot(point[0] - current_x, point[1] - current_y)
            
            if dist >= lookahead_distance:
                return (point[0], point[1], i)
        
        # 如果没找到足够远的点，返回路径终点
        if len(path_points) > 0:
            end_point = path_points[-1]
            return (end_point[0], end_point[1], len(path_points) - 1)
        
        return None
    
    def angular_pid_control(self, target_angular_vel: float, current_angular_vel: float, dt: float) -> float:
        """PID控制器用于角速度平滑控制"""
        error = target_angular_vel - current_angular_vel
        
        # 积分项
        self.angular_integral += error * dt
        # 限制积分项，防止积分饱和
        self.angular_integral = max(-1.0, min(1.0, self.angular_integral))
        
        # 微分项
        derivative = (error - self.angular_last_error) / dt if dt > 0 else 0
        self.angular_last_error = error
        
        # PID输出
        output = (self.angular_pid_kp * error + 
                 self.angular_pid_ki * self.angular_integral + 
                 self.angular_pid_kd * derivative)
        
        return output
    
    def calculate_control_action(self, current_pose: Dict, lookahead_point: Tuple[float, float], target_point: Tuple[float, float], imu_data: Optional[Dict] = None) -> Optional[Dict]:
        """计算控制动作 (Pure Pursuit核心算法)"""
        current_x = current_pose['x']
        current_y = current_pose['y']
        current_yaw = current_pose['yaw']
        
        lookahead_x, lookahead_y = lookahead_point
        
        # 计算到前瞻点的角度
        target_angle = math.atan2(lookahead_y - current_y, lookahead_x - current_x)
        
        # 计算角度误差
        angle_error = target_angle - current_yaw
        
        # 角度归一化到[-π, π]
        while angle_error > math.pi:
            angle_error -= 2 * math.pi
        while angle_error < -math.pi:
            angle_error += 2 * math.pi
        
        # 决定控制策略 - 更精细的阈值
        angle_threshold = 0.08  # 约4.6度的阈值 - 更严格
        
        if abs(angle_error) > angle_threshold:
            # 需要转向 - 使用PID优化的角速度控制
            
            # Pure Pursuit算法计算期望角速度
            desired_angular_vel = angle_error * 1.5  # 比例控制，降低增益
            
            # 如果有IMU数据，使用PID控制器优化
            if imu_data:
                current_angular_vel = imu_data['gyro_z']
                dt = self.motion_model.time_slice_ms / 1000.0
                
                # PID控制器调整角速度
                pid_output = self.angular_pid_control(desired_angular_vel, current_angular_vel, dt)
                desired_angular_vel = pid_output
            
            # 限制角速度范围 - 更保守的限制
            desired_angular_vel = max(-0.3, min(0.3, desired_angular_vel))
            
            # 考虑theta效率倍数
            commanded_theta = desired_angular_vel / self.motion_model.theta_efficiency
            
            return {
                "action_name": "slamtec.agent.actions.MoveByAction",
                "options": {
                    "theta": commanded_theta,
                    "duration": self.motion_model.time_slice_ms
                },
                "type": "turn",
                "description": f"转向 {math.degrees(angle_error):.1f}° (theta={commanded_theta:.3f})",
                "angle_error": angle_error,
                "commanded_theta": commanded_theta
            }
        else:
            # 前进 - 使用动态duration实现渐进式减速
            distance_to_lookahead = math.hypot(lookahead_x - current_x, lookahead_y - current_y)
            distance_to_goal = math.hypot(target_point[0] - current_x, target_point[1] - current_y)
            
            # 计算动态duration - 考虑惯性和渐进减速
            duration = self.calculate_dynamic_duration(distance_to_goal, self.motion_model.forward_speed)
            
            # 超调风险检测 - 只在极近距离触发
            if self.predict_overshoot_risk((current_x, current_y), target_point, self.motion_model.forward_speed):
                duration = max(25, duration // 2)  # 减半但不少于25ms
            
            return {
                "action_name": "slamtec.agent.actions.MoveByAction", 
                "options": {
                    "direction": 0,  # 前进
                    "duration": duration
                },
                "type": "forward",
                "description": f"前进 {duration}ms (目标距离:{distance_to_goal:.3f}m)",
                "duration": duration,
                "distance_to_lookahead": distance_to_lookahead,
                "distance_to_goal": distance_to_goal,
                "speed_ratio": duration / self.motion_model.time_slice_ms
            }
    
    async def execute_action(self, action: Dict) -> bool:
        """执行控制动作"""
        if not self.connected:
            return False
        
        try:
            # 提取payload
            payload = {
                "action_name": action["action_name"],
                "options": action["options"]
            }
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            if response.status_code == 200:
                return True
            else:
                print(f"[ERROR] 动作执行失败: {response.status_code}")
                return False
                
        except Exception as e:
            print(f"[ERROR] 动作执行异常: {e}")
            return False
    
    async def navigate_to_target(self, target_x: float, target_y: float) -> bool:
        """导航到目标点 (主函数)"""
        print(f"\n{'='*80}")
        print(f"🎯 Pure Pursuit导航开始")
        print(f"目标: ({target_x:.3f}, {target_y:.3f})")
        print(f"{'='*80}")
        
        # 1. 获取规划路径
        path_points = await self.get_planned_path(target_x, target_y)
        if not path_points:
            print("[ERROR] ❌ 无法获取路径，导航终止")
            return False
        
        print(f"[路径] ✅ 获取到 {len(path_points)} 个路径点")
        
        # 2. 开始路径跟踪循环
        iteration = 0
        start_time = time.time()
        last_status_time = start_time
        
        successful_actions = 0
        failed_actions = 0
        
        # 超调检测变量
        previous_distance_to_goal = float('inf')
        consecutive_overshoot_count = 0
        
        try:
            while iteration < self.max_iterations:
                iteration += 1
                loop_start_time = time.time()
                
                # 获取当前位姿和IMU数据
                current_pose = await self.get_current_pose()
                if not current_pose:
                    print(f"[ERROR] 无法获取位姿，导航中断")
                    return False
                
                # 获取IMU数据用于PID控制
                imu_data = await self.get_imu_data()
                
                current_x = current_pose['x']
                current_y = current_pose['y']
                
                # 检查是否到达目标 - 使用更精确的检测
                distance_to_goal = math.hypot(target_x - current_x, target_y - current_y)
                
                # 超调检测 - 如果距离开始增加，立即停止
                if self.detect_overshoot((current_x, current_y), (target_x, target_y), previous_distance_to_goal):
                    consecutive_overshoot_count += 1
                    print(f"⚠️ 检测到超调！连续次数: {consecutive_overshoot_count}")
                    
                    if consecutive_overshoot_count >= 3:  # 连续3次超调，强制停止
                        print(f"🛑 连续超调，强制停止导航")
                        elapsed_time = time.time() - start_time
                        print(f"📍 最终位置: ({current_x:.6f}, {current_y:.6f})")
                        print(f"🎯 目标位置: ({target_x:.6f}, {target_y:.6f})")
                        print(f"📏 目标距离: {distance_to_goal:.6f}m")
                        print(f"🕐 耗时: {elapsed_time:.1f}s")
                        return True  # 虽然有超调，但认为导航完成
                else:
                    consecutive_overshoot_count = 0  # 重置超调计数
                
                previous_distance_to_goal = distance_to_goal
                
                if distance_to_goal < self.goal_tolerance:
                    # 到达目标后，再做一次精确调整
                    final_angle_error = math.atan2(target_y - current_y, target_x - current_x) - current_pose['yaw']
                    while final_angle_error > math.pi:
                        final_angle_error -= 2 * math.pi
                    while final_angle_error < -math.pi:
                        final_angle_error += 2 * math.pi
                    
                    elapsed_time = time.time() - start_time
                    print(f"\n🎉 导航成功！")
                    print(f"📍 最终位置: ({current_x:.6f}, {current_y:.6f})")
                    print(f"🎯 目标位置: ({target_x:.6f}, {target_y:.6f})")
                    print(f"📏 目标距离: {distance_to_goal:.6f}m")
                    print(f"📐 角度误差: {math.degrees(abs(final_angle_error)):.3f}°")
                    print(f"🕐 耗时: {elapsed_time:.1f}s")
                    print(f"🔄 迭代次数: {iteration}")
                    print(f"✅ 成功率: {successful_actions}/{successful_actions+failed_actions} ({successful_actions/(successful_actions+failed_actions)*100:.1f}%)" if (successful_actions+failed_actions) > 0 else "")
                    return True
                
                # 计算当前速度用于动态前瞻距离
                current_speed = self.motion_model.forward_speed  # 简化，使用固定速度
                
                # 寻找前瞻点
                lookahead_result = self.find_lookahead_point((current_x, current_y), path_points, current_speed)
                if not lookahead_result:
                    print(f"[ERROR] 无法找到前瞻点")
                    return False
                
                lookahead_x, lookahead_y, path_idx = lookahead_result
                
                # 计算控制动作 - 传入IMU数据和目标点
                control_action = self.calculate_control_action(current_pose, (lookahead_x, lookahead_y), (target_x, target_y), imu_data)
                if not control_action:
                    print(f"[ERROR] 无法计算控制动作")
                    return False
                
                # 执行动作
                success = await self.execute_action(control_action)
                if success:
                    successful_actions += 1
                else:
                    failed_actions += 1
                
                # 定期显示状态 - 显示更多有用信息
                current_time = time.time()
                if current_time - last_status_time >= 1.5:  # 每1.5秒显示一次，更频繁
                    lookahead_dist = self.calculate_dynamic_lookahead_distance(current_speed)
                    status_msg = f"[{iteration:3d}] 位置:({current_x:.3f},{current_y:.3f}) 距离:{distance_to_goal:.3f}m"
                    
                    if control_action['type'] == 'turn':
                        status_msg += f" 转向:{math.degrees(control_action['angle_error']):.1f}° theta:{control_action['commanded_theta']:.3f}"
                    else:
                        speed_ratio = control_action.get('speed_ratio', 1.0)
                        status_msg += f" 前进:{control_action['duration']}ms 速度:{speed_ratio:.2f}x"
                    
                    status_msg += f" 前瞻:{lookahead_dist:.2f}m"
                    
                    if imu_data:
                        status_msg += f" 角速度:{imu_data['gyro_z']:.3f}"
                    
                    print(status_msg)
                    last_status_time = current_time
                
                # 控制频率 - 调整循环时间确保流畅移动
                elapsed = time.time() - loop_start_time
                target_loop_time = 1.0 / self.motion_model.control_frequency  # 基于控制频率计算
                sleep_time = max(0.01, target_loop_time - elapsed)  # 最小10ms
                
                await asyncio.sleep(sleep_time)
        
        except KeyboardInterrupt:
            print(f"\n⚠️ 用户中断导航")
            return False
        
        # 超过最大迭代次数
        elapsed_time = time.time() - start_time
        final_pose = await self.get_current_pose()
        if final_pose:
            final_distance = math.hypot(target_x - final_pose['x'], target_y - final_pose['y'])
            print(f"\n⚠️ 导航超时")
            print(f"📍 最终位置: ({final_pose['x']:.3f}, {final_pose['y']:.3f})")
            print(f"📏 剩余距离: {final_distance:.3f}m")
            print(f"🕐 耗时: {elapsed_time:.1f}s")
            print(f"🔄 迭代次数: {iteration}")
            
        return False
    
    def get_target_from_user(self) -> Tuple[float, float]:
        """从用户获取目标点输入"""
        print("\n" + "="*60)
        print("🎯 Pure Pursuit路径跟踪系统")
        print("请输入目标点坐标")
        print("="*60)
        
        try:
            while True:
                print("\n输入方式:")
                print("1. 直接输入坐标")
                print("2. 使用JSON格式")
                
                choice = input("请选择 (1/2): ").strip()
                
                if choice == '1':
                    # 直接输入坐标
                    x_str = input("目标X坐标 (米): ").strip()
                    y_str = input("目标Y坐标 (米): ").strip()
                    
                    x = float(x_str)
                    y = float(y_str)
                    
                    print(f"✅ 目标点: ({x:.3f}, {y:.3f})")
                    return (x, y)
                
                elif choice == '2':
                    # JSON格式输入
                    print("请输入JSON格式 (示例: {\"target\": {\"x\": 1.47, \"y\": 0.26}}):")
                    json_str = input("JSON: ").strip()
                    
                    data = json.loads(json_str)
                    x = float(data['target']['x'])
                    y = float(data['target']['y'])
                    
                    print(f"✅ 目标点: ({x:.3f}, {y:.3f})")
                    return (x, y)
                
                else:
                    print("❌ 无效选择，请重新输入")
                    
        except KeyboardInterrupt:
            print("\n\n[INFO] 用户取消输入")
            exit(0)
        except (ValueError, KeyError, json.JSONDecodeError) as e:
            print(f"❌ 输入格式错误: {e}")
            print("请重新输入正确的坐标")
            return self.get_target_from_user()
        except Exception as e:
            print(f"❌ 输入错误: {e}")
            return self.get_target_from_user()
    
    async def run(self):
        """运行Pure Pursuit控制器"""
        print("🚀 Pure Pursuit路径跟踪控制器")
        print("基于MoveByAction时间切片实现精确导航")
        
        # 连接底盘
        if not await self.connect():
            print("[ERROR] 无法连接底盘，程序退出")
            return
        
        try:
            # 获取用户输入的目标点
            target_x, target_y = self.get_target_from_user()
            
            # 执行导航
            success = await self.navigate_to_target(target_x, target_y)
            
            if success:
                print(f"\n🎉 导航任务完成！")
            else:
                print(f"\n❌ 导航任务失败")
        
        except KeyboardInterrupt:
            print(f"\n\n⚠️ 用户中断程序")
        
        finally:
            await self.disconnect()
            print("[INFO] 程序已退出")


async def main():
    """主函数"""
    import sys
    
    # 解析命令行参数
    ip = "192.168.31.211"
    if len(sys.argv) > 1:
        if sys.argv[1].replace('.', '').isdigit():
            ip = sys.argv[1]
    
    # 创建并运行控制器
    controller = PurePursuitController(ip)
    await controller.run()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n[INFO] 程序被用户中断")
    except Exception as e:
        print(f"[ERROR] 程序运行错误: {e}")
        import traceback
        traceback.print_exc()