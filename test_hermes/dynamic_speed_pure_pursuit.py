#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
动态速度Pure Pursuit路径跟踪控制器
基于底盘速度API实现真正的连续控制
参考PythonRobotics的标准Pure Pursuit算法
"""
import asyncio
import httpx
import json
import math
import time
from datetime import datetime
from typing import List, Dict, Tuple, Optional


class DynamicSpeedPurePursuit:
    """动态速度Pure Pursuit控制器"""
    
    def __init__(self, ip="192.168.31.211", port=1448):
        self.ip = ip
        self.port = port
        self.base_url = f"http://{ip}:{port}"
        self.client = None
        self.connected = False
        
        # Pure Pursuit参数 - 参考PythonRobotics标准参数
        self.k_lookahead = 0.1               # 前瞻增益k
        self.Lfc = 0.3                       # 基础前瞻距离Lfc (m)
        self.goal_tolerance = 0.05           # 目标容忍距离(m)
        self.max_iterations = 1000           # 最大迭代次数
        
        # 速度控制参数
        self.max_speed = 0.15                # 最大线速度 (m/s)
        self.min_speed = 0.03                # 最小线速度 (m/s)  
        self.speed_kp = 1.0                  # 速度PID增益
        self.current_speed = 0.0             # 当前速度估计
        
        # 角度控制参数
        self.max_angular_speed = 0.8         # 最大角速度 (rad/s)
        self.theta_efficiency = 2.3          # theta参数效率倍数
        
        # 控制频率
        self.control_frequency = 10          # 10Hz控制频率
        self.dt = 1.0 / self.control_frequency
        
        print(f"[Dynamic Pure Pursuit] 初始化控制器: {self.base_url}")
        print(f"[参数] 前瞻增益k: {self.k_lookahead}")
        print(f"[参数] 基础前瞻距离Lfc: {self.Lfc}m") 
        print(f"[参数] 最大速度: {self.max_speed}m/s")
        print(f"[参数] 控制频率: {self.control_frequency}Hz")
    
    async def connect(self):
        """连接底盘"""
        try:
            self.client = httpx.AsyncClient(timeout=15.0)
            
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
                return path_points
            else:
                print(f"[ERROR] 路径规划失败: {response.status_code}")
                return None
                
        except Exception as e:
            print(f"[ERROR] 路径规划异常: {e}")
            return None
    
    async def set_max_speed(self, speed: float) -> bool:
        """设置底盘最大线速度"""
        if not self.connected:
            return False
        
        try:
            # 限制速度范围 0.05-0.7 m/s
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
            print(f"[ERROR] 设置速度异常: {e}")
            return False
    
    async def set_max_angular_speed(self, angular_speed: float) -> bool:
        """设置底盘最大角速度"""
        if not self.connected:
            return False
        
        try:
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
            print(f"[ERROR] 设置角速度异常: {e}")
            return False
    
    async def execute_motion_command(self, linear_vel: float, angular_vel: float, duration: int = 100) -> bool:
        """执行运动指令 - 同时控制线速度和角速度"""
        if not self.connected:
            return False
        
        try:
            # 设置线速度 - 通过动态调整最大速度实现
            speed_success = await self.set_max_speed(abs(linear_vel))
            
            # 构造MoveByAction指令
            if abs(angular_vel) < 0.01:  # 直行
                if linear_vel > 0:
                    options = {"direction": 0, "duration": duration}  # 前进
                else:
                    options = {"direction": 1, "duration": duration}  # 后退
            else:  # 边走边转
                # 计算theta值，考虑效率倍数
                commanded_theta = angular_vel / self.theta_efficiency
                options = {"theta": commanded_theta, "duration": duration}
            
            payload = {
                "action_name": "slamtec.agent.actions.MoveByAction",
                "options": options
            }
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            return response.status_code == 200 and speed_success
            
        except Exception as e:
            print(f"[ERROR] 运动指令执行异常: {e}")
            return False
    
    def calculate_lookahead_distance(self, current_speed: float) -> float:
        """计算动态前瞻距离 - 标准Pure Pursuit公式"""
        # Lf = k * v + Lfc (PythonRobotics标准公式)
        lookahead_distance = self.k_lookahead * current_speed + self.Lfc
        return max(0.1, min(1.0, lookahead_distance))
    
    def find_lookahead_point(self, current_pos: Tuple[float, float], path_points: List[List[float]], 
                           current_speed: float) -> Optional[Tuple[float, float, int]]:
        """寻找前瞻点"""
        current_x, current_y = current_pos
        
        # 计算前瞻距离
        lookahead_distance = self.calculate_lookahead_distance(current_speed)
        
        # 寻找距离当前位置最近的路径点
        min_dist = float('inf')
        closest_idx = 0
        
        for i, point in enumerate(path_points):
            dist = math.hypot(point[0] - current_x, point[1] - current_y)
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
        
        # 从最近点开始寻找前瞻点
        for i in range(closest_idx, len(path_points)):
            point = path_points[i]
            dist = math.hypot(point[0] - current_x, point[1] - current_y)
            
            if dist >= lookahead_distance:
                return (point[0], point[1], i)
        
        # 没找到足够远的点，返回终点
        if len(path_points) > 0:
            end_point = path_points[-1]
            return (end_point[0], end_point[1], len(path_points) - 1)
        
        return None
    
    def calculate_pure_pursuit_control(self, current_pose: Dict, lookahead_point: Tuple[float, float], 
                                     target_point: Tuple[float, float]) -> Tuple[float, float]:
        """计算Pure Pursuit控制指令 - 标准算法"""
        current_x = current_pose['x']
        current_y = current_pose['y']
        current_yaw = current_pose['yaw']
        
        lookahead_x, lookahead_y = lookahead_point
        target_x, target_y = target_point
        
        # 计算到目标的距离，用于速度控制
        distance_to_goal = math.hypot(target_x - current_x, target_y - current_y)
        
        # 速度控制 - 基于距离的PID控制
        if distance_to_goal > 0.3:
            target_speed = self.max_speed  # 远距离保持最大速度
        elif distance_to_goal > 0.15:
            target_speed = self.max_speed * 0.7  # 中距离减速
        elif distance_to_goal > 0.08:
            target_speed = self.max_speed * 0.4  # 近距离大幅减速
        else:
            target_speed = self.min_speed  # 极近距离最小速度
        
        # Pure Pursuit转向控制
        alpha = math.atan2(lookahead_y - current_y, lookahead_x - current_x) - current_yaw
        
        # 角度归一化
        while alpha > math.pi:
            alpha -= 2 * math.pi
        while alpha < -math.pi:
            alpha += 2 * math.pi
        
        # 计算前瞻距离
        Lf = math.hypot(lookahead_x - current_x, lookahead_y - current_y)
        
        # Pure Pursuit公式计算角速度 (适用于差分机器人)
        if Lf < 0.01:  # 避免除零
            angular_velocity = 0.0
        else:
            # 简化的差分机器人Pure Pursuit公式
            angular_velocity = (2.0 * target_speed * math.sin(alpha)) / Lf
        
        # 限制角速度
        angular_velocity = max(-self.max_angular_speed, min(self.max_angular_speed, angular_velocity))
        
        return target_speed, angular_velocity
    
    async def navigate_to_target(self, target_x: float, target_y: float, target_yaw: Optional[float] = None) -> bool:
        """导航到目标点 - 主函数"""
        print(f"\n{'='*80}")
        print(f"🚀 Dynamic Speed Pure Pursuit导航开始")
        print(f"目标位置: ({target_x:.3f}, {target_y:.3f})")
        if target_yaw is not None:
            print(f"目标角度: {math.degrees(target_yaw):.1f}°")
        print(f"{'='*80}")
        
        # 1. 获取规划路径
        path_points = await self.get_planned_path(target_x, target_y)
        if not path_points:
            print("[ERROR] ❌ 无法获取路径，导航终止")
            return False
        
        print(f"[路径] ✅ 获取到 {len(path_points)} 个路径点")
        
        # 2. 初始化控制循环
        iteration = 0
        start_time = time.time()
        last_status_time = start_time
        
        # 设置初始最大角速度
        await self.set_max_angular_speed(self.max_angular_speed)
        
        try:
            while iteration < self.max_iterations:
                iteration += 1
                loop_start_time = time.time()
                
                # 获取当前位姿
                current_pose = await self.get_current_pose()
                if not current_pose:
                    print(f"[ERROR] 无法获取位姿")
                    return False
                
                current_x = current_pose['x']
                current_y = current_pose['y']
                
                # 检查是否到达目标
                distance_to_goal = math.hypot(target_x - current_x, target_y - current_y)
                if distance_to_goal < self.goal_tolerance:
                    elapsed_time = time.time() - start_time
                    print(f"\n🎉 位置导航成功！")
                    print(f"📍 最终位置: ({current_x:.6f}, {current_y:.6f})")
                    print(f"🎯 目标位置: ({target_x:.6f}, {target_y:.6f})")
                    print(f"📏 目标距离: {distance_to_goal:.6f}m")
                    print(f"🕐 耗时: {elapsed_time:.1f}s")
                    print(f"🔄 迭代次数: {iteration}")
                    
                    # 停止机器人
                    await self.set_max_speed(0.05)
                    
                    # 角度调整（如果需要）
                    if target_yaw is not None:
                        print(f"\n🔄 开始角度调整...")
                        angle_success = await self.rotate_to_target_angle(target_yaw)
                        if angle_success:
                            print(f"✅ 角度调整成功！")
                        else:
                            print(f"⚠️ 角度调整失败")
                    
                    return True
                
                # 更新当前速度估计
                self.current_speed = self.max_speed * 0.8  # 估算当前速度
                
                # 寻找前瞻点
                lookahead_result = self.find_lookahead_point(
                    (current_x, current_y), path_points, self.current_speed
                )
                if not lookahead_result:
                    print(f"[ERROR] 无法找到前瞻点")
                    return False
                
                lookahead_x, lookahead_y, path_idx = lookahead_result
                
                # 计算Pure Pursuit控制指令
                linear_vel, angular_vel = self.calculate_pure_pursuit_control(
                    current_pose, (lookahead_x, lookahead_y), (target_x, target_y)
                )
                
                # 执行运动指令
                duration = int(self.dt * 1000)  # 转换为毫秒
                success = await self.execute_motion_command(linear_vel, angular_vel, duration)
                
                if not success:
                    print(f"[WARN] 运动指令执行失败")
                
                # 定期显示状态
                current_time = time.time()
                if current_time - last_status_time >= 1.0:
                    lookahead_dist = self.calculate_lookahead_distance(self.current_speed)
                    print(f"[{iteration:3d}] 位置:({current_x:.3f},{current_y:.3f}) "
                          f"距离:{distance_to_goal:.3f}m 速度:{linear_vel:.2f}m/s "
                          f"角速度:{angular_vel:.2f}rad/s 前瞻:{lookahead_dist:.2f}m")
                    last_status_time = current_time
                
                # 控制频率
                elapsed = time.time() - loop_start_time
                sleep_time = max(0.01, self.dt - elapsed)
                await asyncio.sleep(sleep_time)
        
        except KeyboardInterrupt:
            print(f"\n⚠️ 用户中断导航")
            await self.set_max_speed(0.05)  # 停止机器人
            return False
        
        # 超时
        print(f"\n⚠️ 导航超时")
        await self.set_max_speed(0.05)  # 停止机器人
        return False
    
    async def rotate_to_target_angle(self, target_yaw: float) -> bool:
        """旋转到目标角度"""
        print(f"🎯 目标角度: {math.degrees(target_yaw):.1f}°")
        
        angle_tolerance = math.radians(3.0)  # 3度容忍度
        max_angle_iterations = 50
        
        for iteration in range(max_angle_iterations):
            current_pose = await self.get_current_pose()
            if not current_pose:
                return False
            
            current_yaw = current_pose['yaw']
            angle_error = target_yaw - current_yaw
            
            # 角度归一化
            while angle_error > math.pi:
                angle_error -= 2 * math.pi
            while angle_error < -math.pi:
                angle_error += 2 * math.pi
            
            # 检查是否到达目标角度
            if abs(angle_error) < angle_tolerance:
                print(f"📐 当前角度: {math.degrees(current_yaw):.1f}°")
                print(f"📏 角度误差: {math.degrees(abs(angle_error)):.2f}°")
                return True
            
            # 角度控制
            if abs(angle_error) > math.radians(10):  # 大角度用RotateToAction
                await self.execute_rotate_to_action(target_yaw)
            else:  # 小角度用MoveByAction微调
                commanded_theta = angle_error / self.theta_efficiency
                await self.execute_angle_action(commanded_theta, 200)
            
            await asyncio.sleep(0.2)
        
        return False
    
    async def execute_rotate_to_action(self, target_yaw: float) -> bool:
        """执行RotateToAction"""
        try:
            payload = {
                "action_name": "slamtec.agent.actions.RotateToAction",
                "options": {"angle": target_yaw}
            }
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            return response.status_code == 200
        except Exception as e:
            print(f"[ERROR] RotateToAction异常: {e}")
            return False
    
    async def execute_angle_action(self, theta: float, duration: int) -> bool:
        """执行角度微调"""
        try:
            payload = {
                "action_name": "slamtec.agent.actions.MoveByAction",
                "options": {"theta": theta, "duration": duration}
            }
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            return response.status_code == 200
        except Exception as e:
            print(f"[ERROR] 角度微调异常: {e}")
            return False
    
    def get_target_from_user(self) -> Tuple[float, float, Optional[float]]:
        """获取用户输入的目标点和角度"""
        print("\n" + "="*60)
        print("🚀 Dynamic Speed Pure Pursuit路径跟踪系统")
        print("请输入目标点坐标和角度（可选）")
        print("="*60)
        
        try:
            while True:
                print("\n输入方式:")
                print("1. 直接输入坐标")
                print("2. 使用JSON格式")
                
                choice = input("请选择 (1/2): ").strip()
                
                if choice == '1':
                    x_str = input("目标X坐标 (米): ").strip()
                    y_str = input("目标Y坐标 (米): ").strip()
                    yaw_str = input("目标角度 (度，可选，直接回车跳过): ").strip()
                    
                    x = float(x_str)
                    y = float(y_str)
                    yaw = None
                    
                    if yaw_str:
                        yaw_degrees = float(yaw_str)
                        yaw = math.radians(yaw_degrees)
                        print(f"✅ 目标点: ({x:.3f}, {y:.3f})，角度: {yaw_degrees:.1f}°")
                    else:
                        print(f"✅ 目标点: ({x:.3f}, {y:.3f})，无角度要求")
                    
                    return (x, y, yaw)
                
                elif choice == '2':
                    print("请输入JSON格式:")
                    print('示例1: {"target": {"x": 1.47, "y": 0.26}}')
                    print('示例2: {"target": {"x": 1.47, "y": 0.26, "yaw_degrees": 90}}')
                    json_str = input("JSON: ").strip()
                    
                    data = json.loads(json_str)
                    x = float(data['target']['x'])
                    y = float(data['target']['y'])
                    yaw = None
                    
                    if 'yaw_degrees' in data['target']:
                        yaw_degrees = float(data['target']['yaw_degrees'])
                        yaw = math.radians(yaw_degrees)
                        print(f"✅ 目标点: ({x:.3f}, {y:.3f})，角度: {yaw_degrees:.1f}°")
                    else:
                        print(f"✅ 目标点: ({x:.3f}, {y:.3f})，无角度要求")
                    
                    return (x, y, yaw)
                
                else:
                    print("❌ 无效选择，请重新输入")
                    
        except KeyboardInterrupt:
            print("\n\n[INFO] 用户取消输入")
            exit(0)
        except Exception as e:
            print(f"❌ 输入错误: {e}")
            return self.get_target_from_user()
    
    async def run(self):
        """运行控制器"""
        print("🚀 Dynamic Speed Pure Pursuit路径跟踪控制器")
        print("基于动态速度API实现连续控制")
        
        # 连接底盘
        if not await self.connect():
            print("[ERROR] 无法连接底盘，程序退出")
            return
        
        try:
            # 获取用户输入
            target_x, target_y, target_yaw = self.get_target_from_user()
            
            # 执行导航
            success = await self.navigate_to_target(target_x, target_y, target_yaw)
            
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
    controller = DynamicSpeedPurePursuit(ip)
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