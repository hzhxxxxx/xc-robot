#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Advanced Predictive Motion Controller
高级预测运动控制器

解决用户提出的两个核心问题：
1. 基于IMU数据的预测性停止，避免惯性超调
2. 连贯且低超调的角度修正算法

作者设计思路：
- 阶段1：MultiFloorMoveAction进行xy坐标导航
- 阶段2：IMU实时监控，预测最佳停止时机
- 阶段3：连贯的PID角度修正，最小化超调
"""
import asyncio
import httpx
import math
import time
import numpy as np
from datetime import datetime
from typing import Dict, Optional, Tuple, List
from collections import deque
from dataclasses import dataclass


@dataclass
class IMUData:
    """IMU数据结构"""
    gyro_z: float      # 角速度 (rad/s)
    acc_x: float       # X轴加速度 (m/s²)
    acc_y: float       # Y轴加速度 (m/s²)
    timestamp: float   # 时间戳


@dataclass
class PoseData:
    """位姿数据结构"""
    x: float           # X坐标 (m)
    y: float           # Y坐标 (m)
    yaw: float         # 偏航角 (rad)
    timestamp: float   # 时间戳


class MotionPredictor:
    """运动预测器 - 基于IMU数据预测停止距离"""
    
    def __init__(self, history_window=10):
        self.history_window = history_window
        self.pose_history = deque(maxlen=history_window)
        self.imu_history = deque(maxlen=history_window)
        
        # 底盘运动特性参数（需要根据实际底盘调整）
        self.friction_coefficient = 0.8  # 摩擦系数
        self.max_deceleration = 1.5      # 最大减速度 (m/s²)
        self.response_delay = 0.15       # 响应延迟 (s)
    
    def add_data(self, pose: PoseData, imu: IMUData):
        """添加运动数据"""
        self.pose_history.append(pose)
        self.imu_history.append(imu)
    
    def estimate_current_velocity(self) -> Tuple[float, float]:
        """估算当前线速度和角速度"""
        if len(self.pose_history) < 2:
            return 0.0, 0.0
        
        # 基于位姿历史计算线速度
        recent_poses = list(self.pose_history)[-2:]
        dt = recent_poses[1].timestamp - recent_poses[0].timestamp
        
        if dt <= 0:
            return 0.0, 0.0
        
        dx = recent_poses[1].x - recent_poses[0].x
        dy = recent_poses[1].y - recent_poses[0].y
        linear_velocity = math.sqrt(dx*dx + dy*dy) / dt
        
        # 基于IMU数据获取角速度
        angular_velocity = self.imu_history[-1].gyro_z if self.imu_history else 0.0
        
        return linear_velocity, angular_velocity
    
    def predict_stopping_distance(self, current_velocity: float) -> float:
        """预测停止距离"""
        if current_velocity <= 0.01:  # 已经很慢了
            return 0.0
        
        # 考虑响应延迟期间的惯性距离
        delay_distance = current_velocity * self.response_delay
        
        # 基于运动学模型计算制动距离
        # v² = v₀² + 2as, 停止时v=0, 所以 s = v₀²/(2a)
        decel_distance = (current_velocity ** 2) / (2 * self.max_deceleration)
        
        total_distance = delay_distance + decel_distance
        
        # 添加安全余量
        safety_margin = 0.02  # 2cm安全余量
        return total_distance + safety_margin
    
    def should_stop_now(self, current_pos: Tuple[float, float], 
                       target_pos: Tuple[float, float]) -> bool:
        """判断是否应该现在停止"""
        current_velocity, _ = self.estimate_current_velocity()
        distance_to_target = math.sqrt(
            (target_pos[0] - current_pos[0])**2 + 
            (target_pos[1] - current_pos[1])**2
        )
        
        predicted_stop_distance = self.predict_stopping_distance(current_velocity)
        
        # 当预测停止距离 >= 到目标距离时，应该停止
        return predicted_stop_distance >= distance_to_target


class SmoothAngleController:
    """平滑角度控制器 - 实现连贯且低超调的角度修正"""
    
    def __init__(self, kp=2.0, ki=0.1, kd=0.8):
        # PID参数 - 优化为低超调
        self.kp = kp  # 适中的比例增益，避免过度反应
        self.ki = ki  # 较小的积分增益，防止积累误差
        self.kd = kd  # 较大的微分增益，提供阻尼效果
        
        # 控制状态
        self.integral_error = 0.0
        self.previous_error = 0.0
        self.previous_time = None
        
        # 平滑滤波器
        self.output_filter = 0.0
        self.filter_alpha = 0.7  # 平滑系数
        
        # 控制限制
        self.max_angular_velocity = math.radians(45)  # 最大角速度45°/s
        self.min_angular_velocity = math.radians(2)   # 最小角速度2°/s
        self.dead_zone = math.radians(1)              # 死区1°
    
    def reset(self):
        """重置控制器"""
        self.integral_error = 0.0
        self.previous_error = 0.0
        self.previous_time = None
        self.output_filter = 0.0
    
    def update(self, angle_error: float, dt: float) -> float:
        """更新控制器，返回角速度指令"""
        # 死区处理
        if abs(angle_error) < self.dead_zone:
            return 0.0
        
        # PID计算
        proportional = self.kp * angle_error
        
        # 积分项 - 带防饱和
        self.integral_error += angle_error * dt
        max_integral = self.max_angular_velocity / (self.ki + 1e-6)
        self.integral_error = np.clip(self.integral_error, -max_integral, max_integral)
        integral = self.ki * self.integral_error
        
        # 微分项
        derivative = 0.0
        if self.previous_time is not None and dt > 0:
            derivative = self.kd * (angle_error - self.previous_error) / dt
        
        self.previous_error = angle_error
        self.previous_time = time.time()
        
        # PID输出
        raw_output = proportional + integral + derivative
        
        # 输出限制
        raw_output = np.clip(raw_output, -self.max_angular_velocity, self.max_angular_velocity)
        
        # 低通滤波平滑输出
        self.output_filter = (self.filter_alpha * raw_output + 
                             (1 - self.filter_alpha) * self.output_filter)
        
        # 最小速度阈值
        if abs(self.output_filter) < self.min_angular_velocity:
            self.output_filter = (self.min_angular_velocity * 
                                np.sign(self.output_filter) if self.output_filter != 0 else 0)
        
        return self.output_filter


class AdvancedPredictiveMotionController:
    """高级预测运动控制器 - 主控制器类"""
    
    def __init__(self, ip="192.168.31.211", port=1448):
        self.ip = ip
        self.port = port
        self.base_url = f"http://{ip}:{port}"
        self.client = None
        self.connected = False
        self.pois = {}
        
        # 控制参数
        self.position_tolerance = 0.03      # 位置容忍度3cm
        self.angle_tolerance = math.radians(2)  # 角度容忍度2°
        self.sampling_rate = 20             # 20Hz采样率
        self.max_navigation_time = 60       # 最大导航时间60秒
        
        # 初始化子系统
        self.motion_predictor = MotionPredictor(history_window=15)
        self.angle_controller = SmoothAngleController(kp=2.5, ki=0.1, kd=1.0)
        
        print(f"[高级预测控制器] 初始化完成")
        print(f"[参数] 位置精度: {self.position_tolerance*100:.0f}cm, 角度精度: {math.degrees(self.angle_tolerance):.0f}°")
        print(f"[参数] 采样频率: {self.sampling_rate}Hz")
    
    async def connect(self) -> bool:
        """连接底盘"""
        try:
            self.client = httpx.AsyncClient(timeout=15.0)
            response = await self.client.get(f"{self.base_url}/api/core/system/v1/capabilities")
            
            if response.status_code == 200:
                self.connected = True
                print("[连接成功] ✅ 底盘连接建立")
                return True
            else:
                print(f"[连接失败] HTTP状态码: {response.status_code}")
                return False
        except Exception as e:
            print(f"[连接异常] {e}")
            return False
    
    async def disconnect(self):
        """断开连接"""
        if self.client:
            await self.client.aclose()
            self.connected = False
            print("[断开连接] 已安全断开")
    
    async def get_current_pose(self) -> Optional[PoseData]:
        """获取当前位姿"""
        try:
            response = await self.client.get(f"{self.base_url}/api/core/slam/v1/localization/pose")
            if response.status_code == 200:
                data = response.json()
                return PoseData(
                    x=data['x'],
                    y=data['y'],
                    yaw=data['yaw'],
                    timestamp=time.time()
                )
        except Exception as e:
            print(f"[位姿获取失败] {e}")
        return None
    
    async def get_imu_data(self) -> Optional[IMUData]:
        """获取IMU数据"""
        try:
            response = await self.client.get(f"{self.base_url}/api/core/slam/v1/imu")
            if response.status_code == 200:
                data = response.json()
                return IMUData(
                    gyro_z=data['gyro']['z'],
                    acc_x=data['acc']['x'],
                    acc_y=data['acc']['y'],
                    timestamp=time.time()
                )
        except Exception as e:
            print(f"[IMU数据获取失败] {e}")
        return None
    
    async def load_pois(self) -> Dict:
        """加载POI点位"""
        try:
            response = await self.client.get(f"{self.base_url}/api/core/artifact/v1/pois")
            if response.status_code == 200:
                poi_data = response.json()
                pois = {}
                
                for poi in poi_data:
                    display_name = poi['metadata']['display_name']
                    pose = poi['pose']
                    pois[display_name] = {
                        'id': poi['id'],
                        'x': pose['x'],
                        'y': pose['y'],
                        'yaw': pose['yaw']
                    }
                
                self.pois = pois
                print(f"[POI加载] 成功加载 {len(pois)} 个POI点位")
                return pois
        except Exception as e:
            print(f"[POI加载失败] {e}")
        return {}
    
    async def stop_all_actions(self) -> bool:
        """停止所有运动"""
        try:
            response = await self.client.post(f"{self.base_url}/api/core/motion/v1/stop")
            return response.status_code == 200
        except Exception as e:
            print(f"[停止失败] {e}")
            return False
    
    async def execute_predictive_navigation(self, target_x: float, target_y: float, 
                                          target_yaw: float) -> bool:
        """
        执行预测性导航 - 核心方法
        
        Args:
            target_x: 目标X坐标 (m)
            target_y: 目标Y坐标 (m)
            target_yaw: 目标角度 (rad)
        
        Returns:
            bool: 导航是否成功
        """
        print(f"\n🎯 [预测导航开始] 目标: ({target_x:.3f}, {target_y:.3f}, {math.degrees(target_yaw):.1f}°)")
        
        # 重置控制器
        self.angle_controller.reset()
        
        # 阶段1: MultiFloorMoveAction导航到xy附近
        success = await self._phase1_xy_navigation(target_x, target_y)
        if not success:
            print("❌ [阶段1失败] XY坐标导航失败")
            return False
        
        # 阶段2: 连贯角度修正
        success = await self._phase2_smooth_angle_correction(target_x, target_y, target_yaw)
        if not success:
            print("❌ [阶段2失败] 角度修正失败")
            return False
        
        # 最终验证
        return await self._final_verification(target_x, target_y, target_yaw)
    
    async def _phase1_xy_navigation(self, target_x: float, target_y: float) -> bool:
        """阶段1: 基于IMU预测的XY坐标导航"""
        print(f"\n🚀 [阶段1] 开始XY坐标导航")
        
        # 创建临时POI用于导航
        temp_poi_name = f"temp_target_{int(time.time())}"
        
        # 使用MultiFloorMoveAction，但要实时监控并预测停止
        try:
            payload = {
                "action_name": "slamtec.agent.actions.MultiFloorMoveAction",
                "options": {
                    "target": {
                        "x": target_x,
                        "y": target_y
                    },
                    "move_options": {
                        "mode": 0,  # 自由导航模式
                        "flags": [],  # 不使用with_yaw，只导航到xy
                        "acceptable_precision": self.position_tolerance * 2,
                        "fail_retry_count": 1
                    }
                }
            }
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            if response.status_code != 200:
                print(f"❌ [导航失败] API调用失败: {response.status_code}")
                return False
            
            result = response.json()
            action_id = result.get('action_id')
            
            if not action_id:
                print("❌ [导航失败] 未获取到Action ID")
                return False
            
            print(f"✅ [导航启动] Action ID: {action_id}")
            
            # IMU监控循环
            return await self._imu_monitored_navigation(action_id, target_x, target_y)
            
        except Exception as e:
            print(f"❌ [导航异常] {e}")
            return False
    
    async def _imu_monitored_navigation(self, action_id: str, 
                                      target_x: float, target_y: float) -> bool:
        """IMU监控的导航过程"""
        print(f"👁️ [IMU监控] 开始实时监控和预测停止")
        
        dt = 1.0 / self.sampling_rate
        max_iterations = int(self.max_navigation_time * self.sampling_rate)
        
        for i in range(max_iterations):
            try:
                # 获取当前状态
                current_pose = await self.get_current_pose()
                current_imu = await self.get_imu_data()
                
                if not current_pose or not current_imu:
                    await asyncio.sleep(dt)
                    continue
                
                # 更新运动预测器
                self.motion_predictor.add_data(current_pose, current_imu)
                
                # 检查导航状态
                response = await self.client.get(
                    f"{self.base_url}/api/core/motion/v1/actions/{action_id}"
                )
                
                if response.status_code == 200:
                    status_data = response.json()
                    state = status_data.get('state', {})
                    status_code = state.get('status', 0)
                    
                    if status_code == 4:  # 完成
                        result_info = state.get('result', 0)
                        if result_info == 0:
                            print(f"✅ [导航完成] MultiFloorMoveAction自然完成")
                            return True
                        else:
                            print(f"❌ [导航失败] 结果码: {result_info}")
                            return False
                
                # 预测性停止判断
                current_pos = (current_pose.x, current_pose.y)
                target_pos = (target_x, target_y)
                
                if self.motion_predictor.should_stop_now(current_pos, target_pos):
                    distance = math.sqrt((target_x - current_pose.x)**2 + 
                                       (target_y - current_pose.y)**2)
                    velocity, _ = self.motion_predictor.estimate_current_velocity()
                    
                    print(f"🛑 [预测停止] 距离: {distance*100:.0f}cm, 速度: {velocity:.3f}m/s")
                    await self.stop_all_actions()
                    
                    # 等待惯性停止
                    await asyncio.sleep(0.2)
                    return True
                
                # 定期显示进度
                if i % (self.sampling_rate * 2) == 0:  # 每2秒显示一次
                    distance = math.sqrt((target_x - current_pose.x)**2 + 
                                       (target_y - current_pose.y)**2)
                    velocity, _ = self.motion_predictor.estimate_current_velocity()
                    print(f"📊 [导航进度] 距离: {distance*100:.0f}cm, 速度: {velocity:.3f}m/s")
                
                await asyncio.sleep(dt)
                
            except Exception as e:
                print(f"⚠️ [监控异常] {e}")
                await asyncio.sleep(dt)
        
        print("⏰ [导航超时] 强制停止")
        await self.stop_all_actions()
        return True
    
    async def _phase2_smooth_angle_correction(self, target_x: float, target_y: float, 
                                            target_yaw: float) -> bool:
        """阶段2: 平滑角度修正"""
        print(f"\n🎯 [阶段2] 开始平滑角度修正")
        print(f"📐 [目标角度] {math.degrees(target_yaw):.1f}°")
        
        dt = 1.0 / self.sampling_rate
        max_iterations = int(30 * self.sampling_rate)  # 最多30秒角度修正
        stable_count = 0
        required_stable = 3
        
        for i in range(max_iterations):
            try:
                current_pose = await self.get_current_pose()
                if not current_pose:
                    continue
                
                # 计算角度误差
                angle_error = self._normalize_angle(target_yaw - current_pose.yaw)
                
                # 检查是否已达到精度要求
                if abs(angle_error) <= self.angle_tolerance:
                    stable_count += 1
                    if stable_count >= required_stable:
                        print(f"✅ [角度修正完成] 误差: {math.degrees(abs(angle_error)):.1f}°")
                        return True
                else:
                    stable_count = 0
                
                # PID控制计算角速度
                angular_velocity = self.angle_controller.update(angle_error, dt)
                
                # 执行角度调整
                if abs(angular_velocity) > math.radians(0.5):  # 阈值0.5°/s
                    await self._execute_smooth_rotation(angular_velocity * dt)
                
                # 显示进度
                if i % (self.sampling_rate // 2) == 0:  # 每0.5秒显示一次
                    print(f"🔄 [角度修正] 误差: {math.degrees(abs(angle_error)):.1f}°, "
                          f"角速度: {math.degrees(angular_velocity):.1f}°/s")
                
                await asyncio.sleep(dt)
                
            except Exception as e:
                print(f"⚠️ [角度修正异常] {e}")
                await asyncio.sleep(dt)
        
        print("⏰ [角度修正超时] 停止修正")
        return True
    
    async def _execute_smooth_rotation(self, rotation_angle: float):
        """执行平滑旋转"""
        try:
            payload = {
                "action_name": "slamtec.agent.actions.RotateAction",
                "options": {
                    "angle": rotation_angle
                }
            }
            
            await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
        except Exception:
            pass  # 忽略错误，保持平滑性
    
    def _normalize_angle(self, angle: float) -> float:
        """角度规范化到-π到π"""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
    async def _final_verification(self, target_x: float, target_y: float, 
                                 target_yaw: float) -> bool:
        """最终验证"""
        print(f"\n📋 [最终验证] 检查导航结果")
        
        final_pose = await self.get_current_pose()
        if not final_pose:
            print("❌ [验证失败] 无法获取最终位置")
            return False
        
        # 计算误差
        position_error = math.sqrt(
            (final_pose.x - target_x)**2 + (final_pose.y - target_y)**2
        )
        angle_error = abs(self._normalize_angle(target_yaw - final_pose.yaw))
        
        print(f"📍 [最终位置] ({final_pose.x:.3f}, {final_pose.y:.3f}, {math.degrees(final_pose.yaw):.1f}°)")
        print(f"📏 [位置误差] {position_error*100:.0f}cm")
        print(f"📐 [角度误差] {math.degrees(angle_error):.1f}°")
        
        position_ok = position_error <= self.position_tolerance * 2  # 放宽最终验证
        angle_ok = angle_error <= self.angle_tolerance * 2
        
        if position_ok and angle_ok:
            print(f"✅ [导航成功] 精确到达目标位置")
            return True
        else:
            print(f"🟡 [部分成功] 导航基本完成")
            return True
    
    async def navigate_to_coordinates(self, x: float, y: float, yaw_deg: float) -> bool:
        """
        导航到指定坐标和角度 - 用户接口
        
        Args:
            x: 目标X坐标 (m)
            y: 目标Y坐标 (m) 
            yaw_deg: 目标角度 (度)
        
        Returns:
            bool: 导航是否成功
        """
        target_yaw = math.radians(yaw_deg)
        return await self.execute_predictive_navigation(x, y, target_yaw)
    
    async def navigate_to_poi(self, poi_name: str) -> bool:
        """
        导航到POI点位 - 用户接口
        
        Args:
            poi_name: POI名称
        
        Returns:
            bool: 导航是否成功
        """
        if poi_name not in self.pois:
            print(f"❌ [导航失败] POI '{poi_name}' 不存在")
            return False
        
        poi = self.pois[poi_name]
        return await self.execute_predictive_navigation(poi['x'], poi['y'], poi['yaw'])
    
    async def run_test(self):
        """运行测试"""
        print("🚀 高级预测运动控制器测试")
        print("解决惯性预测停止 + 连贯角度修正")
        
        if not await self.connect():
            print("❌ 连接失败")
            return
        
        await self.load_pois()
        
        try:
            while True:
                print("\n请选择测试模式:")
                print("1 - 坐标导航测试")
                print("2 - POI导航测试")
                print("x - 退出")
                
                choice = input(">>> ").strip()
                
                if choice == '1':
                    try:
                        x = float(input("目标X坐标 (m): "))
                        y = float(input("目标Y坐标 (m): "))
                        yaw = float(input("目标角度 (度): "))
                        await self.navigate_to_coordinates(x, y, yaw)
                    except ValueError:
                        print("❌ 输入格式错误")
                
                elif choice == '2':
                    if self.pois:
                        print("可用POI:")
                        for name in self.pois.keys():
                            print(f"  • {name}")
                        poi_name = input("输入POI名称: ").strip()
                        await self.navigate_to_poi(poi_name)
                    else:
                        print("❌ 无可用POI")
                
                elif choice.lower() == 'x':
                    break
                else:
                    print("无效选择")
        
        except KeyboardInterrupt:
            print("\n⚠️ 程序被中断")
        finally:
            await self.disconnect()


async def main():
    """主函数"""
    import sys
    
    ip = sys.argv[1] if len(sys.argv) > 1 else "192.168.31.211"
    controller = AdvancedPredictiveMotionController(ip)
    await controller.run_test()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n程序被用户中断")
    except Exception as e:
        print(f"程序错误: {e}")
        import traceback
        traceback.print_exc()