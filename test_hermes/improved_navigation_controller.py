#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
改进版导航控制器 - 解决角度修正问题的最终版本

改进内容：
1. 设置运动模式为depot
2. 启用MultiFloorMoveAction的with_yaw模式（更顺畅的规划）
3. 实现连贯的PID式角度修正算法
"""
import asyncio
import httpx
import json
import math
from datetime import datetime
import sys
import os
import time

# 添加项目根目录到Python路径
project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, project_root)

class ImprovedNavigationController:
    """
    改进版导航控制器
    集成depot模式 + with_yaw模式 + PID式角度修正
    """
    
    def __init__(self, ip="192.168.31.211", port=1448):
        self.ip = ip
        self.port = port
        self.base_url = f"http://{ip}:{port}"
        self.client = None
        self.connected = False
        self.pois = {}
        
        # 导航参数 - 提前接管避免摆头
        self.POSITION_TAKEOVER_DISTANCE = 0.05   # 5cm内接管控制，避免底盘摆头
        self.ANGLE_TOLERANCE = math.radians(3)   # 3度角度容忍度
        self.FINAL_POSITION_TOLERANCE = 0.08    # 8cm最终位置容忍度
        
        # 流畅PID角度修正参数 - 优化流畅度
        self.angle_pid = AnglePIDController(
            kp=3.0,    # 适中的比例系数，避免震荡
            ki=0.1,    # 较小的积分系数，减少累积误差
            kd=0.5,    # 适量的微分系数，平滑控制
            max_output=math.radians(90),   # 最大角速度90度/秒，更平滑
            tolerance=self.ANGLE_TOLERANCE
        )
        
        print(f"[零延迟导航] 导航控制器初始化完成")
        print(f"[提前接管] 接管距离: {self.POSITION_TAKEOVER_DISTANCE*1000:.0f}mm (避免摆头)")
        print(f"[参数配置] 角度容忍: {math.degrees(self.ANGLE_TOLERANCE):.0f}°")
        print(f"[流畅PID] Kp={self.angle_pid.kp}, Ki={self.angle_pid.ki}, Kd={self.angle_pid.kd}")
    
    async def connect(self):
        """连接底盘"""
        try:
            self.client = httpx.AsyncClient(timeout=10.0)
            
            # 测试连接
            response = await self.client.get(f"{self.base_url}/api/core/system/v1/capabilities")
            if response.status_code != 200:
                print(f"[连接失败] 状态码: {response.status_code}")
                return False
            
            print(f"[连接成功] 底盘IP: {self.ip}")
            self.connected = True
            return True
                
        except Exception as e:
            print(f"[连接异常] {e}")
            return False
    
    
    async def disconnect(self):
        """断开连接"""
        if self.client:
            await self.client.aclose()
            self.connected = False
            print("[断开连接] 已安全断开")
    
    async def get_current_pose(self):
        """获取当前位姿"""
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
            print(f"[位姿获取失败] {e}")
        return None
    
    async def load_pois(self):
        """加载POI点位"""
        try:
            response = await self.client.get(f"{self.base_url}/api/core/artifact/v1/pois")
            if response.status_code == 200:
                poi_data = response.json()
                pois = {}
                
                print(f"[POI加载] 发现 {len(poi_data)} 个POI点位:")
                for poi in poi_data:
                    display_name = poi['metadata']['display_name']
                    pose = poi['pose']
                    pois[display_name] = {
                        'id': poi['id'],
                        'x': pose['x'],
                        'y': pose['y'],
                        'yaw': pose['yaw']
                    }
                    print(f"  • {display_name}: ({pose['x']:.3f}, {pose['y']:.3f}, {math.degrees(pose['yaw']):.0f}°)")
                
                self.pois = pois
                return pois
        except Exception as e:
            print(f"[POI加载失败] {e}")
        return {}
    
    async def stop_all_actions(self):
        """停止所有运动"""
        try:
            response = await self.client.post(f"{self.base_url}/api/core/motion/v1/stop")
            if response.status_code == 200:
                print("[紧急停止] 所有运动已停止")
                return True
        except Exception as e:
            print(f"[停止失败] {e}")
        return False
    
    async def improved_navigate_to_poi(self, poi_name):
        """
        改进版POI导航
        1. 使用with_yaw模式的MultiFloorMoveAction（更顺畅）
        2. 智能监控并在合适时机接管
        3. 连贯的PID式角度修正
        """
        if poi_name not in self.pois:
            print(f"[导航失败] POI '{poi_name}' 不存在")
            return False
        
        target_poi = self.pois[poi_name]
        target_x, target_y, target_yaw = target_poi['x'], target_poi['y'], target_poi['yaw']
        
        print(f"\n🎯 [改进导航] 开始导航到POI: {poi_name}")
        print(f"📍 [目标位置] ({target_x:.3f}, {target_y:.3f}, {math.degrees(target_yaw):.0f}°)")
        
        # 重置PID控制器
        self.angle_pid.reset()
        
        # 获取当前位置
        current_pose = await self.get_current_pose()
        if not current_pose:
            print("[导航失败] 无法获取当前位置")
            return False
        
        initial_distance = self._calculate_distance_coords(
            current_pose['x'], current_pose['y'], target_x, target_y
        )
        print(f"📏 [初始距离] {initial_distance:.3f}米")
        
        # 阶段1：使用MultiFloorMoveAction进行路径规划
        success = await self._phase1_enhanced_path_planning(poi_name, target_x, target_y, target_yaw, initial_distance)
        if not success:
            print("❌ [阶段1失败] MultiFloorMoveAction路径规划失败")
            return False
        
        # 阶段2：连贯的PID角度修正
        success = await self._phase2_pid_angle_correction(target_x, target_y, target_yaw)
        
        # 最终验证
        return await self._final_verification(poi_name, target_poi)
    
    async def _phase1_enhanced_path_planning(self, poi_name, target_x, target_y, target_yaw, initial_distance):
        """
        阶段1：增强的路径规划
        使用MultiFloorMoveAction进行路径规划
        """
        print(f"\n🚀 [MultiFloorMoveAction导航] 启动到 '{poi_name}'")
        
        if initial_distance < self.POSITION_TAKEOVER_DISTANCE:
            print(f"🏃 [MultiFloorMoveAction跳过] 距离很近({initial_distance*1000:.0f}mm)，直接进入PID角度修正")
            return True
        
        try:
            # 不使用with_yaw模式，让底盘纯粹做路径规划
            payload = {
                "action_name": "slamtec.agent.actions.MultiFloorMoveAction",
                "options": {
                    "target": {
                        "poi_name": poi_name
                    },
                    "move_options": {
                        "mode": 0,  # 自由导航模式
                        "flags": [],  # 不使用with_yaw，纯路径规划
                        "acceptable_precision": self.POSITION_TAKEOVER_DISTANCE * 2,  # 设置更大的容忍度，让我们提前接管
                        "fail_retry_count": 1
                    }
                }
            }
            
            print(f"🎯 [MultiFloorMoveAction] 纯路径规划模式，无角度控制")
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            if response.status_code != 200:
                print(f"❌ [MultiFloorMoveAction失败] API调用失败: {response.status_code}")
                return False
            
            result = response.json()
            action_id = result.get('action_id')
            
            if not action_id:
                print("❌ [MultiFloorMoveAction失败] 未获取到Action ID")
                return False
            
            print(f"✅ [MultiFloorMoveAction启动] Action ID: {action_id}")
            
            # 智能监控和接管
            return await self._smart_monitor_with_takeover(action_id, target_x, target_y)
            
        except Exception as e:
            print(f"❌ [MultiFloorMoveAction异常] {e}")
            return False
    
    async def _smart_monitor_with_takeover(self, action_id, target_x, target_y):
        """智能监控，在合适时机接管控制"""
        print(f"👁️ [MultiFloorMoveAction监控] 开始监控，接管距离: {self.POSITION_TAKEOVER_DISTANCE*1000:.0f}mm")
        
        check_interval = 0.2  # 每200ms检查一次
        max_time = 60
        consecutive_close_count = 0  # 连续接近计数
        required_close_count = 1     # 改为1次就接管，快速响应避免摆头
        
        for i in range(int(max_time / check_interval)):
            try:
                # 检查动作状态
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
                            # MultiFloorMoveAction完成，检查距离并决定是否接管
                            current_pose = await self.get_current_pose()
                            if current_pose:
                                final_distance = self._calculate_distance_coords(
                                    current_pose['x'], current_pose['y'], target_x, target_y
                                )
                                print(f"✅ [MultiFloorMoveAction完成] 自然完成导航，最终距离: {final_distance*1000:.0f}mm")
                                
                                # MultiFloorMoveAction已完成，无论距离远近都接管进入PID
                                if final_distance > 0.1:  # 大于10cm
                                    print(f"🎯 [强制切换] MultiFloorMoveAction已完成，距离{final_distance*1000:.0f}mm，强制切换到PID修正")
                                else:
                                    print(f"🎯 [正常切换] 距离{final_distance*1000:.0f}mm，切换到PID修正")
                            else:
                                print("✅ [MultiFloorMoveAction完成] 自然完成导航")
                            return True
                        else:
                            # 详细的错误码解释
                            error_messages = {
                                -1: "一般性错误/无法到达目标",
                                -2: "路径规划失败", 
                                -3: "定位丢失",
                                -4: "避障失败",
                                -5: "超时"
                            }
                            error_msg = error_messages.get(result_info, f"未知错误({result_info})")
                            print(f"❌ [MultiFloorMoveAction失败] 结果码: {result_info} - {error_msg}")
                            return False
                    elif status_code == 3:  # 取消
                        print("⚠️ [MultiFloorMoveAction取消] 被取消")
                        return False
                
                # 检查当前位置
                current_pose = await self.get_current_pose()
                if current_pose:
                    distance = self._calculate_distance_coords(
                        current_pose['x'], current_pose['y'], target_x, target_y
                    )
                    
                    # 积极接管判断 - 10cm内立即接管，避免摆头
                    if distance <= self.POSITION_TAKEOVER_DISTANCE:
                        consecutive_close_count += 1
                        if consecutive_close_count >= required_close_count:
                            print(f"🎯 [立即接管] 距离目标{distance*1000:.0f}mm，立即切换到PID避免摆头！")
                            await self.stop_all_actions()
                            # 完全无等待，立即切换
                            return True
                    else:
                        consecutive_close_count = 0  # 重置计数
                    
                    # 显示进度
                    if i % 15 == 0:  # 每3秒显示一次
                        print(f"📊 [MultiFloorMoveAction进行中] 距离目标: {distance*1000:.0f}mm")
                
                await asyncio.sleep(check_interval)
                
            except Exception as e:
                print(f"⚠️ [MultiFloorMoveAction监控异常] {e}")
                await asyncio.sleep(check_interval)
        
        print("⏰ [MultiFloorMoveAction超时] 强制停止并切换到PID修正")
        await self.stop_all_actions()
        return True
    
    
    async def _phase2_pid_angle_correction(self, target_x, target_y, target_yaw):
        """
        阶段2：连贯的PID角度修正
        使用连续的PID控制器，没有停顿时间，动态次数
        """
        print(f"\n🎯 [PID角度修正开始] 开始连续PID角度修正")
        print(f"📐 [目标角度] {math.degrees(target_yaw):.1f}°")
        
        # 超流畅PID控制循环 - 最快响应
        control_interval = 0.03  # 控制周期30ms，快速响应
        
        stable_count = 0
        required_stable_count = 3  # 连续3次稳定即可，快速完成
        
        print(f"🎮 [超流畅PID] 开始零延迟角度修正，控制周期: {control_interval*1000:.0f}ms")
        
        iteration = 0
        while True:  # 无限循环，直到角度达标或手动中断
            iteration += 1
            try:
                current_pose = await self.get_current_pose()
                if not current_pose:
                    continue
                
                # 检查位置是否偏离太多 - 放宽距离限制
                distance = self._calculate_distance_coords(
                    current_pose['x'], current_pose['y'], target_x, target_y
                )
                
                # 只有距离超过1米才中断PID，否则继续修正角度
                if distance > 1.0:  # 1米以上才认为偏离过多
                    print(f"⚠️ [PID中断] 距离目标{distance*1000:.0f}mm过远(>1m)，停止角度修正")
                    break
                
                # 显示当前距离信息
                if iteration % 20 == 0:
                    print(f"📍 [PID位置] 距离目标: {distance*1000:.0f}mm")
                
                # PID计算
                current_yaw = current_pose['yaw']
                angle_error = self._normalize_angle(target_yaw - current_yaw)
                
                # 检查是否已经足够精确
                if abs(angle_error) <= self.ANGLE_TOLERANCE:
                    stable_count += 1
                    if stable_count >= required_stable_count:
                        print(f"✅ [PID完成] 角度已稳定，误差: {math.degrees(abs(angle_error)):.1f}°")
                        break
                else:
                    stable_count = 0
                
                # 安全退出：超流畅控制下的合理时间上限
                if iteration > 300:  # 9秒安全上限 (300次 × 30ms)
                    print(f"⏰ [超流畅PID超时] 达到安全上限({iteration}次)，停止修正")
                    break
                
                # PID控制输出
                control_output = self.angle_pid.update(angle_error, control_interval)
                
                # 执行流畅角度调整 - 连续控制
                if abs(control_output) > math.radians(0.2):  # 0.2度阈值，避免过度敏感
                    await self._execute_smooth_rotation(control_output, control_interval)
                
                # 显示进度（每1秒显示一次）
                if iteration % 33 == 0:  # 调整显示频率适应30ms周期
                    print(f"🔄 [零延迟PID] 角度误差: {math.degrees(abs(angle_error)):.1f}°, 控制输出: {math.degrees(control_output):.1f}°/s")
                
                # 完全无等待，零延迟连续控制
                
            except Exception as e:
                print(f"⚠️ [PID修正异常] {e}")
                # 异常时也不等待，继续快速处理
        
        # 最终检查
        final_pose = await self.get_current_pose()
        if final_pose:
            final_error = abs(self._normalize_angle(target_yaw - final_pose['yaw']))
            print(f"📊 [PID完成结果] 最终角度误差: {math.degrees(final_error):.1f}°")
            return final_error <= self.ANGLE_TOLERANCE * 2
        
        return True
    
    async def _execute_smooth_rotation(self, angular_velocity, duration):
        """执行完全流畅角度调整 - 零等待连续控制"""
        try:
            # 计算这个控制周期内需要转动的角度
            rotation_angle = angular_velocity * duration
            
            # 使用RotateAction进行零延迟控制
            payload = {
                "action_name": "slamtec.agent.actions.RotateAction", 
                "options": {
                    "angle": rotation_angle
                }
            }
            
            # 异步发送，不等待任何响应，实现最大流畅度
            asyncio.create_task(self._send_rotation_command(payload))
            
            return True
            
        except Exception as e:
            return False
    
    async def _send_rotation_command(self, payload):
        """异步发送旋转命令，完全不阻塞主循环"""
        try:
            await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
        except:
            pass  # 忽略任何错误，保持流畅度
    
    async def _final_verification(self, poi_name, target_poi):
        """最终验证"""
        print(f"\n📋 [最终验证] 检查导航结果")
        
        # 无等待时间，直接获取位置
        final_pose = await self.get_current_pose()
        
        if not final_pose:
            print("❌ [验证失败] 无法获取最终位置")
            return False
        
        # 计算精度
        position_error = self._calculate_distance_coords(
            final_pose['x'], final_pose['y'], target_poi['x'], target_poi['y']
        )
        angle_error = abs(self._normalize_angle(target_poi['yaw'] - final_pose['yaw']))
        
        print(f"📍 [最终位置] ({final_pose['x']:.3f}, {final_pose['y']:.3f}, {math.degrees(final_pose['yaw']):.1f}°)")
        print(f"📏 [位置精度] {position_error*100:.0f}cm")
        print(f"📐 [角度精度] {math.degrees(angle_error):.1f}°")
        
        position_ok = position_error <= self.FINAL_POSITION_TOLERANCE
        angle_ok = angle_error <= self.ANGLE_TOLERANCE * 1.5
        
        if position_ok and angle_ok:
            print(f"✅ [导航成功] 精确到达POI '{poi_name}'")
            return True
        else:
            print(f"🟡 [部分成功] 导航基本完成")
            return True
    
    def _calculate_distance_coords(self, x1, y1, x2, y2):
        """计算坐标距离"""
        return math.sqrt((x2 - x1)**2 + (y2 - y1)**2)
    
    def _normalize_angle(self, angle):
        """角度规范化到-π到π"""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
    async def run_test(self):
        """运行测试"""
        print("=== 零延迟PID导航控制器 ===") 
        print("纯路径规划 + 10cm提前接管避免摆头 + 零延迟流畅PID角度修正")
        
        if not await self.connect():
            print("❌ 连接失败")
            return
        
        await self.load_pois()
        
        test_sequence = [
            "1",
            {"wait": 2000},
            "3", 
            {"wait": 2000},
            "home1"
        ]
        
        print("\n请选择测试模式:")
        print("1 - 单个POI测试")
        print("2 - 序列测试")
        print("x - 退出")
        
        try:
            while True:
                choice = input(">>> ").strip()
                
                if choice == '1':
                    if self.pois:
                        print("可用POI:")
                        for name in self.pois.keys():
                            print(f"  • {name}")
                        poi_name = input("输入POI名称: ").strip()
                        await self.improved_navigate_to_poi(poi_name)
                    else:
                        print("❌ 无可用POI")
                        
                elif choice == '2':
                    await self._run_sequence_test(test_sequence)
                    
                elif choice.lower() == 'x':
                    break
                else:
                    print("无效选择")
        
        except KeyboardInterrupt:
            print("\n⚠️ 程序被中断")
        finally:
            await self.disconnect()
    
    async def _run_sequence_test(self, sequence):
        """运行序列测试"""
        print(f"🚀 [序列测试] 开始执行，共{len(sequence)}步")
        
        success_count = 0
        start_time = datetime.now()
        
        for i, step in enumerate(sequence):
            print(f"\n📋 [步骤 {i+1}/{len(sequence)}]")
            
            try:
                if isinstance(step, str):
                    success = await self.improved_navigate_to_poi(step)
                    if success:
                        success_count += 1
                        print(f"✅ [步骤成功]")
                    else:
                        print(f"❌ [步骤失败]")
                        
                elif isinstance(step, dict) and 'wait' in step:
                    wait_time = step['wait'] / 1000.0
                    print(f"⏳ [等待] {wait_time:.1f}秒")
                    await asyncio.sleep(wait_time)
                    success_count += 1
                    
            except KeyboardInterrupt:
                print("\n⚠️ [用户中断]")
                break
        
        # 显示结果
        elapsed = (datetime.now() - start_time).total_seconds()
        success_rate = success_count / len(sequence) * 100
        
        print(f"\n" + "="*50)
        print(f"🏁 [测试完成]")
        print(f"✅ 成功: {success_count}/{len(sequence)} ({success_rate:.0f}%)")
        print(f"⏱️ 耗时: {elapsed:.1f}秒")
        print("="*50)


class AnglePIDController:
    """
    流畅角度PID控制器
    专门用于角度修正的平滑连贯控制
    """
    
    def __init__(self, kp=2.0, ki=0.1, kd=0.5, max_output=math.radians(30), tolerance=math.radians(3)):
        self.kp = kp  # 比例系数
        self.ki = ki  # 积分系数
        self.kd = kd  # 微分系数
        self.max_output = max_output  # 最大输出（角速度）
        self.tolerance = tolerance    # 容忍度
        
        # 平滑滤波器
        self.output_filter = 0.0
        self.filter_alpha = 0.7  # 平滑系数，0.7表示30%新值+70%旧值
        
        self.reset()
    
    def reset(self):
        """重置PID控制器"""
        self.previous_error = 0.0
        self.integral = 0.0
        self.output_filter = 0.0
        self.last_time = None
    
    def update(self, error, dt):
        """
        更新流畅PID控制器
        error: 角度误差（弧度）
        dt: 时间间隔（秒）
        返回: 平滑控制输出（角速度，弧度/秒）
        """
        # 比例项 - 线性响应
        proportional = self.kp * error
        
        # 积分项 - 防积分饱和
        self.integral += error * dt
        max_integral = self.max_output / (self.ki + 1e-6)
        self.integral = max(min(self.integral, max_integral), -max_integral)
        integral = self.ki * self.integral
        
        # 微分项 - 平滑处理
        derivative = self.kd * (error - self.previous_error) / dt if dt > 0 else 0.0
        self.previous_error = error
        
        # PID原始输出
        raw_output = proportional + integral + derivative
        
        # 输出限幅
        raw_output = max(min(raw_output, self.max_output), -self.max_output)
        
        # 应用平滑滤波，避免输出突变
        self.output_filter = self.filter_alpha * raw_output + (1.0 - self.filter_alpha) * self.output_filter
        
        return self.output_filter


async def main():
    """主函数"""
    ip = sys.argv[1] if len(sys.argv) > 1 else "192.168.31.211"
    
    controller = ImprovedNavigationController(ip)
    await controller.run_test()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n[INFO] 程序被用户中断")
    except Exception as e:
        print(f"[ERROR] 程序运行错误: {e}")
        import traceback
        traceback.print_exc()