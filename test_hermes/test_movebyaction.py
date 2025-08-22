#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
MoveByAction接口测试脚本
测试不同的参数格式，了解该接口的具体使用方式
用于为Pure Pursuit路径跟踪提供运动控制基础
"""
import asyncio
import httpx
import json
import time
import math
from datetime import datetime


class MoveByActionTester:
    """MoveByAction接口测试器"""
    
    def __init__(self, ip="192.168.31.211", port=1448):
        self.ip = ip
        self.port = port
        self.base_url = f"http://{ip}:{port}"
        self.client = None
        self.connected = False
        
        print(f"[初始化] MoveByAction测试器: {self.base_url}")
    
    async def connect(self):
        """连接底盘"""
        try:
            self.client = httpx.AsyncClient(timeout=10.0)
            
            # 测试连接
            print("正在连接底盘...")
            response = await self.client.get(f"{self.base_url}/api/core/system/v1/capabilities")
            
            if response.status_code == 200:
                print("[SUCCESS] 连接成功!")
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
                    'timestamp': datetime.now()
                }
        except Exception as e:
            print(f"[ERROR] 获取位姿失败: {e}")
        return None
    
    async def stop_all_actions(self):
        """停止所有运动"""
        if not self.connected:
            return False
        
        try:
            response = await self.client.post(f"{self.base_url}/api/core/motion/v1/stop")
            if response.status_code == 200:
                print("[SUCCESS] 已停止所有运动")
                return True
            else:
                print(f"[ERROR] 停止失败: {response.status_code}")
                return False
        except Exception as e:
            print(f"[ERROR] 停止异常: {e}")
            return False
    
    async def test_movebyaction_format_1(self, direction=0):
        """测试格式1：标准数值方向格式（官方确认）"""
        direction_names = {0: "前进", 1: "后退", 2: "右转", 3: "左转"}
        print(f"\n[测试1] 标准方向格式测试 - {direction}({direction_names.get(direction, '未知')})")
        payload = {
            "action_name": "slamtec.agent.actions.MoveByAction",
            "options": {
                "direction": direction,
                "duration": 1000  # 1秒便于观察
            }
        }
        
        return await self._send_movebyaction(payload, f"格式1-方向{direction}")
    
    async def test_movebyaction_format_2(self, theta=0.5):
        """测试格式2：角速度格式（theta参数）"""
        print(f"\n[测试2] 角速度格式测试 - theta={theta}rad/s")
        payload = {
            "action_name": "slamtec.agent.actions.MoveByAction",
            "options": {
                "theta": theta,
                "duration": 1000
            }
        }
        
        return await self._send_movebyaction(payload, f"格式2-theta{theta}")
    
    async def test_movebyaction_format_3(self, direction=0, duration=500):
        """测试格式3：方向+自定义时间格式"""
        direction_names = {0: "前进", 1: "后退", 2: "右转", 3: "左转"}
        print(f"\n[测试3] 方向+时间格式测试 - {direction}({direction_names.get(direction, '未知')}), {duration}ms")
        payload = {
            "action_name": "slamtec.agent.actions.MoveByAction",
            "options": {
                "direction": direction,
                "duration": duration
            }
        }
        
        return await self._send_movebyaction(payload, f"格式3-方向{direction}+{duration}ms")
    
    async def test_movebyaction_format_4(self):
        """测试格式4：后退测试（已验证成功）"""
        print(f"\n[测试4] 后退测试（direction=1，已验证成功）")
        payload = {
            "action_name": "slamtec.agent.actions.MoveByAction",
            "options": {
                "direction": 1,  # 1=后退（已验证）
                "duration": 1000
            }
        }
        
        return await self._send_movebyaction(payload, "格式4-后退成功")
    
    async def test_movebyaction_format_5(self, theta=0.3, duration=1500):
        """测试格式5：角速度+长时间格式"""
        print(f"\n[测试5] 角速度+长时间格式测试 - theta={theta}rad/s, {duration}ms")
        payload = {
            "action_name": "slamtec.agent.actions.MoveByAction",
            "options": {
                "theta": theta,
                "duration": duration
            }
        }
        
        return await self._send_movebyaction(payload, f"格式5-theta{theta}+{duration}ms")
    
    async def test_movebyaction_format_6(self):
        """测试格式6：无duration默认500ms格式"""
        print(f"\n[测试6] 无duration参数格式测试（应默认500ms）")
        payload = {
            "action_name": "slamtec.agent.actions.MoveByAction",
            "options": {
                "direction": 0  # 前进，不指定duration
            }
        }
        
        return await self._send_movebyaction(payload, "格式6-默认500ms")
    
    async def test_direction_values(self):
        """测试各种可能的方向值"""
        print(f"\n{'='*60}")
        print("测试各种方向枚举值")
        print("基于官方示例: ACTION_DIRECTION::FORWARD")
        print(f"{'='*60}")
        
        # 可能的方向值
        directions_to_test = [
            "FORWARD", "BACKWARD", "LEFT", "RIGHT",
            "TURN_LEFT", "TURN_RIGHT", "STOP",
            0, 1, 2, 3, 4, 5, 6  # 数值形式
        ]
        
        successful_directions = []
        
        for direction in directions_to_test:
            print(f"\n[方向测试] 测试方向: {direction}")
            
            payload = {
                "action_name": "slamtec.agent.actions.MoveByAction",
                "options": {
                    "direction": direction
                }
            }
            
            success = await self._send_movebyaction(payload, f"方向-{direction}")
            if success:
                successful_directions.append(direction)
            
            # 短暂等待
            await asyncio.sleep(1)
        
        print(f"\n{'='*60}")
        print("方向测试结果")
        print(f"{'='*60}")
        print(f"成功的方向值: {successful_directions}")
        print(f"总成功数: {len(successful_directions)}/{len(directions_to_test)}")
        
        return successful_directions
    
    async def test_high_frequency_control(self, duration_seconds=10):
        """测试高频短时间MoveByAction控制（Pure Pursuit切片方案）"""
        if not await self.connect():
            print("[ERROR] 无法连接底盘")
            return
        
        print(f"\n{'='*80}")
        print("测试高频短时间MoveByAction控制")
        print("方案：duration设很小 + 高频调用 = 准连续控制")
        print(f"测试时长：{duration_seconds}秒")
        print(f"{'='*80}")
        
        # 测试参数
        short_duration = 50  # 50ms时间切片
        frequency = 20       # 20Hz调用频率
        
        # 定义测试运动序列（模拟Pure Pursuit）
        motion_sequence = [
            {"direction": 0, "duration": short_duration},  # 前进
            {"direction": 0, "duration": short_duration},  # 前进
            {"theta": 0.3, "duration": short_duration},    # 右转
            {"direction": 0, "duration": short_duration},  # 前进
            {"theta": -0.3, "duration": short_duration},   # 左转
            {"direction": 0, "duration": short_duration},  # 前进
        ]
        
        print(f"参数设置:")
        print(f"  时间切片: {short_duration}ms")
        print(f"  调用频率: {frequency}Hz")
        print(f"  运动序列: {len(motion_sequence)}种动作循环")
        
        start_pose = await self.get_current_pose()
        if start_pose:
            print(f"开始位姿: ({start_pose['x']:.3f}, {start_pose['y']:.3f}, {start_pose['yaw']:.3f})")
        
        print(f"\n开始高频短时间控制测试...")
        
        success_count = 0
        failed_count = 0
        start_time = time.time()
        cycle_count = 0
        
        try:
            while time.time() - start_time < duration_seconds:
                cycle_start_time = time.time()
                
                # 循环执行运动序列
                for i, motion in enumerate(motion_sequence):
                    if time.time() - start_time >= duration_seconds:
                        break
                    
                    loop_start = time.time()
                    
                    # 构建payload
                    payload = {
                        "action_name": "slamtec.agent.actions.MoveByAction",
                        "options": motion
                    }
                    
                    try:
                        response = await self.client.post(
                            f"{self.base_url}/api/core/motion/v1/actions",
                            json=payload
                        )
                        
                        if response.status_code == 200:
                            success_count += 1
                        else:
                            failed_count += 1
                            print(f"[ERROR] 动作{i}失败: {response.status_code}")
                    
                    except Exception as e:
                        failed_count += 1
                        print(f"[ERROR] 动作{i}异常: {e}")
                    
                    # 控制时间间隔（等待动作完成）
                    elapsed = time.time() - loop_start
                    wait_time = max(0, (short_duration/1000.0) - elapsed)
                    if wait_time > 0:
                        await asyncio.sleep(wait_time)
                
                cycle_count += 1
                cycle_time = time.time() - cycle_start_time
                
                if cycle_count % 5 == 0:  # 每5个循环显示一次状态
                    elapsed = time.time() - start_time
                    print(f"[{elapsed:.1f}s] 完成{cycle_count}个周期, 成功{success_count}次")
        
        except KeyboardInterrupt:
            print(f"\n[INFO] 用户中断测试")
        
        # 停止运动
        await self.stop_all_actions()
        
        # 获取最终位姿
        end_pose = await self.get_current_pose()
        
        # 显示测试结果
        total_time = time.time() - start_time
        actual_frequency = success_count / total_time if total_time > 0 else 0
        
        print(f"\n{'='*60}")
        print("高频短时间控制测试结果")
        print(f"{'='*60}")
        print(f"测试时长: {total_time:.1f}秒")
        print(f"完成周期: {cycle_count}个")
        print(f"成功指令: {success_count}次") 
        print(f"失败指令: {failed_count}次")
        print(f"实际频率: {actual_frequency:.1f} Hz")
        print(f"成功率: {success_count/(success_count+failed_count)*100:.1f}%" if (success_count+failed_count) > 0 else "N/A")
        
        if start_pose and end_pose:
            dx = end_pose['x'] - start_pose['x']
            dy = end_pose['y'] - start_pose['y']
            distance = (dx*dx + dy*dy)**0.5
            dyaw = end_pose['yaw'] - start_pose['yaw']
            
            print(f"\n运动效果:")
            print(f"起始位姿: ({start_pose['x']:.3f}, {start_pose['y']:.3f}, {start_pose['yaw']:.3f})")
            print(f"结束位姿: ({end_pose['x']:.3f}, {end_pose['y']:.3f}, {end_pose['yaw']:.3f})")
            print(f"总位移: {distance:.3f}m")
            print(f"角度变化: {dyaw:.3f}rad ({dyaw*180/3.14159:.1f}°)")
            print(f"平均速度: {distance/total_time:.3f}m/s")
        
        if success_count > cycle_count * len(motion_sequence) * 0.8:
            print(f"\n✅ 高频短时间控制测试成功！")
            print(f"💡 该方案可用于Pure Pursuit路径跟踪")
            print(f"🔧 建议优化：调整duration和运动序列")
        else:
            print(f"\n❌ 高频短时间控制测试效果不佳")
            print(f"💡 建议：增加duration或降低频率")
        
        print(f"{'='*60}")
    
    async def test_pure_pursuit_simulation(self, target_x=2.0, target_y=1.0):
        """模拟Pure Pursuit算法的MoveByAction实现"""
        if not await self.connect():
            print("[ERROR] 无法连接底盘")
            return
        
        print(f"\n{'='*80}")
        print("Pure Pursuit算法模拟测试")
        print("使用高频短时间MoveByAction实现路径跟踪")
        print(f"目标点: ({target_x:.1f}, {target_y:.1f})")
        print(f"{'='*80}")
        
        duration_ms = 100  # 100ms时间切片
        goal_tolerance = 0.1  # 到达容忍距离
        max_iterations = 200  # 最大迭代次数
        
        iteration = 0
        
        try:
            while iteration < max_iterations:
                iteration += 1
                
                # 获取当前位姿
                current_pose = await self.get_current_pose()
                if not current_pose:
                    print("[ERROR] 无法获取位姿")
                    break
                
                current_x = current_pose['x']
                current_y = current_pose['y'] 
                current_yaw = current_pose['yaw']
                
                # 计算到目标的距离和角度
                dx = target_x - current_x
                dy = target_y - current_y
                distance = (dx*dx + dy*dy)**0.5
                
                # 检查是否到达目标
                if distance < goal_tolerance:
                    print(f"\n✅ 到达目标！距离: {distance:.3f}m")
                    break
                
                # 计算目标角度
                target_angle = math.atan2(dy, dx)
                angle_error = target_angle - current_yaw
                
                # 角度归一化到[-π, π]
                while angle_error > math.pi:
                    angle_error -= 2 * math.pi
                while angle_error < -math.pi:
                    angle_error += 2 * math.pi
                
                # 决定运动策略
                payload = None
                action_desc = ""
                
                if abs(angle_error) > 0.2:  # 需要转向
                    if angle_error > 0:  # 左转
                        payload = {
                            "action_name": "slamtec.agent.actions.MoveByAction",
                            "options": {
                                "direction": 3,  # 左转
                                "duration": duration_ms
                            }
                        }
                        action_desc = "左转"
                    else:  # 右转
                        payload = {
                            "action_name": "slamtec.agent.actions.MoveByAction", 
                            "options": {
                                "direction": 2,  # 右转
                                "duration": duration_ms
                            }
                        }
                        action_desc = "右转"
                else:  # 前进
                    payload = {
                        "action_name": "slamtec.agent.actions.MoveByAction",
                        "options": {
                            "direction": 0,  # 前进
                            "duration": duration_ms
                        }
                    }
                    action_desc = "前进"
                
                # 发送指令
                try:
                    response = await self.client.post(
                        f"{self.base_url}/api/core/motion/v1/actions",
                        json=payload
                    )
                    
                    if response.status_code == 200:
                        if iteration % 10 == 0:  # 每10次显示一次状态
                            print(f"[{iteration}] 位置:({current_x:.2f},{current_y:.2f}) 距离:{distance:.2f}m 角度误差:{angle_error:.2f}rad 动作:{action_desc}")
                    else:
                        print(f"[ERROR] 第{iteration}次指令失败: {response.status_code}")
                
                except Exception as e:
                    print(f"[ERROR] 第{iteration}次异常: {e}")
                
                # 等待动作完成
                await asyncio.sleep(duration_ms / 1000.0)
        
        except KeyboardInterrupt:
            print(f"\n[INFO] 用户中断Pure Pursuit测试")
        
        finally:
            await self.stop_all_actions()
            
            # 显示最终结果
            final_pose = await self.get_current_pose()
            if final_pose:
                final_distance = ((target_x - final_pose['x'])**2 + (target_y - final_pose['y'])**2)**0.5
                print(f"\n📊 Pure Pursuit测试结果:")
                print(f"   目标位置: ({target_x:.3f}, {target_y:.3f})")
                print(f"   最终位置: ({final_pose['x']:.3f}, {final_pose['y']:.3f})")
                print(f"   最终距离: {final_distance:.3f}m")
                print(f"   迭代次数: {iteration}")
                
                if final_distance < goal_tolerance:
                    print(f"   ✅ 导航成功！")
                else:
                    print(f"   ⚠️  未完全到达目标")
    
    async def calibrate_motion_model(self, test_duration=500):
        """运动模型标定 - 测量实际位姿变化"""
        if not await self.connect():
            print("[ERROR] 无法连接底盘")
            return None
        
        print(f"\n{'='*80}")
        print("运动模型标定测试")
        print("目标：建立MoveByAction指令与实际位姿变化的映射关系")
        print(f"测试duration: {test_duration}ms")
        print(f"{'='*80}")
        
        # 定义标定测试
        calibration_tests = [
            {"name": "前进", "action": {"direction": 0, "duration": test_duration}},
            {"name": "后退", "action": {"direction": 1, "duration": test_duration}},
            {"name": "右转", "action": {"direction": 2, "duration": test_duration}},
            {"name": "左转", "action": {"direction": 3, "duration": test_duration}},
            {"name": "角速度+0.3", "action": {"theta": 0.3, "duration": test_duration}},
            {"name": "角速度-0.3", "action": {"theta": -0.3, "duration": test_duration}},
            {"name": "角速度+0.5", "action": {"theta": 0.5, "duration": test_duration}},
            {"name": "角速度-0.5", "action": {"theta": -0.5, "duration": test_duration}},
        ]
        
        motion_data = {}
        
        for test in calibration_tests:
            test_name = test["name"]
            action = test["action"]
            
            print(f"\n--- 标定测试: {test_name} ---")
            print(f"指令: {action}")
            
            # 多次测试求平均值
            position_changes = []
            angle_changes = []
            
            for trial in range(3):  # 每个动作测试3次
                print(f"\n[第{trial+1}次测试]")
                
                # 获取初始位姿
                start_pose = await self.get_current_pose()
                if not start_pose:
                    print(f"[ERROR] 无法获取初始位姿")
                    continue
                
                print(f"起始位姿: x={start_pose['x']:.6f}, y={start_pose['y']:.6f}, yaw={start_pose['yaw']:.6f}")
                
                # 执行动作
                payload = {
                    "action_name": "slamtec.agent.actions.MoveByAction",
                    "options": action
                }
                
                try:
                    response = await self.client.post(
                        f"{self.base_url}/api/core/motion/v1/actions",
                        json=payload
                    )
                    
                    if response.status_code != 200:
                        print(f"[ERROR] 动作执行失败: {response.status_code}")
                        continue
                    
                    # 等待动作完成 + 稳定时间
                    await asyncio.sleep((test_duration / 1000.0) + 0.5)
                    
                    # 获取结束位姿
                    end_pose = await self.get_current_pose()
                    if not end_pose:
                        print(f"[ERROR] 无法获取结束位姿")
                        continue
                    
                    print(f"结束位姿: x={end_pose['x']:.6f}, y={end_pose['y']:.6f}, yaw={end_pose['yaw']:.6f}")
                    
                    # 计算位姿变化
                    dx = end_pose['x'] - start_pose['x']
                    dy = end_pose['y'] - start_pose['y']
                    position_change = (dx*dx + dy*dy)**0.5
                    
                    # 角度变化（处理-π到π的跳跃）
                    angle_change = end_pose['yaw'] - start_pose['yaw']
                    while angle_change > math.pi:
                        angle_change -= 2 * math.pi
                    while angle_change < -math.pi:
                        angle_change += 2 * math.pi
                    
                    print(f"位移: {position_change:.6f}m, dx={dx:.6f}, dy={dy:.6f}")
                    print(f"角度变化: {angle_change:.6f}rad ({math.degrees(angle_change):.3f}°)")
                    
                    position_changes.append({
                        'distance': position_change,
                        'dx': dx,
                        'dy': dy
                    })
                    angle_changes.append(angle_change)
                    
                    # 测试间隔
                    print("等待3秒后进行下次测试...")
                    await asyncio.sleep(3)
                
                except Exception as e:
                    print(f"[ERROR] 测试异常: {e}")
                    continue
            
            # 计算平均值
            if position_changes and angle_changes:
                avg_distance = sum(p['distance'] for p in position_changes) / len(position_changes)
                avg_dx = sum(p['dx'] for p in position_changes) / len(position_changes)
                avg_dy = sum(p['dy'] for p in position_changes) / len(position_changes)
                avg_angle = sum(angle_changes) / len(angle_changes)
                
                # 计算标准差
                distance_std = (sum((p['distance'] - avg_distance)**2 for p in position_changes) / len(position_changes))**0.5 if len(position_changes) > 1 else 0
                angle_std = (sum((a - avg_angle)**2 for a in angle_changes) / len(angle_changes))**0.5 if len(angle_changes) > 1 else 0
                
                motion_data[test_name] = {
                    'action': action,
                    'avg_distance': avg_distance,
                    'avg_dx': avg_dx,
                    'avg_dy': avg_dy,
                    'avg_angle': avg_angle,
                    'distance_std': distance_std,
                    'angle_std': angle_std,
                    'trials': len(position_changes)
                }
                
                print(f"\n=== {test_name} 标定结果 ===")
                print(f"平均位移: {avg_distance:.6f}m ±{distance_std:.6f}")
                print(f"平均dx: {avg_dx:.6f}m, dy: {avg_dy:.6f}m")
                print(f"平均角度变化: {avg_angle:.6f}rad ({math.degrees(avg_angle):.3f}°) ±{math.degrees(angle_std):.3f}°")
                print(f"测试次数: {len(position_changes)}")
            else:
                print(f"[WARNING] {test_name} 测试失败，无有效数据")
        
        # 显示完整标定报告
        print(f"\n{'='*80}")
        print("运动模型标定报告")
        print(f"测试duration: {test_duration}ms")
        print(f"{'='*80}")
        
        if motion_data:
            for test_name, data in motion_data.items():
                print(f"\n【{test_name}】")
                print(f"  指令: {data['action']}")
                print(f"  平均位移: {data['avg_distance']:.6f}m (±{data['distance_std']:.6f})")
                print(f"  平均方向: dx={data['avg_dx']:.6f}m, dy={data['avg_dy']:.6f}m")
                print(f"  平均角度变化: {data['avg_angle']:.6f}rad ({math.degrees(data['avg_angle']):.3f}°)")
                print(f"  角度标准差: ±{math.degrees(data['angle_std']):.3f}°")
                print(f"  测试次数: {data['trials']}")
                
                # 计算线性和角速度
                time_s = test_duration / 1000.0
                linear_velocity = data['avg_distance'] / time_s
                angular_velocity = data['avg_angle'] / time_s
                print(f"  等效线速度: {linear_velocity:.6f} m/s")
                print(f"  等效角速度: {angular_velocity:.6f} rad/s ({math.degrees(angular_velocity):.3f} °/s)")
            
            # 生成运动模型参数
            print(f"\n{'='*60}")
            print("建议的运动模型参数 (用于Pure Pursuit)")
            print(f"{'='*60}")
            
            # 找到前进的数据
            forward_data = motion_data.get('前进')
            if forward_data:
                linear_speed = forward_data['avg_distance'] / (test_duration / 1000.0)
                print(f"前进线速度: {linear_speed:.6f} m/s")
                print(f"建议前进duration: {int(1000 * 0.1 / linear_speed)}ms (移动0.1m)")
            
            # 找到转向数据
            left_data = motion_data.get('左转')
            right_data = motion_data.get('右转')
            if left_data and right_data:
                left_angular_speed = abs(left_data['avg_angle']) / (test_duration / 1000.0)
                right_angular_speed = abs(right_data['avg_angle']) / (test_duration / 1000.0)
                avg_turn_speed = (left_angular_speed + right_angular_speed) / 2
                print(f"转向角速度: {avg_turn_speed:.6f} rad/s ({math.degrees(avg_turn_speed):.3f} °/s)")
                print(f"建议转向duration: {int(1000 * 0.1 / avg_turn_speed)}ms (转向0.1rad)")
            
            # theta参数分析
            theta_tests = [(k, v) for k, v in motion_data.items() if 'theta' in v['action']]
            if theta_tests:
                print(f"\ntheta参数分析:")
                for test_name, data in theta_tests:
                    commanded_theta = data['action']['theta']
                    actual_angular_speed = data['avg_angle'] / (test_duration / 1000.0)
                    efficiency = actual_angular_speed / commanded_theta if commanded_theta != 0 else 0
                    print(f"  {test_name}: 指令{commanded_theta:.1f} → 实际{actual_angular_speed:.6f} (效率{efficiency:.3f})")
        else:
            print("无有效标定数据")
        
        print(f"{'='*80}")
        return motion_data
    
    async def _send_movebyaction(self, payload, format_name):
        """发送MoveByAction请求"""
        if not self.connected:
            print(f"[ERROR] {format_name}: 未连接到底盘")
            return False
        
        try:
            print(f"[{format_name}] 发送payload:")
            print(f"  {json.dumps(payload, indent=2, ensure_ascii=False)}")
            
            # 获取发送前的位姿
            start_pose = await self.get_current_pose()
            if start_pose:
                print(f"[{format_name}] 发送前位姿: ({start_pose['x']:.3f}, {start_pose['y']:.3f}, {start_pose['yaw']:.3f})")
            
            # 发送请求
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            print(f"[{format_name}] HTTP状态码: {response.status_code}")
            
            if response.status_code == 200:
                result = response.json()
                print(f"[{format_name}] 响应内容: {json.dumps(result, indent=2, ensure_ascii=False)}")
                
                action_id = result.get('action_id')
                if action_id:
                    print(f"[SUCCESS] {format_name}: Action创建成功 - ID: {action_id}")
                    
                    # 等待一段时间观察运动效果
                    print(f"[{format_name}] 等待2秒观察运动效果...")
                    await asyncio.sleep(2)
                    
                    # 停止运动
                    await self.stop_all_actions()
                    
                    # 获取结束后的位姿
                    end_pose = await self.get_current_pose()
                    if end_pose and start_pose:
                        dx = end_pose['x'] - start_pose['x']
                        dy = end_pose['y'] - start_pose['y']
                        distance = (dx*dx + dy*dy)**0.5
                        dyaw = end_pose['yaw'] - start_pose['yaw']
                        print(f"[{format_name}] 实际运动: 位移{distance:.3f}m, 角度变化{dyaw:.3f}rad")
                    
                    return True
                else:
                    print(f"[ERROR] {format_name}: 未获取到Action ID")
                    return False
            else:
                print(f"[ERROR] {format_name}: 请求失败")
                if response.text:
                    print(f"[ERROR] {format_name}: 错误详情: {response.text}")
                return False
                
        except Exception as e:
            print(f"[ERROR] {format_name}: 异常 - {e}")
            return False
    
    async def run_all_tests(self):
        """运行所有格式测试"""
        if not await self.connect():
            print("[ERROR] 无法连接底盘")
            return
        
        print("="*80)
        print("开始MoveByAction接口格式测试")
        print("官方描述：遥控移动,需要定时调用以达到连续运动效果")
        print("测试目标：找到正确的参数格式用于Pure Pursuit路径跟踪")
        print("="*80)
        
        # 定义测试参数（基于正确格式）
        test_direction = 0           # 0=前进
        test_theta = 0.3            # 0.3 rad/s 角速度
        test_duration = 1000        # 1000ms 测试时间
        
        # 依次测试各种格式
        test_functions = [
            lambda: self.test_movebyaction_format_1(test_direction),
            lambda: self.test_movebyaction_format_2(test_theta), 
            lambda: self.test_movebyaction_format_3(test_direction, test_duration),
            lambda: self.test_movebyaction_format_4(),  # 后退测试
            lambda: self.test_movebyaction_format_5(test_theta, test_duration),
            lambda: self.test_movebyaction_format_6()   # 默认duration
        ]
        
        successful_formats = []
        failed_formats = []
        
        for i, test_func in enumerate(test_functions, 1):
            print(f"\n{'='*60}")
            print(f"执行测试 {i}/{len(test_functions)}")
            
            try:
                success = await test_func()
                if success:
                    successful_formats.append(f"格式{i}")
                else:
                    failed_formats.append(f"格式{i}")
                
                # 测试间隔
                print(f"等待3秒后进行下一个测试...")
                await asyncio.sleep(3)
                
            except KeyboardInterrupt:
                print(f"\n[INFO] 用户中断测试")
                break
            except Exception as e:
                print(f"[ERROR] 测试{i}异常: {e}")
                failed_formats.append(f"格式{i}")
        
        # 显示测试结果
        print(f"\n{'='*80}")
        print("MoveByAction接口测试结果")
        print(f"{'='*80}")
        print(f"成功格式: {successful_formats if successful_formats else '无'}")
        print(f"失败格式: {failed_formats if failed_formats else '无'}")
        
        if successful_formats:
            print(f"\n✅ 找到 {len(successful_formats)} 种有效格式！")
            print("💡 建议：选择最简单的成功格式用于Pure Pursuit实现")
        else:
            print(f"\n❌ 未找到有效格式")
            print("💡 建议：检查API文档或联系技术支持")
        
        print(f"{'='*80}")
    
    async def test_continuous_movebyaction(self, duration_seconds=10):
        """测试连续调用MoveByAction（模拟Pure Pursuit场景）"""
        if not await self.connect():
            print("[ERROR] 无法连接底盘")
            return
        
        print(f"\n{'='*80}")
        print("测试连续调用MoveByAction（Pure Pursuit模拟）")
        print("官方要求：需要定时调用以达到连续运动效果")
        print(f"测试时长：{duration_seconds}秒，频率：10Hz")
        print(f"{'='*80}")
        
        # 使用正确的方向控制格式
        payload = {
            "action_name": "slamtec.agent.actions.MoveByAction",
            "options": {
                "direction": 0,  # 0=前进
                "duration": 100  # 100ms短时间切片
            }
        }
        
        print(f"使用payload格式: {json.dumps(payload, indent=2, ensure_ascii=False)}")
        
        start_pose = await self.get_current_pose()
        if start_pose:
            print(f"开始位姿: ({start_pose['x']:.3f}, {start_pose['y']:.3f}, {start_pose['yaw']:.3f})")
        
        print(f"\n开始连续发送MoveByAction命令...")
        
        success_count = 0
        failed_count = 0
        start_time = time.time()
        
        try:
            while time.time() - start_time < duration_seconds:
                loop_start = time.time()
                
                try:
                    response = await self.client.post(
                        f"{self.base_url}/api/core/motion/v1/actions",
                        json=payload
                    )
                    
                    if response.status_code == 200:
                        success_count += 1
                        if success_count % 20 == 0:  # 每2秒显示一次状态
                            elapsed = time.time() - start_time
                            print(f"[{elapsed:.1f}s] 成功发送 {success_count} 次命令")
                    else:
                        failed_count += 1
                        print(f"[ERROR] 命令失败: {response.status_code}")
                
                except Exception as e:
                    failed_count += 1
                    print(f"[ERROR] 发送异常: {e}")
                
                # 控制频率为10Hz (每100ms一次)
                elapsed = time.time() - loop_start
                sleep_time = max(0, 0.1 - elapsed)
                if sleep_time > 0:
                    await asyncio.sleep(sleep_time)
        
        except KeyboardInterrupt:
            print(f"\n[INFO] 用户中断测试")
        
        # 停止运动
        await self.stop_all_actions()
        
        # 获取最终位姿
        end_pose = await self.get_current_pose()
        
        # 显示测试结果
        total_time = time.time() - start_time
        actual_frequency = success_count / total_time if total_time > 0 else 0
        
        print(f"\n{'='*60}")
        print("连续调用测试结果")
        print(f"{'='*60}")
        print(f"测试时长: {total_time:.1f}秒")
        print(f"成功发送: {success_count} 次")
        print(f"失败次数: {failed_count} 次")
        print(f"实际频率: {actual_frequency:.1f} Hz")
        print(f"成功率: {success_count/(success_count+failed_count)*100:.1f}%" if (success_count+failed_count) > 0 else "N/A")
        
        if start_pose and end_pose:
            dx = end_pose['x'] - start_pose['x']
            dy = end_pose['y'] - start_pose['y']
            distance = (dx*dx + dy*dy)**0.5
            dyaw = end_pose['yaw'] - start_pose['yaw']
            
            print(f"\n运动效果:")
            print(f"起始位姿: ({start_pose['x']:.3f}, {start_pose['y']:.3f}, {start_pose['yaw']:.3f})")
            print(f"结束位姿: ({end_pose['x']:.3f}, {end_pose['y']:.3f}, {end_pose['yaw']:.3f})")
            print(f"总位移: {distance:.3f}m")
            print(f"角度变化: {dyaw:.3f}rad ({dyaw*180/3.14159:.1f}°)")
            print(f"平均速度: {distance/total_time:.3f}m/s")
        
        if success_count > 0:
            print(f"\n✅ MoveByAction连续调用测试成功！")
            print(f"💡 该接口适合用于Pure Pursuit路径跟踪")
        else:
            print(f"\n❌ MoveByAction连续调用测试失败")
        
        print(f"{'='*60}")
    
    async def interactive_test(self):
        """交互式测试模式"""
        if not await self.connect():
            print("[ERROR] 无法连接底盘")
            return
        
        print("\n=== MoveByAction交互式测试模式 ===")
        print("可手动输入速度参数进行测试")
        
        while True:
            try:
                print(f"\n请输入测试参数:")
                linear_str = input("线速度 (m/s, 默认0.1): ").strip()
                angular_str = input("角速度 (rad/s, 默认0.0): ").strip()
                
                linear_vel = float(linear_str) if linear_str else 0.1
                angular_vel = float(angular_str) if angular_str else 0.0
                
                print(f"\n选择测试格式:")
                print("1. 标准方向格式 (direction)")
                print("2. 角速度格式 (theta)") 
                print("3. 方向+自定义时间格式")
                print("4. 后退测试 (已验证成功)")
                print("5. 角速度+长时间格式")
                print("6. 默认500ms格式")
                print("a. 测试所有格式") 
                print("d. 测试各种方向值")
                print("c. 连续调用测试 (Pure Pursuit模拟)")
                print("h. 高频短时间控制测试")
                print("p. Pure Pursuit算法模拟")
                print("m. 运动模型标定测试 ⭐")
                print("q. 退出")
                
                choice = input("请选择: ").strip().lower()
                
                if choice == 'q':
                    break
                elif choice == 'a':
                    await self.run_all_tests()
                elif choice == 'd':
                    await self.test_direction_values()
                elif choice == 'c':
                    duration = input("测试时长(秒,默认10): ").strip()
                    duration = int(duration) if duration.isdigit() else 10
                    await self.test_continuous_movebyaction(duration)
                elif choice == 'h':
                    duration = input("测试时长(秒,默认10): ").strip()
                    duration = int(duration) if duration.isdigit() else 10
                    await self.test_high_frequency_control(duration)
                elif choice == 'p':
                    try:
                        x_str = input("目标X坐标(默认2.0): ").strip()
                        y_str = input("目标Y坐标(默认1.0): ").strip()
                        x = float(x_str) if x_str else 2.0
                        y = float(y_str) if y_str else 1.0
                        await self.test_pure_pursuit_simulation(x, y)
                    except ValueError:
                        print("[ERROR] 坐标格式错误")
                        await self.test_pure_pursuit_simulation()
                elif choice == 'm':
                    duration = input("标定duration(ms,默认500): ").strip()
                    duration = int(duration) if duration.isdigit() else 500
                    await self.calibrate_motion_model(duration)
                elif choice in ['1', '2', '3', '4', '5', '6']:
                    format_num = int(choice)
                    
                    # 为每个格式准备合适的参数
                    if format_num == 1:  # 标准方向格式
                        direction = input("方向(0=前进,1=后退,2=右转,3=左转, 默认0): ").strip()
                        direction = int(direction) if direction.isdigit() and int(direction) in [0,1,2,3] else 0
                        await self.test_movebyaction_format_1(direction)
                        
                    elif format_num == 2:  # 角速度格式
                        theta = input("角速度(rad/s, 默认0.3): ").strip()
                        theta = float(theta) if theta else 0.3
                        await self.test_movebyaction_format_2(theta)
                        
                    elif format_num == 3:  # 方向+时间格式
                        direction = input("方向(0-3, 默认0): ").strip()
                        direction = int(direction) if direction.isdigit() and int(direction) in [0,1,2,3] else 0
                        duration = input("持续时间(ms, 默认1000): ").strip()
                        duration = int(duration) if duration.isdigit() else 1000
                        await self.test_movebyaction_format_3(direction, duration)
                        
                    elif format_num == 4:  # 后退测试
                        await self.test_movebyaction_format_4()
                        
                    elif format_num == 5:  # 角速度+长时间
                        theta = input("角速度(rad/s, 默认0.3): ").strip()
                        theta = float(theta) if theta else 0.3
                        duration = input("持续时间(ms, 默认1500): ").strip()
                        duration = int(duration) if duration.isdigit() else 1500
                        await self.test_movebyaction_format_5(theta, duration)
                        
                    elif format_num == 6:  # 默认duration
                        await self.test_movebyaction_format_6()
                else:
                    print("无效选择")
                    
            except ValueError:
                print("[ERROR] 输入格式错误，请输入数字")
            except KeyboardInterrupt:
                print("\n[INFO] 退出交互模式")
                break
            except Exception as e:
                print(f"[ERROR] 测试异常: {e}")


async def main():
    """主函数"""
    import sys
    
    # 解析命令行参数
    ip = "192.168.31.211"
    if len(sys.argv) > 1:
        if sys.argv[1].replace('.', '').isdigit():
            ip = sys.argv[1]
    
    tester = MoveByActionTester(ip)
    
    # 选择运行模式
    if len(sys.argv) > 2:
        if sys.argv[2] == "--interactive":
            await tester.interactive_test()
        elif sys.argv[2] == "--continuous":
            duration = 10
            if len(sys.argv) > 3 and sys.argv[3].isdigit():
                duration = int(sys.argv[3])
            await tester.test_continuous_movebyaction(duration)
        elif sys.argv[2] == "--directions":
            await tester.test_direction_values()
        elif sys.argv[2] == "--high-freq":
            duration = 10
            if len(sys.argv) > 3 and sys.argv[3].isdigit():
                duration = int(sys.argv[3])
            await tester.test_high_frequency_control(duration)
        elif sys.argv[2] == "--pure-pursuit":
            target_x = 2.0
            target_y = 1.0
            if len(sys.argv) > 4:
                try:
                    target_x = float(sys.argv[3])
                    target_y = float(sys.argv[4])
                except ValueError:
                    pass
            await tester.test_pure_pursuit_simulation(target_x, target_y)
        elif sys.argv[2] == "--calibrate":
            duration = 500
            if len(sys.argv) > 3 and sys.argv[3].isdigit():
                duration = int(sys.argv[3])
            await tester.calibrate_motion_model(duration)
        else:
            await tester.run_all_tests()
    else:
        await tester.run_all_tests()
    
    await tester.disconnect()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n[INFO] 程序被用户中断")
    except Exception as e:
        print(f"[ERROR] 程序运行错误: {e}")
        import traceback
        traceback.print_exc()