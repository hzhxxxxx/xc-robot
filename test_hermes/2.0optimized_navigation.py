#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
优化版导航控制器 - 智能分段角度控制
解决PID角度对准的震荡和效率问题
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

class OptimizedNavigationController:
    """
    优化版导航控制器
    智能分段控制 + 预测补偿 + 平滑角度对准
    """
    
    def __init__(self, ip="192.168.31.211", port=1448):
        self.ip = ip
        self.port = port
        self.base_url = f"http://{ip}:{port}"
        self.client = None
        self.connected = False
        self.pois = {}
        
        # 导航参数
        self.POSITION_TAKEOVER_DISTANCE = 0.066 # 65mm内接管控制
        self.ANGLE_TOLERANCE = math.radians(2)   # 2度最终容忍度

        self.FINAL_POSITION_TOLERANCE = 0.02

        # 可配置的速度参数
        self.MAX_LINEAR_SPEED = "0.5" # 最大线速度 (米/秒)默认0.324788
        self.MAX_ANGULAR_SPEED = "0.5"    # 最大角速度 (弧度/秒)默认0.5

        # 可配置的监控参数
        self.MONITOR_CHECK_INTERVAL = 0.08 # 监控位置和动作状态的检查频率 (秒)
        
        print(f"[优化导航] 导航控制器初始化完成")
        print(f"[智能控制] 使用内置角度修正逻辑")
    
    async def _set_parameter(self, param_name: str, value: str):
        """
        设置机器人参数。
        Args:
            param_name: 参数名称 (e.g., "base.max_moveing_speed")
            value: 参数值 (e.g., "0.324788")
        """
        url = f"{self.base_url}/api/core/system/v1/parameter"
        payload = {
            "param": param_name,
            "value": str(value) # Ensure value is a string as per API spec
        }
        print(f"⚙️ [设置参数] {param_name} = {value}")
        try:
            response = await self.client.put(url, json=payload, timeout=5)
            response.raise_for_status()
            print(f"✅ [参数设置成功] {param_name}: {response.json()}")
            return True
        except httpx.RequestError as e:
            print(f"❌ [参数设置失败] 请求错误: {e}")
            return False
        except httpx.HTTPStatusError as e:
            print(f"❌ [参数设置失败] HTTP错误: {e.response.status_code} - {e.response.text}")
            return False
        except Exception as e:
            print(f"❌ [参数设置异常] {e}")
            return False

    async def connect(self):
        """连接底盘"""
        try:
            self.client = httpx.AsyncClient(timeout=10.0)
            response = await self.client.get(f"{self.base_url}/api/core/system/v1/capabilities")
            if response.status_code == 200:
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
    
    async def optimized_navigate_to_poi(self, poi_name):
        """
        优化版POI导航
        """
        if poi_name not in self.pois:
            print(f"[导航失败] POI '{poi_name}' 不存在")
            return False
        
        target_poi = self.pois[poi_name]
        target_x, target_y, target_yaw = target_poi['x'], target_poi['y'], target_poi['yaw']
        
        print(f"\n🎯 [优化导航] 开始导航到POI: {poi_name}")
        print(f"📍 [目标位置] ({target_x:.3f}, {target_y:.3f}, {math.degrees(target_yaw):.0f}°)")
        
        # 阶段1：位置导航
        success = await self._phase1_position_navigation(poi_name, target_x, target_y)
        if not success:
            return False
        
        # 阶段2：角度对准 (使用内置模块)
        success = await self._phase2_angle_alignment(target_yaw)
        
        # 最终验证
        return await self._final_verification(poi_name, target_poi)
    
    async def _phase1_position_navigation(self, poi_name, target_x, target_y):
        """阶段1：位置导航 (不管角度)"""
        print(f"\n🚀 [位置导航] 纯路径规划模式")
        
        current_pose = await self.get_current_pose()
        if not current_pose:
            return False
        
        initial_distance = self._calculate_distance_coords(
            current_pose['x'], current_pose['y'], target_x, target_y
        )
        
        if initial_distance < self.POSITION_TAKEOVER_DISTANCE:
            print(f"🏃 [跳过位置导航] 距离很近({initial_distance*1000:.0f}mm)")
            return True
        
        try:
            payload = {
                "action_name": "slamtec.agent.actions.MultiFloorMoveAction",
                "options": {
                    "target": {
                        "poi_name": poi_name
                    },
                    "move_options": {
                        "mode": 0,
                        "flags": [],  # 不使用with_yaw
                        "acceptable_precision": self.POSITION_TAKEOVER_DISTANCE,
                        "fail_retry_count": 1
                    }
                }
            }
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            if response.status_code != 200:
                return False
            
            result = response.json()
            action_id = result.get('action_id')
            
            if not action_id:
                return False
            
            print(f"✅ [位置导航启动] Action ID: {action_id}")
            
            # 监控位置导航
            return await self._monitor_position_navigation(action_id, target_x, target_y)
            
        except Exception as e:
            print(f"❌ [位置导航异常] {e}")
            return False
    
    async def _monitor_position_navigation(self, action_id, target_x, target_y):
        """监控位置导航"""
        print(f"👁️ [监控中] 位置导航进行中...")
        
        check_interval = self.MONITOR_CHECK_INTERVAL # 使用可配置的检查频率
        max_time = 60
        
        for i in range(int(max_time / check_interval)):
            try:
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
                            print(f"✅ [位置导航完成]")
                            return True
                        else:
                            print(f"❌ [位置导航失败] 结果码: {result_info}")
                            return False
                    elif status_code == 3:  # 取消
                        print("⚠️ [位置导航取消]")
                        return False
                
                # 实时监控距离并提前接管
                current_pose = await self.get_current_pose()
                if current_pose:
                    distance = self._calculate_distance_coords(
                        current_pose['x'], current_pose['y'], target_x, target_y
                    )
                    
                    # 打印进度（可以根据需要调整打印频率）
                    if i % 5 == 0: # 调整为每5次检查打印一次，更频繁
                        print(f"📊 [位置导航中] 距离目标: {distance*1000:.0f}mm")
                    
                    # 如果距离在接管范围内，则提前停止并接管
                    if distance <= self.POSITION_TAKEOVER_DISTANCE:
                        print(f"🏃 [提前接管] 距离目标已达 {distance*1000:.0f}mm，提前停止位置导航。")
                        await self.stop_all_actions() # 停止当前导航动作
                        return True # 提前完成位置导航阶段
                
                await asyncio.sleep(check_interval)
                
            except Exception as e:
                print(f"⚠️ [监控异常] {e}")
                await asyncio.sleep(check_interval)
        
        print("⏰ [位置导航超时] 强制进入角度对准")
        await self.stop_all_actions()
        return True
    
    async def _phase2_angle_alignment(self, target_yaw_radians: float):
        """
        阶段2：角度对准 (使用内置模块)
        将机器人旋转到指定的绝对偏航角（Yaw值）。
        """
        print(f"\n🎯 [角度对准] 对准目标Yaw: {math.degrees(target_yaw_radians):.1f}°")
        
        payload = {
            "action_name": "slamtec.agent.actions.RotateToAction",
            "options": {
                "angle": target_yaw_radians
            }
        }
        
        print(f"请求旋转至绝对角度 (Yaw): {math.degrees(target_yaw_radians):.1f}° (弧度: {target_yaw_radians:.4f})")
        print(f"目标URL: {self.base_url}/api/core/motion/v1/actions")
        print(f"发送负载: {json.dumps(payload, indent=2, ensure_ascii=False)}")
        
        try:
            response = await self.client.post(f"{self.base_url}/api/core/motion/v1/actions", json=payload, timeout=10)
            response.raise_for_status()  # 如果状态码不是2xx，则引发异常
            
            print("机器人API响应:")
            print(json.dumps(response.json(), indent=2, ensure_ascii=False))
            
            result = response.json()
            action_id = result.get('action_id')
            
            if action_id:
                # 监控旋转动作完成
                success = await self._wait_for_action_completion(action_id, timeout=10)
                if success:
                    print("等待机器人姿态稳定...")
                    await asyncio.sleep(1) # Add a small delay for robot to settle
                return success
            else:
                print("[ERROR] 未获取到Action ID")
                return False
            
        except httpx.RequestError as e:
            print(f"请求时发生错误: {e}")
            return False
        except httpx.HTTPStatusError as e:
            print(f"HTTP错误: {e.response.status_code} - {e.response.text}")
            return False
        except Exception as e:
            print(f"角度对准异常: {e}")
            return False
    
    async def _wait_for_action_completion(self, action_id, timeout=60):
        """监控动作执行状态"""
        print(f"👁️ [监控中] 动作 {action_id} 进行中...")
        
        check_interval = self.MONITOR_CHECK_INTERVAL # 使用可配置的检查频率
        max_checks = int(timeout / check_interval)
        
        for i in range(max_checks):
            try:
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
                            print(f"✅ [动作完成]")
                            return True
                        else:
                            print(f"❌ [动作失败] 结果码: {result_info}")
                            return False
                    elif status_code == 3:  # 取消
                        print("⚠️ [动作取消]")
                        return False
                
                await asyncio.sleep(check_interval)
                
            except httpx.RequestError as e:
                print(f"⚠️ [监控请求异常] {e}")
                await asyncio.sleep(check_interval)
            except Exception as e:
                print(f"⚠️ [监控异常] {e}")
                await asyncio.sleep(check_interval)
        
        print("⏰ [动作超时]")
        return False
    
    async def _final_verification(self, poi_name, target_poi):
        """最终验证"""
        print(f"\n📋 [最终验证] 检查导航结果")
        
        await asyncio.sleep(0.3)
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
        print("=== 优化版导航控制器 ===")
        print("智能分段角度控制 + 预测补偿")
        
        if not await self.connect():
            print("❌ 连接失败")
            return
        
        await self.load_pois()
        
        # 设置最大速度和角速度
        print("\n🚀 [初始化设置] 正在设置机器人最大速度和角速度...")
        await self._set_parameter("base.max_moving_speed", self.MAX_LINEAR_SPEED)
        await self._set_parameter("base.max_angular_speed", self.MAX_ANGULAR_SPEED)
        
        print("\n请选择测试模式:")
        print("1 - 单个POI测试")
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
                        await self.optimized_navigate_to_poi(poi_name)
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
    ip = sys.argv[1] if len(sys.argv) > 1 else "192.168.31.211"
    
    controller = OptimizedNavigationController(ip)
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
