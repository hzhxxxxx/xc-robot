#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
测试速度控制与movebyaction集成效果
目标：让机器人连贯前进0.3米，验证动态速度调整的有效性
"""
import asyncio
import httpx
import time
import math
from datetime import datetime


class SpeedControlTester:
    """速度控制集成测试器"""
    
    def __init__(self, ip="192.168.31.211", port=1448):
        self.ip = ip
        self.port = port
        self.base_url = f"http://{ip}:{port}"
        self.client = None
        self.connected = False
        
        print(f"[测试器] 初始化: {self.base_url}")
        print(f"[目标] 测试机器人连贯前进0.3米")
    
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
                    'timestamp': datetime.now()
                }
        except Exception as e:
            print(f"[ERROR] 获取位姿失败: {e}")
        return None
    
    async def set_max_speed(self, speed: float) -> bool:
        """设置最大线速度"""
        if not self.connected:
            return False
        
        try:
            # 限制在API允许范围内: 0.05-0.7 m/s
            speed = max(0.05, min(0.7, speed))
            
            payload = {
                "param": "base.max_moving_speed",
                "value": str(speed)
            }
            
            print(f"[速度设置] 设置最大线速度: {speed:.3f} m/s")
            
            response = await self.client.put(
                f"{self.base_url}/api/core/system/v1/parameter",
                json=payload
            )
            
            if response.status_code == 200:
                print(f"[SUCCESS] ✅ 速度设置成功")
                return True
            else:
                print(f"[ERROR] 速度设置失败: {response.status_code}")
                return False
                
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
                    "direction": 0,  # 前进
                    "duration": duration_ms
                }
            }
            
            response = await self.client.post(
                f"{self.base_url}/api/core/motion/v1/actions",
                json=payload
            )
            
            success = response.status_code == 200
            if success:
                print(f"[执行] 前进 {duration_ms}ms")
            else:
                print(f"[ERROR] 前进动作失败: {response.status_code}")
            
            return success
            
        except Exception as e:
            print(f"[ERROR] 前进动作异常: {e}")
            return False
    
    async def test_continuous_forward_motion(self, target_distance: float = 0.3):
        """
        测试连贯前进运动
        
        参数:
            target_distance: 目标前进距离 (米)
        """
        print(f"\n{'='*60}")
        print(f"🚀 开始测试连贯前进运动")
        print(f"🎯 目标距离: {target_distance:.1f}米")
        print(f"{'='*60}")
        
        # 1. 记录起始位姿
        start_pose = await self.get_current_pose()
        if not start_pose:
            print("[ERROR] 无法获取起始位姿")
            return False
        
        print(f"[起始位置] ({start_pose['x']:.3f}, {start_pose['y']:.3f}, {math.degrees(start_pose['yaw']):.1f}°)")
        
        # 2. 测试不同的速度设置策略 (使用0.2-0.7有效速度范围)
        test_scenarios = [
            {
                "name": "中等速度",
                "speed": 0.3,
                "duration_ms": 300,  # 增加到300ms确保有效移动
                "iterations": 8      # 0.3m/s * 0.3s * 8次 = 0.72m理论距离
            },
            {
                "name": "较高速度", 
                "speed": 0.5,
                "duration_ms": 250,  # 250ms
                "iterations": 6      # 0.5m/s * 0.25s * 6次 = 0.75m理论距离
            },
            {
                "name": "渐进加速",
                "speed_range": (0.2, 0.6),
                "duration_ms": 250,
                "iterations": 10
            }
        ]
        
        for i, scenario in enumerate(test_scenarios):
            print(f"\n--- 测试场景 {i+1}: {scenario['name']} ---")
            
            # 获取当前位姿
            current_pose = await self.get_current_pose()
            if not current_pose:
                print("[ERROR] 无法获取当前位姿")
                continue
            
            start_x, start_y = current_pose['x'], current_pose['y']
            start_time = time.time()
            
            if scenario['name'] == "渐进加速":
                # 渐进加速测试
                speed_min, speed_max = scenario['speed_range']
                iterations = scenario['iterations']
                
                for j in range(iterations):
                    # 线性加速
                    progress = j / (iterations - 1)
                    current_speed = speed_min + (speed_max - speed_min) * progress
                    
                    # 设置速度
                    await self.set_max_speed(current_speed)
                    await asyncio.sleep(0.02)  # 短暂等待速度设置生效
                    
                    # 执行前进
                    await self.execute_move_forward(scenario['duration_ms'])
                    await asyncio.sleep(0.05)  # 动作间隔
                    
                    if j % 5 == 0:  # 每5次显示一次状态
                        pose = await self.get_current_pose()
                        if pose:
                            distance_moved = math.hypot(pose['x'] - start_x, pose['y'] - start_y)
                            print(f"  [{j:2d}/{iterations}] 速度:{current_speed:.3f}m/s, 已移动:{distance_moved:.3f}m")
            
            else:
                # 恒定速度测试
                speed = scenario['speed']
                iterations = scenario['iterations']
                
                # 设置固定速度
                await self.set_max_speed(speed)
                await asyncio.sleep(0.1)  # 等待速度设置生效
                
                for j in range(iterations):
                    # 执行前进
                    await self.execute_move_forward(scenario['duration_ms'])
                    await asyncio.sleep(0.05)  # 动作间隔
                    
                    if j % 10 == 0:  # 每10次显示一次状态
                        pose = await self.get_current_pose()
                        if pose:
                            distance_moved = math.hypot(pose['x'] - start_x, pose['y'] - start_y)
                            print(f"  [{j:2d}/{iterations}] 已移动:{distance_moved:.3f}m")
            
            # 计算最终结果
            end_time = time.time()
            final_pose = await self.get_current_pose()
            
            if final_pose:
                total_distance = math.hypot(final_pose['x'] - start_x, final_pose['y'] - start_y)
                elapsed_time = end_time - start_time
                avg_speed = total_distance / elapsed_time if elapsed_time > 0 else 0
                
                print(f"  📊 结果:")
                print(f"    实际距离: {total_distance:.3f}m (目标: {target_distance:.1f}m)")
                print(f"    耗时: {elapsed_time:.1f}s")
                print(f"    平均速度: {avg_speed:.3f}m/s")
                print(f"    距离误差: {abs(total_distance - target_distance):.3f}m")
                
                # 等待用户确认继续下一个测试
                if i < len(test_scenarios) - 1:
                    input("\n按回车键继续下一个测试...")
            
            await asyncio.sleep(1.0)  # 测试间隔
        
        # 3. 总结测试结果
        final_pose = await self.get_current_pose()
        if final_pose and start_pose:
            total_distance = math.hypot(final_pose['x'] - start_pose['x'], final_pose['y'] - start_pose['y'])
            print(f"\n🎯 测试总结:")
            print(f"起始位置: ({start_pose['x']:.3f}, {start_pose['y']:.3f})")
            print(f"最终位置: ({final_pose['x']:.3f}, {final_pose['y']:.3f})")
            print(f"总移动距离: {total_distance:.3f}m")
        
        return True
    
    async def test_basic_speed_setting(self):
        """测试基本速度设置功能"""
        print(f"\n{'='*40}")
        print(f"🧪 基本速度设置测试")
        print(f"{'='*40}")
        
        # 测试不同速度设置 (使用有效速度范围0.2-0.7)
        test_speeds = [0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
        
        for speed in test_speeds:
            success = await self.set_max_speed(speed)
            if success:
                print(f"✅ 速度 {speed:.2f}m/s 设置成功")
            else:
                print(f"❌ 速度 {speed:.2f}m/s 设置失败")
            await asyncio.sleep(0.5)
        
        print(f"✅ 基本速度设置测试完成")
    
    async def run_integration_test(self):
        """运行集成测试"""
        print("🚀 速度控制与movebyaction集成测试")
        print("目标: 验证动态速度调整与高频movebyaction的配合效果")
        
        # 连接底盘
        if not await self.connect():
            print("❌ 无法连接底盘，测试终止")
            return
        
        try:
            # 1. 基本速度设置测试
            await self.test_basic_speed_setting()
            
            # 用户确认
            input("\n按回车键开始连贯前进测试...")
            
            # 2. 连贯前进运动测试
            await self.test_continuous_forward_motion(0.3)
            
            print(f"\n🎉 集成测试完成！")
            
        except KeyboardInterrupt:
            print(f"\n⚠️ 用户中断测试")
        except Exception as e:
            print(f"❌ 测试出错: {e}")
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
    
    # 创建并运行测试器
    tester = SpeedControlTester(ip)
    await tester.run_integration_test()


if __name__ == "__main__":
    print("🔧 速度控制集成测试工具")
    print("测试动态速度调整 + 高频movebyaction的协作效果")
    
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n程序被用户中断")
    except Exception as e:
        print(f"程序错误: {e}")
        import traceback
        traceback.print_exc()