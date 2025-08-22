#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
平滑加速度曲线测试器
基于测试结果优化：渐进加速效果最好，设计多种平滑加速曲线
目标：让机器人连贯前进0.3米，通过平滑加速克服底盘惯性
"""
import asyncio
import httpx
import time
import math
from datetime import datetime


class SmoothAccelerationTester:
    """平滑加速度曲线测试器"""
    
    def __init__(self, ip="192.168.31.211", port=1448):
        self.ip = ip
        self.port = port
        self.base_url = f"http://{ip}:{port}"
        self.client = None
        self.connected = False
        
        print(f"[平滑加速测试器] 初始化: {self.base_url}")
        print(f"[目标] 通过平滑加速曲线实现精确0.3米移动")
    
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
    
    def generate_linear_acceleration_curve(self, steps: int, speed_min: float, speed_max: float):
        """生成线性加速曲线"""
        speeds = []
        for i in range(steps):
            progress = i / (steps - 1)
            speed = speed_min + (speed_max - speed_min) * progress
            speeds.append(speed)
        return speeds
    
    def generate_smooth_s_curve(self, steps: int, speed_min: float, speed_max: float):
        """生成S型平滑加速曲线 (基于正弦函数)"""
        speeds = []
        for i in range(steps):
            progress = i / (steps - 1)
            # S曲线: 0.5 * (1 - cos(π * progress))
            smooth_progress = 0.5 * (1 - math.cos(math.pi * progress))
            speed = speed_min + (speed_max - speed_min) * smooth_progress
            speeds.append(speed)
        return speeds
    
    def generate_exponential_acceleration_curve(self, steps: int, speed_min: float, speed_max: float, exp_factor: float = 2.0):
        """生成指数加速曲线"""
        speeds = []
        for i in range(steps):
            progress = i / (steps - 1)
            # 指数曲线: progress^exp_factor
            exp_progress = pow(progress, exp_factor)
            speed = speed_min + (speed_max - speed_min) * exp_progress
            speeds.append(speed)
        return speeds
    
    def generate_trapezoidal_curve(self, steps: int, speed_min: float, speed_max: float, accel_ratio: float = 0.3):
        """生成梯形加速曲线 (加速-匀速-减速)"""
        speeds = []
        accel_steps = int(steps * accel_ratio)
        decel_steps = accel_steps
        cruise_steps = steps - accel_steps - decel_steps
        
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
    
    def generate_bell_curve(self, steps: int, speed_min: float, speed_max: float):
        """生成钟形曲线 (高斯分布启发)"""
        speeds = []
        for i in range(steps):
            progress = i / (steps - 1)
            # 钟形曲线: exp(-4 * (progress - 0.5)^2)
            bell_progress = math.exp(-4 * (progress - 0.5)**2)
            speed = speed_min + (speed_max - speed_min) * bell_progress
            speeds.append(speed)
        return speeds
    
    async def test_acceleration_curve(self, curve_name: str, speeds: list, duration_ms: int, target_distance: float = 0.3):
        """测试加速度曲线"""
        print(f"\n--- 测试加速曲线: {curve_name} ---")
        print(f"步数: {len(speeds)}, 每步时长: {duration_ms}ms")
        print(f"速度范围: {min(speeds):.3f} - {max(speeds):.3f} m/s")
        
        # 获取起始位姿
        start_pose = await self.get_current_pose()
        if not start_pose:
            print("[ERROR] 无法获取起始位姿")
            return False
        
        start_x, start_y = start_pose['x'], start_pose['y']
        start_time = time.time()
        
        # 执行加速曲线
        for i, speed in enumerate(speeds):
            # 设置速度
            await self.set_max_speed(speed)
            await asyncio.sleep(0.02)  # 短暂等待速度设置生效
            
            # 执行前进
            await self.execute_move_forward(duration_ms)
            
            # 显示进度
            if i % 3 == 0 or i == len(speeds) - 1:
                pose = await self.get_current_pose()
                if pose:
                    distance_moved = math.hypot(pose['x'] - start_x, pose['y'] - start_y)
                    print(f"  [{i:2d}/{len(speeds)}] 速度:{speed:.3f}m/s, 已移动:{distance_moved:.3f}m")
            
            await asyncio.sleep(0.02)  # 动作间隔
        
        # 计算最终结果
        end_time = time.time()
        final_pose = await self.get_current_pose()
        
        if final_pose:
            total_distance = math.hypot(final_pose['x'] - start_x, final_pose['y'] - start_y)
            elapsed_time = end_time - start_time
            avg_speed = total_distance / elapsed_time if elapsed_time > 0 else 0
            
            print(f"  📊 {curve_name} 结果:")
            print(f"    实际距离: {total_distance:.3f}m (目标: {target_distance:.1f}m)")
            print(f"    耗时: {elapsed_time:.1f}s")
            print(f"    平均速度: {avg_speed:.3f}m/s")
            print(f"    距离误差: {abs(total_distance - target_distance):.3f}m")
            print(f"    误差率: {abs(total_distance - target_distance)/target_distance*100:.1f}%")
            
            return total_distance
        
        return 0
    
    async def run_smooth_acceleration_tests(self):
        """运行平滑加速度测试（用户选择曲线）"""
        print(f"\n{'='*70}")
        print(f"🚀 平滑加速度曲线测试")
        print(f"目标：通过优化的加速曲线实现精确0.6米移动")
        print(f"{'='*70}")
        
        target_distance = 0.6
        
        # 基于你的测试结果优化的参数（针对0.6米目标距离调整）
        test_configs = [
            {
                "name": "优化线性加速",
                "curve_func": self.generate_linear_acceleration_curve,
                "params": {"steps": 18, "speed_min": 0.25, "speed_max": 0.65},
                "duration_ms": 300,
                "description": "线性递增速度，稳定可靠"
            },
            {
                "name": "S型平滑加速",
                "curve_func": self.generate_smooth_s_curve,
                "params": {"steps": 20, "speed_min": 0.3, "speed_max": 0.7},
                "duration_ms": 250,
                "description": "平滑S曲线，避免突变"
            },
            {
                "name": "指数加速曲线",
                "curve_func": self.generate_exponential_acceleration_curve,
                "params": {"steps": 15, "speed_min": 0.2, "speed_max": 0.6, "exp_factor": 1.5},
                "duration_ms": 350,
                "description": "指数加速，后期快速"
            },
            {
                "name": "梯形加速曲线",
                "curve_func": self.generate_trapezoidal_curve,
                "params": {"steps": 22, "speed_min": 0.25, "speed_max": 0.65, "accel_ratio": 0.4},
                "duration_ms": 280,
                "description": "加速-匀速-减速组合"
            },
            {
                "name": "钟形加速曲线",
                "curve_func": self.generate_bell_curve,
                "params": {"steps": 24, "speed_min": 0.2, "speed_max": 0.7},
                "duration_ms": 200,
                "description": "钟形分布，中间最快"
            }
        ]
        
        # 显示可用曲线选项
        print(f"\n📋 可用的加速曲线:")
        for i, config in enumerate(test_configs):
            print(f"  {i+1}. {config['name']} - {config['description']}")
            params = config['params']
            speed_info = f"速度:{params['speed_min']:.2f}-{params['speed_max']:.2f}m/s, "
            speed_info += f"步数:{params['steps']}, 时长:{config['duration_ms']}ms"
            print(f"     {speed_info}")
        
        print(f"  0. 测试所有曲线")
        
        # 用户选择
        while True:
            try:
                choice = input(f"\n请选择要测试的曲线 (0-{len(test_configs)}): ").strip()
                choice_num = int(choice)
                
                if choice_num == 0:
                    # 测试所有曲线
                    selected_configs = test_configs
                    break
                elif 1 <= choice_num <= len(test_configs):
                    # 测试单个曲线
                    selected_configs = [test_configs[choice_num - 1]]
                    break
                else:
                    print(f"❌ 请输入 0-{len(test_configs)} 之间的数字")
            except ValueError:
                print(f"❌ 请输入有效数字")
            except KeyboardInterrupt:
                print(f"\n⚠️ 用户取消选择")
                return
        
        # 执行选中的测试
        results = []
        
        for config in selected_configs:
            print(f"\n🧪 准备测试: {config['name']}")
            print(f"   {config['description']}")
            
            # 生成速度曲线
            speeds = config['curve_func'](**config['params'])
            
            # 显示速度曲线预览
            print(f"   速度曲线: {speeds[0]:.3f} → {max(speeds):.3f} → {speeds[-1]:.3f} m/s")
            print(f"   总步数: {len(speeds)}步, 每步: {config['duration_ms']}ms")
            
            # 用户确认
            input("   按回车键开始测试...")
            
            # 执行测试
            distance = await self.test_acceleration_curve(
                config['name'], 
                speeds, 
                config['duration_ms'], 
                target_distance
            )
            
            results.append({
                "name": config['name'],
                "distance": distance,
                "error": abs(distance - target_distance),
                "error_rate": abs(distance - target_distance) / target_distance * 100
            })
            
            if len(selected_configs) > 1:
                await asyncio.sleep(2.0)
        
        # 显示测试结果总结
        if len(results) > 1:
            print(f"\n{'='*70}")
            print(f"📊 加速曲线测试结果对比")
            print(f"{'='*70}")
            
            # 按误差排序
            results.sort(key=lambda x: x['error'])
            
            for i, result in enumerate(results):
                status = "🥇" if i == 0 else "🥈" if i == 1 else "🥉" if i == 2 else "📊"
                print(f"{status} {result['name']:<20}: {result['distance']:.3f}m "
                      f"(误差: {result['error']:.3f}m, {result['error_rate']:.1f}%)")
            
            # 推荐最佳方案
            best = results[0]
            print(f"\n🎯 推荐最佳方案: {best['name']}")
            print(f"   实现距离: {best['distance']:.3f}m (目标: {target_distance}m)")
            print(f"   误差率: {best['error_rate']:.1f}%")
        
        elif len(results) == 1:
            result = results[0]
            print(f"\n🎯 测试结果: {result['name']}")
            print(f"   实现距离: {result['distance']:.3f}m (目标: {target_distance}m)")
            print(f"   误差: {result['error']:.3f}m ({result['error_rate']:.1f}%)")
            if result['error_rate'] < 10:
                print(f"   ✅ 误差率良好！")
            elif result['error_rate'] < 20:
                print(f"   ⚠️ 误差率可接受")
            else:
                print(f"   ❌ 误差率较大，需要优化")
    
    async def run(self):
        """运行测试器"""
        if not await self.connect():
            print("❌ 无法连接底盘，测试终止")
            return
        
        try:
            await self.run_smooth_acceleration_tests()
            print(f"\n🎉 平滑加速测试完成！")
            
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
    tester = SmoothAccelerationTester(ip)
    await tester.run()


if __name__ == "__main__":
    print("📈 平滑加速度曲线测试器")
    print("基于测试结果优化，设计多种平滑加速曲线实现精确移动")
    
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n程序被用户中断")
    except Exception as e:
        print(f"程序错误: {e}")
        import traceback
        traceback.print_exc()