#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机器人速度控制API封装
基于官网说明实现高中低预设速度和自定义速度控制
参考: Robotstudio中的速度控制功能
"""
import asyncio
import httpx
import json
from typing import Optional, Dict, Literal
from enum import Enum


class SpeedPreset(Enum):
    """预设速度等级"""
    LOW = "low"
    MEDIUM = "medium" 
    HIGH = "high"


class RobotSpeedController:
    """机器人速度控制器"""
    
    def __init__(self, ip="192.168.31.211", port=1448):
        self.ip = ip
        self.port = port
        self.base_url = f"http://{ip}:{port}"
        self.client = None
        self.connected = False
        
        # 预设速度配置 (基于官网Robotstudio的高中低三档)
        self.speed_presets = {
            SpeedPreset.LOW: {
                "linear": 0.1,      # 低速: 0.1 m/s
                "angular": 0.3,     # 低角速度: 0.3 rad/s
                "description": "低速模式 - 适合精确操作"
            },
            SpeedPreset.MEDIUM: {
                "linear": 0.25,     # 中速: 0.25 m/s  
                "angular": 0.6,     # 中角速度: 0.6 rad/s
                "description": "中速模式 - 平衡速度与精度"
            },
            SpeedPreset.HIGH: {
                "linear": 0.5,      # 高速: 0.5 m/s
                "angular": 1.0,     # 高角速度: 1.0 rad/s
                "description": "高速模式 - 快速移动"
            }
        }
        
        # 速度范围限制 (基于API文档)
        self.linear_speed_range = (0.05, 0.7)    # 线速度范围 m/s
        self.angular_speed_range = (0.1, 2.0)    # 角速度范围 rad/s
        
        print(f"[速度控制器] 初始化: {self.base_url}")
        print(f"[速度范围] 线速度: {self.linear_speed_range[0]}-{self.linear_speed_range[1]} m/s")
        print(f"[速度范围] 角速度: {self.angular_speed_range[0]}-{self.angular_speed_range[1]} rad/s")
    
    async def connect(self) -> bool:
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
    
    async def set_system_parameter(self, param: str, value: str) -> bool:
        """
        设置系统参数 - 基础API调用
        
        参数:
            param: 参数名 (如 "base.max_moving_speed")
            value: 参数值 (字符串格式)
        """
        if not self.connected:
            print("[ERROR] 未连接底盘")
            return False
        
        try:
            payload = {
                "param": param,
                "value": value
            }
            
            response = await self.client.put(
                f"{self.base_url}/api/core/system/v1/parameter",
                json=payload
            )
            
            if response.status_code == 200:
                print(f"[SUCCESS] 参数设置成功: {param} = {value}")
                return True
            else:
                print(f"[ERROR] 参数设置失败: {response.status_code} - {param} = {value}")
                if response.text:
                    print(f"[ERROR] 错误详情: {response.text}")
                return False
                
        except Exception as e:
            print(f"[ERROR] 参数设置异常: {e}")
            return False
    
    async def set_max_linear_speed(self, speed: float) -> bool:
        """
        设置最大线速度 (自定义速度)
        
        参数:
            speed: 最大线速度 m/s (范围: 0.05-0.7)
        """
        # 限制在有效范围内
        speed = max(self.linear_speed_range[0], min(self.linear_speed_range[1], speed))
        
        success = await self.set_system_parameter("base.max_moving_speed", str(speed))
        
        if success:
            print(f"[速度设置] ✅ 最大线速度设置为: {speed:.3f} m/s")
        
        return success
    
    async def set_max_angular_speed(self, angular_speed: float) -> bool:
        """
        设置最大角速度
        
        参数:
            angular_speed: 最大角速度 rad/s
        """
        # 限制在有效范围内
        angular_speed = max(self.angular_speed_range[0], min(self.angular_speed_range[1], angular_speed))
        
        success = await self.set_system_parameter("base.max_angular_speed", str(angular_speed))
        
        if success:
            print(f"[速度设置] ✅ 最大角速度设置为: {angular_speed:.3f} rad/s")
        
        return success
    
    async def set_speed_preset(self, preset: SpeedPreset) -> bool:
        """
        设置预设速度等级 (高中低三档)
        
        参数:
            preset: 速度预设等级 (SpeedPreset.LOW/MEDIUM/HIGH)
        """
        if preset not in self.speed_presets:
            print(f"[ERROR] 无效的速度预设: {preset}")
            return False
        
        config = self.speed_presets[preset]
        
        print(f"\n[预设速度] 设置为 {preset.value.upper()} 模式")
        print(f"[描述] {config['description']}")
        
        # 同时设置线速度和角速度
        linear_success = await self.set_max_linear_speed(config['linear'])
        angular_success = await self.set_max_angular_speed(config['angular'])
        
        return linear_success and angular_success
    
    async def set_custom_speed(self, linear_speed: float, angular_speed: Optional[float] = None) -> bool:
        """
        设置自定义速度 (类似官网的自定义功能)
        
        参数:
            linear_speed: 自定义线速度 m/s
            angular_speed: 自定义角速度 rad/s (可选)
        """
        print(f"\n[自定义速度] 设置线速度: {linear_speed:.3f} m/s")
        
        linear_success = await self.set_max_linear_speed(linear_speed)
        angular_success = True
        
        if angular_speed is not None:
            print(f"[自定义速度] 设置角速度: {angular_speed:.3f} rad/s")
            angular_success = await self.set_max_angular_speed(angular_speed)
        
        return linear_success and angular_success
    
    async def get_current_speed_settings(self) -> Optional[Dict]:
        """获取当前速度设置"""
        if not self.connected:
            return None
        
        try:
            # 尝试获取当前参数值 (这个API可能不存在，作为扩展功能)
            # 实际项目中可能需要维护本地状态
            print("[INFO] 当前速度设置获取功能待实现")
            return None
            
        except Exception as e:
            print(f"[ERROR] 获取速度设置失败: {e}")
            return None
    
    def get_preset_info(self, preset: SpeedPreset) -> Dict:
        """获取预设速度信息"""
        return self.speed_presets.get(preset, {})
    
    def list_all_presets(self):
        """列出所有可用的预设速度"""
        print(f"\n📋 可用的预设速度:")
        for preset, config in self.speed_presets.items():
            print(f"  {preset.value.upper():>6}: {config['description']}")
            print(f"         线速度: {config['linear']:.2f} m/s, 角速度: {config['angular']:.2f} rad/s")
    
    async def test_all_speed_presets(self):
        """测试所有预设速度"""
        print(f"\n🧪 测试所有预设速度")
        
        for preset in SpeedPreset:
            print(f"\n--- 测试 {preset.value.upper()} 速度 ---")
            success = await self.set_speed_preset(preset)
            
            if success:
                print(f"✅ {preset.value.upper()} 速度设置成功")
            else:
                print(f"❌ {preset.value.upper()} 速度设置失败")
            
            await asyncio.sleep(1.0)  # 等待设置生效
    
    async def interactive_speed_control(self):
        """交互式速度控制"""
        print(f"\n🎮 交互式速度控制")
        self.list_all_presets()
        
        while True:
            print(f"\n请选择操作:")
            print(f"1. 设置预设速度 (低/中/高)")
            print(f"2. 设置自定义线速度")
            print(f"3. 设置自定义线速度+角速度")
            print(f"4. 测试所有预设")
            print(f"0. 退出")
            
            try:
                choice = input("请输入选项 (0-4): ").strip()
                
                if choice == '0':
                    break
                elif choice == '1':
                    print("预设速度选项:")
                    print("  l - LOW (低速)")
                    print("  m - MEDIUM (中速)")  
                    print("  h - HIGH (高速)")
                    
                    preset_choice = input("请选择 (l/m/h): ").strip().lower()
                    
                    if preset_choice == 'l':
                        await self.set_speed_preset(SpeedPreset.LOW)
                    elif preset_choice == 'm':
                        await self.set_speed_preset(SpeedPreset.MEDIUM)
                    elif preset_choice == 'h':
                        await self.set_speed_preset(SpeedPreset.HIGH)
                    else:
                        print("❌ 无效选择")
                
                elif choice == '2':
                    speed_str = input("请输入线速度 (0.05-0.7 m/s): ").strip()
                    try:
                        speed = float(speed_str)
                        await self.set_custom_speed(speed)
                    except ValueError:
                        print("❌ 无效的速度值")
                
                elif choice == '3':
                    linear_str = input("请输入线速度 (0.05-0.7 m/s): ").strip()
                    angular_str = input("请输入角速度 (0.1-2.0 rad/s): ").strip()
                    try:
                        linear = float(linear_str)
                        angular = float(angular_str)
                        await self.set_custom_speed(linear, angular)
                    except ValueError:
                        print("❌ 无效的速度值")
                
                elif choice == '4':
                    await self.test_all_speed_presets()
                
                else:
                    print("❌ 无效选项")
                    
            except KeyboardInterrupt:
                print("\n⚠️ 用户中断")
                break
            except Exception as e:
                print(f"❌ 操作错误: {e}")
    
    async def run(self):
        """运行速度控制器"""
        print("🚀 机器人速度控制API测试")
        print("基于官网Robotstudio速度控制功能")
        
        # 连接底盘
        if not await self.connect():
            print("❌ 无法连接底盘，程序退出")
            return
        
        try:
            # 交互式控制
            await self.interactive_speed_control()
            
        except KeyboardInterrupt:
            print(f"\n⚠️ 用户中断程序")
        finally:
            await self.disconnect()


async def main():
    """主函数"""
    import sys
    
    # 解析命令行参数
    ip = "192.168.31.211"
    if len(sys.argv) > 1:
        if sys.argv[1].replace('.', '').isdigit():
            ip = sys.argv[1]
    
    # 创建并运行速度控制器
    controller = RobotSpeedController(ip)
    await controller.run()


if __name__ == "__main__":
    print("⚡ 机器人速度控制API")
    print("支持高中低预设速度和自定义速度控制")
    
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n程序被用户中断")
    except Exception as e:
        print(f"程序错误: {e}")
        import traceback
        traceback.print_exc()