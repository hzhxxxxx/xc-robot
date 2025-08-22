#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乐白夹爪标准控制脚本
参考CSDN教程标准用法
"""

import time
import logging

try:
    from pymodbus.client import ModbusSerialClient as ModbusClient
    from pymodbus.exceptions import ModbusException
except ImportError:
    print("请安装 pymodbus: pip install pymodbus")
    exit(1)

class LeBaiGripperStandard:
    def __init__(self, port='COM4'):
        """初始化夹爪控制器"""
        self.port = port
        self.client = None
        self.slave_id = 1
        
        # 设置日志
        logging.basicConfig(level=logging.INFO)
        self.logger = logging.getLogger(__name__)
        
    def connect(self):
        """连接夹爪"""
        try:
            self.client = ModbusClient(
                port=self.port,
                baudrate=115200,
                timeout=3,
                stopbits=1,
                bytesize=8,
                parity='N'
            )
            
            # 连接设备
            connection = self.client.connect()
            if connection:
                print(f"✅ 连接成功: {self.port}")
                return True
            else:
                print(f"❌ 连接失败: {self.port}")
                return False
                
        except Exception as e:
            print(f"❌ 连接异常: {e}")
            return False
    
    def disconnect(self):
        """断开连接"""
        if self.client:
            self.client.close()
            print("已断开连接")
    
    def write_single_register(self, address, value):
        """写单个寄存器"""
        try:
            # 使用 write_register 写单个寄存器
            result = self.client.write_register(address, value, slave=self.slave_id)
            
            # 检查是否有错误
            if result.isError():
                print(f"❌ 写入失败: 地址={address}, 值={value}")
                print(f"   错误: {result}")
                return False
            else:
                print(f"✅ 写入成功: 地址={address}, 值={value}")
                return True
                
        except ModbusException as e:
            print(f"❌ Modbus异常: {e}")
            return False
        except Exception as e:
            print(f"❌ 写入异常: {e}")
            return False
    
    def read_holding_registers(self, address, count=1):
        """读保持寄存器"""
        try:
            # 使用 read_holding_registers 读寄存器
            result = self.client.read_holding_registers(address, count, slave=self.slave_id)
            
            # 检查是否有错误
            if result.isError():
                print(f"❌ 读取失败: 地址={address}")
                print(f"   错误: {result}")
                return None
            else:
                values = result.registers
                if count == 1:
                    print(f"✅ 读取成功: 地址={address}, 值={values[0]}")
                    return values[0]
                else:
                    print(f"✅ 读取成功: 地址={address}, 值={values}")
                    return values
                    
        except ModbusException as e:
            print(f"❌ Modbus异常: {e}")
            return None
        except Exception as e:
            print(f"❌ 读取异常: {e}")
            return None
    
    def set_amplitude(self, amplitude):
        """设置夹爪幅度 (0-100)"""
        if not 0 <= amplitude <= 100:
            print("❌ 幅度值必须在0-100之间")
            return False
        
        # 寄存器地址：40000对应Modbus地址0（40001-1=40000）
        # 但根据协议，直接使用40000
        print(f"设置夹爪幅度: {amplitude}%")
        return self.write_single_register(40000, amplitude)
    
    def set_force(self, force):
        """设置夹爪力度 (0-100)"""
        if not 0 <= force <= 100:
            print("❌ 力度值必须在0-100之间")
            return False
        
        print(f"设置夹爪力度: {force}%")
        return self.write_single_register(40001, force)
    
    def set_speed(self, speed):
        """设置夹爪速度 (0-100)"""
        if not 0 <= speed <= 100:
            print("❌ 速度值必须在0-100之间")
            return False
        
        print(f"设置夹爪速度: {speed}%")
        return self.write_single_register(40010, speed)
    
    def get_current_position(self):
        """获取当前位置"""
        pos = self.read_holding_registers(40005)
        if pos is not None:
            print(f"当前位置: {pos}%")
        return pos
    
    def get_current_torque(self):
        """获取当前力矩"""
        torque = self.read_holding_registers(40006)
        if torque is not None:
            print(f"当前力矩: {torque}%")
        return torque
    
    def is_command_complete(self):
        """检查指令是否完成"""
        status = self.read_holding_registers(40007)
        if status is not None:
            complete = (status == 1)
            print(f"指令状态: {'完成' if complete else '执行中'}")
            return complete
        return None
    
    def is_stroke_complete(self):
        """检查找行程是否完成"""
        status = self.read_holding_registers(40009)
        if status is not None:
            complete = (status == 0)  # 0表示找行程完成
            print(f"找行程状态: {'完成' if complete else '未找行程'}")
            return complete
        return None
    
    def find_stroke(self):
        """执行找行程"""
        print("执行找行程指令")
        return self.write_single_register(40008, 1)
    
    def close_auto_stroke(self):
        """关闭自动找行程"""
        print("关闭自动找行程")
        return self.write_single_register(40090, 1)
    
    def wait_for_completion(self, timeout=10):
        """等待指令完成"""
        print(f"等待指令完成（超时{timeout}秒）...")
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            if self.is_command_complete():
                return True
            time.sleep(0.2)
        
        print("⚠️ 等待超时")
        return False
    
    def wait_for_stroke(self, timeout=30):
        """等待找行程完成"""
        print(f"等待找行程完成（超时{timeout}秒）...")
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            if self.is_stroke_complete():
                return True
            print("   找行程中...")
            time.sleep(1)
        
        print("⚠️ 找行程超时")
        return False
    
    def open_gripper(self, amplitude=100, force=50):
        """张开夹爪"""
        print(f"张开夹爪: 幅度={amplitude}%, 力度={force}%")
        
        # 按顺序设置参数
        if not self.set_force(force):
            return False
        time.sleep(0.1)
        
        if not self.set_amplitude(amplitude):
            return False
        
        return self.wait_for_completion()
    
    def close_gripper(self, amplitude=0, force=50):
        """关闭夹爪"""
        print(f"关闭夹爪: 幅度={amplitude}%, 力度={force}%")
        
        # 按顺序设置参数
        if not self.set_force(force):
            return False
        time.sleep(0.1)
        
        if not self.set_amplitude(amplitude):
            return False
        
        return self.wait_for_completion()
    
    def get_status(self):
        """获取完整状态"""
        print("\n=== 夹爪状态 ===")
        pos = self.get_current_position()
        torque = self.get_current_torque()
        cmd_done = self.is_command_complete()
        stroke_done = self.is_stroke_complete()
        
        status = {
            'position': pos,
            'torque': torque,
            'command_complete': cmd_done,
            'stroke_complete': stroke_done
        }
        
        print(f"状态汇总: {status}")
        return status


def test_connection():
    """连接测试"""
    print("=== 连接测试 ===")
    gripper = LeBaiGripperStandard()
    
    try:
        if gripper.connect():
            print("✅ 连接测试成功")
            
            # 尝试读取状态
            print("\n尝试读取夹爪状态:")
            gripper.get_status()
            
            gripper.disconnect()
            return True
        else:
            print("❌ 连接测试失败")
            return False
    except Exception as e:
        print(f"❌ 连接测试异常: {e}")
        return False


def test_basic_operations():
    """基本操作测试"""
    print("\n=== 基本操作测试 ===")
    gripper = LeBaiGripperStandard()
    
    try:
        if not gripper.connect():
            return False
        
        # 1. 读取初始状态
        print("\n1. 读取初始状态:")
        gripper.get_status()
        
        # 2. 设置速度
        print("\n2. 设置速度为30%:")
        gripper.set_speed(30)
        time.sleep(0.5)
        
        # 3. 张开夹爪
        print("\n3. 张开夹爪到80%:")
        success = gripper.open_gripper(80, 50)
        if success:
            print("✅ 张开成功")
        else:
            print("❌ 张开失败")
        
        time.sleep(2)
        
        # 4. 检查位置
        print("\n4. 检查当前位置:")
        gripper.get_current_position()
        
        # 5. 关闭夹爪
        print("\n5. 关闭夹爪到20%:")
        success = gripper.close_gripper(20, 50)
        if success:
            print("✅ 关闭成功")
        else:
            print("❌ 关闭失败")
        
        time.sleep(2)
        
        # 6. 最终状态
        print("\n6. 最终状态:")
        gripper.get_status()
        
        print("\n✅ 基本操作测试完成")
        return True
        
    except Exception as e:
        print(f"❌ 基本操作测试异常: {e}")
        return False
    finally:
        gripper.disconnect()


def interactive_mode():
    """交互模式"""
    print("\n=== 交互模式 ===")
    gripper = LeBaiGripperStandard()
    
    try:
        if not gripper.connect():
            return
        
        print("\n交互命令:")
        print("  o <幅度> - 张开夹爪 (0-100)")
        print("  c <幅度> - 关闭夹爪 (0-100)")
        print("  f <力度> - 设置力度 (0-100)")
        print("  s <速度> - 设置速度 (0-100)")
        print("  status - 查看状态")
        print("  find - 执行找行程")
        print("  auto_off - 关闭自动找行程")
        print("  quit - 退出")
        
        while True:
            try:
                cmd = input("\n请输入命令: ").strip().lower()
                
                if cmd == 'quit':
                    break
                elif cmd == 'status':
                    gripper.get_status()
                elif cmd == 'find':
                    gripper.find_stroke()
                    gripper.wait_for_stroke()
                elif cmd == 'auto_off':
                    gripper.close_auto_stroke()
                elif cmd.startswith('o '):
                    amplitude = int(cmd.split()[1])
                    gripper.open_gripper(amplitude, 50)
                elif cmd.startswith('c '):
                    amplitude = int(cmd.split()[1])
                    gripper.close_gripper(amplitude, 50)
                elif cmd.startswith('f '):
                    force = int(cmd.split()[1])
                    gripper.set_force(force)
                elif cmd.startswith('s '):
                    speed = int(cmd.split()[1])
                    gripper.set_speed(speed)
                else:
                    print("未知命令")
                    
            except (ValueError, IndexError):
                print("❌ 命令格式错误")
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"❌ 命令执行错误: {e}")
    
    finally:
        gripper.disconnect()


def main():
    """主程序"""
    print("乐白夹爪标准控制程序")
    print("基于CSDN教程标准用法")
    print("确保夹爪连接到 COM4 端口")
    
    while True:
        print("\n请选择测试项目:")
        print("1. 连接测试")
        print("2. 基本操作测试")
        print("3. 交互模式")
        print("0. 退出")
        
        try:
            choice = input("请选择 (0-3): ").strip()
            
            if choice == '0':
                break
            elif choice == '1':
                test_connection()
            elif choice == '2':
                test_basic_operations()
            elif choice == '3':
                interactive_mode()
            else:
                print("❌ 无效选择")
                
        except KeyboardInterrupt:
            print("\n程序中断")
            break
        except Exception as e:
            print(f"❌ 程序异常: {e}")
    
    print("程序结束")


if __name__ == "__main__":
    main()