#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乐白夹爪修复版控制脚本
根据协议文档使用正确的功能码和地址
"""

import time
import logging

try:
    from pymodbus.client import ModbusSerialClient
except ImportError:
    print("请安装 pymodbus: pip install pymodbus")
    exit(1)

class LeBaiGripperFixed:
    def __init__(self, port='COM4'):
        """初始化夹爪控制器"""
        self.port = port
        self.client = None
        self.slave_id = 1
        
        # 设置日志
        logging.basicConfig(level=logging.INFO)
        self.logger = logging.getLogger(__name__)
        
        # 寄存器地址（十六进制，按协议文档）
        self.REG_POSITION = 0x9C40   # 40000 夹爪幅度控制
        self.REG_FORCE = 0x9C41      # 40001 夹爪力度控制
        self.REG_CUR_POS = 0x9C45    # 40005 夹爪当前位置
        self.REG_CUR_TORQUE = 0x9C46 # 40006 夹爪当前力矩
        self.REG_CMD_DONE = 0x9C47   # 40007 指令是否执行完
        self.REG_FIND_STROKE = 0x9C48 # 40008 找行程指令
        self.REG_STROKE_STATUS = 0x9C49 # 40009 夹爪未找行程状态
        self.REG_SPEED = 0x9C4A      # 40010 设置夹爪开合速度
        self.REG_AUTO_STROKE = 0x9C9A # 40090 关闭自动找行程
        
    def connect(self):
        """连接夹爪"""
        try:
            self.client = ModbusSerialClient(
                port=self.port,
                baudrate=115200,
                bytesize=8,
                parity='N',
                stopbits=1,
                timeout=3
            )
            
            if self.client.connect():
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
        """写单个寄存器 - 使用功能码10"""
        try:
            # 使用 write_registers 方法写单个寄存器（功能码10）
            result = self.client.write_registers(address, [value], slave=self.slave_id)
            
            if hasattr(result, 'isError') and result.isError():
                print(f"❌ 写入失败: 地址=0x{address:04X}, 值={value}")
                print(f"   错误信息: {result}")
                return False
            else:
                print(f"✅ 写入成功: 地址=0x{address:04X}, 值={value}")
                return True
        except Exception as e:
            print(f"❌ 写入异常: {e}")
            return False
    
    def read_holding_register(self, address):
        """读保持寄存器 - 使用功能码03"""
        try:
            # 使用 read_holding_registers 方法（功能码03）
            result = self.client.read_holding_registers(address, 1, slave=self.slave_id)
            
            if hasattr(result, 'isError') and result.isError():
                print(f"❌ 读取失败: 地址=0x{address:04X}")
                print(f"   错误信息: {result}")
                return None
            else:
                value = result.registers[0]
                print(f"✅ 读取成功: 地址=0x{address:04X}, 值={value}")
                return value
        except Exception as e:
            print(f"❌ 读取异常: {e}")
            return None
    
    def set_position(self, pos):
        """设置夹爪位置 (0-100)"""
        if not 0 <= pos <= 100:
            print("❌ 位置值必须在0-100之间")
            return False
        
        print(f"设置夹爪位置: {pos}%")
        return self.write_single_register(self.REG_POSITION, pos)
    
    def set_force(self, force):
        """设置夹爪力度 (0-100)"""
        if not 0 <= force <= 100:
            print("❌ 力度值必须在0-100之间")
            return False
        
        print(f"设置夹爪力度: {force}%")
        return self.write_single_register(self.REG_FORCE, force)
    
    def set_speed(self, speed):
        """设置夹爪速度 (0-100)"""
        if not 0 <= speed <= 100:
            print("❌ 速度值必须在0-100之间")
            return False
        
        print(f"设置夹爪速度: {speed}%")
        return self.write_single_register(self.REG_SPEED, speed)
    
    def get_position(self):
        """获取当前位置"""
        pos = self.read_holding_register(self.REG_CUR_POS)
        if pos is not None:
            print(f"当前位置: {pos}%")
        return pos
    
    def get_torque(self):
        """获取当前力矩"""
        torque = self.read_holding_register(self.REG_CUR_TORQUE)
        if torque is not None:
            print(f"当前力矩: {torque}%")
        return torque
    
    def is_command_complete(self):
        """检查指令是否完成"""
        status = self.read_holding_register(self.REG_CMD_DONE)
        if status is not None:
            complete = (status == 1)
            print(f"指令执行状态: {'完成' if complete else '执行中'}")
            return complete
        return None
    
    def is_stroke_complete(self):
        """检查找行程是否完成"""
        status = self.read_holding_register(self.REG_STROKE_STATUS)
        if status is not None:
            complete = (status == 0)  # 0表示找行程完成
            print(f"找行程状态: {'完成' if complete else '未找行程'}")
            return complete
        return None
    
    def find_stroke(self):
        """执行找行程"""
        print("执行找行程指令")
        return self.write_single_register(self.REG_FIND_STROKE, 1)
    
    def close_auto_stroke(self):
        """关闭自动找行程"""
        print("关闭自动找行程")
        return self.write_single_register(self.REG_AUTO_STROKE, 1)
    
    def wait_for_completion(self, timeout=10):
        """等待指令完成"""
        print(f"等待指令完成（超时{timeout}秒）...")
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            if self.is_command_complete():
                print("✅ 指令执行完成")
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
                print("✅ 找行程完成")
                return True
            print("   找行程中...")
            time.sleep(1)
        
        print("⚠️ 找行程超时")
        return False
    
    def open_gripper(self, pos=100, force=50):
        """张开夹爪"""
        print(f"张开夹爪: 位置={pos}%, 力度={force}%")
        
        # 先设置力度
        if not self.set_force(force):
            return False
        time.sleep(0.1)
        
        # 再设置位置
        if not self.set_position(pos):
            return False
        
        return self.wait_for_completion()
    
    def close_gripper(self, pos=0, force=50):
        """关闭夹爪"""
        print(f"关闭夹爪: 位置={pos}%, 力度={force}%")
        
        # 先设置力度
        if not self.set_force(force):
            return False
        time.sleep(0.1)
        
        # 再设置位置
        if not self.set_position(pos):
            return False
        
        return self.wait_for_completion()
    
    def get_status(self):
        """获取完整状态"""
        print("\n=== 夹爪状态 ===")
        pos = self.get_position()
        torque = self.get_torque()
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
    """测试连接"""
    print("=== 连接测试 ===")
    gripper = LeBaiGripperFixed()
    
    if gripper.connect():
        print("✅ 连接测试成功")
        gripper.get_status()
        gripper.disconnect()
        return True
    else:
        print("❌ 连接测试失败")
        return False


def test_basic_control():
    """测试基本控制"""
    print("\n=== 基本控制测试 ===")
    gripper = LeBaiGripperFixed()
    
    try:
        if not gripper.connect():
            return False
        
        # 初始状态
        print("\n1. 获取初始状态:")
        gripper.get_status()
        
        # 设置参数
        print("\n2. 设置基本参数:")
        gripper.set_speed(30)
        gripper.set_force(50)
        time.sleep(0.5)
        
        # 张开夹爪
        print("\n3. 张开夹爪:")
        gripper.open_gripper(100, 50)
        time.sleep(2)
        
        # 检查位置
        print("\n4. 检查张开后位置:")
        gripper.get_position()
        
        # 关闭夹爪
        print("\n5. 关闭夹爪:")
        gripper.close_gripper(0, 50)
        time.sleep(2)
        
        # 最终状态
        print("\n6. 最终状态:")
        gripper.get_status()
        
        print("\n✅ 基本控制测试完成")
        return True
        
    except Exception as e:
        print(f"❌ 测试异常: {e}")
        return False
    finally:
        gripper.disconnect()


def test_find_stroke():
    """测试找行程"""
    print("\n=== 找行程测试 ===")
    gripper = LeBaiGripperFixed()
    
    try:
        if not gripper.connect():
            return False
        
        print("1. 关闭自动找行程:")
        gripper.close_auto_stroke()
        time.sleep(1)
        
        print("\n2. 执行找行程:")
        gripper.find_stroke()
        
        print("\n3. 等待找行程完成:")
        if gripper.wait_for_stroke():
            print("✅ 找行程测试成功")
            return True
        else:
            print("❌ 找行程测试失败")
            return False
            
    except Exception as e:
        print(f"❌ 找行程测试异常: {e}")
        return False
    finally:
        gripper.disconnect()


def interactive_control():
    """交互式控制"""
    print("\n=== 交互式控制 ===")
    gripper = LeBaiGripperFixed()
    
    try:
        if not gripper.connect():
            return
        
        print("\n可用命令:")
        print("  o <位置> - 张开夹爪 (0-100)")
        print("  c <位置> - 关闭夹爪 (0-100)")
        print("  f <力度> - 设置力度 (0-100)")
        print("  s <速度> - 设置速度 (0-100)")
        print("  status - 查看状态")
        print("  find - 执行找行程")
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
                elif cmd.startswith('o '):
                    pos = int(cmd.split()[1])
                    gripper.open_gripper(pos, 50)
                elif cmd.startswith('c '):
                    pos = int(cmd.split()[1])
                    gripper.close_gripper(pos, 50)
                elif cmd.startswith('f '):
                    force = int(cmd.split()[1])
                    gripper.set_force(force)
                elif cmd.startswith('s '):
                    speed = int(cmd.split()[1])
                    gripper.set_speed(speed)
                else:
                    print("未知命令")
                    
            except (ValueError, IndexError):
                print("命令格式错误")
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"命令执行错误: {e}")
    
    finally:
        gripper.disconnect()


def main():
    """主程序"""
    print("乐白夹爪修复版测试程序")
    print("确保夹爪连接到 COM4 端口")
    
    while True:
        print("\n请选择:")
        print("1. 连接测试")
        print("2. 基本控制测试")
        print("3. 找行程测试")
        print("4. 交互控制")
        print("5. 完整测试流程")
        print("0. 退出")
        
        try:
            choice = input("请选择 (0-5): ").strip()
            
            if choice == '0':
                break
            elif choice == '1':
                test_connection()
            elif choice == '2':
                test_basic_control()
            elif choice == '3':
                test_find_stroke()
            elif choice == '4':
                interactive_control()
            elif choice == '5':
                print("开始完整测试流程...")
                if test_connection():
                    test_find_stroke()
                    test_basic_control()
                print("完整测试流程结束")
            else:
                print("无效选择")
                
        except KeyboardInterrupt:
            print("\n程序中断")
            break
        except Exception as e:
            print(f"程序异常: {e}")
    
    print("程序结束")


if __name__ == "__main__":
    main()