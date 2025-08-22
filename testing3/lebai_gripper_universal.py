#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乐白夹爪通用兼容版本
自动检测pymodbus版本并使用正确的参数
"""

import time
import inspect

try:
    from pymodbus.client import ModbusSerialClient as ModbusClient
    from pymodbus.exceptions import ModbusException
except ImportError:
    print("请安装 pymodbus: pip install pymodbus")
    exit(1)

class LeBaiGripperUniversal:
    def __init__(self, port='COM4'):
        """初始化夹爪控制器"""
        self.port = port
        self.client = None
        self.slave_id = 1
        
        # 自动检测参数名称
        self.slave_param = self._detect_slave_param()
        print(f"检测到的参数名称: {self.slave_param}")
        
        # 寄存器地址（十六进制表示）
        self.REG_AMPLITUDE = 0x9C40      # 夹爪幅度控制
        self.REG_FORCE = 0x9C41          # 夹爪力度控制
        self.REG_CUR_POSITION = 0x9C45   # 夹爪当前位置
        self.REG_CUR_TORQUE = 0x9C46     # 夹爪当前力矩
        self.REG_CMD_COMPLETE = 0x9C47   # 指令是否执行完
        self.REG_FIND_STROKE = 0x9C48    # 找行程指令
        self.REG_STROKE_STATUS = 0x9C49  # 夹爪未找行程状态
        self.REG_SPEED = 0x9C4A          # 设置夹爪开合速度
        self.REG_AUTO_STROKE = 0x9C9A    # 关闭自动找行程
        
    def _detect_slave_param(self):
        """自动检测应该使用的参数名称"""
        # 创建一个临时客户端来检测参数
        temp_client = ModbusClient(port='COM1', timeout=1)
        
        # 检查 read_holding_registers 方法的参数
        try:
            sig = inspect.signature(temp_client.read_holding_registers)
            if 'unit' in sig.parameters:
                return 'unit'
            elif 'slave' in sig.parameters:
                return 'slave'
            else:
                # 默认尝试 unit
                return 'unit'
        except:
            return 'unit'
    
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
    
    def write_multiple_registers(self, address, value):
        """写多路寄存器 - 使用功能码10"""
        try:
            values = [value] if isinstance(value, int) else value
            
            # 动态构造参数
            kwargs = {self.slave_param: self.slave_id}
            result = self.client.write_registers(address, values, **kwargs)
            
            if result.isError():
                print(f"❌ 写入失败: 地址=0x{address:04X}, 值={value}")
                return False
            else:
                print(f"✅ 写入成功: 地址=0x{address:04X}, 值={value}")
                return True
                
        except Exception as e:
            print(f"❌ 写入异常: {e}")
            return False
    
    def read_holding_registers(self, address, count=1):
        """读保持寄存器 - 使用功能码03"""
        try:
            # 动态构造参数
            kwargs = {self.slave_param: self.slave_id}
            result = self.client.read_holding_registers(address, count, **kwargs)
            
            if result.isError():
                print(f"❌ 读取失败: 地址=0x{address:04X}")
                return None
            else:
                values = result.registers
                if count == 1:
                    print(f"✅ 读取成功: 地址=0x{address:04X}, 值={values[0]}")
                    return values[0]
                else:
                    print(f"✅ 读取成功: 地址=0x{address:04X}, 值={values}")
                    return values
                    
        except Exception as e:
            print(f"❌ 读取异常: {e}")
            return None
    
    def set_amplitude(self, amplitude):
        """设置夹爪幅度 (0-100)"""
        if not 0 <= amplitude <= 100:
            print("❌ 幅度值必须在0-100之间")
            return False
        
        print(f"设置夹爪幅度: {amplitude}%")
        return self.write_multiple_registers(self.REG_AMPLITUDE, amplitude)
    
    def set_force(self, force):
        """设置夹爪力度 (0-100)"""
        if not 0 <= force <= 100:
            print("❌ 力度值必须在0-100之间")
            return False
        
        print(f"设置夹爪力度: {force}%")
        return self.write_multiple_registers(self.REG_FORCE, force)
    
    def set_speed(self, speed):
        """设置夹爪速度 (0-100)"""
        if not 0 <= speed <= 100:
            print("❌ 速度值必须在0-100之间")
            return False
        
        print(f"设置夹爪速度: {speed}%")
        return self.write_multiple_registers(self.REG_SPEED, speed)
    
    def find_stroke(self):
        """执行找行程"""
        print("执行找行程指令")
        return self.write_multiple_registers(self.REG_FIND_STROKE, 1)
    
    def close_auto_stroke(self):
        """关闭自动找行程"""
        print("关闭自动找行程")
        return self.write_multiple_registers(self.REG_AUTO_STROKE, 1)
    
    def get_current_position(self):
        """获取当前位置"""
        return self.read_holding_registers(self.REG_CUR_POSITION)
    
    def get_current_torque(self):
        """获取当前力矩"""
        return self.read_holding_registers(self.REG_CUR_TORQUE)
    
    def is_command_complete(self):
        """检查指令是否完成"""
        status = self.read_holding_registers(self.REG_CMD_COMPLETE)
        if status is not None:
            complete = (status == 1)
            print(f"指令状态: {'完成' if complete else '执行中'}")
            return complete
        return None
    
    def is_stroke_complete(self):
        """检查找行程是否完成"""
        status = self.read_holding_registers(self.REG_STROKE_STATUS)
        if status is not None:
            complete = (status == 0)  # 0表示找行程完成
            print(f"找行程状态: {'完成' if complete else '未找行程'}")
            return complete
        return None
    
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
    
    def open_gripper(self, amplitude=100, force=50):
        """张开夹爪"""
        print(f"张开夹爪: 幅度={amplitude}%, 力度={force}%")
        
        if not self.set_force(force):
            return False
        time.sleep(0.1)
        
        if not self.set_amplitude(amplitude):
            return False
        
        return self.wait_for_completion()
    
    def close_gripper(self, amplitude=0, force=50):
        """关闭夹爪"""
        print(f"关闭夹爪: 幅度={amplitude}%, 力度={force}%")
        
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


def test_simple():
    """简单测试"""
    print("=== 简单测试 ===")
    gripper = LeBaiGripperUniversal()
    
    try:
        # 连接
        if not gripper.connect():
            return False
        
        # 读取状态
        print("\n1. 读取当前状态:")
        gripper.get_status()
        
        # 设置力度
        print("\n2. 设置力度50%:")
        gripper.set_force(50)
        time.sleep(0.5)
        
        # 设置幅度
        print("\n3. 设置幅度80%:")
        gripper.set_amplitude(80)
        time.sleep(0.5)
        
        # 等待完成
        gripper.wait_for_completion()
        
        # 再次读取状态
        print("\n4. 最终状态:")
        gripper.get_status()
        
        print("\n✅ 简单测试完成")
        return True
        
    except Exception as e:
        print(f"❌ 测试异常: {e}")
        return False
    finally:
        gripper.disconnect()


def test_write_only():
    """纯写入测试"""
    print("\n=== 纯写入测试 ===")
    gripper = LeBaiGripperUniversal()
    
    try:
        if not gripper.connect():
            return False
        
        print("1. 关闭自动找行程:")
        success1 = gripper.close_auto_stroke()
        
        print("\n2. 设置力度:")
        success2 = gripper.set_force(50)
        
        print("\n3. 设置速度:")
        success3 = gripper.set_speed(30)
        
        print("\n4. 设置幅度:")
        success4 = gripper.set_amplitude(100)
        
        if all([success1, success2, success3, success4]):
            print("\n✅ 所有写入操作成功")
        else:
            print("\n❌ 部分写入操作失败")
        
        return True
        
    except Exception as e:
        print(f"❌ 写入测试异常: {e}")
        return False
    finally:
        gripper.disconnect()


def interactive():
    """交互模式"""
    print("\n=== 交互模式 ===")
    gripper = LeBaiGripperUniversal()
    
    try:
        if not gripper.connect():
            return
        
        print("\n可用命令:")
        print("  o <幅度> - 张开夹爪")
        print("  c <幅度> - 关闭夹爪")
        print("  f <力度> - 设置力度")
        print("  s <速度> - 设置速度")
        print("  status - 查看状态")
        print("  find - 找行程")
        print("  quit - 退出")
        
        while True:
            try:
                cmd = input("\n命令: ").strip().lower()
                
                if cmd == 'quit':
                    break
                elif cmd == 'status':
                    gripper.get_status()
                elif cmd == 'find':
                    gripper.find_stroke()
                elif cmd.startswith('o '):
                    val = int(cmd.split()[1])
                    gripper.open_gripper(val, 50)
                elif cmd.startswith('c '):
                    val = int(cmd.split()[1])
                    gripper.close_gripper(val, 50)
                elif cmd.startswith('f '):
                    val = int(cmd.split()[1])
                    gripper.set_force(val)
                elif cmd.startswith('s '):
                    val = int(cmd.split()[1])
                    gripper.set_speed(val)
                else:
                    print("未知命令")
                    
            except (ValueError, IndexError):
                print("格式错误")
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"错误: {e}")
    
    finally:
        gripper.disconnect()


def main():
    """主程序"""
    print("乐白夹爪通用兼容版本")
    print("自动检测pymodbus版本参数")
    
    while True:
        print("\n选择测试:")
        print("1. 简单测试")
        print("2. 纯写入测试")
        print("3. 交互模式")
        print("0. 退出")
        
        choice = input("选择: ").strip()
        
        if choice == '0':
            break
        elif choice == '1':
            test_simple()
        elif choice == '2':
            test_write_only()
        elif choice == '3':
            interactive()
        else:
            print("无效选择")
    
    print("程序结束")


if __name__ == "__main__":
    main()