#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乐白夹爪简化控制脚本 - 兼容最新 pymodbus 版本
"""

import time
import logging

# 导入 pymodbus
try:
    from pymodbus.client import ModbusSerialClient
except ImportError:
    print("请安装 pymodbus: pip install pymodbus")
    exit(1)

class LeBaiGripper:
    def __init__(self, port='COM4'):
        """初始化夹爪控制器"""
        self.port = port
        self.client = None
        
        # 设置日志
        logging.basicConfig(level=logging.INFO)
        self.logger = logging.getLogger(__name__)
        
        # 寄存器地址（40000系列，实际地址需要减去40001）
        self.REG_POSITION = 40000 - 40001  # -1 (幅度控制)
        self.REG_FORCE = 40001 - 40001     # 0  (力度控制)
        self.REG_CUR_POS = 40005 - 40001   # 4  (当前位置)
        self.REG_CUR_TORQUE = 40006 - 40001 # 5 (当前力矩)
        self.REG_CMD_DONE = 40007 - 40001  # 6  (指令完成)
        self.REG_FIND_STROKE = 40008 - 40001 # 7 (找行程)
        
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
    
    def write_reg(self, address, value):
        """写寄存器"""
        try:
            result = self.client.write_register(address, value, unit=1)
            if hasattr(result, 'isError') and result.isError():
                print(f"❌ 写入失败: 地址={address}, 值={value}")
                return False
            else:
                print(f"✅ 写入成功: 地址={address}, 值={value}")
                return True
        except Exception as e:
            print(f"❌ 写入异常: {e}")
            return False
    
    def read_reg(self, address):
        """读寄存器"""
        try:
            result = self.client.read_holding_registers(address, 1, unit=1)
            if hasattr(result, 'isError') and result.isError():
                print(f"❌ 读取失败: 地址={address}")
                return None
            else:
                value = result.registers[0]
                print(f"✅ 读取成功: 地址={address}, 值={value}")
                return value
        except Exception as e:
            print(f"❌ 读取异常: {e}")
            return None
    
    def set_position(self, pos):
        """设置位置 (0-100)"""
        if 0 <= pos <= 100:
            return self.write_reg(self.REG_POSITION, pos)
        else:
            print("❌ 位置值必须在0-100之间")
            return False
    
    def set_force(self, force):
        """设置力度 (0-100)"""
        if 0 <= force <= 100:
            return self.write_reg(self.REG_FORCE, force)
        else:
            print("❌ 力度值必须在0-100之间")
            return False
    
    def get_position(self):
        """获取当前位置"""
        return self.read_reg(self.REG_CUR_POS)
    
    def get_torque(self):
        """获取当前力矩"""
        return self.read_reg(self.REG_CUR_TORQUE)
    
    def is_done(self):
        """检查指令是否完成"""
        result = self.read_reg(self.REG_CMD_DONE)
        return result == 1 if result is not None else False
    
    def find_stroke(self):
        """执行找行程"""
        return self.write_reg(self.REG_FIND_STROKE, 1)
    
    def wait_done(self, timeout=10):
        """等待指令完成"""
        start = time.time()
        while time.time() - start < timeout:
            if self.is_done():
                print("✅ 指令执行完成")
                return True
            time.sleep(0.1)
        print("⚠️ 等待超时")
        return False
    
    def open_gripper(self, pos=100, force=50):
        """张开夹爪"""
        print(f"张开夹爪: 位置={pos}%, 力度={force}%")
        self.set_force(force)
        time.sleep(0.1)
        self.set_position(pos)
        return self.wait_done()
    
    def close_gripper(self, pos=0, force=50):
        """关闭夹爪"""
        print(f"关闭夹爪: 位置={pos}%, 力度={force}%")
        self.set_force(force)
        time.sleep(0.1)
        self.set_position(pos)
        return self.wait_done()


def test_basic():
    """基本测试"""
    print("=== 乐白夹爪基本测试 ===")
    
    gripper = LeBaiGripper('COM4')
    
    try:
        # 连接
        if not gripper.connect():
            return
        
        # 读取当前状态
        print("\n1. 读取当前状态:")
        pos = gripper.get_position()
        torque = gripper.get_torque()
        done = gripper.is_done()
        print(f"   位置: {pos}, 力矩: {torque}, 完成: {done}")
        
        # 设置力度
        print("\n2. 设置力度为50%:")
        gripper.set_force(50)
        
        # 张开夹爪
        print("\n3. 张开夹爪到100%:")
        gripper.open_gripper(100, 50)
        time.sleep(1)
        
        # 读取位置
        pos = gripper.get_position()
        print(f"   当前位置: {pos}%")
        
        time.sleep(2)
        
        # 关闭夹爪
        print("\n4. 关闭夹爪到0%:")
        gripper.close_gripper(0, 50)
        time.sleep(1)
        
        # 读取位置
        pos = gripper.get_position()
        print(f"   当前位置: {pos}%")
        
        print("\n✅ 测试完成")
        
    except Exception as e:
        print(f"❌ 测试异常: {e}")
    finally:
        gripper.disconnect()


def interactive():
    """交互式控制"""
    print("=== 交互式控制 ===")
    
    gripper = LeBaiGripper('COM4')
    
    try:
        if not gripper.connect():
            return
        
        print("\n命令:")
        print("  o <位置> - 张开 (0-100)")
        print("  c <位置> - 关闭 (0-100)")  
        print("  f <力度> - 设置力度 (0-100)")
        print("  s - 查看状态")
        print("  q - 退出")
        
        while True:
            cmd = input("\n输入命令: ").strip().lower()
            
            if cmd == 'q':
                break
            elif cmd == 's':
                pos = gripper.get_position()
                torque = gripper.get_torque()
                done = gripper.is_done()
                print(f"位置: {pos}%, 力矩: {torque}%, 完成: {done}")
            elif cmd.startswith('o '):
                try:
                    pos = int(cmd.split()[1])
                    gripper.open_gripper(pos, 50)
                except:
                    print("格式错误: o <位置>")
            elif cmd.startswith('c '):
                try:
                    pos = int(cmd.split()[1])
                    gripper.close_gripper(pos, 50)
                except:
                    print("格式错误: c <位置>")
            elif cmd.startswith('f '):
                try:
                    force = int(cmd.split()[1])
                    gripper.set_force(force)
                except:
                    print("格式错误: f <力度>")
            else:
                print("未知命令")
    
    except KeyboardInterrupt:
        print("\n程序中断")
    finally:
        gripper.disconnect()


if __name__ == "__main__":
    print("乐白夹爪控制程序")
    print("确保夹爪连接到 COM4")
    
    while True:
        print("\n选择:")
        print("1. 基本测试")
        print("2. 交互控制")
        print("0. 退出")
        
        choice = input("请选择: ").strip()
        
        if choice == '0':
            break
        elif choice == '1':
            test_basic()
        elif choice == '2':
            interactive()
        else:
            print("无效选择")
    
    print("程序结束")