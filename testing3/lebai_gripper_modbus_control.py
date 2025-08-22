#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乐白夹爪 Modbus RTU 控制脚本
通讯协议: RS485, 115200, 8N1
Modbus地址: 1
"""

import time
import logging

# 兼容不同版本的 pymodbus
try:
    # pymodbus 3.x 新版本
    from pymodbus.client import ModbusSerialClient as ModbusClient
except ImportError:
    try:
        # pymodbus 2.x 旧版本
        from pymodbus.client.sync import ModbusSerialClient as ModbusClient
    except ImportError:
        raise ImportError("请安装 pymodbus: pip install pymodbus")

try:
    from pymodbus.exceptions import ModbusException
except ImportError:
    # 某些版本可能没有这个异常类
    class ModbusException(Exception):
        pass

class LebaiGripperController:
    def __init__(self, port='COM4', baudrate=115200, timeout=1):
        """
        初始化乐白夹爪控制器
        
        Args:
            port: 串口号 (默认COM4)
            baudrate: 波特率 (默认115200)
            timeout: 超时时间 (默认1秒)
        """
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.slave_id = 1  # Modbus地址固定为1
        self.client = None
        
        # 寄存器地址定义 (按协议文档)
        self.REG_POSITION_CONTROL = 40000    # 0x9C40 夹爪幅度控制
        self.REG_FORCE_CONTROL = 40001       # 0x9C41 夹爪力度控制  
        self.REG_CURRENT_POSITION = 40005    # 0x9C45 夹爪当前位置
        self.REG_CURRENT_TORQUE = 40006      # 0x9C46 夹爪当前力矩
        self.REG_COMMAND_COMPLETE = 40007    # 0x9C47 指令是否执行完
        self.REG_FIND_STROKE = 40008         # 0x9C48 找行程指令
        self.REG_STROKE_STATUS = 40009       # 0x9C49 夹爪未找行程状态
        self.REG_SPEED_SETTING = 40010       # 0x9C4A 设置夹爪开合速度
        self.REG_SPEED_SAVE = 40011          # 0x9C4B 保存夹爪开合速度
        self.REG_AUTO_STROKE_DISABLE = 40090 # 0x9C9A 关闭自动找行程
        self.REG_ADDRESS_SETTING = 40091     # 0x9C9B 设置夹爪地址
        
        self.setup_logging()
    
    def setup_logging(self):
        """设置日志"""
        logging.basicConfig(
            level=logging.INFO,
            format='%(asctime)s - %(levelname)s - %(message)s'
        )
        self.logger = logging.getLogger(__name__)
    
    def connect(self):
        """连接到夹爪"""
        try:
            self.client = ModbusClient(
                method='rtu',
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.timeout,
                parity='N',
                stopbits=1,
                bytesize=8
            )
            
            connection_result = self.client.connect()
            if connection_result or self.client.is_socket_open():
                self.logger.info(f"成功连接到乐白夹爪，端口: {self.port}")
                return True
            else:
                self.logger.error(f"连接失败，端口: {self.port}")
                return False
                
        except Exception as e:
            self.logger.error(f"连接异常: {e}")
            return False
    
    def disconnect(self):
        """断开连接"""
        if self.client:
            self.client.close()
            self.logger.info("已断开夹爪连接")
    
    def write_register(self, address, value):
        """写入单个寄存器"""
        try:
            # 对于40000系列寄存器，需要减去40001得到实际地址
            modbus_address = address - 40001
            result = self.client.write_register(modbus_address, value, unit=self.slave_id)
            
            if result.isError():
                self.logger.error(f"写寄存器失败: 地址={address}, 值={value}")
                return False
            else:
                self.logger.info(f"写寄存器成功: 地址={address}, 值={value}")
                return True
                
        except Exception as e:
            self.logger.error(f"写寄存器异常: {e}")
            return False
    
    def read_register(self, address):
        """读取单个寄存器"""
        try:
            # 对于40000系列寄存器，需要减去40001得到实际地址
            modbus_address = address - 40001
            result = self.client.read_holding_registers(modbus_address, 1, unit=self.slave_id)
            
            if result.isError():
                self.logger.error(f"读寄存器失败: 地址={address}")
                return None
            else:
                value = result.registers[0]
                self.logger.info(f"读寄存器成功: 地址={address}, 值={value}")
                return value
                
        except Exception as e:
            self.logger.error(f"读寄存器异常: {e}")
            return None
    
    def set_position(self, position):
        """
        设置夹爪位置
        
        Args:
            position: 位置值 (0-100)
        """
        if not (0 <= position <= 100):
            self.logger.error("位置值必须在0-100范围内")
            return False
            
        return self.write_register(self.REG_POSITION_CONTROL, position)
    
    def set_force(self, force):
        """
        设置夹爪力度
        
        Args:
            force: 力度值 (0-100)
        """
        if not (0 <= force <= 100):
            self.logger.error("力度值必须在0-100范围内")
            return False
            
        return self.write_register(self.REG_FORCE_CONTROL, force)
    
    def get_current_position(self):
        """获取当前位置"""
        return self.read_register(self.REG_CURRENT_POSITION)
    
    def get_current_torque(self):
        """获取当前力矩"""
        return self.read_register(self.REG_CURRENT_TORQUE)
    
    def is_command_complete(self):
        """检查指令是否执行完成"""
        result = self.read_register(self.REG_COMMAND_COMPLETE)
        return result == 1 if result is not None else None
    
    def find_stroke(self):
        """执行找行程指令"""
        return self.write_register(self.REG_FIND_STROKE, 1)
    
    def is_stroke_found(self):
        """检查是否找到行程"""
        result = self.read_register(self.REG_STROKE_STATUS)
        return result == 0 if result is not None else None  # 0表示找行程完成
    
    def set_speed(self, speed):
        """
        设置夹爪开合速度
        
        Args:
            speed: 速度值 (0-100)
        """
        if not (0 <= speed <= 100):
            self.logger.error("速度值必须在0-100范围内")
            return False
            
        return self.write_register(self.REG_SPEED_SETTING, speed)
    
    def save_speed(self, speed):
        """
        保存夹爪开合速度(断电保留)
        
        Args:
            speed: 速度值 (0-100)
        """
        if not (0 <= speed <= 100):
            self.logger.error("速度值必须在0-100范围内")
            return False
            
        return self.write_register(self.REG_SPEED_SAVE, speed)
    
    def disable_auto_stroke(self, mode=1):
        """
        关闭自动找行程
        
        Args:
            mode: 1=关闭, 2=关闭且断电保存, 3=恢复且断电保存
        """
        if mode not in [1, 2, 3]:
            self.logger.error("模式值必须是1, 2, 或3")
            return False
            
        return self.write_register(self.REG_AUTO_STROKE_DISABLE, mode)
    
    def open_gripper(self, position=100, force=50):
        """
        张开夹爪
        
        Args:
            position: 张开位置 (0-100, 默认100)
            force: 力度 (0-100, 默认50)
        """
        self.logger.info(f"张开夹爪到位置: {position}, 力度: {force}")
        
        if not self.set_force(force):
            return False
            
        if not self.set_position(position):
            return False
            
        return True
    
    def close_gripper(self, position=0, force=50):
        """
        关闭夹爪
        
        Args:
            position: 关闭位置 (0-100, 默认0)
            force: 力度 (0-100, 默认50)
        """
        self.logger.info(f"关闭夹爪到位置: {position}, 力度: {force}")
        
        if not self.set_force(force):
            return False
            
        if not self.set_position(position):
            return False
            
        return True
    
    def wait_for_completion(self, timeout=10):
        """
        等待指令执行完成
        
        Args:
            timeout: 超时时间(秒)
        """
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            if self.is_command_complete():
                self.logger.info("指令执行完成")
                return True
                
            time.sleep(0.1)
        
        self.logger.warning("等待指令完成超时")
        return False
    
    def initialize_gripper(self):
        """初始化夹爪"""
        self.logger.info("开始初始化夹爪...")
        
        # 1. 关闭自动找行程
        if not self.disable_auto_stroke(1):
            self.logger.error("关闭自动找行程失败")
            return False
        
        time.sleep(0.5)
        
        # 2. 执行找行程
        if not self.find_stroke():
            self.logger.error("执行找行程失败")
            return False
        
        # 3. 等待找行程完成
        self.logger.info("等待找行程完成...")
        start_time = time.time()
        
        while time.time() - start_time < 30:  # 最多等待30秒
            if self.is_stroke_found():
                self.logger.info("找行程完成")
                break
            time.sleep(0.5)
        else:
            self.logger.warning("找行程超时")
            return False
        
        # 4. 设置默认速度
        if not self.set_speed(50):
            self.logger.error("设置速度失败")
            return False
        
        self.logger.info("夹爪初始化完成")
        return True
    
    def get_status(self):
        """获取夹爪状态"""
        status = {
            'position': self.get_current_position(),
            'torque': self.get_current_torque(),
            'command_complete': self.is_command_complete(),
            'stroke_found': self.is_stroke_found()
        }
        
        self.logger.info(f"夹爪状态: {status}")
        return status


def main():
    """主程序示例"""
    # 创建夹爪控制器
    gripper = LebaiGripperController(port='COM4')
    
    try:
        # 连接夹爪
        if not gripper.connect():
            print("连接失败")
            return
        
        # 初始化夹爪
        if not gripper.initialize_gripper():
            print("初始化失败")
            return
        
        # 获取状态
        status = gripper.get_status()
        print(f"当前状态: {status}")
        
        # 张开夹爪
        print("张开夹爪...")
        gripper.open_gripper(100, 50)
        gripper.wait_for_completion()
        
        time.sleep(2)
        
        # 关闭夹爪
        print("关闭夹爪...")
        gripper.close_gripper(0, 50)
        gripper.wait_for_completion()
        
        # 获取最终状态
        final_status = gripper.get_status()
        print(f"最终状态: {final_status}")
        
    except KeyboardInterrupt:
        print("程序被用户中断")
        
    except Exception as e:
        print(f"程序异常: {e}")
        
    finally:
        # 断开连接
        gripper.disconnect()


if __name__ == "__main__":
    main()