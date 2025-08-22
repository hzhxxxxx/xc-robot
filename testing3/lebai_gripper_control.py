#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乐白夹爪直接控制程序
绕过FR3机械臂WebApp，通过Modbus RTU协议直接控制乐白夹爪

基于分析：
1. FR3机械臂WebApp不支持乐白夹爪（仅支持Robotiq、慧灵、天机、大寰、知行等品牌）
2. 乐白夹爪使用标准Modbus RTU协议通信
3. FR3机械臂可设置为Modbus主站，直接与夹爪通信

硬件连接：
- 乐白夹爪RS485线（A/B线）连接到FR3机械臂末端RS485接口
- 夹爪供电：24V DC
- 通信参数：115200波特率，8N1数据格式

作者：基于FR3机械臂SDK和乐白夹爪通信协议V1.5
日期：2025-08-06
"""

import sys
import os
import time
import logging

# 添加FR3控制库路径
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(current_dir)  # 上级目录才是项目根目录
fr3_control_path = os.path.join(project_root, 'fr3_control')

if os.path.exists(fr3_control_path):
    sys.path.insert(0, fr3_control_path)
    print(f"✓ 已添加fr3_control路径: {fr3_control_path}")
else:
    print(f"✗ 未找到fr3_control文件夹: {fr3_control_path}")
    sys.exit(1)

sys.path.insert(0, project_root)

try:
    from fairino import Robot
    print("✅ fairino库导入成功")
except ImportError as e:
    print(f"❌ fairino库导入失败: {e}")
    sys.exit(1)

class LeBaiGripperController:
    """乐白夹爪控制器类"""
    
    # 乐白夹爪Modbus寄存器地址定义
    REG_POSITION_CONTROL = 0x9C40  # 40000 - 夹爪幅度控制（可写）0-100
    REG_FORCE_CONTROL = 0x9C41     # 40001 - 夹爪力度控制（可写）0-100  
    REG_CURRENT_POSITION = 0x9C45  # 40005 - 夹爪当前位置（可读）0-100
    REG_CURRENT_FORCE = 0x9C46     # 40006 - 夹爪当前力矩（可读）0-100
    REG_FIND_STROKE = 0x9C48       # 40008 - 找行程指令（可写）
    REG_STATUS = 0x9C47            # 40007 - 夹爪状态（可读）1-完成，0-执行中
    
    # 夹爪设备地址
    GRIPPER_DEVICE_ADDR = 1
    
    def __init__(self, robot_ip='192.168.58.2'):
        """
        初始化夹爪控制器
        
        Args:
            robot_ip: FR3机械臂IP地址
        """
        self.robot_ip = robot_ip
        self.robot = None
        self.is_connected = False
        
        # 设置日志
        logging.basicConfig(level=logging.INFO, 
                          format='%(asctime)s - %(levelname)s - %(message)s')
        self.logger = logging.getLogger(__name__)
        
    def connect(self):
        """连接机械臂并配置Modbus通信"""
        try:
            # 连接机械臂
            self.robot = Robot.RPC(self.robot_ip)
            self.logger.info(f"成功连接到机械臂: {self.robot_ip}")
            
            # 设置外设协议为Modbus主站
            error = self.robot.SetExDevProtocol(4098)  # 4098 = ModbusMaster
            if error != 0:
                raise Exception(f"设置Modbus主站失败，错误码: {error}")
            self.logger.info("成功设置机械臂为Modbus主站")
            
            # 验证协议设置
            error, protocol = self.robot.GetExDevProtocol()
            if error != 0 or protocol != 4098:
                raise Exception(f"验证Modbus协议失败，错误码: {error}, 协议: {protocol}")
            
            # 设置末端通信参数（乐白夹爪要求：115200, 8N1）
            # 参数说明：baudRate=7(115200), dataBit=8, stopBit=1, verify=0(None), 
            #          timeout=100ms, timeoutTimes=3, period=100ms
            error = self.robot.SetAxleCommunicationParam(7, 8, 1, 0, 100, 3, 100)
            if error != 0:
                raise Exception(f"设置通信参数失败，错误码: {error}")
            self.logger.info("成功设置通信参数: 115200波特率, 8N1")
            
            # 验证通信参数
            result = self.robot.GetAxleCommunicationParam()
            if result[0] == 0:
                params = result[1:]
                self.logger.info(f"通信参数验证: 波特率={params[0]}, 数据位={params[1]}, "
                               f"停止位={params[2]}, 校验位={params[3]}")
            
            self.is_connected = True
            self.logger.info("夹爪控制器初始化完成")
            return True
            
        except Exception as e:
            self.logger.error(f"连接失败: {e}")
            return False
    
    def _write_register(self, reg_addr, value, description=""):
        """
        写入Modbus寄存器
        
        Args:
            reg_addr: 寄存器地址
            value: 写入值
            description: 操作描述
        """
        if not self.is_connected:
            raise Exception("未连接到机械臂")
        
        # 分解寄存器地址为高8位和低8位
        reg_h_addr = (reg_addr >> 8) & 0xFF
        reg_l_addr = reg_addr & 0xFF
        
        # 调用AxleSensorRegWrite函数
        # 参数：设备地址, 寄存器高8位, 寄存器低8位, 寄存器个数, 数据1, 数据2, 是否阻塞
        error = self.robot.AxleSensorRegWrite(
            self.GRIPPER_DEVICE_ADDR, reg_h_addr, reg_l_addr, 1, value, 0, 0
        )
        
        if error != 0:
            raise Exception(f"{description}失败，错误码: {error}")
        
        self.logger.info(f"{description}成功: 寄存器0x{reg_addr:04X} = {value}")
        return True
    
    def find_stroke(self):
        """
        执行夹爪找行程（初始化）
        这是夹爪使用前的必要步骤
        """
        self.logger.info("开始执行夹爪找行程...")
        self._write_register(self.REG_FIND_STROKE, 1, "找行程指令")
        
        # 等待找行程完成
        self.logger.info("等待找行程完成...")
        time.sleep(3)  # 给夹爪足够时间完成找行程
        
        self.logger.info("夹爪找行程完成")
    
    def set_position(self, position):
        """
        设置夹爪位置
        
        Args:
            position: 位置百分比 (0-100)，0=完全闭合，100=完全打开
        """
        if not 0 <= position <= 100:
            raise ValueError("位置值必须在0-100之间")
        
        self._write_register(self.REG_POSITION_CONTROL, position, 
                           f"设置夹爪位置为{position}%")
    
    def set_force(self, force):
        """
        设置夹爪力度
        
        Args:
            force: 力度百分比 (0-100)
        """
        if not 0 <= force <= 100:
            raise ValueError("力度值必须在0-100之间")
        
        self._write_register(self.REG_FORCE_CONTROL, force, 
                           f"设置夹爪力度为{force}%")
    
    def open_gripper(self, position=100, force=50):
        """
        打开夹爪
        
        Args:
            position: 打开位置百分比 (0-100)
            force: 力度百分比 (0-100)
        """
        self.logger.info(f"打开夹爪到{position}%，力度{force}%")
        self.set_force(force)
        time.sleep(0.1)  # 短暂延时确保力度设置生效
        self.set_position(position)
    
    def close_gripper(self, position=0, force=50):
        """
        关闭夹爪
        
        Args:
            position: 关闭位置百分比 (0-100)
            force: 力度百分比 (0-100)
        """
        self.logger.info(f"关闭夹爪到{position}%，力度{force}%")
        self.set_force(force)
        time.sleep(0.1)  # 短暂延时确保力度设置生效
        self.set_position(position)
    
    def wait_for_completion(self, timeout=10):
        """
        等待夹爪动作完成
        
        Args:
            timeout: 超时时间（秒）
        
        注意：此功能需要AxleSensorRegRead函数支持，
        如果SDK中没有此函数，需要联系法奥意威技术支持获取
        """
        self.logger.warning("等待完成功能需要AxleSensorRegRead函数支持")
        self.logger.warning("如果SDK中没有此函数，请联系法奥意威技术支持")
        # 暂时使用固定延时
        time.sleep(2)
    
    def disconnect(self):
        """断开连接"""
        if self.robot:
            try:
                self.robot.CloseRPC()
                self.logger.info("已断开机械臂连接")
            except:
                pass
        self.is_connected = False


def demo_gripper_control():
    """夹爪控制演示程序"""
    
    # 创建夹爪控制器
    gripper = LeBaiGripperController('192.168.58.2')
    
    try:
        # 连接并初始化
        if not gripper.connect():
            print("连接失败，请检查网络和机械臂状态")
            return
        
        print("=== 乐白夹爪控制演示 ===")
        
        # 1. 执行找行程（初始化）
        print("\n1. 执行夹爪找行程...")
        gripper.find_stroke()
        
        # 2. 设置力度
        print("\n2. 设置夹爪力度为30%...")
        gripper.set_force(30)
        time.sleep(1)
        
        # 3. 打开夹爪
        print("\n3. 打开夹爪到80%...")
        gripper.open_gripper(position=80, force=30)
        time.sleep(2)
        
        # 4. 关闭夹爪
        print("\n4. 关闭夹爪到20%...")
        gripper.close_gripper(position=20, force=30)
        time.sleep(2)
        
        # 5. 完全打开
        print("\n5. 完全打开夹爪...")
        gripper.open_gripper(position=100, force=50)
        time.sleep(2)
        
        # 6. 完全关闭
        print("\n6. 完全关闭夹爪...")
        gripper.close_gripper(position=0, force=50)
        time.sleep(2)
        
        print("\n=== 演示完成 ===")
        
    except Exception as e:
        print(f"演示过程中发生错误: {e}")
    
    finally:
        # 断开连接
        gripper.disconnect()


if __name__ == "__main__":
    demo_gripper_control()
