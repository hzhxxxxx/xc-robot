#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乐白夹爪Lua末端协议控制程序
基于FR3机械臂末端Lua开放功能和乐白夹爪通讯协议V1.5

控制流程：
1. 设置末端通讯参数（115200, 8N1）
2. 启用末端Lua脚本功能
3. 配置夹爪为乐白品牌
4. 使用FR3夹爪控制SDK函数进行控制

作者：基于FR3机械臂SDK和乐白夹爪末端Lua适配协议
日期：2025-08-06
"""

import sys
import os
import time
import logging
from typing import Optional, Tuple

# 添加FR3控制库路径
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = current_dir
fr3_control_path = os.path.join(project_root, 'fr3_control')

if os.path.exists(fr3_control_path):
    sys.path.insert(0, fr3_control_path)
    print(f"✓ 已添加fr3_control路径: {fr3_control_path}")
else:
    print(f"✗ 未找到fr3_control文件夹: {fr3_control_path}")
    sys.exit(1)

try:
    from fairino import Robot
    print("✅ fairino库导入成功")
except ImportError as e:
    print(f"❌ fairino库导入失败: {e}")
    sys.exit(1)


class LeBaiGripperLuaController:
    """乐白夹爪Lua末端协议控制器"""
    
    # 乐白夹爪厂商编号（自定义，因为FR3默认不支持乐白）
    LEBAI_COMPANY_ID = 6  # 6-乐白（自定义编号）
    LEBAI_DEVICE_ID = 0   # 设备型号编号
    
    def __init__(self, robot_ip='192.168.58.2'):
        """
        初始化乐白夹爪控制器
        
        Args:
            robot_ip: FR3机械臂IP地址
        """
        self.robot_ip = robot_ip
        self.robot = None
        self.is_connected = False
        self.gripper_id = 1  # 夹爪ID，支持1-8
        
        # 设置日志
        logging.basicConfig(level=logging.INFO, 
                          format='%(asctime)s - %(levelname)s - %(message)s')
        self.logger = logging.getLogger(__name__)
        
    def connect(self) -> bool:
        """连接并初始化机械臂末端Lua夹爪控制"""
        try:
            # 1. 连接机械臂
            self.robot = Robot.RPC(self.robot_ip)
            self.logger.info(f"成功连接到机械臂: {self.robot_ip}")
            
            # 2. 设置末端通讯参数（乐白夹爪：115200, 8N1）
            self.logger.info("设置末端通讯参数...")
            error = self.robot.SetAxleCommunicationParam(7, 8, 1, 0, 100, 3, 100)
            if error != 0:
                raise Exception(f"设置通讯参数失败，错误码: {error}")
            self.logger.info("✓ 通讯参数设置成功: 115200波特率, 8N1")
            
            # 3. 启用末端Lua脚本功能
            self.logger.info("启用末端Lua脚本功能...")
            error = self.robot.SetAxleLuaEnable(1)  # 1=启用
            if error != 0:
                raise Exception(f"启用末端Lua失败，错误码: {error}")
            self.logger.info("✓ 末端Lua脚本功能已启用")
            
            # 4. 验证Lua状态
            error, status = self.robot.GetAxleLuaEnableStatus()
            if error != 0 or status != 1:
                raise Exception(f"末端Lua状态验证失败，错误码: {error}, 状态: {status}")
            self.logger.info("✓ 末端Lua状态验证通过")
            
            # 5. 配置夹爪为乐白品牌（使用自定义编号）
            self.logger.info("配置夹爪为乐白品牌...")
            error = self.robot.SetGripperConfig(self.LEBAI_COMPANY_ID, self.LEBAI_DEVICE_ID)
            if error != 0:
                raise Exception(f"配置夹爪失败，错误码: {error}")
            self.logger.info("✓ 夹爪配置成功")
            
            # 6. 验证夹爪配置
            error, config = self.robot.GetGripperConfig()
            if error == 0:
                self.logger.info(f"当前夹爪配置: 厂商={config[0]}, 设备={config[1]}")
            
            self.is_connected = True
            self.logger.info("🎉 乐白夹爪Lua控制器初始化完成")
            return True
            
        except Exception as e:
            self.logger.error(f"初始化失败: {e}")
            return False
    
    def _check_connection(self):
        """检查连接状态"""
        if not self.is_connected:
            raise Exception("未连接到机械臂，请先调用connect()方法")
    
    def initialize_gripper(self) -> bool:
        """
        初始化夹爪（找行程）
        这是夹爪使用前的必要步骤
        """
        self._check_connection()
        self.logger.info("开始初始化夹爪（找行程）...")
        
        try:
            # 激活夹爪
            error = self.robot.ActGripper(self.gripper_id, 1)  # 1=激活
            if error != 0:
                raise Exception(f"激活夹爪失败，错误码: {error}")
            self.logger.info("✓ 夹爪激活成功")
            
            # 等待激活完成
            time.sleep(2)
            
            self.logger.info("✓ 夹爪初始化完成")
            return True
            
        except Exception as e:
            self.logger.error(f"初始化夹爪失败: {e}")
            return False
    
    def set_position(self, position: int, force: int = 50, speed: int = 50, 
                    timeout: int = 30, block: bool = True) -> bool:
        """
        设置夹爪位置
        
        Args:
            position: 位置百分比 (0-100)，0=完全闭合，100=完全打开
            force: 力度百分比 (0-100)
            speed: 速度百分比 (0-100)
            timeout: 超时时间（秒）
            block: 是否阻塞等待完成
        """
        self._check_connection()
        
        if not 0 <= position <= 100:
            raise ValueError("位置值必须在0-100之间")
        if not 0 <= force <= 100:
            raise ValueError("力度值必须在0-100之间")
        if not 0 <= speed <= 100:
            raise ValueError("速度值必须在0-100之间")
        
        try:
            self.logger.info(f"设置夹爪位置: {position}%, 力度: {force}%, 速度: {speed}%")
            
            # 使用FR3夹爪控制函数，Lua脚本会处理具体的Modbus通讯
            error = self.robot.MoveGripper(
                index=self.gripper_id,
                pos=position,
                vel=speed,
                force=force,
                maxtime=timeout * 1000,  # 转换为毫秒
                block=1 if block else 0,
                type=0,
                rotNum=0,
                rotVel=0,
                rotTorque=0
            )
            
            if error != 0:
                raise Exception(f"设置夹爪位置失败，错误码: {error}")
            
            self.logger.info("✓ 夹爪位置设置成功")
            
            # 如果是阻塞模式，等待完成
            if block:
                return self.wait_for_completion(timeout)
            
            return True
            
        except Exception as e:
            self.logger.error(f"设置夹爪位置失败: {e}")
            return False
    
    def open_gripper(self, position: int = 100, force: int = 50, speed: int = 50) -> bool:
        """
        打开夹爪
        
        Args:
            position: 打开位置百分比 (0-100)
            force: 力度百分比 (0-100)
            speed: 速度百分比 (0-100)
        """
        self.logger.info(f"打开夹爪到{position}%")
        return self.set_position(position, force, speed)
    
    def close_gripper(self, position: int = 0, force: int = 50, speed: int = 50) -> bool:
        """
        关闭夹爪
        
        Args:
            position: 关闭位置百分比 (0-100)
            force: 力度百分比 (0-100)  
            speed: 速度百分比 (0-100)
        """
        self.logger.info(f"关闭夹爪到{position}%")
        return self.set_position(position, force, speed)
    
    def wait_for_completion(self, timeout: int = 10) -> bool:
        """
        等待夹爪动作完成
        
        Args:
            timeout: 超时时间（秒）
        """
        try:
            start_time = time.time()
            
            while time.time() - start_time < timeout:
                error, status = self.robot.GetGripperMotionDone()
                
                if error != 0:
                    self.logger.warning(f"获取夹爪状态失败，错误码: {error}")
                    time.sleep(0.5)
                    continue
                
                # status格式: [fault, motion_done]
                if len(status) >= 2:
                    fault, motion_done = status[0], status[1]
                    
                    if fault == 1:  # 有错误
                        self.logger.error("夹爪运动出现故障")
                        return False
                    
                    if motion_done == 1:  # 运动完成
                        self.logger.info("✓ 夹爪运动完成")
                        return True
                
                time.sleep(0.2)
            
            self.logger.warning("等待夹爪完成超时")
            return False
            
        except Exception as e:
            self.logger.error(f"等待完成失败: {e}")
            return False
    
    def get_gripper_status(self) -> Optional[dict]:
        """
        获取夹爪状态信息
        
        Returns:
            包含夹爪状态信息的字典，失败返回None
        """
        self._check_connection()
        
        try:
            error, status = self.robot.GetGripperMotionDone()
            
            if error != 0:
                self.logger.error(f"获取夹爪状态失败，错误码: {error}")
                return None
            
            if len(status) >= 2:
                return {
                    'fault': status[0],  # 0=无故障, 1=有故障
                    'motion_done': status[1],  # 0=运动中, 1=运动完成
                    'timestamp': time.time()
                }
            
            return None
            
        except Exception as e:
            self.logger.error(f"获取夹爪状态异常: {e}")
            return None
    
    def reset_gripper(self) -> bool:
        """重置夹爪"""
        self._check_connection()
        
        try:
            self.logger.info("重置夹爪...")
            error = self.robot.ActGripper(self.gripper_id, 0)  # 0=复位
            if error != 0:
                raise Exception(f"重置夹爪失败，错误码: {error}")
            
            time.sleep(1)  # 等待重置完成
            self.logger.info("✓ 夹爪重置成功")
            return True
            
        except Exception as e:
            self.logger.error(f"重置夹爪失败: {e}")
            return False
    
    def disconnect(self):
        """断开连接"""
        if self.robot:
            try:
                self.robot.CloseRPC()
                self.logger.info("已断开机械臂连接")
            except:
                pass
        self.is_connected = False


def demo_lebai_gripper_control():
    """乐白夹爪控制演示程序"""
    
    print("=" * 50)
    print("    乐白夹爪Lua末端协议控制演示")
    print("=" * 50)
    
    # 创建控制器
    gripper = LeBaiGripperLuaController('192.168.58.2')
    
    try:
        # 1. 连接并初始化
        print("\n1. 连接并初始化机械臂...")
        if not gripper.connect():
            print("❌ 连接失败，请检查网络和机械臂状态")
            return
        
        # 2. 初始化夹爪
        print("\n2. 初始化夹爪（找行程）...")
        if not gripper.initialize_gripper():
            print("❌ 夹爪初始化失败")
            return
        
        # 3. 获取初始状态
        print("\n3. 获取夹爪初始状态...")
        status = gripper.get_gripper_status()
        if status:
            print(f"   夹爪状态: 故障={status['fault']}, 运动完成={status['motion_done']}")
        
        # 4. 打开夹爪
        print("\n4. 打开夹爪到80%...")
        if gripper.open_gripper(position=80, force=30, speed=50):
            print("✓ 夹爪打开成功")
        time.sleep(2)
        
        # 5. 关闭夹爪
        print("\n5. 关闭夹爪到20%...")
        if gripper.close_gripper(position=20, force=30, speed=50):
            print("✓ 夹爪关闭成功")
        time.sleep(2)
        
        # 6. 完全打开
        print("\n6. 完全打开夹爪...")
        if gripper.open_gripper(position=100, force=50, speed=80):
            print("✓ 夹爪完全打开成功")
        time.sleep(2)
        
        # 7. 完全关闭
        print("\n7. 完全关闭夹爪...")
        if gripper.close_gripper(position=0, force=50, speed=80):
            print("✓ 夹爪完全关闭成功")
        time.sleep(2)
        
        # 8. 最终状态检查
        print("\n8. 检查最终状态...")
        status = gripper.get_gripper_status()
        if status:
            print(f"   最终状态: 故障={status['fault']}, 运动完成={status['motion_done']}")
        
        print("\n🎉 演示完成！")
        
    except Exception as e:
        print(f"❌ 演示过程中发生错误: {e}")
    
    finally:
        # 断开连接
        gripper.disconnect()


if __name__ == "__main__":
    demo_lebai_gripper_control()