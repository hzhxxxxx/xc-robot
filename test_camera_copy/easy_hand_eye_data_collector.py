#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
EasyHandEye标定数据收集工具
集成现有的相机和机械臂控制功能
"""

import sys
import os
import time
import numpy as np
from pyorbbecsdk import *
import json
from datetime import datetime
from easy_hand_eye_calibration import EasyHandEyeCalibrator

# 添加FR3控制库路径
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(current_dir)
fr3_control_path = os.path.join(project_root, 'fr3_control')

if os.path.exists(fr3_control_path):
    sys.path.insert(0, fr3_control_path)
    print(f"✓ 已添加fr3_control路径: {fr3_control_path}")
else:
    print(f"✗ 未找到fr3_control文件夹: {fr3_control_path}")

try:
    from fairino import Robot
    print("✅ fairino库导入成功")
    ROBOT_AVAILABLE = True
except ImportError as e:
    print(f"⚠️ fairino库导入失败: {e}")
    print("将在仅数据收集模式下运行")
    ROBOT_AVAILABLE = False

class EasyHandEyeDataCollector:
    """EasyHandEye标定数据收集器"""
    
    def __init__(self, calibration_mode='AX=ZB'):
        """
        初始化数据收集器
        
        Args:
            calibration_mode: 标定模式 'AX=XB' 或 'AX=ZB'
        """
        self.calibrator = EasyHandEyeCalibrator(calibration_mode=calibration_mode)
        self.camera_pipeline = None
        self.robot = None
        self.collection_count = 0
        
        print(f"🚀 EasyHandEye数据收集器初始化完成")
        print(f"📊 标定模式: {calibration_mode}")
    
    def initialize_camera(self):
        """初始化相机"""
        print("🔍 初始化相机系统...")
        
        try:
            self.camera_pipeline = Pipeline()
            config = Config()
            
            # 配置深度流
            depth_profile_list = self.camera_pipeline.get_stream_profile_list(OBSensorType.DEPTH_SENSOR)
            depth_profile = depth_profile_list.get_default_video_stream_profile()
            config.enable_stream(depth_profile)
            
            # 配置彩色流
            color_profile_list = self.camera_pipeline.get_stream_profile_list(OBSensorType.COLOR_SENSOR)
            color_profile = color_profile_list.get_default_video_stream_profile()
            config.enable_stream(color_profile)
            
            self.camera_pipeline.start(config)
            
            # 预热相机
            for _ in range(10):
                self.camera_pipeline.wait_for_frames(100)
            
            print("✅ 相机初始化完成")
            return True
            
        except Exception as e:
            print(f"❌ 相机初始化失败: {e}")
            return False
    
    def initialize_robot(self):
        """初始化机械臂"""
        if not ROBOT_AVAILABLE:
            print("⚠️ 机械臂库不可用，跳过机械臂初始化")
            return False
            
        print("🤖 初始化机械臂...")
        
        try:
            self.robot = Robot.RPC('192.168.58.2')
            
            if not hasattr(self.robot, 'is_conect') or not self.robot.is_conect:
                print("❌ 机械臂连接失败")
                return False
            print("✅ 机械臂连接成功")
            
            # 设置自动模式并使能
            ret = self.robot.Mode(0)
            if ret != 0:
                print(f"❌ 设置自动模式失败，错误码: {ret}")
                return False
            
            time.sleep(0.5)
            
            ret = self.robot.RobotEnable(1)
            if ret != 0:
                print(f"❌ 使能失败，错误码: {ret}")
                return False
            print("✅ 机械臂已使能")
            
            time.sleep(1.5)
            return True
            
        except Exception as e:
            print(f"❌ 机械臂初始化异常: {e}")
            return False
    
    def capture_calibration_image(self, save_path: str = None) -> str:
        """捕获标定图像"""
        if self.camera_pipeline is None:
            print("❌ 相机未初始化")
            return None
        
        try:
            frames = self.camera_pipeline.wait_for_frames(1000)
            color_frame = frames.get_color_frame()
            
            if color_frame is None:
                print("❌ 获取彩色帧失败")
                return None
            
            # 转换为numpy数组
            color_data = np.frombuffer(color_frame.get_data(), dtype=np.uint8)
            height = color_frame.get_height()
            width = color_frame.get_width()
            color_image = color_data.reshape((height, width, 3))
            
            # 生成保存路径
            if save_path is None:
                timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                save_path = os.path.join(self.calibrator.output_dir, f"calibration_{timestamp}.jpg")
            
            # 保存图像
            cv2.imwrite(save_path, color_image)
            print(f"✅ 图像已保存: {save_path}")
            
            return save_path
            
        except Exception as e:
            print(f"❌ 图像捕获失败: {e}")
            return None
    
    def get_robot_pose(self) -> str:
        """获取机械臂位姿字符串"""
        if not ROBOT_AVAILABLE or self.robot is None:
            # 手动输入模式
            print("📍 请手动输入机械臂位姿:")
            print("格式: [x, y, z, rx, ry, rz] 或 x y z rx ry rz")
            pose_input = input("机械臂位姿: ").strip()
            return pose_input
        
        try:
            error, tcp_pose = self.robot.GetActualToolFlangePose()
            if error != 0:
                print(f"❌ 获取TCP位姿失败，错误码: {error}")
                return None
            
            # 获取关节角度
            error, joint_angles = self.robot.GetActualJointPos()
            if error != 0:
                joint_angles = [0, 0, 0, 0, 0, 0]
            
            # 构建位姿字符串 [x, y, z, rx, ry, rz]
            pose_str = f"[{tcp_pose[0]:.2f}, {tcp_pose[1]:.2f}, {tcp_pose[2]:.2f}, {joint_angles[3]:.2f}, {joint_angles[4]:.2f}, {joint_angles[5]:.2f}]"
            
            print(f"✅ 机械臂位姿: {pose_str}")
            return pose_str
            
        except Exception as e:
            print(f"❌ 获取机械臂位姿异常: {e}")
            return None
    
    def collect_calibration_pair(self, description: str = "") -> bool:
        """
        收集标定数据对
        
        Args:
            description: 标定点描述
        """
        print(f"\n{'='*60}")
        print(f"📍 收集标定数据对 {self.collection_count + 1}")
        if description:
            print(f"📝 描述: {description}")
        print(f"{'='*60}")
        
        print("📋 操作步骤:")
        print("1. 将标定板放置在机械臂工作空间内")
        print("2. 确保标定板清晰可见")
        print("3. 移动机械臂到合适的观测位置")
        print("4. 按回车开始采集...")
        
        input("准备好后按回车继续...")
        
        # 获取机械臂位姿
        robot_pose = self.get_robot_pose()
        if robot_pose is None:
            print("❌ 获取机械臂位姿失败")
            return False
        
        # 捕获图像
        image_path = self.capture_calibration_image()
        if image_path is None:
            print("❌ 图像捕获失败")
            return False
        
        # 添加标定数据对
        success = self.calibrator.add_calibration_pair(image_path, robot_pose)
        
        if success:
            self.collection_count += 1
            print(f"✅ 标定数据对收集成功! (总数: {self.collection_count})")
            return True
        else:
            print("❌ 标定数据对收集失败")
            return False
    
    def collect_grid_calibration(self, num_points: int = 8) -> bool:
        """
        网格式收集标定数据
        
        Args:
            num_points: 标定点数量
        """
        print(f"🎯 网格式标定数据收集")
        print(f"📊 目标收集 {num_points} 个标定点")
        print(f"📋 建议: 在不同位置和姿态下收集数据")
        
        collected_count = 0
        
        for i in range(num_points):
            print(f"\n{'🔸' * 25} 标定点 {i+1}/{num_points} {'🔸' * 25}")
            print(f"📍 请将标定板放置在位置 {i+1}")
            print(f"💡 建议:")
            print(f"   - 改变机械臂的姿态 (旋转20-30度)")
            print(f"   - 改变观测距离")
            print(f"   - 确保标定板清晰可见")
            
            choice = input(f"选择操作: [c]收集此点 / [s]跳过 / [q]完成收集: ").strip().lower()
            
            if choice == 'q':
                print("🏁 用户选择完成收集")
                break
            elif choice == 's':
                print("⏭️ 跳过此点")
                continue
            elif choice == 'c':
                if self.collect_calibration_pair(f"网格点{i+1}"):
                    collected_count += 1
                else:
                    print("❌ 标定点收集失败")
            else:
                print("⚠️ 输入无效，跳过此点")
        
        print(f"\n📊 标定数据收集总结:")
        print(f"   成功收集: {collected_count} 个标定点")
        print(f"   建议最少: 3 个标定点")
        
        return collected_count >= 3
    
    def run_calibration(self) -> bool:
        """运行完整的标定流程"""
        print("🚀 开始EasyHandEye标定流程")
        print("=" * 60)
        
        # 初始化设备
        if not self.initialize_camera():
            print("❌ 相机初始化失败")
            return False
        
        robot_ready = self.initialize_robot()
        if not robot_ready:
            print("⚠️ 机械臂初始化失败，将使用手动输入模式")
        
        print("\n📋 操作选项:")
        print("1. 收集新的标定数据")
        print("2. 加载已有标定数据")
        print("3. 执行标定")
        print("4. 验证标定结果")
        print("5. 退出")
        
        while True:
            choice = input("\n请选择操作 (1-5): ").strip()
            
            if choice == '1':
                print("\n🎯 开始收集标定数据...")
                num_points = int(input("请输入要收集的标定点数量 (建议5-8): ") or "5")
                if self.collect_grid_calibration(num_points):
                    print("✅ 标定数据收集完成")
                else:
                    print("❌ 标定数据收集失败")
            
            elif choice == '2':
                filename = input("请输入标定数据文件名 (如: calibration_results.json): ").strip()
                if self.calibrator.load_calibration_results(filename):
                    print("✅ 标定数据加载成功")
                else:
                    print("❌ 标定数据加载失败")
            
            elif choice == '3':
                if len(self.calibrator.calibration_data) < 3:
                    print(f"❌ 标定数据不足: {len(self.calibrator.calibration_data)}/3")
                    print("请先收集足够的标定数据")
                    continue
                
                print("\n🔧 开始执行标定...")
                if self.calibrator.calibrate():
                    print("✅ 标定完成!")
                    
                    # 显示标定结果
                    print(f"\n📊 标定结果:")
                    print(f"变换矩阵:")
                    print(self.calibrator.hand_eye_transform)
                    
                    # 验证标定结果
                    validation = self.calibrator.validate_calibration()
                    print(f"\n📊 验证结果:")
                    for key, value in validation.items():
                        if key != 'error':
                            print(f"   {key}: {value}")
                else:
                    print("❌ 标定失败")
            
            elif choice == '4':
                if self.calibrator.hand_eye_transform is None:
                    print("❌ 请先执行标定")
                    continue
                
                print("\n🔍 验证标定结果...")
                validation = self.calibrator.validate_calibration()
                
                if 'error' in validation:
                    print("❌ 验证失败")
                else:
                    print("✅ 验证完成!")
                    print(f"📊 验证结果:")
                    for key, value in validation.items():
                        print(f"   {key}: {value}")
            
            elif choice == '5':
                print("👋 退出程序")
                break
            
            else:
                print("❌ 无效选择")
        
        return True
    
    def cleanup(self):
        """清理资源"""
        if self.camera_pipeline:
            try:
                self.camera_pipeline.stop()
                print("✅ 相机已关闭")
            except:
                pass
        
        if self.robot:
            try:
                self.robot.ServoMoveEnd()
                self.robot.RobotEnable(0)
                self.robot.CloseRPC()
                print("✅ 机械臂连接已关闭")
            except:
                pass

def main():
    """主函数"""
    collector = EasyHandEyeDataCollector(calibration_mode='AX=ZB')
    
    try:
        success = collector.run_calibration()
        return 0 if success else 1
        
    except KeyboardInterrupt:
        print("\n🛑 用户中断程序")
        return 1
    except Exception as e:
        print(f"\n❌ 程序异常: {e}")
        import traceback
        traceback.print_exc()
        return 1
    finally:
        collector.cleanup()

if __name__ == "__main__":
    try:
        exit_code = main()
        sys.exit(exit_code)
    except KeyboardInterrupt:
        print("\n🛑 程序终止")
        sys.exit(1)