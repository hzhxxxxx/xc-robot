#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
像素坐标转完整TCP坐标工具
功能：输入像素坐标和深度值，输出完整的TCP坐标 [x, y, z, rx, ry, rz]
"""

import sys
import os
import time
import numpy as np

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
    ROBOT_AVAILABLE = False

class PixelToCompleteTCPTool:
    def __init__(self):
        # 新的手眼标定变换矩阵 (方法0 - 最稳定)
        self.new_transform_matrix = np.array([
            [ 0.99878281,  0.01828112,  0.04581166, -0.03413313],
            [-0.0169267,   0.99941313, -0.02978047,  0.0530811 ],
            [-0.0463292,   0.02896878,  0.99850609,  0.30938637],
            [ 0.0,         0.0,         0.0,         1.0        ]
        ])
        
        # 旧的变换矩阵 (之前使用的)
        self.old_transform_matrix = np.array([
            [-0.233311, -0.865085,  0.444064, -329.8],
            [-0.972278,  0.200238, -0.120748,  125.2],
            [ 0.015539, -0.459926, -0.887821, -129.9],
            [      0.0,       0.0,       0.0,    1.0]
        ])
        
        self.robot = None
        
        print("✅ 像素坐标转完整TCP工具初始化完成")
        self.load_camera_intrinsics()
        self.initialize_robot()
    
    def load_camera_intrinsics(self):
        """加载相机内参"""
        current_dir = os.path.dirname(os.path.abspath(__file__))
        project_root = os.path.dirname(current_dir)
        intrinsics_path = os.path.join(project_root, "IntrinsicMatrix.npz")
        
        try:
            # 加载内参文件
            data = np.load(intrinsics_path)
            camera_matrix = data['arr_0']  # 通常是3x3的相机内参矩阵
            
            # 提取内参
            self.fx = camera_matrix[0, 0]
            self.fy = camera_matrix[1, 1]
            self.cx = camera_matrix[0, 2]
            self.cy = camera_matrix[1, 2]
            
            print(f"✅ 相机内参加载成功:")
            print(f"   焦距: fx={self.fx:.2f}, fy={self.fy:.2f}")
            print(f"   主点: cx={self.cx:.2f}, cy={self.cy:.2f}")
            return True
            
        except Exception as e:
            print(f"❌ 加载相机内参失败: {e}")
            print("⚠️ 将使用默认内参")
            self.fx = 680.77
            self.fy = 683.52
            self.cx = 645.59
            self.cy = 390.81
            return False
    
    def initialize_robot(self):
        """初始化机械臂连接（可选）"""
        if not ROBOT_AVAILABLE:
            print("⚠️ 机械臂库不可用，将使用手动输入模式")
            return False
        
        try:
            print("🤖 尝试连接机械臂...")
            self.robot = Robot.RPC('192.168.58.2')
            
            if not hasattr(self.robot, 'is_conect') or not self.robot.is_conect:
                print("⚠️ 机械臂连接失败，将使用手动输入模式")
                self.robot = None
                return False
            
            print("✅ 机械臂连接成功")
            return True
            
        except Exception as e:
            print(f"⚠️ 机械臂连接异常: {e}，将使用手动输入模式")
            self.robot = None
            return False
    
    def get_current_tcp_pose(self):
        """获取当前TCP位姿"""
        if self.robot is None:
            # 手动输入模式
            print("\n📍 请输入当前机械臂TCP位姿:")
            try:
                x = float(input("X坐标 (mm): "))
                y = float(input("Y坐标 (mm): "))
                z = float(input("Z坐标 (mm): "))
                rx = float(input("RX姿态 (度): "))
                ry = float(input("RY姿态 (度): "))
                rz = float(input("RZ姿态 (度): "))
                
                current_tcp = [x, y, z, rx, ry, rz]
                print(f"✅ 当前TCP位姿: [{x:.1f}, {y:.1f}, {z:.1f}, {rx:.1f}, {ry:.1f}, {rz:.1f}]")
                return current_tcp
                
            except ValueError:
                print("❌ 输入格式错误")
                return None
        else:
            # 自动获取
            try:
                error, current_tcp = self.robot.GetActualToolFlangePose()
                if error == 0:
                    print(f"✅ 当前TCP位姿: [{current_tcp[0]:.1f}, {current_tcp[1]:.1f}, {current_tcp[2]:.1f}, {current_tcp[3]:.1f}, {current_tcp[4]:.1f}, {current_tcp[5]:.1f}]")
                    return current_tcp
                else:
                    print(f"❌ 获取TCP位姿失败，错误码: {error}")
                    return None
            except Exception as e:
                print(f"❌ 获取TCP位姿异常: {e}")
                return None
    
    def pixel_to_3d(self, pixel_u, pixel_v, depth_mm):
        """像素坐标转换为3D坐标"""
        depth_m = depth_mm / 1000.0
        
        # 像素坐标到3D坐标的转换公式
        x = (pixel_u - self.cx) * depth_m / self.fx
        y = (pixel_v - self.cy) * depth_m / self.fy
        z = depth_m
        
        # 转换为毫米
        x_mm = x * 1000.0
        y_mm = y * 1000.0
        z_mm = z * 1000.0
        
        print(f"📐 像素→3D转换:")
        print(f"   像素坐标: ({pixel_u}, {pixel_v}), 深度: {depth_mm}mm")
        print(f"   3D坐标: [{x_mm:.1f}, {y_mm:.1f}, {z_mm:.1f}] mm")
        
        return np.array([x_mm, y_mm, z_mm])
    
    def transform_coordinates(self, camera_coords, use_new_matrix=True):
        """执行坐标变换"""
        transform_matrix = self.new_transform_matrix if use_new_matrix else self.old_transform_matrix
        
        if use_new_matrix:
            # 新变换矩阵：输入单位毫米，转换为米进行计算
            camera_coords_m = camera_coords / 1000.0  # 转换为米
            camera_homo = np.array([camera_coords_m[0], camera_coords_m[1], camera_coords_m[2], 1.0])
            
            # 应用变换矩阵
            robot_homo = transform_matrix @ camera_homo
            robot_coords_mm = robot_homo[:3] * 1000.0  # 转换回毫米
        else:
            # 旧变换矩阵：直接使用毫米单位
            camera_homo = np.array([camera_coords[0], camera_coords[1], camera_coords[2], 1.0])
            robot_homo = transform_matrix @ camera_homo
            robot_coords_mm = robot_homo[:3]
        
        print(f"🔄 坐标变换:")
        print(f"   相机坐标: [{camera_coords[0]:.1f}, {camera_coords[1]:.1f}, {camera_coords[2]:.1f}] mm")
        print(f"   变换偏移: [{robot_coords_mm[0]:.1f}, {robot_coords_mm[1]:.1f}, {robot_coords_mm[2]:.1f}] mm")
        
        return robot_coords_mm
    
    def calculate_complete_tcp(self, current_tcp, robot_offset):
        """计算完整的目标TCP坐标"""
        target_tcp = current_tcp.copy()
        
        # 只修改位置，保持姿态不变
        target_tcp[0] = current_tcp[0] + robot_offset[0]  # X
        target_tcp[1] = current_tcp[1] + robot_offset[1]  # Y
        target_tcp[2] = current_tcp[2] + robot_offset[2]  # Z
        # 姿态保持不变: target_tcp[3], target_tcp[4], target_tcp[5]
        
        return target_tcp
    
    def run(self):
        """运行主程序"""
        print("\n" + "="*60)
        print("🎯 像素坐标转完整TCP坐标工具")
        print("="*60)
        
        try:
            while True:
                # 1. 获取当前TCP位姿
                print("\n📍 步骤1: 获取当前机械臂TCP位姿")
                current_tcp = self.get_current_tcp_pose()
                if current_tcp is None:
                    print("❌ 无法获取当前TCP位姿")
                    break
                
                # 2. 输入像素坐标和深度
                print("\n📍 步骤2: 输入物体的像素坐标和深度值")
                try:
                    pixel_u = float(input("像素U坐标 (列): "))
                    pixel_v = float(input("像素V坐标 (行): "))
                    depth_mm = float(input("深度值 (mm): "))
                    
                    if depth_mm <= 0:
                        print("❌ 深度值必须大于0")
                        continue
                        
                except ValueError:
                    print("❌ 输入格式错误，请输入数字")
                    continue
                
                # 3. 选择变换矩阵
                print("\n🔄 步骤3: 选择变换矩阵")
                print("1. 新变换矩阵 (新标定结果)")
                print("2. 旧变换矩阵 (之前使用)")
                
                matrix_choice = input("请选择 (1 或 2): ").strip()
                use_new = matrix_choice != "2"
                matrix_name = "新变换矩阵" if use_new else "旧变换矩阵"
                print(f"✅ 选择了: {matrix_name}")
                
                # 4. 执行完整转换
                print("\n🔄 步骤4: 执行完整坐标转换")
                
                # 像素坐标转3D坐标
                camera_coords = self.pixel_to_3d(pixel_u, pixel_v, depth_mm)
                
                # 3D坐标转机械臂偏移量
                robot_offset = self.transform_coordinates(camera_coords, use_new)
                
                # 计算完整目标TCP坐标
                target_tcp = self.calculate_complete_tcp(current_tcp, robot_offset)
                
                # 5. 显示结果
                print(f"\n🎯 最终结果:")
                print("="*60)
                print(f"当前TCP位姿: [{current_tcp[0]:.1f}, {current_tcp[1]:.1f}, {current_tcp[2]:.1f}, {current_tcp[3]:.1f}, {current_tcp[4]:.1f}, {current_tcp[5]:.1f}]")
                print(f"变换偏移量:   [{robot_offset[0]:+.1f}, {robot_offset[1]:+.1f}, {robot_offset[2]:+.1f}, +0.0, +0.0, +0.0]")
                print(f"目标TCP位姿: [{target_tcp[0]:.1f}, {target_tcp[1]:.1f}, {target_tcp[2]:.1f}, {target_tcp[3]:.1f}, {target_tcp[4]:.1f}, {target_tcp[5]:.1f}]")
                
                print(f"\n📋 完整TCP坐标 (可直接复制使用):")
                print(f"[{target_tcp[0]:.1f}, {target_tcp[1]:.1f}, {target_tcp[2]:.1f}, {target_tcp[3]:.1f}, {target_tcp[4]:.1f}, {target_tcp[5]:.1f}]")
                
                # 6. 询问是否继续
                print(f"\n🔄 是否继续转换其他坐标？(y/n): ", end="")
                continue_choice = input().strip().lower()
                
                if continue_choice not in ['y', 'yes', '是']:
                    break
                    
            print("\n👋 感谢使用像素坐标转完整TCP工具!")
                
        except KeyboardInterrupt:
            print("\n🛑 程序被用户中断")
        except Exception as e:
            print(f"\n❌ 程序异常: {e}")
            import traceback
            traceback.print_exc()
        finally:
            if self.robot:
                try:
                    self.robot.CloseRPC()
                except:
                    pass

def main():
    """主函数"""
    print("🚀 启动像素坐标转完整TCP坐标工具")
    print("📋 功能: 像素坐标 + 深度值 → 完整TCP坐标 [x, y, z, rx, ry, rz]")
    
    tool = PixelToCompleteTCPTool()
    tool.run()

if __name__ == "__main__":
    main()