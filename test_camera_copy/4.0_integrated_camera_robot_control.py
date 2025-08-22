#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
物体3D坐标变换工具 (增强版) - 分步运动版本
功能：输入物体在相机中的3D坐标，经过变换矩阵→旋转矩阵→偏差值，输出最终的机械臂坐标
并读取机械臂当前位置，计算目标绝对坐标，支持两步分段控制机械臂移动
"""

import numpy as np
import sys
import os
import time
import math
from pyorbbecsdk import *
import open3d as o3d
from pymodbus.client import ModbusSerialClient as ModbusClient
from pymodbus.exceptions import ModbusIOException, ConnectionException
from pymodbus import pymodbus_apply_logging_config

# ===================== 配置参数 =====================
# 偏差值配置 (可以直接修改这里的数值)
OFFSET_X = 5.0  # X方向偏差 (mm)
OFFSET_Y = 7.0  # Y方向偏差 (mm) 
OFFSET_Z = -135.0  # Z方向偏差 (mm)

# 分步运动等待时间配置
STEP_WAIT_TIME = 1.0  # 第一步运动完成后的等待时间 (秒)
# ==================================================

# 添加FR3控制库路径
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(current_dir)
fr3_control_path = os.path.join(project_root, 'fr3_control')

if os.path.exists(fr3_control_path):
    sys.path.insert(0, fr3_control_path)

try:
    from fairino import Robot
    ROBOT_AVAILABLE = True
except ImportError:
    ROBOT_AVAILABLE = False

# ===================== 相机识别模块 =====================
class SimpleObjectDetector:
    def __init__(self):
        self.camera_pipeline = None
        self.camera_intrinsics = None

        # 检测参数配置
        self.min_depth = 200      # 20cm
        self.max_depth = 700      # 70cm

        # 点云处理参数
        self.voxel_size = 0.003   # 3mm下采样
        self.statistical_nb_neighbors = 20
        self.statistical_std_ratio = 2.5

        print("✅ 简化的点云物体检测系统初始化完成")

    def initialize_camera(self):
        """初始化相机"""
        print("🔍 初始化相机...")

        try:
            self.camera_pipeline = Pipeline()
            config = Config()

            # 配置深度流和彩色流
            depth_profile_list = self.camera_pipeline.get_stream_profile_list(OBSensorType.DEPTH_SENSOR)
            color_profile_list = self.camera_pipeline.get_stream_profile_list(OBSensorType.COLOR_SENSOR)

            depth_profile = depth_profile_list.get_default_video_stream_profile()
            color_profile = color_profile_list.get_default_video_stream_profile()

            config.enable_stream(depth_profile)
            config.enable_stream(color_profile)
            self.camera_pipeline.start(config)

            # 获取相机内参
            try:
                depth_video_profile = depth_profile.as_video_stream_profile()
                self.camera_intrinsics = depth_video_profile.get_intrinsics()
                print(f"✅ 相机内参: fx={self.camera_intrinsics.fx:.1f}, fy={self.camera_intrinsics.fy:.1f}")
            except:
                # 使用默认内参
                self.camera_intrinsics = type('obj', (object,), {
                    'fx': 694.8356123259316, 'fy': 697.1369871410024,
                    'ppx': 649.6439475263359, 'ppy': 354.0791667067006,
                    'width': 1280, 'height': 720
                })()
                print("✅ 使用默认相机内参")

            # 预热相机
            for _ in range(5):
                self.camera_pipeline.wait_for_frames(100)

            print("✅ 相机初始化完成")
            return True

        except Exception as e:
            print(f"❌ 相机初始化失败: {e}")
            return False

    def get_point_cloud_directly(self):
        """直接获得相机的点云图"""
        print("📷 获取相机点云图...")

        try:
            # 使用点云滤波器直接获取点云
            point_cloud_filter = PointCloudFilter()
            align_filter = AlignFilter(align_to_stream=OBStreamType.COLOR_STREAM)

            # 获取帧数据
            frames = self.camera_pipeline.wait_for_frames(1000)
            if frames is None:
                print("❌ 获取帧数据失败")
                return None

            depth_frame = frames.get_depth_frame()
            color_frame = frames.get_color_frame()

            if not depth_frame:
                print("❌ 获取深度帧失败")
                return None
            
            if not color_frame:
                print("❌ 获取彩色帧失败")
                return None

            # 对齐帧
            aligned_frames = align_filter.process(frames)
            if aligned_frames is None:
                print("❌ 帧对齐失败")
                return None

            # 设置点云格式
            point_format = OBFormat.RGB_POINT if color_frame else OBFormat.POINT
            point_cloud_filter.set_create_point_format(point_format)

            # 生成点云
            point_cloud_frame = point_cloud_filter.process(aligned_frames)
            if point_cloud_frame is None:
                print("❌ 点云生成失败")
                return None

            # 转换为Open3D点云格式
            pcd = self.convert_orbbec_to_open3d(point_cloud_frame, color_frame is not None)

            if pcd is not None:
                print(f"✅ 点云获取完成，点数: {len(pcd.points)}")

            return pcd

        except Exception as e:
            print(f"❌ 点云获取失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def convert_orbbec_to_open3d(self, point_cloud_frame, has_color):
        """将Orbbec点云帧转换为Open3D点云"""
        try:
            # 获取点云数据
            points_data = np.frombuffer(point_cloud_frame.get_data(), dtype=np.float32)

            if has_color:
                # RGB点云格式：每个点6个float32值 (x, y, z, r, g, b)
                points_data = points_data.reshape(-1, 6)
                points = points_data[:, :3]  # XYZ坐标
                colors = points_data[:, 3:6] / 255.0  # RGB颜色，归一化到[0,1]
            else:
                # 普通点云格式：每个点3个float32值 (x, y, z)
                points_data = points_data.reshape(-1, 3)
                points = points_data
                colors = None

            # 过滤无效点
            valid_mask = ~np.isnan(points).any(axis=1) & ~np.isinf(points).any(axis=1)
            valid_mask &= (points[:, 2] > 0)  # Z坐标大于0

            if np.sum(valid_mask) == 0:
                print("❌ 没有有效的点云数据")
                return None

            points = points[valid_mask]
            if colors is not None:
                colors = colors[valid_mask]

            # 创建Open3D点云
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(points)

            if colors is not None:
                pcd.colors = o3d.utility.Vector3dVector(colors)

            return pcd

        except Exception as e:
            print(f"❌ 点云格式转换失败: {e}")
            return None

    def preprocess_point_cloud(self, pcd, save_debug=True):
        """点云预处理"""
        print("🔧 点云预处理...")
        try:
            # 分析原始点云的深度分布
            points = np.asarray(pcd.points)
            depths = points[:, 2]  # 点云坐标直接就是mm单位

            print(f"📊 原始点云深度分析:")
            print(f"   总点数: {len(points)}")
            print(f"   深度范围: {depths.min():.1f}mm - {depths.max():.1f}mm")
            print(f"   深度均值: {depths.mean():.1f}mm")
            print(f"   深度中位数: {np.median(depths):.1f}mm")

            # 深度过滤（直接使用mm单位）
            depth_mask = (points[:, 2] >= self.min_depth) & (points[:, 2] <= self.max_depth)
            valid_depth_count = np.sum(depth_mask)

            print(f"🔍 深度过滤 ({self.min_depth}mm - {self.max_depth}mm):")
            print(f"   符合深度条件的点数: {valid_depth_count}")

            if valid_depth_count < 100:
                print("⚠️ 深度过滤后点数太少，扩大深度范围")
                # 自动调整深度范围
                depth_10th = np.percentile(depths, 10)
                depth_90th = np.percentile(depths, 90)

                expanded_min = max(100, depth_10th - 50)  # 至少100mm，向前扩展50mm
                expanded_max = min(1500, depth_90th + 100)  # 最多1500mm，向后扩展100mm

                depth_mask = (points[:, 2] >= expanded_min) & (points[:, 2] <= expanded_max)
                valid_depth_count = np.sum(depth_mask)

                print(f"   使用扩展范围: {expanded_min:.1f}mm - {expanded_max:.1f}mm")
                print(f"   扩展后点数: {valid_depth_count}")

            if valid_depth_count < 100:
                print("❌ 深度过滤后点数仍然太少")
                return None

            filtered_pcd = pcd.select_by_index(np.where(depth_mask)[0])
            print(f"✅ 深度过滤后点数: {len(filtered_pcd.points)}")

            # 统计滤波去噪
            cleaned_pcd, _ = filtered_pcd.remove_statistical_outlier(
                nb_neighbors=self.statistical_nb_neighbors,
                std_ratio=self.statistical_std_ratio
            )
            print(f"✅ 统计滤波后点数: {len(cleaned_pcd.points)}")

            # 下采样
            downsampled_pcd = cleaned_pcd.voxel_down_sample(voxel_size=self.voxel_size)
            print(f"✅ 下采样后点数: {len(downsampled_pcd.points)}")

            return downsampled_pcd

        except Exception as e:
            print(f"❌ 点云预处理失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def remove_table_by_y_range(self, pcd, table_ratio=0.15, save_debug=True):
        """基于Y坐标范围智能去除桌面（底部点云）"""
        try:
            print("🎨 基于Y坐标范围智能去除桌面...")

            points = np.asarray(pcd.points)  # 点云坐标直接就是mm单位

            # 分析Y坐标分布（注意：相机坐标系中Y轴向下为正）
            y_coords = points[:, 1]
            y_min = np.min(y_coords)  # 最上面的点（Y值最小）
            y_max = np.max(y_coords)  # 最下面的点（Y值最大）
            y_range_total = y_max - y_min

            print(f"   Y坐标分析:")
            print(f"   Y坐标范围: {y_min:.1f}mm 到 {y_max:.1f}mm")
            print(f"   总Y范围: {y_range_total:.1f}mm")
            print(f"   最下面的点 (桌面区域): Y = {y_max:.1f}mm")

            # 智能计算移除范围：基于总Y范围的比例
            remove_range_mm = y_range_total * table_ratio

            # 定义要移除的Y坐标范围：从最下面往上移除计算出的范围
            y_remove_min = y_max - remove_range_mm  # 移除范围的上边界
            y_remove_max = y_max                    # 移除范围的下边界（最下面）

            print(f"   智能移除计算:")
            print(f"   桌面比例: {table_ratio*100:.1f}%")
            print(f"   计算移除厚度: {remove_range_mm:.1f}mm")
            print(f"   移除Y范围: {y_remove_min:.1f}mm 到 {y_remove_max:.1f}mm")

            # 额外的安全检查：确保移除范围合理
            if remove_range_mm < 10:
                print("⚠️ 计算的移除范围太小，设置最小值10mm")
                remove_range_mm = 10
                y_remove_min = y_max - remove_range_mm
            elif remove_range_mm > y_range_total * 0.5:
                print("⚠️ 计算的移除范围太大，限制为总范围的50%")
                remove_range_mm = y_range_total * 0.5
                y_remove_min = y_max - remove_range_mm

            print(f"   最终移除厚度: {remove_range_mm:.1f}mm")

            # 创建移除掩码：移除底部指定范围的点
            table_mask = (y_coords >= y_remove_min) & (y_coords <= y_remove_max)
            object_mask = ~table_mask

            table_count = np.sum(table_mask)
            object_count = np.sum(object_mask)

            print(f"   移除结果:")
            print(f"   原始点数: {len(points)}")
            print(f"   移除点数: {table_count} ({table_count/len(points)*100:.1f}%)")
            print(f"   保留点数: {object_count} ({object_count/len(points)*100:.1f}%)")

            # 验证移除效果
            if object_count < 50:
                print("⚠️ 移除桌面后点数太少，可能移除范围过大")
                print(f"💡 建议：减小桌面比例（当前{table_ratio*100:.1f}%）")
                return pcd

            if table_count < len(points) * 0.05:
                print("⚠️ 移除的点数太少，可能桌面检测不充分")
                print(f"💡 建议：增大桌面比例（当前{table_ratio*100:.1f}%）")

            # 创建过滤后的点云（只保留非桌面的点）
            object_pcd = pcd.select_by_index(np.where(object_mask)[0])

            print(f"✅ 基于Y坐标智能移除桌面完成")
            return object_pcd

        except Exception as e:
            print(f"❌ Y坐标桌面移除失败: {e}")
            import traceback
            traceback.print_exc()
            return pcd

    def find_nearest_point_cluster(self, pcd, save_debug=True):
        """找到最近的点集并计算目标坐标"""
        try:
            if len(pcd.points) < 5:
                print("❌ 点数太少，无法找到有效点集")
                return None

            print("🎯 寻找最近的点集...")

            points = np.asarray(pcd.points)  # 点云坐标直接就是mm单位

            # 按Z坐标排序，找到最近的点
            z_coords = points[:, 2]
            min_z = np.min(z_coords)

            print(f"   最近距离: {min_z:.1f}mm")

            # 定义"最近点集"：Z坐标在最小值附近的点（直接使用mm）
            z_threshold = 20  # 20mm范围内认为是同一个点集
            near_mask = z_coords <= (min_z + z_threshold)

            near_points = points[near_mask]

            if len(near_points) < 3:
                print("⚠️ 最近点集点数太少，扩大搜索范围")
                z_threshold = 50  # 扩大到50mm
                near_mask = z_coords <= (min_z + z_threshold)
                near_points = points[near_mask]

            print(f"   最近点集点数: {len(near_points)} (阈值: {z_threshold}mm)")

            if len(near_points) < 3:
                print("❌ 最近点集仍然太少")
                return None

            # 在最近点集中进行聚类，找到最大的连通区域
            if len(near_points) > 10:
                # 如果点数较多，进行聚类找到最大的连通区域
                near_pcd = o3d.geometry.PointCloud()
                near_pcd.points = o3d.utility.Vector3dVector(near_points)

                # 使用较小的聚类参数（注意：Open3D的eps参数需要与点云单位一致）
                labels = np.array(near_pcd.cluster_dbscan(eps=10, min_points=3))  # 10mm聚类半径

                if labels.max() >= 0:
                    # 找到最大的簇
                    unique_labels, counts = np.unique(labels[labels >= 0], return_counts=True)
                    largest_cluster_label = unique_labels[np.argmax(counts)]
                    largest_cluster_mask = labels == largest_cluster_label
                    target_points = near_points[largest_cluster_mask]

                    print(f"   最大连通区域点数: {len(target_points)}")
                else:
                    # 如果聚类失败，使用所有最近点
                    target_points = near_points
                    print(f"   聚类失败，使用所有最近点: {len(target_points)}")
            else:
                # 点数较少，直接使用所有最近点
                target_points = near_points
                print(f"   直接使用所有最近点: {len(target_points)}")

            # 计算目标坐标：[平均x, 平均y, 最小z]（直接使用mm单位）
            target_x = np.mean(target_points[:, 0])
            target_y = np.mean(target_points[:, 1])
            target_z = np.min(target_points[:, 2])  # 使用最小Z值

            target_coords = np.array([target_x, target_y, target_z])

            print(f"🎯 目标坐标计算完成:")
            print(f"   X坐标 (平均): {target_x:.1f}mm")
            print(f"   Y坐标 (平均): {target_y:.1f}mm")
            print(f"   Z坐标 (最小): {target_z:.1f}mm")

            return {
                'target_coordinates_mm': target_coords,  # 直接就是mm单位
                'point_count': len(target_points),
                'z_threshold_used_mm': z_threshold,  # mm单位
                'cluster_points': target_points
            }

        except Exception as e:
            print(f"❌ 最近点集检测失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def detect_target_object(self, save_debug=False):
        """完整的目标物体检测流程"""
        print("\n🔍 开始目标物体检测...")
        print("=" * 60)

        try:
            # 第一步：获取点云
            pcd = self.get_point_cloud_directly()
            if pcd is None:
                print("❌ 点云获取失败")
                return None

            # 第二步：预处理点云
            processed_pcd = self.preprocess_point_cloud(pcd, save_debug)
            if processed_pcd is None:
                print("❌ 点云预处理失败")
                return None

            # 第三步：基于Y坐标范围智能去除桌面
            object_pcd = self.remove_table_by_y_range(processed_pcd, table_ratio=0.15, save_debug=save_debug)

            # 第四步：找最近点集并计算目标坐标
            target_result = self.find_nearest_point_cluster(object_pcd, save_debug)

            if target_result is None:
                print("❌ 未找到有效的目标点集")
                return None

            # 显示结果
            coords_mm = target_result['target_coordinates_mm']
            print(f"\n🎯 目标检测结果:")
            print("=" * 50)
            print(f"📍 目标坐标 (相机坐标系):")
            print(f"   X = {coords_mm[0]:7.1f} mm")
            print(f"   Y = {coords_mm[1]:7.1f} mm")
            print(f"   Z = {coords_mm[2]:7.1f} mm (最近距离)")
            print(f"\n📊 检测统计:")
            print(f"   目标点集点数: {target_result['point_count']}")
            print(f"   Z轴搜索阈值: {target_result['z_threshold_used_mm']} mm")
            print("=" * 50)

            return target_result

        except Exception as e:
            print(f"❌ 检测流程失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def cleanup(self):
        """清理资源"""
        if self.camera_pipeline:
            try:
                self.camera_pipeline.stop()
                print("✅ 相机已关闭")
            except:
                pass

# ===================== 手眼标定模块 =====================
def camera_to_robot_coords(camera_x, camera_y, camera_z):
    """
    将相机坐标系中的3D坐标转换为机械臂末端坐标系中的坐标
    
    参数:
        camera_x, camera_y, camera_z: 物体在相机坐标系中的3D坐标 (mm)
    
    返回:
        最终的机械臂坐标
    """
    print(f"\n🔄 开始坐标变换...")
    
    # 步骤1: 新的手眼标定变换矩阵 (机械臂末端到相机, 单位:毫米)
    transform_matrix = np.array([
        [ 0.999626 ,-0.0235772 , -0.013845  , -12.3782],
        [ 0.0237553,  0.999635,   0.0128432, -113.164],
        [ 0.0135371, -0.0131673,  0.999822,   39.7528],
        [ 0.0,        0.0,        0.0,        1.0    ]
    ])
    
    # 构造齐次坐标
    camera_homo = np.array([camera_x, camera_y, camera_z, 1.0])
    
    # 矩阵乘法: 变换矩阵 × 相机坐标
    robot_homo = transform_matrix @ camera_homo
    
    # 提取xyz坐标
    robot_x, robot_y, robot_z = robot_homo[:3]
    
    print(f"   步骤1 - 手眼标定变换:")
    print(f"     输入相机坐标: [{camera_x:.1f}, {camera_y:.1f}, {camera_z:.1f}] mm")
    print(f"     变换后坐标: [{robot_x:.1f}, {robot_y:.1f}, {robot_z:.1f}] mm")
    
    # 步骤2: 加上偏差值 (使用程序开头定义的变量)
    final_x = robot_x + OFFSET_X
    final_y = robot_y + OFFSET_Y
    final_z = robot_z + OFFSET_Z
    
    print(f"   步骤2 - 添加偏差值:")
    print(f"     偏差值: [{OFFSET_X:+.1f}, {OFFSET_Y:+.1f}, {OFFSET_Z:+.1f}] mm")
    print(f"     最终增量坐标: [{final_x:.1f}, {final_y:.1f}, {final_z:.1f}] mm")
    
    return robot_x, robot_y, robot_z, final_x, final_y, final_z

def initialize_robot():
    """初始化机械臂连接"""
    if not ROBOT_AVAILABLE:
        print("⚠️ 机械臂库不可用，将使用模拟模式")
        return None
        
    print("🤖 初始化机械臂连接...")
    
    try:
        # 连接机械臂
        robot = Robot.RPC('192.168.58.2')
        
        if not hasattr(robot, 'is_conect') or not robot.is_conect:
            print("❌ 机械臂连接失败")
            return None
        print("✅ 机械臂连接成功")
        
        # 设置自动模式并使能
        ret = robot.Mode(0)
        if ret != 0:
            print(f"❌ 设置自动模式失败，错误码: {ret}")
            return None
        print("✅ 设置为自动模式")
        
        time.sleep(0.5)
        
        ret = robot.RobotEnable(1)
        if ret != 0:
            print(f"❌ 使能失败，错误码: {ret}")
            return None
        print("✅ 机械臂已使能")
        
        time.sleep(1.5)
        
        return robot
        
    except Exception as e:
        print(f"❌ 机械臂初始化异常: {e}")
        return None

def get_current_tcp_pose(robot):
    """获取当前TCP位姿"""
    if robot is None:
        print("⚠️ 机械臂不可用，请手动输入当前TCP位姿")
        try:
            print("\n📍 请输入当前机械臂TCP位姿:")
            x = float(input("X坐标 (mm): "))
            y = float(input("Y坐标 (mm): "))
            z = float(input("Z坐标 (mm): "))
            rx = float(input("RX姿态 (度): "))
            ry = float(input("RY姿态 (度): "))
            rz = float(input("RZ姿态 (度): "))
            return [x, y, z, rx, ry, rz]
        except ValueError:
            print("❌ 输入格式错误")
            return None
    
    try:
        error, current_tcp = robot.GetActualToolFlangePose()
        if error == 0:
            print(f"✅ 当前TCP位姿: X={current_tcp[0]:.1f}, Y={current_tcp[1]:.1f}, Z={current_tcp[2]:.1f}")
            print(f"            姿态: RX={current_tcp[3]:.2f}, RY={current_tcp[4]:.2f}, RZ={current_tcp[5]:.2f}")
            return current_tcp
        else:
            print(f"❌ 获取TCP位姿失败，错误码: {error}")
            return None
    except Exception as e:
        print(f"❌ 获取TCP位姿异常: {e}")
        return None


def validate_target_pose(current_tcp, target_pose):
    """验证目标位姿的安全性"""
    if current_tcp is None or target_pose is None:
        print("⚠️ 无法验证安全性，位姿数据无效")
        return True
    
    # 计算移动距离
    dx = target_pose[0] - current_tcp[0]
    dy = target_pose[1] - current_tcp[1]
    dz = target_pose[2] - current_tcp[2]
    move_distance = (dx**2 + dy**2 + dz**2)**0.5
    
    print(f"\n🔍 安全性检查:")
    print(f"   移动距离: {move_distance:.1f} mm ({move_distance/10:.1f} cm)")
    print(f"   移动向量: [{dx:+.1f}, {dy:+.1f}, {dz:+.1f}] mm")
    
    # 安全距离检查
    if move_distance > 1000:  # 100cm
        print("⚠️ 警告：移动距离超过100cm，可能不安全")
        confirm = input("是否继续？(y/n): ").strip().lower()
        return confirm in ['y', 'yes', '是']
    elif move_distance > 500:  # 50cm
        print("⚠️ 注意：移动距离超过50cm")
        confirm = input("是否继续？(y/n): ").strip().lower()
        return confirm in ['y', 'yes', '是']
    elif move_distance < 5:  # 0.5cm
        print("⚠️ 移动距离很小，可能没有意义")
        confirm = input("是否继续？(y/n): ").strip().lower()
        return confirm in ['y', 'yes', '是']
    else:
        print("✅ 移动距离在安全范围内")
        return True

def smooth_servo_motion(robot, start_pose, target_pose, distance_mm, step_name=""):
    """平滑ServoCart运动（基于参考代码的最佳实践）"""
    
    if robot is None:
        print("⚠️ 机械臂不可用，仅模拟移动")
        print(f"模拟增量移动: [{dx:+.1f}, {dy:+.1f}, {dz:+.1f}] mm")
        time.sleep(1.0)
        print("✅ 模拟增量移动完成")
        return True
    
    try:
        dx = target_pose[0]
        dy = target_pose[1]
        dz = target_pose[2]
        # 直接构造增量位姿 [dx, dy, dz, drx, dry, drz]
        target_incremental_pose = [dx, dy, dz, 0.0, 0.0, 0.0]
        
        # 计算移动距离，用于确定插值点数量
        move_distance = (dx**2 + dy**2 + dz**2)**0.5
        
        print(f"\n🚀 开始执行插值增量运动...")
        print(f"📏 增量移动: dx={dx:+.1f}mm, dy={dy:+.1f}mm, dz={dz:+.1f}mm")
        print(f"📐 欧拉角增量: drx=0°, dry=0°, drz=0°") 
        print(f"📏 总移动距离: {move_distance:.1f}mm")
        
        # 增量模式专用参数（速度控制成功后，尝试提高效率）
        steps = max(100, int(move_distance / 2.0))  # 适中插值点，每4mm一个点
        servo_speed = 5.0                           # 5.0是安全范围内最低速度
        cycle_time = 0.010                          # 降低到40ms，在稳定基础上提高效率
        
        print(f"🔧 插值参数: steps={steps}, speed={servo_speed}, cycle={cycle_time*1000:.0f}ms")
        print(f"🎯 目标增量: [{dx:+.1f}, {dy:+.1f}, {dz:+.1f}, 0.0, 0.0, 0.0]")
        print(f"💡 增量模式特点: 每个插值点都是小步进，需要更多点和更低速度")
        print(f"📈 使用平缓S-曲线: 降低陡峭度2.0，控制中段最大速度")
        print(f"🔑 关键修正: 80ms伺服周期 + 每步限制2mm，双重控制避免速度超限")
        print(f"⏳ 预计总耗时: {(steps * cycle_time):.1f}秒（慢无所谓，稳定最重要）")
        
        # 启动伺服模式
        ret = robot.ServoMoveStart()
        if ret != 0:
            print(f"❌ 伺服运动开始失败，错误码: {ret}")
            return False
        print("✅ 伺服模式已启动")
        
        # 执行插值轨迹运动
        success_count = 0
        failed_count = 0
        
        for i in range(steps + 1):
            t = i / steps
            
            # S-曲线插值确保更平滑的加速度变化
            if t <= 0.0:
                t_smooth = 0.0
            elif t >= 1.0:
                t_smooth = 1.0
            else:
                # S-曲线（Sigmoid变种）：控制最大速度，避免中段速度过快
                # 使用更平缓的S-曲线，降低最大速度
                steepness = 2.0  # 降低陡峭度，让速度变化更平缓
                t_smooth = 0.5 * (1.0 + math.tanh(steepness * (t - 0.5)) / math.tanh(steepness * 0.5))
            
            # 计算当前步骤的增量位姿（从0插值到目标增量）
            interpolated_incremental_pose = []
            
            # 计算相对于上一步的增量变化
            if i == 0:
                prev_t_smooth = 0.0
            else:
                prev_t = (i-1) / steps
                if prev_t <= 0.0:
                    prev_t_smooth = 0.0
                elif prev_t >= 1.0:
                    prev_t_smooth = 1.0
                else:
                    prev_t_smooth = 0.5 * (1.0 + math.tanh(steepness * (prev_t - 0.5)) / math.tanh(steepness * 0.5))
            
            # 计算每步的实际增量变化
            step_delta_t = t_smooth - prev_t_smooth
            
            for j in range(6):  # dx,dy,dz,drx,dry,drz
                step_increment = step_delta_t * target_incremental_pose[j]
                
                # 限制每步最大增量（避免中段速度过快）
                max_step_increment = 2.0 if j < 3 else 0.1  # xyz限制2mm，角度限制0.1度
                if abs(step_increment) > max_step_increment:
                    step_increment = max_step_increment if step_increment > 0 else -max_step_increment
                
                interpolated_incremental_pose.append(step_increment)
            
            # 发送增量模式伺服指令（mode=2）
            ret = robot.ServoCart(mode=2, desc_pos=interpolated_incremental_pose, vel=servo_speed)
            if ret == 0:
                success_count += 1
            else:
                failed_count += 1
                # 只在前几次失败时显示错误，避免刷屏
                if failed_count <= 5:
                    print(f"⚠️ 轨迹点 {i} 执行失败，错误码: {ret}")
            
            # 显示进度（每25%显示一次）
            if i % (steps // 4) == 0:
                progress = (i / steps) * 100
                step_size = (step_delta_t**2 * sum(target_incremental_pose[j]**2 for j in range(3)))**0.5
                print(f"控制速度进度: {progress:.1f}%, 当前步增量: [{interpolated_incremental_pose[0]:+.2f}, {interpolated_incremental_pose[1]:+.2f}, {interpolated_incremental_pose[2]:+.2f}], 步长: {step_size:.2f}mm")
            
            # 关键：等待足够的处理时间（参考文档建议）
            time.sleep(cycle_time)
        
        # 结束伺服模式
        ret = robot.ServoMoveEnd()
        if ret != 0:
            print(f"⚠️ 伺服运动结束警告，错误码: {ret}")
        else:
            print("✅ 伺服模式已结束")
        
        # 统计执行结果
        success_rate = (success_count / (steps + 1)) * 100
        print(f"\n📊 执行统计:")
        print(f"   总轨迹点数: {steps + 1}")
        print(f"   成功执行: {success_count}")
        print(f"   执行失败: {failed_count}")
        print(f"   成功率: {success_rate:.1f}%")
        
        # 判断运动是否成功（成功率>80%为合格）
        motion_success = success_rate > 80.0
        
        if motion_success:
            print("✅ 插值增量运动完成")
        else:
            print("❌ 插值增量运动失败，成功率过低")
            
        return motion_success
            
    except Exception as e:
        print(f"❌ 增量运动异常: {e}")
        try:
            robot.ServoMoveEnd()
        except:
            pass
        return False


def move_to_target_and_return_two_steps(robot, step1_increment, step2_increment):
    """控制机械臂分两步增量运动，停留3秒后分步返回原位置"""
    if robot is None:
        print("⚠️ 机械臂不可用，仅模拟增量运动")
        print(f"模拟分步增量运动:")
        print(f"  第一步增量: [{step1_increment[0]:+.1f}, {step1_increment[1]:+.1f}, {step1_increment[2]:+.1f}] (X-Y轴)")
        print(f"  等待 {STEP_WAIT_TIME} 秒...")
        time.sleep(0.5)  # 缩短模拟时间
        print(f"  第二步增量: [{step2_increment[0]:+.1f}, {step2_increment[1]:+.1f}, {step2_increment[2]:+.1f}] (Z轴)")
        print("模拟停留3秒...")
        time.sleep(0.5)  # 缩短模拟时间
        print("模拟分步返回增量运动...")
        print(f"  第一步返回增量: [{-step2_increment[0]:+.1f}, {-step2_increment[1]:+.1f}, {-step2_increment[2]:+.1f}] (Z轴返回)")
        print(f"  等待 {STEP_WAIT_TIME} 秒...")
        time.sleep(0.5)  # 缩短模拟时间
        print(f"  第二步返回增量: [{-step1_increment[0]:+.1f}, {-step1_increment[1]:+.1f}, {-step1_increment[2]:+.1f}] (X-Y轴返回)")
        print("模拟分步返回完成!")
        return True
    
    try:
        print(f"\n🚀 开始分步增量运动序列...")
        print(f"📍 第一步增量:   [{step1_increment[0]:+.1f}, {step1_increment[1]:+.1f}, {step1_increment[2]:+.1f}] (X-Y轴)")
        print(f"🎯 第二步增量:   [{step2_increment[0]:+.1f}, {step2_increment[1]:+.1f}, {step2_increment[2]:+.1f}] (Z轴)")
        
        # 第一步运动：X-Y增量运动
        step1_distance = np.sqrt(step1_increment[0]**2 + step1_increment[1]**2)
        
        
        print(f"\n🔸 第一步增量运动：X-Y轴")
        print(f"📏 第一步距离: {step1_distance:.1f} mm")
        
        # 第一步增量运动：从零增量到第一步增量
        zero_increment = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        step1_success = smooth_servo_motion(robot, zero_increment, step1_increment, step1_distance, "第一步")
        
        if not step1_success:
            print("❌ 第一步运动失败")
            return False
        
        print("✅ 第一步运动完成")
        
        # 等待指定时间
        print(f"⏳ 第一步完成后等待 {STEP_WAIT_TIME} 秒...")
        time.sleep(STEP_WAIT_TIME)
        
        # 第二步运动：Z轴增量运动
        step2_distance = abs(step2_increment[2])
        
        print(f"\n🔹 第二步增量运动：Z轴")
        print(f"📏 第二步距离: {step2_distance:.1f} mm")
        
        # 第二步增量运动：从零增量到第二步增量
        step2_success = smooth_servo_motion(robot, zero_increment, step2_increment, step2_distance, "第二步")
        
        if not step2_success:
            print("❌ 第二步运动失败")
            return False
        
        print("✅ 第二步运动完成，已完成所有增量运动")
        
        # 停留3秒
        print("⏳ 在目标位置停留3秒...并夹住")
        time.sleep(1.0)
        client = ModbusClient(port='COM4', baudrate=115200, stopbits=1, bytesize=8, parity='N', timeout=5)
        result = client.write_registers(address=40000, values=[50], device_id=1)
        time.sleep(1.0)
        
        # 分步返回原位置（反向增量运动）
        print("\n🔄 开始分步返回原位置...")
        
        # 第一步返回：Z轴反向增量运动
        return_step2_increment = [-step2_increment[0], -step2_increment[1], -step2_increment[2], 0.0, 0.0, 0.0]
        return_step1_distance = abs(return_step2_increment[2])
        
        print(f"📍 第一步返回增量: [{return_step2_increment[0]:+.1f}, {return_step2_increment[1]:+.1f}, {return_step2_increment[2]:+.1f}] (Z轴返回)")
        
        print(f"\n🔹 第一步返回：Z轴反向增量运动")
        print(f"📏 第一步返回距离: {return_step1_distance:.1f} mm")
        
        return_step1_success = smooth_servo_motion(robot, zero_increment, return_step2_increment, return_step1_distance, "返回第一步")
        
        if not return_step1_success:
            print("❌ 第一步返回失败")
            return False
        
        print("✅ 第一步返回完成")
        
        # 等待指定时间
        print(f"⏳ 第一步返回完成后等待 {STEP_WAIT_TIME} 秒...")
        time.sleep(STEP_WAIT_TIME)
        
        # 第二步返回：X-Y轴反向增量运动
        return_step1_increment = [-step1_increment[0], -step1_increment[1], -step1_increment[2], 0.0, 0.0, 0.0]
        return_step2_distance = np.sqrt(return_step1_increment[0]**2 + return_step1_increment[1]**2)
        
        print(f"📍 第二步返回增量: [{return_step1_increment[0]:+.1f}, {return_step1_increment[1]:+.1f}, {return_step1_increment[2]:+.1f}] (X-Y轴返回)")
        
        print(f"\n🔸 第二步返回：X-Y轴反向增量运动")
        print(f"📏 第二步返回距离: {return_step2_distance:.1f} mm")
        
        return_step2_success = smooth_servo_motion(robot, zero_increment, return_step1_increment, return_step2_distance, "返回第二步")
        
        time.sleep(3)
        result = client.write_registers(address=40000, values=[100], device_id=1)

        if not return_step2_success:
            print("❌ 第二步返回失败")
            return False
        
        print("✅ 第二步返回完成，已回到原始位置")
        print("✅ 分步增量返回序列完成！")
        return True
            
    except Exception as e:
        print(f"❌ 机械臂运动异常: {e}")
        return False

def main():
    """主函数"""
    print("🎯 4.0 完整的相机识别-机械臂控制系统")
    print("功能：相机识别目标物体 → 手眼变换 → 旋转变换 → 偏差补偿 → 直接增量运动")
    print("="*100)
    print(f"📋 当前偏差值配置: [{OFFSET_X:+.1f}, {OFFSET_Y:+.1f}, {OFFSET_Z:+.1f}] mm")
    print("💡 如需修改配置，请编辑程序开头的配置变量")
    print("="*100)

    # 初始化相机检测器
    print("\n🔍 初始化相机检测器...")
    camera_detector = SimpleObjectDetector()
    if not camera_detector.initialize_camera():
        print("❌ 相机初始化失败")
        return 1

    # 初始化机械臂
    robot = initialize_robot()

    try:
        while True:
            try:
                # 获取当前TCP位姿
                print(f"\n📍 获取机械臂当前位姿...")
                current_tcp = get_current_tcp_pose(robot)
                if current_tcp is None:
                    print("❌ 无法获取当前TCP位姿")
                    continue

                # 记录初始位置
                initial_pose = current_tcp.copy()

                print("\n" + "="*70)
                print("选择输入方式:")
                print("  1. 相机自动识别目标物体")
                print("  2. 手动输入相机坐标")
                print("  q. 退出程序")

                # 相机自动识别模式
                print("\n🎯 步骤1：相机自动识别目标物体...")
                print("-" * 50)

                detection_result = camera_detector.detect_target_object(save_debug=False)
                if detection_result is None:
                    print("❌ 相机识别失败，请重试")
                    continue

                # 获取相机坐标
                coords_mm = detection_result['target_coordinates_mm']
                camera_x, camera_y, camera_z = coords_mm

                print(f"✅ 相机识别成功！")
                print(f"📍 检测到的目标坐标: X={camera_x:.1f}mm, Y={camera_y:.1f}mm, Z={camera_z:.1f}mm")

                
                # 执行完整的坐标变换
                robot_x, robot_y, robot_z, final_x, final_y, final_z = \
                    camera_to_robot_coords(camera_x, camera_y, camera_z)
                
                # 直接使用手眼变换结果作为增量坐标
                # 增量模式：[dx, dy, dz, drx, dry, drz] - 位置用变换结果，姿态增量为0
                target_pose = [final_x, final_y, final_z, 0.0, 0.0, 0.0]
                
                # 显示详细结果
                print(f"\n🎯 完整变换结果:")
                print("="*60)
                print(f"📍 输入相机坐标:     [{camera_x:.1f}, {camera_y:.1f}, {camera_z:.1f}] mm")
                print(f"🔄 手眼变换结果:     [{robot_x:.1f}, {robot_y:.1f}, {robot_z:.1f}] mm")
                print(f"🔄 最终目标坐标:     [{final_x:.1f}, {final_y:.1f}, {final_z:.1f}] mm")
                print(f"🏠 当前机械臂位置:   [{current_tcp[0]:.1f}, {current_tcp[1]:.1f}, {current_tcp[2]:.1f}] mm")
                
                if target_pose:
                    # 分步增量运动计划：第一步X-Y增量，第二步Z增量
                    step1_increment = [target_pose[0], target_pose[1], 0.0, 0.0, 0.0, 0.0]  # X-Y增量，Z保持0
                    step2_increment = [0.0, 0.0, target_pose[2], 0.0, 0.0, 0.0]  # Z增量，X-Y保持0
                    
                    print(f"🎯 总增量目标:       [{target_pose[0]:+.1f}, {target_pose[1]:+.1f}, {target_pose[2]:+.1f}] mm")
                    print(f"📋 完整增量位姿:     [{target_pose[0]:+.1f}, {target_pose[1]:+.1f}, {target_pose[2]:+.1f}, {target_pose[3]:+.2f}, {target_pose[4]:+.2f}, {target_pose[5]:+.2f}]")
                    
                    # 显示分步运动计划
                    print(f"\n🔸 分步增量运动计划:")
                    print(f"   第一步增量: [{step1_increment[0]:+.1f}, {step1_increment[1]:+.1f}, {step1_increment[2]:+.1f}] (X-Y轴增量，Z为0)")
                    print(f"   等待:       {STEP_WAIT_TIME} 秒")
                    print(f"   第二步增量: [{step2_increment[0]:+.1f}, {step2_increment[1]:+.1f}, {step2_increment[2]:+.1f}] (Z轴增量，X-Y为0)")
                    
                    # 计算移动距离
                    step1_distance = np.sqrt(step1_increment[0]**2 + step1_increment[1]**2)
                    step2_distance = abs(step2_increment[2])
                    total_distance = np.sqrt(target_pose[0]**2 + target_pose[1]**2 + target_pose[2]**2)
                    
                    print(f"📏 第一步距离:       {step1_distance:.1f} mm ({step1_distance/10:.1f} cm)")
                    print(f"📏 第二步距离:       {step2_distance:.1f} mm ({step2_distance/10:.1f} cm)")
                    print(f"📏 总移动距离:       {total_distance:.1f} mm ({total_distance/10:.1f} cm)")
                    
                    # 验证目标位姿安全性
                    if not validate_target_pose(current_tcp, target_pose):
                        print("❌ 用户取消运动")
                        continue
                    
                    # 最终确认
                    print(f"\n❓ 确认执行分步增量运动？")
                    print(f"   运动流程: 第一步增量(X-Y) → 等待{STEP_WAIT_TIME}s → 第二步增量(Z) → 停留3秒 → 分步返回")
                    print(f"   分步返回: 第一步返回增量(Z轴) → 等待{STEP_WAIT_TIME}s → 第二步返回增量(X-Y轴)")
                    print(f"   当前位置: [{current_tcp[0]:.1f}, {current_tcp[1]:.1f}, {current_tcp[2]:.1f}]")
                    print(f"   第一步增量: [{step1_increment[0]:+.1f}, {step1_increment[1]:+.1f}, {step1_increment[2]:+.1f}]")
                    print(f"   第二步增量: [{step2_increment[0]:+.1f}, {step2_increment[1]:+.1f}, {step2_increment[2]:+.1f}]")
                    print(f"   注意：使用工具坐标系增量模式 (ServoCart mode=2)")
                    confirm = input("确认分步增量运动 (y/n): ").strip().lower()
                    
                    if confirm not in ['y', 'yes', '是']:
                        print("❌ 用户取消运动")
                        continue
                    
                    # 执行分步运动序列
                    print(f"\n🚀 开始执行分步运动序列...")
                    motion_success = move_to_target_and_return_two_steps(robot, step1_increment, step2_increment)
                    
                    if motion_success:
                        print("✅ 分步运动序列完成！")
                    else:
                        print("❌ 分步运动序列失败")
                
                # 询问是否继续
                print(f"\n🔄 是否继续转换其他坐标？(y/n): ", end="")
                continue_choice = input().strip().lower()
                
                if continue_choice not in ['y', 'yes', '是']:
                    break
                    
            except ValueError:
                print("❌ 输入格式错误，请输入数字")
                continue
            except KeyboardInterrupt:
                print("\n🛑 程序被用户中断")
                break
    
    finally:
        # 清理资源
        if robot:
            try:
                robot.ServoMoveEnd()
                robot.RobotEnable(0)
                robot.CloseRPC()
                print("✅ 机械臂连接已关闭")
            except:
                pass
                
        print("\n👋 感谢使用坐标变换工具!")

if __name__ == "__main__":
    main()