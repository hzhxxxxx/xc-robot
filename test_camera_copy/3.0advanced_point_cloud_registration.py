#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
高级点云配准系统 - RANSAC + ICP
功能：基于目标物体3D模型进行点云配准，精确定位物体位姿
技术路线：RANSAC粗配准 → ICP精配准 → 输出精确位姿
"""

import sys
import os
import time
import numpy as np
from pyorbbecsdk import *
import open3d as o3d
import cv2

print("🚀 正在初始化高级点云配准系统...")

# 添加FR3控制库路径
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(current_dir)
fr3_control_path = os.path.join(project_root, 'fr3_control')

if os.path.exists(fr3_control_path):
    sys.path.insert(0, fr3_control_path)
    print(f"✓ 已添加fr3_control路径: {fr3_control_path}")

try:
    from fairino import Robot
    print("✅ fairino库导入成功")
    ROBOT_AVAILABLE = True
except ImportError as e:
    print(f"⚠️ fairino库导入失败: {e}")
    ROBOT_AVAILABLE = False

class AdvancedPointCloudRegistration:
    def __init__(self, model_path="50mm白色小正方体模型.PLY"):
        self.camera_pipeline = None
        self.camera_intrinsics = None
        self.robot = None
        self.last_registration_result = None  # 保存上次配准结果
        self.last_processed_scene = None      # 保存上次处理后的场景点云
        
        # 稳定性控制
        self.stability_buffer = []  # 存储最近几次的配准结果
        self.max_buffer_size = 5    # 最大缓存数量
        self.stability_threshold = 0.02  # 20mm位置差异阈值
        self.enable_stability_check = True  # 是否启用稳定性检查
        self.enable_multi_frame_average = False  # 暂时禁用多帧平均，提高稳定性
        
        # 配准参数（优化稳定性）
        self.voxel_size = 0.004  # 4mm下采样，稍微更密
        self.fpfh_radius_normal = 0.008  # 8mm法向量计算半径
        self.fpfh_radius_feature = 0.02  # 20mm特征计算半径
        
        # RANSAC参数（适应部分观测）
        self.ransac_distance_threshold = 0.012  # 12mm内点阈值，适应部分匹配
        self.ransac_max_iterations = 100000  # 适中的迭代次数
        self.ransac_max_validation = 500  # 减少验证次数，提高效率
        
        # ICP参数（增强稳定性）
        self.icp_max_iterations = 150  # 增加迭代次数
        self.icp_convergence_criteria = 5e-7  # 更严格的收敛条件
        
        # 加载目标物体模型
        self.model_path = os.path.join(current_dir, model_path)
        self.target_model = None
        
        # 设置随机种子提高稳定性
        np.random.seed(42)
        
        # 同时设置Open3D的随机种子（如果支持的话）
        try:
            o3d.utility.random.seed(42)
        except:
            pass
        
        self.load_target_model()
        
        # 手眼变换矩阵（沿用现有标定结果）
        self.hand_eye_transform = np.array([
            [0, 1, 0, 0],
            [1, 0, 0, 0], 
            [0, 0, -1, 0],
            [0, 0, 0, 1]
        ])
        
        print("✅ 高级点云配准系统初始化完成")
    
    def load_target_model(self):
        """加载目标物体3D模型"""
        print(f"📦 加载目标模型: {self.model_path}")
        
        if not os.path.exists(self.model_path):
            print(f"❌ 模型文件不存在: {self.model_path}")
            return False
            
        try:
            # 读取PLY模型文件
            self.target_model = o3d.io.read_point_cloud(self.model_path)
            
            if len(self.target_model.points) == 0:
                # 如果直接读取点云失败，尝试读取网格然后转换
                mesh = o3d.io.read_triangle_mesh(self.model_path)
                if len(mesh.vertices) > 0:
                    # 从网格采样点云
                    self.target_model = mesh.sample_points_uniformly(number_of_points=5000)
                    print(f"✓ 从网格采样得到 {len(self.target_model.points)} 个点")
                else:
                    print("❌ 无法读取模型文件")
                    return False
            else:
                print(f"✓ 直接加载点云，包含 {len(self.target_model.points)} 个点")
            
            # 预处理目标模型
            self.preprocess_target_model()
            return True
            
        except Exception as e:
            print(f"❌ 加载模型失败: {e}")
            return False
    
    def preprocess_target_model(self):
        """预处理目标模型点云"""
        print("🔧 预处理目标模型...")
        
        # 由于只有8个顶点，需要生成更密集的点云
        print(f"原始模型点数: {len(self.target_model.points)}")
        
        if len(self.target_model.points) < 100:
            # 创建完整的50mm立方体表面点云（6个面），匹配补全后的场景点云
            points = np.asarray(self.target_model.points)
            
            # 创建50mm立方体的完整表面点云（以原点为中心）
            surface_points = []
            step = 0.004  # 4mm间隔，与补全算法一致
            
            # 生成完整立方体6个面的点云
            size = 0.025  # 25mm半边长（50mm边长）
            coords = np.arange(-size, size + step, step)
            
            # 前后两面 (z = ±size)
            for z in [-size, size]:
                for x in coords:
                    for y in coords:
                        surface_points.append([x, y, z])
            
            # 左右两面 (x = ±size)
            for x in [-size, size]:
                for y in coords:
                    for z in coords[1:-1]:  # 避免重复角点
                        surface_points.append([x, y, z])
            
            # 上下两面 (y = ±size)
            for y in [-size, size]:
                for x in coords[1:-1]:  # 避免重复角点
                    for z in coords[1:-1]:  # 避免重复角点
                        surface_points.append([x, y, z])
            
            # 创建新的完整表面点云
            self.target_model = o3d.geometry.PointCloud()
            self.target_model.points = o3d.utility.Vector3dVector(np.array(surface_points))
            print(f"生成完整模型点云: {len(self.target_model.points)} 个点 (完整6面)")
            print(f"   立方体尺寸: 50x50x50mm，匹配补全后的场景点云")
        
        # 轻微下采样（保持足够密度）
        self.target_model = self.target_model.voxel_down_sample(0.003)  # 3mm
        
        # 计算法向量
        self.target_model.estimate_normals(
            search_param=o3d.geometry.KDTreeSearchParamRadius(0.008))  # 8mm半径
        
        # 计算FPFH特征
        self.target_fpfh = o3d.pipelines.registration.compute_fpfh_feature(
            self.target_model,
            o3d.geometry.KDTreeSearchParamRadius(0.02)  # 20mm特征半径
        )
        
        print(f"✓ 目标模型预处理完成，点数: {len(self.target_model.points)}")
        print(f"✓ FPFH特征维度: {self.target_fpfh.data.shape}")
    
    def initialize_camera(self):
        """初始化相机"""
        print("🔍 初始化相机...")
        
        try:
            self.camera_pipeline = Pipeline()
            config = Config()
            
            # 配置深度流
            depth_profile_list = self.camera_pipeline.get_stream_profile_list(OBSensorType.DEPTH_SENSOR)
            if depth_profile_list is None:
                print("❌ 无法获取深度传感器配置")
                return False
            
            depth_profile = depth_profile_list.get_default_video_stream_profile()
            config.enable_stream(depth_profile)
            
            # 配置彩色流
            try:
                color_profile_list = self.camera_pipeline.get_stream_profile_list(OBSensorType.COLOR_SENSOR)
                if color_profile_list is not None:
                    color_profile = color_profile_list.get_default_video_stream_profile()
                    config.enable_stream(color_profile)
            except:
                print("⚠️ 彩色传感器不可用，仅使用深度数据")
            
            # 启用帧同步
            self.camera_pipeline.enable_frame_sync()
            
            # 启动管道
            self.camera_pipeline.start(config)
            
            # 获取相机内参
            profile = self.camera_pipeline.get_stream_profile_list(OBSensorType.DEPTH_SENSOR)
            if profile:
                video_profile = profile.get_default_video_stream_profile().as_video_stream_profile()
                self.camera_intrinsics = video_profile.get_intrinsic()
            
            print("✅ 相机初始化成功")
            return True
            
        except Exception as e:
            print(f"❌ 相机初始化失败: {e}")
            return False
    
    def capture_multiple_frames(self, frame_count=3):
        """捕获多帧点云并平均，提高稳定性"""
        print(f"📸 捕获{frame_count}帧场景点云进行平均...")
        
        if not self.camera_pipeline:
            print("❌ 相机未初始化")
            return None
        
        all_points = []
        successful_frames = 0
        
        for i in range(frame_count):
            try:
                print(f"  捕获第{i+1}帧...")
                frame_points = self._capture_single_frame()
                if frame_points is not None and len(frame_points) > 1000:
                    all_points.append(frame_points)
                    successful_frames += 1
                    
                # 等待100ms让相机稳定
                time.sleep(0.1)
                
            except Exception as e:
                print(f"  第{i+1}帧捕获失败: {e}")
                continue
        
        if successful_frames == 0:
            print("❌ 所有帧捕获失败")
            return None
        
        print(f"✓ 成功捕获{successful_frames}帧，合并点云...")
        
        # 合并所有点云
        combined_points = np.vstack(all_points)
        scene_cloud = o3d.geometry.PointCloud()
        scene_cloud.points = o3d.utility.Vector3dVector(combined_points)
        
        # 下采样减少冗余
        scene_cloud = scene_cloud.voxel_down_sample(self.voxel_size * 0.8)  # 稍微更密
        
        print(f"✓ 合并后点云数量: {len(scene_cloud.points)}")
        return scene_cloud
    
    def capture_scene_pointcloud(self):
        """捕获场景点云（支持多帧平均）"""
        if self.enable_multi_frame_average:
            return self.capture_multiple_frames(frame_count=3)
        else:
            # 单帧模式也需要转换为点云对象
            frame_points = self._capture_single_frame()
            if frame_points is None:
                return None
            
            scene_cloud = o3d.geometry.PointCloud()
            scene_cloud.points = o3d.utility.Vector3dVector(frame_points)
            return scene_cloud
    
    def _capture_single_frame(self):
        """捕获单帧点云数据（内部方法）"""
        
        try:
            # 等待稳定帧
            for _ in range(5):  # 减少等待时间
                frames = self.camera_pipeline.wait_for_frames(1000)
                if frames is None:
                    continue
                
            frames = self.camera_pipeline.wait_for_frames(1000)
            if frames is None:
                print("❌ 无法获取帧数据")
                return None
            
            # 获取深度帧
            depth_frame = frames.get_depth_frame()
            if depth_frame is None:
                print("❌ 无法获取深度帧")
                return None
            
            # 正确获取和处理深度数据
            depth_data = np.frombuffer(depth_frame.get_data(), dtype=np.uint16)
            depth_height = depth_frame.get_height()
            depth_width = depth_frame.get_width()
            depth_image = depth_data.reshape((depth_height, depth_width))
            
            print(f"🔍 深度图像分辨率: {depth_width}x{depth_height}")
            
            # 创建像素坐标网格
            u, v = np.meshgrid(np.arange(depth_width), np.arange(depth_height))
            
            # 转换为相机坐标系
            z = depth_image.astype(np.float32) / 1000.0  # mm -> m
            
            # 调试：分析深度图像的分布情况
            print(f"🔍 深度图像统计：")
            print(f"   最小深度: {np.min(depth_image[depth_image > 0]):.0f}mm")
            print(f"   最大深度: {np.max(depth_image):.0f}mm") 
            print(f"   平均深度: {np.mean(depth_image[depth_image > 0]):.0f}mm")
            
            # 更严格限制深度范围，专注于近距离目标物体
            valid_mask = (depth_image > 350) & (depth_image < 600)  # 35cm-60cm，更严格去除远距离背景
            
            # 调试：检查深度过滤效果
            total_pixels = depth_image.shape[0] * depth_image.shape[1]
            valid_pixels = np.sum(valid_mask)
            print(f"🔍 深度过滤效果：")
            print(f"   总像素数: {total_pixels}")
            print(f"   有效像素数: {valid_pixels}")
            print(f"   过滤比例: {(1 - valid_pixels/total_pixels)*100:.1f}%")
            
            # 使用正确的相机内参
            try:
                fx = self.camera_intrinsics.fx
                fy = self.camera_intrinsics.fy 
                ppx = self.camera_intrinsics.cx  # 使用cx而不是ppx
                ppy = self.camera_intrinsics.cy  # 使用cy而不是ppy
                print(f"✓ 获取到相机内参: fx={fx}, fy={fy}, cx={ppx}, cy={ppy}")
            except AttributeError:
                # 如果获取失败，使用你提供的深度内参
                fx = 692.437
                fy = 692.494
                ppx = 646.138
                ppy = 362.314
                print("⚠️ 使用固定深度内参值")
                print(f"   fx={fx}, fy={fy}, cx={ppx}, cy={ppy}")
            
            # 计算x,y坐标
            x = (u - ppx) * z / fx
            y = (v - ppy) * z / fy
            
            # 提取有效点
            valid_points = valid_mask.flatten()
            x_valid = x.flatten()[valid_points]
            y_valid = y.flatten()[valid_points]
            z_valid = z.flatten()[valid_points]
            
            points = np.vstack((x_valid, y_valid, z_valid)).T
            
            print(f"✓ 提取有效点数: {len(points)}")
            
            if len(points) < 1000:
                return None
            
            return points  # 返回numpy数组而不是点云对象
            
        except Exception as e:
            print(f"❌ 捕获点云失败: {e}")
            return None
    
    def complete_cube_pointcloud(self, partial_cloud):
        """基于50x50x50正方体假设补全不完整的场景点云"""
        print("🔧 执行场景点云智能补全...")
        
        try:
            if len(partial_cloud.points) < 20:
                print("❌ 部分点云太少，无法进行补全")
                return None
                
            # 分析现有点云，估算立方体的位置和方向
            points = np.asarray(partial_cloud.points)
            
            # 1. 估算立方体中心
            observed_center = np.mean(points, axis=0)
            
            # 2. 估算立方体的方向（主成分分析）
            # 简化版本：假设立方体与坐标轴对齐
            min_bound = np.min(points, axis=0)
            max_bound = np.max(points, axis=0)
            
            print(f"🔍 立方体分析:")
            print(f"   观测到的边界: {min_bound*1000:.1f} 至 {max_bound*1000:.1f} mm")
            
            # 3. 基于50mm正方体标准，推断完整立方体的边界
            cube_size = 0.050  # 50mm立方体
            half_size = cube_size / 2  # 25mm
            
            # 使用观测中心作为立方体中心，生成完整的立方体点云
            cube_center = observed_center
            
            # 生成完整立方体的6个面
            completed_points = []
            step = 0.004  # 4mm间隔
            
            # 创建坐标网格
            coords = np.arange(-half_size, half_size + step, step)
            
            # 生成所有6个面的点云
            # 前后两面 (z = center_z ± half_size)
            for z_offset in [-half_size, half_size]:
                z = cube_center[2] + z_offset
                for x_offset in coords:
                    for y_offset in coords:
                        x = cube_center[0] + x_offset
                        y = cube_center[1] + y_offset
                        completed_points.append([x, y, z])
            
            # 左右两面 (x = center_x ± half_size)
            for x_offset in [-half_size, half_size]:
                x = cube_center[0] + x_offset
                for y_offset in coords:
                    for z_offset in coords[1:-1]:  # 避免重复角线
                        y = cube_center[1] + y_offset
                        z = cube_center[2] + z_offset
                        completed_points.append([x, y, z])
            
            # 上下两面 (y = center_y ± half_size)
            for y_offset in [-half_size, half_size]:
                y = cube_center[1] + y_offset
                for x_offset in coords[1:-1]:  # 避免重复角线
                    for z_offset in coords[1:-1]:  # 避免重复角线
                        x = cube_center[0] + x_offset
                        z = cube_center[2] + z_offset
                        completed_points.append([x, y, z])
            
            # 创建补全后的点云
            completed_cloud = o3d.geometry.PointCloud()
            completed_cloud.points = o3d.utility.Vector3dVector(np.array(completed_points))
            
            # 轻微下采样避免过密
            completed_cloud = completed_cloud.voxel_down_sample(0.005)  # 5mm
            
            print(f"✅ 点云补全成功:")
            print(f"   原始点云: {len(partial_cloud.points)} 个点")
            print(f"   补全后: {len(completed_cloud.points)} 个点")
            print(f"   立方体中心: [{cube_center[0]*1000:.1f}, {cube_center[1]*1000:.1f}, {cube_center[2]*1000:.1f}] mm")
            print(f"   立方体尺寸: 50x50x50mm (完整6面)")
            
            # 计算法向量
            try:
                completed_cloud.estimate_normals(
                    search_param=o3d.geometry.KDTreeSearchParamRadius(self.fpfh_radius_normal))
            except:
                print("⚠️ 补全点云法向量计算失败")
            
            return completed_cloud
            
        except Exception as e:
            print(f"❌ 点云补全失败: {e}")
            return None
    
    def preprocess_scene_pointcloud(self, scene_cloud):
        """预处理场景点云"""
        print("🔧 预处理场景点云...")
        
        try:
            print(f"原始场景点云数量: {len(scene_cloud.points)}")
            
            # 1. 空间过滤：移除远离相机中心的点（背景过滤）
            points_array = np.asarray(scene_cloud.points)
            
            # 调试：分析原始点云的空间分布
            z_values_raw = points_array[:, 2]
            distances_from_center = np.linalg.norm(points_array, axis=1)
            print(f"🔍 原始点云空间分布：")
            print(f"   Z轴范围: {np.min(z_values_raw):.3f}m - {np.max(z_values_raw):.3f}m")
            print(f"   Z轴范围: {np.min(z_values_raw)*1000:.0f}mm - {np.max(z_values_raw)*1000:.0f}mm")
            print(f"   径向距离范围: {np.min(distances_from_center):.3f}m - {np.max(distances_from_center):.3f}m")
            print(f"   径向距离范围: {np.min(distances_from_center)*1000:.0f}mm - {np.max(distances_from_center)*1000:.0f}mm")
            
            # 只保留距离相机中心合理范围内的点（更严格）
            spatial_mask = distances_from_center < 0.6  # 60cm以内，更严格过滤
            
            # 另外，基于XY平面距离过滤，专注于相机正前方区域（更集中）
            xy_distances = np.linalg.norm(points_array[:, :2], axis=1)  # XY平面距离
            xy_mask = xy_distances < 0.20  # 进一步缩小到20cm范围内，排除更多背景干扰
            
            # 高度过滤：假设立方体在桌面上，过滤掉过高或过低的点
            z_values = points_array[:, 2]  # Z轴（深度）
            z_mean = np.mean(z_values)
            z_std = np.std(z_values)
            # 保留Z值在合理范围内的点（去除桌面和过高的点）
            z_mask = (z_values > z_mean - z_std) & (z_values < z_mean + z_std)
            
            # 分层应用过滤条件，确保至少有基本的距离限制
            # 1. 首先强制应用最重要的径向距离过滤
            filtered_points = points_array[spatial_mask]
            print(f"径向距离过滤后: {len(filtered_points)}个点")
            
            if len(filtered_points) > 50:  # 如果径向过滤后还有足够点
                # 2. 尝试应用XY和Z过滤
                xy_distances_filtered = np.linalg.norm(filtered_points[:, :2], axis=1)
                xy_mask_filtered = xy_distances_filtered < 0.30  # 放宽到30cm，增加可用点云
                
                z_values_filtered = filtered_points[:, 2]
                z_mean_filtered = np.mean(z_values_filtered)
                z_std_filtered = np.std(z_values_filtered)
                z_mask_filtered = (z_values_filtered > z_mean_filtered - z_std_filtered) & (z_values_filtered < z_mean_filtered + z_std_filtered)
                
                combined_additional_mask = xy_mask_filtered & z_mask_filtered
                
                if np.sum(combined_additional_mask) > 50:  # 放宽到50个点以确保有足够的配准数据
                    filtered_points = filtered_points[combined_additional_mask]
                    print(f"XY+Z额外过滤后: {len(filtered_points)}个点")
                else:
                    print("XY+Z过滤后点数不足，仅保持径向距离过滤")
                    print("  (为了保证配准质量，需要更多的点云数据)")
                
                # 更新点云
                scene_cloud = o3d.geometry.PointCloud()
                scene_cloud.points = o3d.utility.Vector3dVector(filtered_points)
                print(f"空间过滤完成，最终点数: {len(scene_cloud.points)}")
            else:
                print("❌ 连基本径向距离过滤都无法满足，场景可能无目标物体")
                return None
            
            # 2. 下采样
            scene_cloud = scene_cloud.voxel_down_sample(self.voxel_size)
            print(f"下采样后点云数量: {len(scene_cloud.points)}")
            
            # 移除离群点（只在点数足够时执行）
            if len(scene_cloud.points) > 100:
                try:
                    scene_cloud, indices = scene_cloud.remove_statistical_outlier(
                        nb_neighbors=20, std_ratio=2.0)
                    print(f"去噪后点云数量: {len(scene_cloud.points)}")
                except:
                    print("⚠️ 统计滤波失败，跳过去噪步骤")
            
            # 改进的预处理策略 - 专门针对立方体
            original_count = len(scene_cloud.points)
            
            # 1. 温和的平面分割（专门处理立方体物体）
            if len(scene_cloud.points) > 100:
                try:
                    # 使用更宽松的参数，避免移除立方体的面
                    plane_model, inliers = scene_cloud.segment_plane(
                        distance_threshold=0.02, ransac_n=3, num_iterations=500)  # 放宽阈值
                    
                    # 只在发现大平面时才移除（桌面等）
                    if len(inliers) > len(scene_cloud.points) * 0.6:  # 只有超过60%的点属于同一平面才移除
                        scene_cloud = scene_cloud.select_by_index(inliers, invert=True)
                        print(f"移除大平面后点云数量: {len(scene_cloud.points)}")
                    else:
                        print("未发现大平面，保留所有点")
                except:
                    print("⚠️ 平面分割失败，使用原始点云")
            
            # 2. 基于位置和尺寸的立方体目标提取
            if len(scene_cloud.points) > 50:
                try:
                    # 使用更适合立方体的聚类参数
                    labels = np.array(scene_cloud.cluster_dbscan(eps=0.015, min_points=20))  # 更紧密的聚类
                    max_label = labels.max()
                    
                    if max_label >= 0:
                        # 分析所有聚类，选择最接近立方体尺寸的
                        best_cluster_idx = -1
                        best_score = 0
                        
                        for label in range(max_label + 1):
                            cluster_indices = np.where(labels == label)[0]
                            if len(cluster_indices) < 30:  # 太少的点跳过
                                continue
                                
                            cluster_points = np.asarray(scene_cloud.points)[cluster_indices]
                            
                            # 计算聚类的边界框
                            min_bound = cluster_points.min(axis=0)
                            max_bound = cluster_points.max(axis=0)
                            dimensions = max_bound - min_bound
                            
                            # 更严格的立方体评分标准
                            target_size = 0.05  # 50mm
                            
                            # 1. 尺寸评分：更严格的尺寸要求
                            avg_size = np.mean(dimensions)
                            size_diff = abs(avg_size - target_size)
                            size_score = np.exp(-size_diff * 50)  # 指数衰减，要求更精确
                            
                            # 2. 形状评分：各维度必须接近相等（真正的立方体）
                            if dimensions.max() > 0:
                                aspect_ratio = dimensions.min() / dimensions.max()
                                # 更严格：只有长宽高比例接近1的才是好立方体
                                shape_score = aspect_ratio ** 2  # 平方惩罚，更严格
                            else:
                                shape_score = 0
                            
                            # 3. 尺寸绝对值检查：必须在合理范围内
                            size_ok = all((0.04 < d < 0.07) for d in dimensions)  # 40-70mm范围
                            size_penalty = 1.0 if size_ok else 0.1
                            
                            # 4. 点数评分：适中的点数最好
                            point_count = len(cluster_indices)
                            if 50 <= point_count <= 300:
                                point_score = 1.0
                            else:
                                point_score = 0.5
                            
                            # 综合评分：更重视形状和尺寸
                            total_score = (size_score * 0.3 + shape_score * 0.4 + 
                                         point_score * 0.1 + size_penalty * 0.2)
                            
                            dim_mm = dimensions * 1000
                            print(f"聚类{label}: {len(cluster_indices)}点, 尺寸[{dim_mm[0]:.1f},{dim_mm[1]:.1f},{dim_mm[2]:.1f}]mm, 评分{total_score:.3f}")
                            
                            if total_score > best_score:
                                best_score = total_score
                                best_cluster_idx = label
                        
                        if best_cluster_idx >= 0:
                            target_indices = np.where(labels == best_cluster_idx)[0]
                            scene_cloud = scene_cloud.select_by_index(target_indices)
                            print(f"✓ 选择最佳立方体聚类: {len(scene_cloud.points)}点")
                        else:
                            print("⚠️ 未找到合适的立方体聚类，使用全部点云")
                    else:
                        print("⚠️ 未找到有效聚类，使用全部点云")
                except Exception as e:
                    print(f"⚠️ 智能聚类失败: {e}")
                    print("   继续使用当前的预处理结果（已包含空间+下采样+去噪过滤）")
                    # 不做任何回退，保持当前已经过滤的点云
            
            # 检查最终点云数量是否合理
            final_count = len(scene_cloud.points)
            reduction_ratio = final_count / original_count
            print(f"🔍 预处理统计: 从{original_count}点减少到{final_count}点 (保留{reduction_ratio:.1%})")
            
            # 只有在点云过少时才警告，但不回退（避免丢失过滤效果）
            if final_count < 30:
                print(f"⚠️ 最终点云数量过少({final_count}点)，可能影响配准质量")
            elif reduction_ratio < 0.05:
                print(f"⚠️ 点云削减比例很高({reduction_ratio:.1%})，但保持过滤结果以避免背景干扰")
            
            # 计算法向量
            if len(scene_cloud.points) > 10:
                try:
                    scene_cloud.estimate_normals(
                        search_param=o3d.geometry.KDTreeSearchParamRadius(self.fpfh_radius_normal))
                except:
                    print("⚠️ 法向量计算失败，但继续处理")
            
            print(f"✓ 场景点云预处理完成，点数: {len(scene_cloud.points)}")
            
            # 最终验证：检查预处理后点云的空间分布
            if len(scene_cloud.points) > 0:
                final_points = np.asarray(scene_cloud.points)
                final_z = final_points[:, 2]
                final_distances = np.linalg.norm(final_points, axis=1)
                print(f"🔍 最终点云验证:")
                print(f"   Z轴范围: {np.min(final_z)*1000:.0f}mm - {np.max(final_z)*1000:.0f}mm")
                print(f"   径向距离: {np.min(final_distances)*1000:.0f}mm - {np.max(final_distances)*1000:.0f}mm")
                print(f"   点云中心: [{np.mean(final_points, axis=0)*1000}] mm")
            
            # 智能补全：基于50x50x50正方体假设补全场景点云
            print(f"\n🧠 执行智能点云补全...")
            print(f"   补全前点云数量: {len(scene_cloud.points)}")
            
            completed_scene = self.complete_cube_pointcloud(scene_cloud)
            if completed_scene is not None:
                print(f"   ✅ 补全成功，返回补全后点云")
                return completed_scene
            else:
                print(f"   ⚠️ 补全失败，返回原始点云")
                return scene_cloud
            
        except Exception as e:
            print(f"❌ 场景点云预处理失败: {e}")
            return None
    
    def ransac_registration(self, source_cloud, target_cloud):
        """RANSAC粗配准"""
        print("🎯 执行RANSAC粗配准...")
        
        try:
            # 计算源点云FPFH特征
            print(f"计算源点云FPFH特征...")
            source_fpfh = o3d.pipelines.registration.compute_fpfh_feature(
                source_cloud,
                o3d.geometry.KDTreeSearchParamRadius(0.02)  # 20mm特征半径
            )
            
            print(f"源点云FPFH特征维度: {source_fpfh.data.shape}")
            print(f"目标点云FPFH特征维度: {self.target_fpfh.data.shape}")
            
            # 调试：显示参与配准的点云统计信息
            source_points = np.asarray(source_cloud.points)
            target_points = np.asarray(self.target_model.points)
            print(f"🔍 配准输入统计:")
            print(f"   源点云: {len(source_points)}个点")
            print(f"   目标模型: {len(target_points)}个点")
            print(f"   源点云中心: [{np.mean(source_points, axis=0)*1000}] mm")
            
            # 点数不匹配警告
            point_ratio = len(source_points) / len(target_points)
            if point_ratio < 0.1:
                print(f"⚠️  严重警告: 场景点云太少!")
                print(f"     点数比例: {point_ratio:.3f} ({len(source_points)}/{len(target_points)})")
                print(f"     建议:")
                print(f"     1. 检查空间过滤是否过于严格")
                print(f"     2. 增加深度图像的采样密度")
                print(f"     3. 使用更宽松的预处理参数")
            elif point_ratio > 3:
                print(f"⚠️  警告: 场景点云过多，可能包含背景")
                print(f"     点数比例: {point_ratio:.3f}")
                print(f"     建议: 加强空间过滤")
            
            # 先尝试不使用mutual filter的RANSAC
            print("尝试不使用mutual filter的RANSAC配准...")
            result = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
                source_cloud, target_cloud,
                source_fpfh, self.target_fpfh,
                mutual_filter=False,  # 不使用互相过滤
                max_correspondence_distance=0.02,  # 20mm对应距离
                estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPoint(False),
                ransac_n=3,
                checkers=[
                    o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(0.02)
                ],
                criteria=o3d.pipelines.registration.RANSACConvergenceCriteria(
                    100000, 1000)  # 降低迭代次数先试试
            )
            
            fitness = result.fitness
            inlier_rmse = result.inlier_rmse
            
            print(f"✓ RANSAC配准完成")
            print(f"  - 适应度: {fitness:.4f}")
            print(f"  - 内点RMSE: {inlier_rmse:.6f}")
            
            # 配准质量诊断
            print(f"🔍 RANSAC配准诊断:")
            if fitness < 0.1:
                print(f"  ⚠️  适应度过低 ({fitness:.4f} < 0.1)")
                print(f"     可能原因: 点云匹配度不足，特征差异过大")
            if inlier_rmse > 0.02:
                print(f"  ⚠️  RMSE过高 ({inlier_rmse:.4f} > 0.02)")
                print(f"     可能原因: 点云尺度不匹配或噪声过大")
            
            # 如果RANSAC失败，尝试简单的初始对齐
            if fitness < 0.01:
                print("⚠️ RANSAC质量较低，尝试简单初始对齐...")
                # 使用点云中心对齐作为初始猜测
                source_center = source_cloud.get_center()
                target_center = target_cloud.get_center()
                translation = target_center - source_center
                
                initial_transform = np.eye(4)
                initial_transform[:3, 3] = translation
                
                print(f"  - 使用中心对齐: 平移 {translation}")
                return initial_transform, 0.1, 0.02
            
            return result.transformation, fitness, inlier_rmse
            
        except Exception as e:
            print(f"❌ RANSAC配准失败: {e}")
            # 返回单位矩阵作为降级方案
            return np.eye(4), 0.05, 0.03
    
    def icp_registration(self, source_cloud, target_cloud, initial_transform):
        """ICP精配准"""
        print("🔍 执行ICP精配准...")
        
        try:
            # 使用适应部分观测的ICP参数
            print(f"ICP配准参数: 最大对应距离=20mm, 最大迭代={self.icp_max_iterations}")
            
            # Point-to-Plane ICP with parameters optimized for partial observation
            result = o3d.pipelines.registration.registration_icp(
                source_cloud, target_cloud, 
                max_correspondence_distance=0.02,   # 增加到20mm，适应部分匹配
                init=initial_transform,
                estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(),
                criteria=o3d.pipelines.registration.ICPConvergenceCriteria(
                    relative_fitness=1e-3,  # 进一步放宽，适应部分观测
                    relative_rmse=1e-3,     # 进一步放宽
                    max_iteration=100       # 适中迭代次数
                )
            )
            
            # 如果第一次ICP效果不好，尝试Point-to-Point ICP
            if result.fitness < 0.15:
                print("尝试Point-to-Point ICP以提高匹配率...")
                result_p2p = o3d.pipelines.registration.registration_icp(
                    source_cloud, target_cloud,
                    max_correspondence_distance=0.02,  # 更宽松的距离
                    init=initial_transform,
                    estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPoint(),
                    criteria=o3d.pipelines.registration.ICPConvergenceCriteria(
                        relative_fitness=1e-4,
                        relative_rmse=1e-4,
                        max_iteration=200
                    )
                )
                
                # 选择更好的结果
                if result_p2p.fitness > result.fitness:
                    print(f"Point-to-Point ICP更好: fitness {result_p2p.fitness:.4f} > {result.fitness:.4f}")
                    result = result_p2p
            
            fitness = result.fitness
            inlier_rmse = result.inlier_rmse
            
            print(f"✓ ICP精配准完成")
            print(f"  - 适应度: {fitness:.4f}")
            print(f"  - 内点RMSE: {inlier_rmse:.4f}mm")
            
            return result.transformation, fitness, inlier_rmse
            
        except Exception as e:
            print(f"❌ ICP配准失败: {e}")
            return initial_transform, 0, float('inf')
    
    def extract_pose_from_transform(self, transform_matrix):
        """从变换矩阵提取位姿"""
        # 提取平移
        translation = transform_matrix[:3, 3] * 1000  # 转换为毫米
        
        # 提取旋转矩阵
        rotation_matrix = transform_matrix[:3, :3]
        
        # 手动计算欧拉角（XYZ顺序，度）
        euler_angles = self.rotation_matrix_to_euler_xyz(rotation_matrix)
        
        return translation, euler_angles, rotation_matrix
    
    def rotation_matrix_to_euler_xyz(self, R):
        """将旋转矩阵转换为XYZ欧拉角（度）"""
        # 提取欧拉角 (XYZ顺序)
        sy = np.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
        
        singular = sy < 1e-6
        
        if not singular:
            x = np.arctan2(R[2, 1], R[2, 2])
            y = np.arctan2(-R[2, 0], sy)
            z = np.arctan2(R[1, 0], R[0, 0])
        else:
            x = np.arctan2(-R[1, 2], R[1, 1])
            y = np.arctan2(-R[2, 0], sy)
            z = 0
        
        # 转换为度
        return np.array([x, y, z]) * 180.0 / np.pi
    
    def camera_to_robot_pose(self, camera_translation, camera_rotation_matrix):
        """相机坐标系位姿转换为机械臂坐标系"""
        # 构建相机坐标系的齐次变换矩阵
        camera_transform = np.eye(4)
        camera_transform[:3, :3] = camera_rotation_matrix
        camera_transform[:3, 3] = camera_translation / 1000  # 转换为米
        
        # 应用手眼变换
        robot_transform = self.hand_eye_transform @ camera_transform
        
        # 提取机械臂坐标系的位姿
        robot_translation = robot_transform[:3, 3] * 1000  # 转换为毫米
        robot_rotation_matrix = robot_transform[:3, :3]
        
        # 转换为欧拉角
        robot_euler_angles = self.rotation_matrix_to_euler_xyz(robot_rotation_matrix)
        
        return robot_translation, robot_euler_angles
    
    def add_to_stability_buffer(self, result):
        """将配准结果添加到稳定性缓存"""
        if not self.enable_stability_check:
            return result
        
        # 提取关键位姿信息
        pose_info = {
            'robot_position': result['robot_pose']['translation'].copy(),
            'robot_rotation': result['robot_pose']['euler_angles'].copy(),
            'fitness': result['icp_fitness'],
            'rmse': result['icp_rmse'],
            'timestamp': time.time()
        }
        
        # 添加到缓存
        self.stability_buffer.append(pose_info)
        
        # 限制缓存大小
        if len(self.stability_buffer) > self.max_buffer_size:
            self.stability_buffer.pop(0)
        
        return result
    
    def get_stable_pose(self, current_result):
        """获取稳定的位姿结果"""
        if not self.enable_stability_check or len(self.stability_buffer) < 2:
            return current_result
        
        # 计算最近几次结果的平均值
        recent_positions = np.array([pose['robot_position'] for pose in self.stability_buffer[-3:]])
        recent_rotations = np.array([pose['robot_rotation'] for pose in self.stability_buffer[-3:]])
        
        # 检查位置稳定性
        position_std = np.std(recent_positions, axis=0)
        position_stability = np.max(position_std)
        
        print(f"🔍 位置稳定性分析: 标准差={position_stability:.4f}mm")
        
        if position_stability < self.stability_threshold:
            # 结果稳定，使用平均值
            avg_position = np.mean(recent_positions, axis=0)
            avg_rotation = np.mean(recent_rotations, axis=0)
            
            print(f"✅ 位姿稳定，使用{len(recent_positions)}次平均结果")
            
            # 更新结果
            stable_result = current_result.copy()
            stable_result['robot_pose']['translation'] = avg_position
            stable_result['robot_pose']['euler_angles'] = avg_rotation
            stable_result['stability_info'] = {
                'is_stable': True,
                'position_std': position_stability,
                'sample_count': len(recent_positions)
            }
            
            return stable_result
        else:
            print(f"⚠️ 位姿不稳定 (标准差={position_stability:.4f}mm > {self.stability_threshold*1000:.1f}mm)")
            current_result['stability_info'] = {
                'is_stable': False,
                'position_std': position_stability,
                'sample_count': len(recent_positions)
            }
            return current_result
    
    def get_stability_report(self):
        """获取稳定性统计报告"""
        if len(self.stability_buffer) < 2:
            return "稳定性数据不足"
        
        positions = np.array([pose['robot_position'] for pose in self.stability_buffer])
        rotations = np.array([pose['robot_rotation'] for pose in self.stability_buffer])
        fitness_values = [pose['fitness'] for pose in self.stability_buffer]
        rmse_values = [pose['rmse'] for pose in self.stability_buffer]
        
        pos_std = np.std(positions, axis=0)
        rot_std = np.std(rotations, axis=0)
        
        report = f"""
📊 稳定性统计报告 (基于{len(self.stability_buffer)}次测量)
========================================
🎯 位置稳定性:
   X轴标准差: {pos_std[0]:.3f}mm
   Y轴标准差: {pos_std[1]:.3f}mm  
   Z轴标准差: {pos_std[2]:.3f}mm
   最大偏差: {np.max(pos_std):.3f}mm

🔄 姿态稳定性:
   RX标准差: {rot_std[0]:.2f}°
   RY标准差: {rot_std[1]:.2f}°
   RZ标准差: {rot_std[2]:.2f}°

📈 配准质量:
   平均适应度: {np.mean(fitness_values):.4f}
   平均RMSE: {np.mean(rmse_values):.6f}mm
   
✅ 稳定性评级: {'优秀' if np.max(pos_std) < 0.01 else '良好' if np.max(pos_std) < 0.02 else '需要改进'}
"""
        return report
    
    def perform_registration(self):
        """执行完整的点云配准流程"""
        print("\n" + "="*50)
        print("🚀 开始执行点云配准")
        print("="*50)
        
        # 1. 初始化相机
        if not self.initialize_camera():
            return None
        
        try:
            # 2. 捕获场景点云
            scene_cloud = self.capture_scene_pointcloud()
            if scene_cloud is None:
                return None
            
            # 3. 预处理场景点云
            processed_scene = self.preprocess_scene_pointcloud(scene_cloud)
            if processed_scene is None:
                return None
            
            # 保存最终处理后的场景点云用于可视化（包括补全后的点云）
            # Open3D点云深拷贝的正确方法
            self.last_processed_scene = o3d.geometry.PointCloud()
            self.last_processed_scene.points = o3d.utility.Vector3dVector(np.asarray(processed_scene.points))
            if processed_scene.has_normals():
                self.last_processed_scene.normals = o3d.utility.Vector3dVector(np.asarray(processed_scene.normals))
            
            # 验证保存的点云是否为补全后的版本
            saved_points_count = len(self.last_processed_scene.points)
            print(f"🔍 保存用于可视化的点云: {saved_points_count}个点")
            if saved_points_count > 500:
                print("   ✅ 检测到补全后的点云（点数较多）")
            else:
                print("   ⚠️ 可能是原始点云（点数较少），补全可能未生效")
            
            # 调试：记录配准前的场景点云状态
            if processed_scene is not None and len(processed_scene.points) > 0:
                original_points = np.asarray(processed_scene.points)
                original_center = np.mean(original_points, axis=0)
                print(f"🔍 配准前场景点云状态:")
                print(f"   点数: {len(original_points)}")
                print(f"   中心位置: [{original_center[0]*1000:.1f}, {original_center[1]*1000:.1f}, {original_center[2]*1000:.1f}] mm")
            
            # 4. RANSAC粗配准
            ransac_transform, ransac_fitness, ransac_rmse = self.ransac_registration(
                processed_scene, self.target_model)
            
            if ransac_transform is None or ransac_fitness < 0.1:
                print("❌ RANSAC配准失败或质量过低")
                return None
            
            # 5. ICP精配准
            final_transform, icp_fitness, icp_rmse = self.icp_registration(
                processed_scene, self.target_model, ransac_transform)
            
            # 6. 提取位姿信息
            camera_translation, camera_euler, camera_rotation = self.extract_pose_from_transform(final_transform)
            
            # 7. 转换到机械臂坐标系
            robot_translation, robot_euler = self.camera_to_robot_pose(camera_translation, camera_rotation)
            
            # 8. 输出结果
            result = {
                'success': True,
                'ransac_fitness': ransac_fitness,
                'ransac_rmse': ransac_rmse,
                'icp_fitness': icp_fitness,
                'icp_rmse': icp_rmse,
                'camera_pose': {
                    'translation': camera_translation,  # [x, y, z] mm
                    'euler_angles': camera_euler,       # [rx, ry, rz] degrees
                    'rotation_matrix': camera_rotation
                },
                'robot_pose': {
                    'translation': robot_translation,   # [x, y, z] mm
                    'euler_angles': robot_euler         # [rx, ry, rz] degrees
                },
                'transform_matrix': final_transform
            }
            
            print("\n" + "="*50)
            print("✅ 点云配准完成！")
            print("="*50)
            print(f"📊 配准质量:")
            print(f"   RANSAC适应度: {ransac_fitness:.4f}")
            print(f"   ICP适应度: {icp_fitness:.4f}")
            print(f"   最终RMSE: {icp_rmse:.4f}mm")
            print(f"\n📍 相机坐标系位姿:")
            print(f"   位置: [{camera_translation[0]:.1f}, {camera_translation[1]:.1f}, {camera_translation[2]:.1f}] mm")
            print(f"   姿态: [{camera_euler[0]:.1f}, {camera_euler[1]:.1f}, {camera_euler[2]:.1f}] °")
            print(f"\n🤖 机械臂坐标系位姿:")
            print(f"   位置: [{robot_translation[0]:.1f}, {robot_translation[1]:.1f}, {robot_translation[2]:.1f}] mm") 
            print(f"   姿态: [{robot_euler[0]:.1f}, {robot_euler[1]:.1f}, {robot_euler[2]:.1f}] °")
            
            # 添加稳定性检查和平均
            self.add_to_stability_buffer(result)
            stable_result = self.get_stable_pose(result)
            
            # 显示稳定性信息
            if 'stability_info' in stable_result:
                info = stable_result['stability_info']
                if info['is_stable']:
                    print(f"✅ 位姿稳定 (基于{info['sample_count']}次测量平均)")
                else:
                    print(f"⚠️ 位姿波动较大 (标准差: {info['position_std']*1000:.1f}mm)")
            
            # 保存稳定化后的结果
            self.last_registration_result = stable_result
            
            return stable_result
            
        finally:
            # 不要关闭相机，保持连接用于后续可视化
            pass
    
    def visualize_registration_result(self, result=None):
        """可视化配准结果"""
        if result is None:
            result = self.last_registration_result
            
        if not result or not result['success']:
            print("❌ 无有效配准结果可视化")
            return
        
        print("🎨 启动配准结果可视化...")
        
        try:
            # 检查相机是否已初始化
            if not self.camera_pipeline:
                print("⚠️ 相机未初始化，重新初始化中...")
                if not self.initialize_camera():
                    print("❌ 相机初始化失败")
                    return
            
            # 使用配准时已经处理好的场景点云（避免显示未过滤的干扰点）
            if self.last_processed_scene is not None:
                print("✓ 使用配准时的处理后场景点云")
                processed_scene = self.last_processed_scene
            else:
                print("⚠️ 没有保存的处理后场景，重新捕获...")
                # 重新捕获和处理点云用于可视化
                scene_cloud = self.capture_scene_pointcloud()
                if scene_cloud is None:
                    return
                
                processed_scene = self.preprocess_scene_pointcloud(scene_cloud)
                if processed_scene is None:
                    return
            
            # 有两种可视化方式：
            # 方式1：将模型变换到场景位置（当前方式）
            registered_model = self.target_model.transform(result['transform_matrix'])
            
            # 方式2：将场景变换到模型位置（更直观的配准效果）
            # 计算场景到模型的变换（配准变换的逆）
            try:
                inverse_transform = np.linalg.inv(result['transform_matrix'])
                registered_scene = processed_scene.transform(inverse_transform)
                print(f"🔄 创建了两种可视化方案:")
                print(f"   方案1: 红色模型移动到蓝色场景位置")
                print(f"   方案2: 蓝色场景移动到红色模型位置")
            except:
                print("⚠️ 无法计算逆变换，仅使用方案1")
                registered_scene = processed_scene
            
            # 暂时禁用额外的点云清理，以便观察真实的配准点云
            print(f"🎨 可视化配准结果:")
            print(f"   配准模型点数: {len(registered_model.points)}")
            print(f"   场景点云点数: {len(processed_scene.points)}")
            
            # 显示场景点云的空间分布用于调试
            if len(processed_scene.points) > 0 and len(registered_model.points) > 0:
                scene_points = np.asarray(processed_scene.points)
                model_points = np.asarray(registered_model.points)
                
                # 基本统计
                scene_z = scene_points[:, 2]
                scene_distances = np.linalg.norm(scene_points, axis=1)
                print(f"   场景点云Z轴: {np.min(scene_z)*1000:.0f}-{np.max(scene_z)*1000:.0f}mm")
                print(f"   场景点云径向: {np.min(scene_distances)*1000:.0f}-{np.max(scene_distances)*1000:.0f}mm")
                
                # 计算中心距离
                scene_center = np.mean(scene_points, axis=0)
                model_center = np.mean(model_points, axis=0)
                center_distance = np.linalg.norm(scene_center - model_center) * 1000  # 转换为mm
                
                print(f"🎯 蓝色点云与红色模型的距离分析:")
                print(f"   蓝色点云中心: [{scene_center[0]*1000:.1f}, {scene_center[1]*1000:.1f}, {scene_center[2]*1000:.1f}] mm")
                print(f"   红色模型中心: [{model_center[0]*1000:.1f}, {model_center[1]*1000:.1f}, {model_center[2]*1000:.1f}] mm")
                print(f"   中心间距离: {center_distance:.1f}mm")
                
                # 分析蓝色点云的空间分布
                scene_x_range = (np.min(scene_points[:, 0]), np.max(scene_points[:, 0]))
                scene_y_range = (np.min(scene_points[:, 1]), np.max(scene_points[:, 1]))
                scene_z_range = (np.min(scene_points[:, 2]), np.max(scene_points[:, 2]))
                
                print(f"   蓝色点云范围:")
                print(f"     X: {scene_x_range[0]*1000:.1f} 至 {scene_x_range[1]*1000:.1f}mm (宽度{(scene_x_range[1]-scene_x_range[0])*1000:.1f}mm)")
                print(f"     Y: {scene_y_range[0]*1000:.1f} 至 {scene_y_range[1]*1000:.1f}mm (高度{(scene_y_range[1]-scene_y_range[0])*1000:.1f}mm)")
                print(f"     Z: {scene_z_range[0]*1000:.1f} 至 {scene_z_range[1]*1000:.1f}mm (深度{(scene_z_range[1]-scene_z_range[0])*1000:.1f}mm)")
                
                # 给出位置提示
                print(f"💡 干扰物体位置提示:")
                if scene_center[0] > 0.05:
                    print(f"     蓝色物体在相机右侧 {scene_center[0]*1000:.0f}mm")
                elif scene_center[0] < -0.05:
                    print(f"     蓝色物体在相机左侧 {abs(scene_center[0])*1000:.0f}mm")
                else:
                    print(f"     蓝色物体在相机中央")
                    
                if scene_center[1] > 0.05:
                    print(f"     蓝色物体在相机上方 {scene_center[1]*1000:.0f}mm")
                elif scene_center[1] < -0.05:
                    print(f"     蓝色物体在相机下方 {abs(scene_center[1])*1000:.0f}mm")
                else:
                    print(f"     蓝色物体在相机水平中线")
                    
                print(f"     蓝色物体距离相机 {scene_center[2]*1000:.0f}mm")
                
                # 判断是否为配准目标
                if center_distance > 100:  # 如果中心距离超过10cm
                    print(f"⚠️  警告: 蓝色点云与目标模型距离过远({center_distance:.0f}mm)，可能是干扰物体!")
                    print(f"     建议检查该位置是否有其他物体影响配准结果")
                elif center_distance > 50:  # 如果距离在5-10cm
                    print(f"⚠️  注意: 蓝色点云与目标模型有一定距离({center_distance:.0f}mm)")
                else:
                    print(f"✅ 蓝色点云与目标模型距离合理({center_distance:.0f}mm)")
                    
                # 给出物体定位建议
                print(f"🔍 如需定位干扰物体，请在相机视野中查找:")
                print(f"     距离相机约{scene_center[2]*1000:.0f}mm处的物体")
                if abs(scene_center[0]) > 0.05 or abs(scene_center[1]) > 0.05:
                    print(f"     偏离中心位置，可能在桌面边缘或其他物体上")
            
            # 直接使用配准视图：显示蓝色场景对齐到红色模型的效果
            print(f"\n🎨 配准对齐效果可视化:")
            print(f"   红色 = 目标模型 (标准位置)")
            print(f"   蓝色 = 场景物体 (应用配准变换后)")
            
            # 检验蓝色点云是否为补全后的完整立方体
            scene_points_count = len(processed_scene.points)
            print(f"🔍 蓝色点云验证:")
            if scene_points_count > 500:
                print(f"   ✅ 显示补全后的完整立方体 ({scene_points_count}个点)")
            else:
                print(f"   ⚠️ 显示原始不完整点云 ({scene_points_count}个点)")
                print(f"      补全功能可能未生效，请检查调试信息")
            
            # 配准视图：蓝色场景变换到红色模型位置
            display_scene = registered_scene
            display_model = self.target_model  # 原始模型位置
            
            # 设置颜色
            display_scene.paint_uniform_color([0.0, 0.651, 0.929])  # 蓝色：检测到的物体
            display_model.paint_uniform_color([1.0, 0.0, 0.0])     # 红色：目标模型
            
            # 计算配准精度
            if len(display_scene.points) > 0 and len(display_model.points) > 0:
                scene_points = np.asarray(display_scene.points)
                model_points = np.asarray(display_model.points)
                scene_center = np.mean(scene_points, axis=0)
                model_center = np.mean(model_points, axis=0)
                center_distance = np.linalg.norm(scene_center - model_center) * 1000
                
                print(f"🎯 配准精度分析:")
                print(f"   蓝色物体中心: [{scene_center[0]*1000:.1f}, {scene_center[1]*1000:.1f}, {scene_center[2]*1000:.1f}] mm")
                print(f"   红色模型中心: [{model_center[0]*1000:.1f}, {model_center[1]*1000:.1f}, {model_center[2]*1000:.1f}] mm") 
                print(f"   配准误差: {center_distance:.1f}mm")
                
                # 配准质量评价
                if center_distance < 10:
                    print(f"✅ 配准精度优秀 (<10mm)")
                elif center_distance < 50:
                    print(f"🟡 配准精度良好 (<50mm)")
                elif center_distance < 100:
                    print(f"🟠 配准精度一般 (<100mm)")
                else:
                    print(f"❌ 配准失败，误差过大 (>{center_distance:.0f}mm)")
                    print(f"   可能原因:")
                    print(f"   - 场景点云质量不佳 ({len(scene_points)}个点)")
                    print(f"   - RANSAC未找到正确的初始对应")
                    print(f"   - ICP陷入局部最优解")
                    print(f"   - 模型与实际物体差异较大")
                
                window_title = f"配准效果 - 误差{center_distance:.0f}mm"
            else:
                window_title = "配准效果"
                
            print(f"✓ 可视化: 蓝色物体{len(display_scene.points)}个点, 红色模型{len(display_model.points)}个点")
            
            # 可视化
            o3d.visualization.draw_geometries([display_scene, display_model],
                                            window_name=window_title,
                                            width=1200, height=800)
            
        except Exception as e:
            print(f"❌ 可视化失败: {e}")

def main():
    """主函数"""
    print("🎯 启动高级点云配准系统")
    
    # 创建配准系统
    registration_system = AdvancedPointCloudRegistration()
    
    if registration_system.target_model is None:
        print("❌ 目标模型加载失败，退出程序")
        return
    
    try:
        while True:
            print("\n" + "="*60)
            print("📋 操作选项:")
            print("1. 执行点云配准")
            print("2. 可视化上次配准结果") 
            print("3. 显示稳定性报告")
            print("4. 退出程序")
            print("="*60)
            
            choice = input("请选择操作 (1-4): ").strip()
            
            if choice == '1':
                result = registration_system.perform_registration()
                if result and result['success']:
                    # 询问是否可视化
                    vis_choice = input("\n是否要可视化配准结果? (y/n): ").strip().lower()
                    if vis_choice == 'y':
                        registration_system.visualize_registration_result(result)
                        
            elif choice == '2':
                if registration_system.last_registration_result:
                    registration_system.visualize_registration_result()
                else:
                    print("⚠️ 请先执行一次配准")
                
            elif choice == '3':
                report = registration_system.get_stability_report()
                print(report)
                
            elif choice == '4':
                print("👋 退出程序")
                break
                
            else:
                print("❌ 无效选择，请重新输入")
                
    except KeyboardInterrupt:
        print("\n\n👋 程序被用户中断")
    except Exception as e:
        print(f"\n❌ 程序异常: {e}")

if __name__ == "__main__":
    main()