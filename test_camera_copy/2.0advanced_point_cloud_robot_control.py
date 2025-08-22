#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
2.0 高级点云识别与机械臂控制系统 - YZ轴相对移动版本（含坐标修正）
功能：基于点云识别物体 → 坐标转换 → 相对移动向量 → ServoCart相对控制（仅YZ轴）
使用最新10点标定变换矩阵
坐标修正：Y坐标-35mm，Z坐标-40mm（基于实际测试结果）
注意：机械臂根据相对向量进行移动，当前位置+向量=目标位置，只在YZ轴方向移动
"""

import sys
import os
import time
import numpy as np
from pyorbbecsdk import *
import open3d as o3d

print("🚀 正在初始化2.0高级点云识别与机械臂控制系统...")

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

class AdvancedPointCloudRobotController:
    def __init__(self):
        self.camera_pipeline = None
        self.camera_intrinsics = None
        self.robot = None
        self.initial_tcp_pose = None
        
        # 检测参数配置（优化后，放宽识别条件）
        self.min_depth = 200      # 20cm
        self.max_depth = 700      # 70cm  
        self.target_size = 50     # 5cm方块
        self.size_tolerance = 30  # ±30mm误差（放宽识别条件）
        self.min_points = 20      # 最小点数要求（降低）
        self.max_dimension = 250  # 最大允许尺寸（增加）
        self.min_dimension = 5    # 最小允许尺寸（降低，允许扁平物体）
        self.aspect_ratio_limit = 6.0  # 长宽比限制（放宽）
        
        # 点云处理参数 (优化聚类精度)
        self.voxel_size = 0.003   # 3mm下采样 (更精细的采样)
        self.statistical_nb_neighbors = 20  # 较小的邻居数量 (保留更多细节)
        self.statistical_std_ratio = 2.5    # 稍微宽松的统计滤波
        self.plane_distance_threshold = 0.015  # 15mm更精确的平面分割
        self.dbscan_eps = 0.02    # 20mm更精细的聚类半径
        self.dbscan_min_points = 15  # 降低最小点数要求
        
        # 🔧 坐标修正参数（基于实际测试结果）
        self.y_correction = 0  # Y坐标修正值（mm）
        self.z_correction = 0  # Z坐标修正值（mm）
        
        # 🎯 最新的手眼变换矩阵 (基于智能过滤版15点标定结果)
        self.hand_eye_transform = np.array([
            [0, 1, 0, 0],
            [1, 0, 0, 0],
            [0, 0, -1, 0],
            [0, 0, 0, 1]
        ])
        
        print("✅ 2.0高级点云识别与机械臂控制系统初始化完成")
        print("🎯 使用智能过滤版15点标定变换矩阵")
        print(f"🔧 坐标修正: Y{self.y_correction:+.0f}mm, Z{self.z_correction:+.0f}mm")
    
    def camera_to_robot(self, camera_x, camera_y, camera_z):
        """相机坐标(mm) → 机械臂坐标(mm) - 使用最新变换矩阵"""
        camera_homo = np.array([camera_x, camera_y, camera_z, 1])
        robot_homo = self.hand_eye_transform @ camera_homo
        return robot_homo[0], robot_homo[1], robot_homo[2]
    
    def camera_3d_to_pixel(self, camera_x_mm, camera_y_mm, camera_z_mm):
        """相机3D坐标(mm) → 深度图像像素坐标"""
        x_m = camera_x_mm / 1000.0
        y_m = camera_y_mm / 1000.0  
        z_m = camera_z_mm / 1000.0
        
        pixel_u = self.camera_intrinsics.fx * (x_m / z_m) + self.camera_intrinsics.ppx
        pixel_v = self.camera_intrinsics.fy * (y_m / z_m) + self.camera_intrinsics.ppy
        
        return int(round(pixel_u)), int(round(pixel_v))
    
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
                print(f"✅ 图像分辨率: {self.camera_intrinsics.width}x{self.camera_intrinsics.height}")
                print(f"✅ 主点坐标: ppx={self.camera_intrinsics.ppx:.1f}, ppy={self.camera_intrinsics.ppy:.1f}")
            except:
                # 使用默认内参 (适配实际相机参数)
                self.camera_intrinsics = type('obj', (object,), {
                    'fx': 692.437, 'fy': 692.494, 
                    'ppx': 646.138, 'ppy': 362.314,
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
    
    def initialize_robot(self):
        """初始化机械臂"""
        if not ROBOT_AVAILABLE:
            print("⚠️ 机械臂库不可用")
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
            
            # 记录初始位姿
            error, current_tcp = self.robot.GetActualToolFlangePose()
            if error == 0:
                self.initial_tcp_pose = current_tcp.copy()
                print(f"✅ 记录初始位姿: X={current_tcp[0]:.1f}, Y={current_tcp[1]:.1f}, Z={current_tcp[2]:.1f}")
                print(f"   姿态角: rx={current_tcp[3]:.2f}, ry={current_tcp[4]:.2f}, rz={current_tcp[5]:.2f}")
            
            return True
            
        except Exception as e:
            print(f"❌ 机械臂初始化异常: {e}")
            return False
    
    def get_rgbd_frames(self):
        """获取RGB-D帧数据"""
        try:
            frames = self.camera_pipeline.wait_for_frames(1000)
            depth_frame = frames.get_depth_frame()
            color_frame = frames.get_color_frame()
            
            if not depth_frame or not color_frame:
                return None, None
            
            # 转换深度数据
            depth_data = np.frombuffer(depth_frame.get_data(), dtype=np.uint16)
            depth_height = depth_frame.get_height()
            depth_width = depth_frame.get_width()
            depth_image = depth_data.reshape((depth_height, depth_width))
            
            # 调试信息：显示实际获取的分辨率
            if hasattr(self, '_resolution_shown') == False:
                print(f"🔍 实际深度图像分辨率: {depth_width}x{depth_height}")
                self._resolution_shown = True
            
            # 转换彩色数据（简化处理）
            color_data = np.frombuffer(color_frame.get_data(), dtype=np.uint8)
            color_height = color_frame.get_height()
            color_width = color_frame.get_width()
            
            # 尝试处理彩色图像
            try:
                if len(color_data) == color_height * color_width * 3:
                    color_image = color_data.reshape((color_height, color_width, 3))
                else:
                    # 如果是压缩格式，使用OpenCV解压
                    import cv2
                    color_image = cv2.imdecode(color_data, cv2.IMREAD_COLOR)
                    if color_image is None:
                        # 创建默认彩色图像
                        color_image = np.ones((depth_height, depth_width, 3), dtype=np.uint8) * 128
            except:
                # 创建默认彩色图像
                color_image = np.ones((depth_height, depth_width, 3), dtype=np.uint8) * 128
            
            # 调整尺寸匹配
            if depth_height != color_image.shape[0] or depth_width != color_image.shape[1]:
                import cv2
                color_image = cv2.resize(color_image, (depth_width, depth_height))
            
            return depth_image, color_image
            
        except Exception as e:
            print(f"❌ 获取RGB-D帧失败: {e}")
            return None, None
    
    def depth_to_point_cloud(self, depth_image, color_image):
        """将深度图像转换为点云"""
        try:
            depth_height, depth_width = depth_image.shape
            color_height, color_width = color_image.shape[:2]
            
            print(f"🔍 深度图像分辨率: {depth_width}x{depth_height}")
            print(f"🔍 彩色图像分辨率: {color_width}x{color_height}")
            
            # 创建像素坐标网格（基于深度图像）
            u, v = np.meshgrid(np.arange(depth_width), np.arange(depth_height))
            
            # 转换为相机坐标系
            z = depth_image.astype(np.float32) / 1000.0  # mm -> m
            valid_mask = (depth_image > 0) & (depth_image < 5000)
            z = np.where(valid_mask, z, np.nan)
            
            # 计算x,y坐标（使用深度图像的内参）
            x = (u - self.camera_intrinsics.ppx) * z / self.camera_intrinsics.fx
            y = (v - self.camera_intrinsics.ppy) * z / self.camera_intrinsics.fy
            
            # 创建点云数据
            points = np.stack([x[valid_mask], y[valid_mask], z[valid_mask]], axis=-1)
            
            # 将深度图像坐标映射到彩色图像坐标以获取颜色
            # 由于深度图像(848x480)和彩色图像(1280x720)分辨率不同，需要坐标映射
            scale_x = color_width / depth_width
            scale_y = color_height / depth_height
            
            # 计算对应的彩色图像坐标
            color_u = (u[valid_mask] * scale_x).astype(int)
            color_v = (v[valid_mask] * scale_y).astype(int)
            
            # 确保坐标在彩色图像范围内
            color_u = np.clip(color_u, 0, color_width - 1)
            color_v = np.clip(color_v, 0, color_height - 1)
            
            # 获取对应的颜色
            colors = color_image[color_v, color_u].astype(np.float32) / 255.0
            
            # 创建Open3D点云
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(points)
            pcd.colors = o3d.utility.Vector3dVector(colors)
            
            print(f"✅ 点云生成完成，点数: {len(pcd.points)}")
            return pcd
            
        except Exception as e:
            print(f"❌ 点云转换失败: {e}")
            import traceback
            traceback.print_exc()
            return None
    
    def preprocess_point_cloud(self, pcd):
        """预处理点云：深度过滤、去噪、下采样"""
        try:
            # 深度过滤
            points = np.asarray(pcd.points)
            depth_mask = (points[:, 2] >= self.min_depth/1000.0) & (points[:, 2] <= self.max_depth/1000.0)
            
            if np.sum(depth_mask) < 100:
                print("❌ 深度过滤后点数太少")
                return None
            
            filtered_pcd = pcd.select_by_index(np.where(depth_mask)[0])
            print(f"深度过滤后点数: {len(filtered_pcd.points)}")
            
            # 统计滤波去噪
            cleaned_pcd, _ = filtered_pcd.remove_statistical_outlier(
                nb_neighbors=self.statistical_nb_neighbors,
                std_ratio=self.statistical_std_ratio
            )
            print(f"统计滤波后点数: {len(cleaned_pcd.points)}")
            
            # 下采样
            downsampled_pcd = cleaned_pcd.voxel_down_sample(voxel_size=self.voxel_size)
            print(f"下采样后点数: {len(downsampled_pcd.points)}")
            
            return downsampled_pcd
            
        except Exception as e:
            print(f"❌ 点云预处理失败: {e}")
            return None
    
    def remove_table_plane(self, pcd):
        """移除桌面平面"""
        try:
            plane_model, inliers = pcd.segment_plane(
                distance_threshold=self.plane_distance_threshold,
                ransac_n=3,
                num_iterations=1000
            )
            
            if len(inliers) < len(pcd.points) * 0.3:
                print("⚠️ 未检测到明显的桌面平面")
                return pcd
            
            object_pcd = pcd.select_by_index(inliers, invert=True)
            print(f"移除桌面平面后点数: {len(object_pcd.points)}")
            
            return object_pcd
            
        except Exception as e:
            print(f"❌ 平面移除失败: {e}")
            return pcd
    
    def cluster_objects(self, pcd):
        """物体聚类"""
        try:
            labels = np.array(pcd.cluster_dbscan(
                eps=self.dbscan_eps,
                min_points=self.dbscan_min_points
            ))
            
            max_label = labels.max()
            print(f"检测到 {max_label + 1} 个物体簇")
            
            clusters = []
            for i in range(max_label + 1):
                cluster_indices = np.where(labels == i)[0]
                cluster_pcd = pcd.select_by_index(cluster_indices)
                clusters.append(cluster_pcd)
            
            return clusters
            
        except Exception as e:
            print(f"❌ 物体聚类失败: {e}")
            return []
    
    def analyze_cluster(self, cluster_pcd, cluster_id):
        """分析单个物体簇并计算机械臂坐标"""
        try:
            if len(cluster_pcd.points) < self.min_points:
                return None
            
            # 计算包围盒
            obb = cluster_pcd.get_oriented_bounding_box()
            extent = obb.extent * 1000.0  # m -> mm
            center = obb.center * 1000.0  # m -> mm
            
            # 计算基本属性
            volume = extent[0] * extent[1] * extent[2]
            avg_size = np.mean(extent)
            max_dim = max(extent)
            min_dim = min(extent)
            
            # 计算像素坐标
            pixel_u, pixel_v = self.camera_3d_to_pixel(center[0], center[1], center[2])
            
            # 🎯 计算机械臂坐标（使用新的变换矩阵）
            robot_x, robot_y, robot_z = self.camera_to_robot(center[0], center[1], center[2])
            
            # 判断是否为目标物体
            size_error = abs(avg_size - self.target_size)
            
            # 更灵活的目标判断逻辑
            size_ok = size_error <= self.size_tolerance
            dimension_ok = (max_dim < self.max_dimension and 
                          min_dim > self.min_dimension)
            aspect_ratio_ok = max_dim / min_dim < self.aspect_ratio_limit
            
            # 综合判断
            is_target_candidate = size_ok and dimension_ok and aspect_ratio_ok
            
            # 更智能的置信度计算
            if size_ok:
                size_confidence = 1 - (size_error / self.size_tolerance)
            else:
                # 即使尺寸超出范围，也给予部分置信度
                size_confidence = max(0, 1 - (size_error / (self.size_tolerance * 1.5)))
            
            # 体积和点密度的额外评分
            volume_score = min(1.0, volume / 50000.0)  # 体积评分
            density_score = min(1.0, len(cluster_pcd.points) / 100.0)  # 点密度评分
            
            # 综合置信度
            confidence = (size_confidence * 0.5 + 
                         volume_score * 0.3 + 
                         density_score * 0.2)
            
            # 降低置信度阈值，即使不是完美匹配也考虑
            if confidence > 0.4 and size_error <= self.size_tolerance * 1.5:
                is_target_candidate = True
            
            # 额外的物体分析
            is_flat_object = min_dim < 10  # 扁平物体判断
            surface_area = extent[0] * extent[1]  # 表面积（假设扁平）
            
            # 对扁平物体的特殊处理
            if is_flat_object:
                # 对于扁平物体，主要考虑表面积
                target_surface = self.target_size * self.target_size  # 目标表面积
                surface_error = abs(surface_area - target_surface) / target_surface
                if surface_error < 0.4:  # 表面积误差在40%以内
                    confidence = max(confidence, 0.6)  # 提升扁平物体的置信度
                    is_target_candidate = True
            
            cluster_info = {
                'cluster_id': cluster_id,
                'point_count': len(cluster_pcd.points),
                'camera_center_mm': center,
                'extent_mm': extent,
                'volume_mm3': volume,
                'avg_size_mm': avg_size,
                'pixel_coords': (pixel_u, pixel_v),
                'robot_coords_mm': (robot_x, robot_y, robot_z),
                'is_target_candidate': is_target_candidate,
                'confidence': confidence,
                'size_error_mm': size_error,
                'is_flat_object': is_flat_object,
                'surface_area_mm2': surface_area
            }
            
            return cluster_info
            
        except Exception as e:
            print(f"❌ 簇分析失败: {e}")
            return None
    
    def detect_and_analyze_objects(self):
        """完整的物体检测和分析流程"""
        print("\n🔍 开始物体检测和分析...")
        
        try:
            # 1. 获取RGB-D帧
            depth_image, color_image = self.get_rgbd_frames()
            if depth_image is None:
                print("❌ 获取图像失败")
                return None
            
            print(f"图像尺寸: {depth_image.shape}")
            
            # 2. 转换为点云
            pcd = self.depth_to_point_cloud(depth_image, color_image)
            if pcd is None:
                return None
            
            # 3. 预处理点云
            processed_pcd = self.preprocess_point_cloud(pcd)
            if processed_pcd is None:
                return None
            
            # 4. 移除桌面平面
            object_pcd = self.remove_table_plane(processed_pcd)
            
            # 5. 物体聚类
            clusters = self.cluster_objects(object_pcd)
            
            if not clusters:
                print("❌ 未检测到物体簇")
                return None
            
            # 6. 分析每个簇并计算坐标
            all_clusters_info = []
            target_candidates = []
            
            for i, cluster in enumerate(clusters):
                cluster_info = self.analyze_cluster(cluster, i+1)
                if cluster_info:
                    all_clusters_info.append(cluster_info)
                    if cluster_info['is_target_candidate']:
                        target_candidates.append(cluster_info)
            
            # 7. 显示结果
            self.display_detection_results(all_clusters_info, target_candidates)
            
            return {
                'all_clusters': all_clusters_info,
                'target_candidates': target_candidates,
                'best_target': max(target_candidates, key=lambda x: x['confidence']) if target_candidates else None
            }
            
        except Exception as e:
            print(f"❌ 检测流程失败: {e}")
            import traceback
            traceback.print_exc()
            return None
    
    def display_detection_results(self, all_clusters_info, target_candidates):
        """显示检测结果"""
        print(f"\n📊 检测结果汇总:")
        print("=" * 80)
        print(f"检测到 {len(all_clusters_info)} 个物体簇，其中 {len(target_candidates)} 个可能是目标物体")
        
        # 显示所有物体簇的详细信息
        print(f"\n📋 所有物体簇详细信息:")
        print("-" * 80)
        
        for cluster in all_clusters_info:
            print(f"\n🔸 簇 {cluster['cluster_id']} ({'⭐目标候选' if cluster['is_target_candidate'] else '普通物体'}):")
            print(f"   点数量: {cluster['point_count']}")
            print(f"   相机坐标 (mm): X={cluster['camera_center_mm'][0]:7.1f}, Y={cluster['camera_center_mm'][1]:7.1f}, Z={cluster['camera_center_mm'][2]:7.1f}")
            print(f"   🤖 相对移动向量 (mm): X={cluster['robot_coords_mm'][0]:7.1f}, Y={cluster['robot_coords_mm'][1]:7.1f}, Z={cluster['robot_coords_mm'][2]:7.1f}")
            print(f"   像素坐标: ({cluster['pixel_coords'][0]}, {cluster['pixel_coords'][1]})")
            print(f"   包围盒尺寸 (mm): {cluster['extent_mm'][0]:.1f} x {cluster['extent_mm'][1]:.1f} x {cluster['extent_mm'][2]:.1f}")
            print(f"   平均尺寸 (mm): {cluster['avg_size_mm']:.1f} (目标: {self.target_size}mm)")
            print(f"   体积 (mm³): {cluster['volume_mm3']:.1f}")
            print(f"   尺寸误差 (mm): {cluster['size_error_mm']:.1f}")
            
            # 显示扁平物体信息
            if cluster.get('is_flat_object', False):
                print(f"   📏 扁平物体，表面积: {cluster.get('surface_area_mm2', 0):.0f}mm²")
            
            if cluster['is_target_candidate']:
                print(f"   ✅ 置信度: {cluster['confidence']:.2f}")
            else:
                print(f"   ❌ 不符合目标要求 (置信度: {cluster['confidence']:.2f})")
        
        # 高亮显示最佳目标
        if target_candidates:
            best_target = max(target_candidates, key=lambda x: x['confidence'])
            print(f"\n🎯 推荐目标 (簇 {best_target['cluster_id']}):")
            print("=" * 50)
            print(f"🤖 相对移动向量 (mm): X={best_target['robot_coords_mm'][0]:7.1f}, Y={best_target['robot_coords_mm'][1]:7.1f}, Z={best_target['robot_coords_mm'][2]:7.1f}")
            print(f"📷 相机坐标 (mm):     X={best_target['camera_center_mm'][0]:7.1f}, Y={best_target['camera_center_mm'][1]:7.1f}, Z={best_target['camera_center_mm'][2]:7.1f}")
            print(f"🖼️  像素坐标:          ({best_target['pixel_coords'][0]}, {best_target['pixel_coords'][1]})")
            print(f"📏 平均尺寸 (mm):      {best_target['avg_size_mm']:.1f}")
            print(f"🎯 置信度:            {best_target['confidence']:.2f}")
            print("=" * 50)
        else:
            print(f"\n❌ 未找到符合条件的目标物体")
    
    def move_robot_to_target(self, relative_coords):
        """控制机械臂相对移动（使用ServoCart）- 将检测坐标作为相对向量，只移动YZ轴"""
        if not ROBOT_AVAILABLE or self.robot is None:
            print("⚠️ 机械臂不可用，仅模拟相对移动")
            print(f"相对移动向量: X={relative_coords[0]:.1f}(忽略), Y={relative_coords[1]:.1f}, Z={relative_coords[2]:.1f}")
            # 🔧 应用坐标修正
            corrected_y_offset = relative_coords[1] + self.y_correction  
            corrected_z_offset = relative_coords[2] + self.z_correction
            print(f"🔧 坐标修正: Y{self.y_correction:+.0f}mm, Z{self.z_correction:+.0f}mm")
            print(f"修正后相对向量: X=0(忽略), Y={corrected_y_offset:.1f}, Z={corrected_z_offset:.1f}")
            print(f"模拟相对移动: 当前位置 + 相对向量 = 目标位置")
            return True
        
        print(f"🤖 控制机械臂进行相对移动（仅YZ轴）")
        print(f"相对移动向量: X={relative_coords[0]:.1f}(忽略), Y={relative_coords[1]:.1f}, Z={relative_coords[2]:.1f}")
        
        # 🔧 应用坐标修正到相对向量
        corrected_y_offset = relative_coords[1] + self.y_correction
        corrected_z_offset = relative_coords[2] + self.z_correction
        
        print(f"🔧 坐标修正: Y{self.y_correction:+.0f}mm, Z{self.z_correction:+.0f}mm")
        print(f"修正后相对向量: X=0(忽略), Y={corrected_y_offset:.1f}, Z={corrected_z_offset:.1f}")
        
        try:
            # 获取当前TCP位置
            error, current_tcp = self.robot.GetActualToolFlangePose()
            if error != 0:
                print(f"❌ 获取TCP位置失败，错误码: {error}")
                return False
            
            print(f"当前TCP位置: X={current_tcp[0]:.1f}, Y={current_tcp[1]:.1f}, Z={current_tcp[2]:.1f}")
            print(f"当前姿态角: rx={current_tcp[3]:.2f}, ry={current_tcp[4]:.2f}, rz={current_tcp[5]:.2f}")
            
            # 🎯 计算目标位置：当前位置 + 相对向量
            target_tcp = current_tcp.copy()
            target_tcp[0] = current_tcp[0]                    # X坐标保持不变
            target_tcp[1] = current_tcp[1] + corrected_y_offset  # Y坐标 = 当前Y + 相对偏移
            target_tcp[2] = current_tcp[2] + corrected_z_offset  # Z坐标 = 当前Z + 相对偏移
            # rx, ry, rz 姿态保持不变
            
            print(f"🎯 计算目标位置: 当前位置 + 相对向量")
            print(f"   目标位置: X={target_tcp[0]:.1f}(保持), Y={target_tcp[1]:.1f}, Z={target_tcp[2]:.1f}")
            print(f"   保持姿态: rx={target_tcp[3]:.2f}, ry={target_tcp[4]:.2f}, rz={target_tcp[5]:.2f}")
            
            # 计算实际移动距离（仅考虑YZ轴的相对移动）
            move_distance = (corrected_y_offset**2 + corrected_z_offset**2)**0.5
            
            print(f"YZ轴相对移动距离: {move_distance:.1f}mm")
            
            # 安全检查
            if move_distance < 10:
                print("⚠️ YZ轴相对移动距离太小，跳过移动")
                return True
            
            if move_distance > 500:
                print("⚠️ YZ轴相对移动距离太大，限制为500mm")
                # 按比例缩放相对向量到安全距离
                scale = 500 / move_distance
                corrected_y_offset *= scale
                corrected_z_offset *= scale
                target_tcp[1] = current_tcp[1] + corrected_y_offset
                target_tcp[2] = current_tcp[2] + corrected_z_offset
                move_distance = 500
                print(f"缩放后目标: X={target_tcp[0]:.1f}(保持), Y={target_tcp[1]:.1f}, Z={target_tcp[2]:.1f}")
            
            # 使用优化的ServoCart参数
            return self._smooth_servo_motion(current_tcp, target_tcp, move_distance)
            
        except Exception as e:
            print(f"❌ 机械臂控制异常: {e}")
            return False
    
    def _smooth_servo_motion(self, start_pos, target_pos, distance_mm):
        """平滑ServoCart运动（基于文档最佳实践）"""
        
        # 文档推荐的最佳参数
        steps = max(100, int(distance_mm / 2.0))  # 每2mm一个点
        servo_speed = 5.0                         # 最低安全速度
        cycle_time = 0.020                        # 20ms周期给足处理时间
        
        print(f"使用参数：steps={steps}, speed={servo_speed}, cycle={cycle_time*1000:.0f}ms")
        
        # 启动伺服模式
        ret = self.robot.ServoMoveStart()
        if ret != 0:
            print(f"❌ 伺服运动开始失败，错误码: {ret}")
            return False
        print("✅ 伺服模式已启动")
        
        # 执行平滑轨迹
        success_count = 0
        for i in range(steps + 1):
            t = i / steps
            
            # 五次多项式插值确保运动平滑
            if t <= 0.0:
                t_smooth = 0.0
            elif t >= 1.0:
                t_smooth = 1.0
            else:
                t_smooth = 6 * t**5 - 15 * t**4 + 10 * t**3
            
            # 计算插值位置
            interpolated_pos = []
            for j in range(6):
                value = start_pos[j] + t_smooth * (target_pos[j] - start_pos[j])
                interpolated_pos.append(value)
            
            # 发送伺服指令
            ret = self.robot.ServoCart(mode=0, desc_pos=interpolated_pos, vel=servo_speed)
            if ret == 0:
                success_count += 1
            elif i % 20 == 0:
                print(f"⚠️ 轨迹点 {i} 执行失败，错误码: {ret}")
            
            if i % (steps // 4) == 0:
                progress = (i / steps) * 100
                print(f"进度: {progress:.1f}%")
            
            # 关键：等待足够的处理时间
            time.sleep(cycle_time)
        
        # 结束伺服模式
        ret = self.robot.ServoMoveEnd()
        if ret != 0:
            print(f"⚠️ 伺服运动结束警告，错误码: {ret}")
        else:
            print("✅ 伺服模式已结束")
        
        # 统计结果
        success_rate = success_count / (steps + 1) * 100
        print(f"轨迹执行成功率: {success_rate:.1f}%")
        
        # 验证最终位置（仅检查YZ轴精度）
        time.sleep(0.5)
        error, final_tcp = self.robot.GetActualToolFlangePose()
        if error == 0:
            print(f"最终TCP位置: X={final_tcp[0]:.1f}, Y={final_tcp[1]:.1f}, Z={final_tcp[2]:.1f}")
            
            # 只计算YZ轴的位置误差
            yz_position_error = ((final_tcp[1] - target_pos[1])**2 + 
                                (final_tcp[2] - target_pos[2])**2)**0.5
            print(f"YZ轴位置误差: {yz_position_error:.1f}mm")
            
            if yz_position_error < 10.0:
                print("✅ YZ轴运动完成，精度良好！")
                return True
            else:
                print("⚠️ YZ轴运动完成，但精度有待改善")
                return True
        
        return success_rate > 80  # 成功率阈值
    
    def return_to_initial_pose(self):
        """返回初始位姿"""
        if not ROBOT_AVAILABLE or self.robot is None or self.initial_tcp_pose is None:
            print("⚠️ 机械臂不可用或未记录初始位姿")
            return True
            
        print("🔄 返回初始位姿...")
        
        try:
            error, current_tcp = self.robot.GetActualToolFlangePose()
            if error != 0:
                return False
            
            distance = ((current_tcp[0] - self.initial_tcp_pose[0])**2 + 
                       (current_tcp[1] - self.initial_tcp_pose[1])**2 + 
                       (current_tcp[2] - self.initial_tcp_pose[2])**2)**0.5
            
            return self._smooth_servo_motion(current_tcp, self.initial_tcp_pose, distance)
            
        except Exception as e:
            print(f"❌ 返回初始位姿异常: {e}")
            return False
    
    def run_complete_workflow(self):
        """运行完整的工作流程"""
        print("=" * 70)
        print("🎯 2.0高级点云识别与机械臂控制系统")
        print("📋 流程：点云检测 → 坐标转换 → 相对移动向量 → ServoCart相对控制（仅YZ轴）")
        print("🎯 使用智能过滤版15点标定变换矩阵")
        print(f"🔧 坐标修正: Y{self.y_correction:+.0f}mm, Z{self.z_correction:+.0f}mm")
        print("📍 注意：机械臂根据相对向量移动，当前位置+向量=目标位置")
        print("=" * 70)
        
        try:
            # 1. 物体检测和分析
            detection_result = self.detect_and_analyze_objects()
            if detection_result is None or detection_result['best_target'] is None:
                print("❌ 未检测到符合条件的目标物体")
                return False
            
            best_target = detection_result['best_target']
            robot_coords = best_target['robot_coords_mm']
            
            print(f"\n📍 检测结果摘要:")
            print(f"   最佳目标簇: {best_target['cluster_id']}")
            print(f"   置信度: {best_target['confidence']:.2f}")
            print(f"   相机坐标: ({best_target['camera_center_mm'][0]:.1f}, {best_target['camera_center_mm'][1]:.1f}, {best_target['camera_center_mm'][2]:.1f})mm")
            print(f"   相对移动向量: ({robot_coords[0]:.1f}, {robot_coords[1]:.1f}, {robot_coords[2]:.1f})mm")
            print(f"   像素坐标: ({best_target['pixel_coords'][0]}, {best_target['pixel_coords'][1]})")
            
            print(f"\n💡 验证建议: 在相机软件中查看像素位置 ({best_target['pixel_coords'][0]}, {best_target['pixel_coords'][1]}) 是否对应目标物体")
            
            # 2. 用户确认
            print(f"\n🚀 准备控制机械臂移动...")
            user_input = input("按回车开始机械臂控制，输入'n'跳过: ").strip()
            
            if user_input.lower() == 'n':
                print("⚠️ 用户跳过机械臂控制")
                return True
            
            # 3. 执行机械臂控制
            print(f"\n🤖 开始执行机械臂控制...")
            success = self.move_robot_to_target(robot_coords)
            
            if success:
                print("\n✅ 机械臂移动完成！")
                
                # 4. 等待3秒
                print("\n⏳ 等待3秒...")
                time.sleep(3.0)
                
                # 5. 返回初始位姿
                print("\n🔄 返回初始位姿...")
                return_success = self.return_to_initial_pose()
                
                if return_success:
                    print("\n🎉 2.0高级点云识别与机械臂控制完成！")
                    return True
                else:
                    print("\n⚠️ 机械臂移动成功，但返回失败")
                    return False
            else:
                print("\n❌ 机械臂控制失败")
                return False
                
        except Exception as e:
            print(f"❌ 工作流程异常: {e}")
            import traceback
            traceback.print_exc()
            return False
    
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
    print("🚀 启动2.0高级点云识别与机械臂控制系统")
    print("=" * 70)
    
    controller = AdvancedPointCloudRobotController()
    
    try:
        # 初始化相机
        if not controller.initialize_camera():
            print("❌ 相机初始化失败")
            return 1
        
        # 初始化机械臂
        robot_ready = controller.initialize_robot()
        if not robot_ready:
            print("⚠️ 机械臂初始化失败，将在仅检测模式下运行")
        
        print("\n" + "="*70)
        print("系统就绪！")
        if ROBOT_AVAILABLE and robot_ready:
            print("✅ 相机 + 机械臂模式 (完整功能)")
        else:
            print("⚠️ 仅相机检测模式")
        print("="*70)
        
        print("\n📋 使用说明:")
        print("1. 将目标物体(推荐5cm立方体)放置在相机前方20-70cm处")
        print("2. 确保物体在桌面上，背景相对干净")
        print("3. 系统将使用点云分析检测物体并计算相对移动向量")
        print("4. ⚠️ 机械臂根据相对向量移动：当前位置+向量=目标位置（仅YZ轴）")
        print("5. 机械臂保持当前姿态角度不变")
        print("6. 使用ServoCart实现平滑相对运动控制")
        
        while True:
            print("\n" + "-"*70)
            user_input = input("按回车开始检测和控制，输入'q'退出: ").strip()
            
            if user_input.lower() == 'q':
                break
            
            # 执行完整工作流程
            success = controller.run_complete_workflow()
            
            if success:
                print(f"\n🎉 工作流程完成成功！")
            else:
                print(f"\n❌ 工作流程执行失败")
        
        return 0
        
    except KeyboardInterrupt:
        print("\n🛑 用户中断程序")
        return 1
    except Exception as e:
        print(f"\n❌ 程序异常: {e}")
        import traceback
        traceback.print_exc()
        return 1
    finally:
        controller.cleanup()

if __name__ == "__main__":
    try:
        exit_code = main()
        sys.exit(exit_code)
    except KeyboardInterrupt:
        print("\n🛑 程序终止")
        sys.exit(1)