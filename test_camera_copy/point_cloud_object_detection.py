#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
点云聚类相机识别目标物体系统
功能：基于点云聚类识别物体并获得相机坐标系下的XYZ坐标
流程：获取点云 → 点云预处理 → 物体聚类 → 物体簇分析
"""

import sys
import os
import time
import numpy as np
from pyorbbecsdk import *
import open3d as o3d

print("🚀 正在初始化点云聚类相机识别目标物体系统...")

class PointCloudObjectDetector:
    def __init__(self):
        self.camera_pipeline = None
        self.camera_intrinsics = None
        
        # 检测参数配置（与原程序一致）
        self.min_depth = 200      # 20cm
        self.max_depth = 700      # 70cm  
        self.target_size = 50     # 5cm方块
        self.size_tolerance = 30  # ±30mm误差
        self.min_points = 20      # 最小点数要求
        self.max_dimension = 250  # 最大允许尺寸
        self.min_dimension = 5    # 最小允许尺寸
        self.aspect_ratio_limit = 6.0  # 长宽比限制
        
        # 点云处理参数（与原程序一致）
        self.voxel_size = 0.003   # 3mm下采样
        self.statistical_nb_neighbors = 20  # 邻居数量
        self.statistical_std_ratio = 2.5    # 统计滤波
        self.plane_distance_threshold = 0.015  # 15mm平面分割
        self.dbscan_eps = 0.02    # 20mm聚类半径
        self.dbscan_min_points = 15  # 最小点数要求
        
        print("✅ 点云聚类相机识别目标物体系统初始化完成")
    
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
        """第一步：直接获得相机的点云图"""
        print("📷 第一步：直接获取相机点云图...")
        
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
            
            # 对齐帧
            aligned_frames = align_filter.process(frames)
            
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
        """第二步：点云预处理（与原程序完全一致）"""
        print("🔧 第二步：点云预处理...")
        try:
            # 分析原始点云的深度分布
            points = np.asarray(pcd.points)
            depths = points[:, 2] 

            print(f"📊 原始点云深度分析:")
            print(f"   总点数: {len(points)}")
            print(f"   深度范围: {depths.min():.1f}mm - {depths.max():.1f}mm")
            print(f"   深度均值: {depths.mean():.1f}mm")
            print(f"   深度中位数: {np.median(depths):.1f}mm")

            # 保存原始点云用于调试
            if save_debug:
                self.save_point_cloud_ply(pcd, "01_original_pointcloud.ply")

            # 深度过滤 - 先用更宽松的范围
            depth_mask = (points[:, 2] >= self.min_depth) & (points[:, 2] <= self.max_depth)
            valid_depth_count = np.sum(depth_mask)

            print(f"🔍 深度过滤 ({self.min_depth}mm - {self.max_depth}mm):")
            print(f"   符合深度条件的点数: {valid_depth_count}")

            if valid_depth_count < 100:
                print("⚠️ 深度过滤后点数太少，尝试扩大深度范围...")
                # 自动调整深度范围
                depth_10th = np.percentile(depths, 10)
                depth_90th = np.percentile(depths, 90)

                print(f"   建议深度范围: {depth_10th:.1f}mm - {depth_90th:.1f}mm")

                # 使用更宽松的深度范围
                expanded_min = max(100, depth_10th - 50)  # 至少10cm
                expanded_max = min(1500, depth_90th + 100)  # 最多150cm

                depth_mask = (points[:, 2] >= expanded_min) & (points[:, 2] <= expanded_max)
                valid_depth_count = np.sum(depth_mask)

                print(f"   使用扩展范围: {expanded_min:.1f}mm - {expanded_max:.1f}mm")
                print(f"   扩展后点数: {valid_depth_count}")

                if valid_depth_count < 100:
                    print("❌ 即使扩展深度范围，点数仍然太少")
                    return None

            filtered_pcd = pcd.select_by_index(np.where(depth_mask)[0])
            print(f"✅ 深度过滤后点数: {len(filtered_pcd.points)}")

            # 保存深度过滤后的点云
            if save_debug:
                self.save_point_cloud_ply(filtered_pcd, "02_depth_filtered.ply")

            # 统计滤波去噪
            cleaned_pcd, _ = filtered_pcd.remove_statistical_outlier(
                nb_neighbors=self.statistical_nb_neighbors,
                std_ratio=self.statistical_std_ratio
            )
            print(f"✅ 统计滤波后点数: {len(cleaned_pcd.points)}")

            # 保存去噪后的点云
            if save_debug:
                self.save_point_cloud_ply(cleaned_pcd, "03_denoised.ply")

            # 体素下采样
            downsampled_pcd = cleaned_pcd.voxel_down_sample(voxel_size=self.voxel_size)
            print(f"✅ 下采样后点数: {len(downsampled_pcd.points)}")

            # 保存下采样后的点云
            if save_debug:
                self.save_point_cloud_ply(downsampled_pcd, "04_downsampled.ply")

            return downsampled_pcd

        except Exception as e:
            print(f"❌ 点云预处理失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def save_point_cloud_ply(self, pcd, filename):
        """保存点云为PLY文件用于可视化"""
        try:
            # 创建保存目录
            save_dir = os.path.join(os.getcwd(), "debug_pointclouds")
            if not os.path.exists(save_dir):
                os.makedirs(save_dir)

            filepath = os.path.join(save_dir, filename)
            o3d.io.write_point_cloud(filepath, pcd)
            print(f"💾 已保存点云: {filepath}")

        except Exception as e:
            print(f"⚠️ 保存点云失败: {e}")

    def remove_table_plane(self, pcd, save_debug=True):
        """智能平面检测和分割算法"""
        try:
            print("🔍 智能平面分割算法...")

            # 分析点云的整体分布
            points = np.asarray(pcd.points)
            z_coords = points[:, 2]
            z_range = z_coords.max() - z_coords.min()

            print(f"   点云Z轴范围: {z_range*1000:.1f}mm")

            # 如果Z轴范围很小，说明大部分点都在同一水平面上，可能不需要平面分割
            if z_range < 0.05:  # 小于50mm
                print("⚠️ 点云Z轴范围很小，可能都在同一平面上，跳过平面分割")
                if save_debug:
                    self.save_point_cloud_ply(pcd, "05_skip_plane_removal.ply")
                return pcd

            # 尝试检测水平桌面
            best_horizontal_plane = None
            best_horizontal_ratio = 0

            # 尝试不同的距离阈值检测水平面
            distance_thresholds = [0.005, 0.01, 0.015, 0.02, 0.025, 0.03]

            for threshold in distance_thresholds:
                try:
                    plane_model, inliers = pcd.segment_plane(
                        distance_threshold=threshold,
                        ransac_n=3,
                        num_iterations=1000
                    )

                    plane_ratio = len(inliers) / len(pcd.points)

                    # 检查是否是水平平面
                    normal = plane_model[:3]
                    z_axis = np.array([0, 0, 1])
                    angle = np.arccos(np.abs(np.dot(normal, z_axis))) * 180 / np.pi

                    print(f"   阈值 {threshold*1000:.0f}mm: 平面点数 {len(inliers)} ({plane_ratio:.1%}), 与Z轴夹角: {angle:.1f}°")

                    # 水平桌面：与Z轴夹角小于30度
                    if angle < 30 and plane_ratio > best_horizontal_ratio:
                        best_horizontal_ratio = plane_ratio
                        best_horizontal_plane = (plane_model, inliers)

                except Exception as e:
                    continue

            # 判断是否找到了合适的水平桌面
            if best_horizontal_plane is not None and best_horizontal_ratio >= 0.1:  # 至少10%的点
                plane_model, inliers = best_horizontal_plane
                print(f"\n✅ 检测到水平桌面: {len(inliers)} 点 ({best_horizontal_ratio:.1%})")

                if save_debug:
                    plane_pcd = pcd.select_by_index(inliers)
                    self.save_point_cloud_ply(plane_pcd, "05a_detected_horizontal_plane.ply")

                object_pcd = pcd.select_by_index(inliers, invert=True)
                print(f"   移除桌面后点数: {len(object_pcd.points)}")

                if save_debug:
                    self.save_point_cloud_ply(object_pcd, "05b_objects_after_plane_removal.ply")

                return object_pcd

            else:
                print("⚠️ 未检测到明显的水平桌面")
                print("💡 这可能是因为：")
                print("   1. 桌面不在视野中或被物体遮挡")
                print("   2. 相机角度导致桌面不是水平的")
                print("   3. 点云主要来自物体表面而非桌面")
                print("   → 跳过平面分割，直接进行物体检测")

                if save_debug:
                    self.save_point_cloud_ply(pcd, "05_no_horizontal_plane_found.ply")

                return pcd

        except Exception as e:
            print(f"❌ 平面分割失败: {e}")
            return pcd

    def filter_white_objects(self, pcd, save_debug=True):
        """基于颜色过滤白色物体"""
        try:
            if not pcd.has_colors():
                print("⚠️ 点云没有颜色信息，跳过颜色过滤")
                return pcd

            print("� 基于颜色过滤白色物体...")

            colors = np.asarray(pcd.colors)
            points = np.asarray(pcd.points)

            # 白色物体的颜色特征：RGB值都比较高且相近
            # 计算颜色的亮度和饱和度
            brightness = np.mean(colors, axis=1)  # 亮度
            color_std = np.std(colors, axis=1)    # 颜色标准差（饱和度的反向指标）

            # 白色物体特征：高亮度、低饱和度
            white_mask = (brightness > 0.6) & (color_std < 0.15)  # 调整阈值

            print(f"   原始点数: {len(points)}")
            print(f"   白色区域点数: {np.sum(white_mask)} ({np.sum(white_mask)/len(points):.1%})")

            if np.sum(white_mask) < 100:
                print("⚠️ 白色区域点数太少，保留所有点")
                return pcd

            # 创建过滤后的点云
            white_pcd = pcd.select_by_index(np.where(white_mask)[0])

            if save_debug:
                self.save_point_cloud_ply(white_pcd, "05c_white_filtered.ply")

            print(f"✅ 白色过滤后点数: {len(white_pcd.points)}")
            return white_pcd

        except Exception as e:
            print(f"❌ 颜色过滤失败: {e}")
            return pcd

    def detect_intersecting_planes(self, pcd, save_debug=True):
        """检测垂直相交的薄面结构（专门针对立方体的两个可见面）"""
        print("🔍 检测垂直相交薄面结构...")

        try:
            points = np.asarray(pcd.points)
            if len(points) < 10:
                print("   点数太少，无法检测薄面结构")
                return []

            # 1. 基于空间位置的粗略分组
            # 将点云按照X、Y、Z坐标进行网格化分组
            grid_size = 0.01  # 10mm网格

            # 计算网格索引
            min_coords = points.min(axis=0)
            grid_indices = ((points - min_coords) / grid_size).astype(int)

            # 创建网格字典
            grid_dict = {}
            for i, grid_idx in enumerate(grid_indices):
                key = tuple(grid_idx)
                if key not in grid_dict:
                    grid_dict[key] = []
                grid_dict[key].append(i)

            # 2. 连通性分析 - 找到相邻的网格组
            def get_neighbors(grid_key):
                """获取相邻的网格"""
                x, y, z = grid_key
                neighbors = []
                for dx in [-1, 0, 1]:
                    for dy in [-1, 0, 1]:
                        for dz in [-1, 0, 1]:
                            if dx == 0 and dy == 0 and dz == 0:
                                continue
                            neighbor_key = (x + dx, y + dy, z + dz)
                            if neighbor_key in grid_dict:
                                neighbors.append(neighbor_key)
                return neighbors

            # 3. 使用连通组件分析找到连接的区域
            visited = set()
            components = []

            for grid_key in grid_dict:
                if grid_key in visited:
                    continue

                # BFS找连通组件
                component = []
                queue = [grid_key]
                visited.add(grid_key)

                while queue:
                    current = queue.pop(0)
                    component.extend(grid_dict[current])

                    for neighbor in get_neighbors(current):
                        if neighbor not in visited:
                            visited.add(neighbor)
                            queue.append(neighbor)

                if len(component) >= 5:  # 至少5个点
                    components.append(component)

            print(f"   检测到 {len(components)} 个连通组件")

            # 4. 分析每个组件，判断是否为薄面结构
            valid_clusters = []

            for i, component_indices in enumerate(components):
                if len(component_indices) < 5:
                    continue

                component_points = points[component_indices]

                # 计算包围盒
                min_bound = component_points.min(axis=0)
                max_bound = component_points.max(axis=0)
                extent = max_bound - min_bound

                # 判断是否为薄面：至少有一个维度很小
                thin_threshold = 0.005  # 5mm
                is_thin = np.any(extent < thin_threshold)

                # 使用方差分析判断是否为平面结构
                variances = np.var(component_points, axis=0)
                is_planar = np.min(variances) < 0.0001  # 某个方向方差很小，说明是平面

                # 额外检查：计算点到拟合平面的距离
                try:
                    # 简单的平面拟合检查
                    centered_points = component_points - np.mean(component_points, axis=0)

                    # 计算协方差矩阵的特征值
                    cov_matrix = np.cov(centered_points.T)
                    eigenvalues = np.linalg.eigvals(cov_matrix)
                    eigenvalues = np.sort(eigenvalues)[::-1]  # 降序排列

                    # 如果最小特征值相对很小，说明点主要分布在一个平面上
                    planarity = eigenvalues[2] / (eigenvalues[0] + 1e-10)
                    is_planar = is_planar or planarity < 0.01

                except:
                    pass

                print(f"   组件 {i+1}: {len(component_indices)} 点, 尺寸 {extent[0]*1000:.1f}x{extent[1]*1000:.1f}x{extent[2]*1000:.1f}mm")
                print(f"      薄面: {'是' if is_thin else '否'}, 平面: {'是' if is_planar else '否'}")

                # 如果是薄面或平面结构，且尺寸合理，则认为是有效簇
                max_extent = np.max(extent)
                if (is_thin or is_planar) and 0.02 < max_extent < 0.15:  # 20mm到150mm
                    cluster_pcd = pcd.select_by_index(component_indices)
                    valid_clusters.append(cluster_pcd)

                    if save_debug:
                        self.save_point_cloud_ply(cluster_pcd, f"06_thin_plane_{i+1:02d}.ply")

            return valid_clusters

        except Exception as e:
            print(f"❌ 薄面检测失败: {e}")
            import traceback
            traceback.print_exc()
            return []

    def cluster_objects(self, pcd, save_debug=True):
        """改进的物体聚类算法 - 专门处理薄面结构"""
        print("🎯 第三步：改进的物体聚类（薄面结构检测）...")

        # 先进行颜色过滤
        if pcd.has_colors():
            pcd = self.filter_white_objects(pcd, save_debug)

        if len(pcd.points) < 10:
            print("❌ 白色过滤后点数太少")
            return []

        try:
            # 方法1：传统DBSCAN聚类（适用于密集点云）
            print("\n🔍 方法1：传统DBSCAN聚类")
            traditional_clusters = self.traditional_clustering(pcd)

            # 方法2：薄面结构检测（适用于稀疏薄面）
            print("\n🔍 方法2：薄面结构检测")
            thin_plane_clusters = self.detect_intersecting_planes(pcd, save_debug)

            # 合并结果，优先选择薄面检测结果
            if len(thin_plane_clusters) > 0:
                print(f"✅ 薄面检测成功，发现 {len(thin_plane_clusters)} 个薄面结构")
                final_clusters = thin_plane_clusters
            elif len(traditional_clusters) > 0:
                print(f"✅ 传统聚类成功，发现 {len(traditional_clusters)} 个簇")
                final_clusters = traditional_clusters
            else:
                print("❌ 两种方法都未检测到有效簇")
                return []

            # 保存最终结果
            if save_debug:
                for i, cluster in enumerate(final_clusters):
                    self.save_point_cloud_ply(cluster, f"06_final_cluster_{i+1:02d}.ply")

            return final_clusters

        except Exception as e:
            print(f"❌ 物体聚类失败: {e}")
            import traceback
            traceback.print_exc()
            return []

    def traditional_clustering(self, pcd):
        """传统DBSCAN聚类方法"""
        try:
            # 针对薄面结构优化的参数
            clustering_params = [
                {"eps": 0.005, "min_points": 3},  # 5mm, 3点 - 极小薄面
                {"eps": 0.008, "min_points": 4},  # 8mm, 4点 - 小薄面
                {"eps": 0.01, "min_points": 5},   # 10mm, 5点 - 中等薄面
                {"eps": 0.015, "min_points": 6},  # 15mm, 6点 - 较大薄面
            ]

            best_clusters = []
            best_cluster_count = 0

            for params in clustering_params:
                try:
                    labels = np.array(pcd.cluster_dbscan(
                        eps=params["eps"],
                        min_points=params["min_points"]
                    ))

                    max_label = labels.max()
                    cluster_count = max_label + 1 if max_label >= 0 else 0

                    print(f"   参数 eps={params['eps']*1000:.0f}mm, min_points={params['min_points']}: {cluster_count} 个簇")

                    if cluster_count > best_cluster_count and cluster_count <= 5:
                        clusters = []
                        for i in range(max_label + 1):
                            cluster_indices = np.where(labels == i)[0]
                            cluster_pcd = pcd.select_by_index(cluster_indices)
                            if len(cluster_pcd.points) >= 3:
                                clusters.append(cluster_pcd)

                        if len(clusters) > best_cluster_count:
                            best_cluster_count = len(clusters)
                            best_clusters = clusters

                except Exception as e:
                    continue

            return best_clusters

        except Exception as e:
            print(f"❌ 传统聚类失败: {e}")
            return []

    def save_colored_clusters(self, pcd, labels, filename):
        """保存带颜色标记的聚类结果"""
        try:
            # 为每个簇分配不同颜色
            colors = np.zeros((len(labels), 3))
            max_label = labels.max()

            # 生成不同的颜色
            import matplotlib.pyplot as plt
            cmap = plt.cm.get_cmap('tab10')

            for i in range(max_label + 1):
                mask = labels == i
                color = cmap(i / max(max_label, 1))[:3]
                colors[mask] = color

            # 噪声点设为灰色
            noise_mask = labels == -1
            colors[noise_mask] = [0.5, 0.5, 0.5]

            # 创建带颜色的点云
            colored_pcd = o3d.geometry.PointCloud()
            colored_pcd.points = pcd.points
            colored_pcd.colors = o3d.utility.Vector3dVector(colors)

            self.save_point_cloud_ply(colored_pcd, filename)

        except Exception as e:
            print(f"⚠️ 保存彩色聚类结果失败: {e}")

    def analyze_cluster(self, cluster_pcd, cluster_id):
        """第四步：详细的物体簇分析"""
        print(f"📊 第四步：分析簇 {cluster_id}...")
        try:
            if len(cluster_pcd.points) < 5:  # 降低最小点数要求
                print(f"   簇 {cluster_id}: 点数太少 ({len(cluster_pcd.points)} < 5)")
                return None

            points = np.asarray(cluster_pcd.points)

            # 计算轴对齐包围盒 (AABB) - 更稳定
            min_bound = points.min(axis=0)
            max_bound = points.max(axis=0)
            aabb_center = (min_bound + max_bound) / 2
            aabb_extent = max_bound - min_bound

            # 计算有向包围盒 (OBB) - 更精确
            try:
                obb = cluster_pcd.get_oriented_bounding_box()
                obb_center = np.asarray(obb.center)
                obb_extent = np.asarray(obb.extent)
                obb_volume = obb_extent[0] * obb_extent[1] * obb_extent[2]
            except:
                # 如果OBB计算失败，使用AABB
                obb_center = aabb_center
                obb_extent = aabb_extent
                obb_volume = aabb_extent[0] * aabb_extent[1] * aabb_extent[2]

            # 计算点云密度
            aabb_volume = aabb_extent[0] * aabb_extent[1] * aabb_extent[2]
            point_density = len(points) / max(aabb_volume, 1e-6)  # 点/立方米

            # 分析颜色信息（如果有）
            color_info = {}
            if cluster_pcd.has_colors():
                colors = np.asarray(cluster_pcd.colors)
                avg_color = np.mean(colors, axis=1)
                color_std = np.std(colors, axis=1)

                # 判断是否为白色物体
                brightness = np.mean(avg_color)
                saturation = np.mean(color_std)
                is_white = brightness > 0.6 and saturation < 0.15

                color_info = {
                    'avg_brightness': brightness,
                    'avg_saturation': saturation,
                    'is_white_object': is_white,
                    'dominant_color_rgb': np.mean(colors, axis=0)
                }

            # 计算形状特征
            max_dim = max(obb_extent)
            min_dim = min(obb_extent)
            aspect_ratio = max_dim / max(min_dim, 1e-6)

            # 判断物体类型
            is_cube_like = aspect_ratio < 2.0 and len(obb_extent[obb_extent > max_dim * 0.5]) >= 2
            is_flat = min_dim < max_dim * 0.3

            cluster_info = {
                'cluster_id': cluster_id,
                'point_count': len(cluster_pcd.points),

                # 位置信息 (相机坐标系，单位：米)
                'camera_center_m': obb_center,
                'camera_center_mm': obb_center * 1000,  # 转换为mm显示

                # 尺寸信息
                'aabb_extent_m': aabb_extent,
                'aabb_extent_mm': aabb_extent * 1000,
                'obb_extent_m': obb_extent,
                'obb_extent_mm': obb_extent * 1000,

                # 体积和密度
                'aabb_volume_m3': aabb_volume,
                'obb_volume_m3': obb_volume,
                'point_density_per_m3': point_density,

                # 形状特征
                'max_dimension_m': max_dim,
                'min_dimension_m': min_dim,
                'aspect_ratio': aspect_ratio,
                'is_cube_like': is_cube_like,
                'is_flat_object': is_flat,

                # 颜色信息
                'color_info': color_info
            }

            # 详细输出
            print(f"   ✅ 簇 {cluster_id} 详细信息:")
            print(f"      📍 中心坐标 (mm): X={obb_center[0]*1000:.1f}, Y={obb_center[1]*1000:.1f}, Z={obb_center[2]*1000:.1f}")
            print(f"      📏 AABB尺寸 (mm): {aabb_extent[0]*1000:.1f} x {aabb_extent[1]*1000:.1f} x {aabb_extent[2]*1000:.1f}")
            print(f"      📐 OBB尺寸 (mm):  {obb_extent[0]*1000:.1f} x {obb_extent[1]*1000:.1f} x {obb_extent[2]*1000:.1f}")
            print(f"      🔢 点数: {len(cluster_pcd.points)}")
            print(f"      📦 体积 (mm³): AABB={aabb_volume*1e9:.1f}, OBB={obb_volume*1e9:.1f}")
            print(f"      📊 点密度: {point_density:.0f} 点/m³")
            print(f"      📏 长宽比: {aspect_ratio:.2f}")
            print(f"      🔷 形状: {'立方体状' if is_cube_like else '扁平状' if is_flat else '不规则'}")

            if color_info:
                print(f"      🎨 颜色: 亮度={color_info['avg_brightness']:.2f}, 饱和度={color_info['avg_saturation']:.2f}")
                print(f"      ⚪ 白色物体: {'是' if color_info['is_white_object'] else '否'}")
                rgb = color_info['dominant_color_rgb']
                print(f"      🌈 主色调 RGB: ({rgb[0]:.2f}, {rgb[1]:.2f}, {rgb[2]:.2f})")

            return cluster_info

        except Exception as e:
            print(f"❌ 簇 {cluster_id} 分析失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def detect_and_analyze_objects(self, save_debug=True):
        """完整的物体检测和分析流程"""
        print("\n🔍 开始物体检测和分析...")
        print("=" * 60)

        if save_debug:
            print("💾 调试模式：将保存中间处理步骤的点云文件到 debug_pointclouds/ 目录")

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
                print("💡 建议：检查 debug_pointclouds/ 目录中的点云文件来分析问题")
                return None

            # 移除桌面平面
            object_pcd = self.remove_table_plane(processed_pcd, save_debug)

            # 第三步：物体聚类
            clusters = self.cluster_objects(object_pcd, save_debug)

            if not clusters:
                print("❌ 未检测到物体簇")
                print("💡 建议：")
                print("   1. 检查 debug_pointclouds/ 目录中的点云文件")
                print("   2. 可能需要调整聚类参数 (eps, min_points)")
                print("   3. 确保物体在合适的深度范围内")
                return None

            # 第四步：分析每个簇
            all_clusters_info = []

            for i, cluster in enumerate(clusters):
                cluster_info = self.analyze_cluster(cluster, i+1)
                if cluster_info:
                    all_clusters_info.append(cluster_info)

            # 显示结果
            self.display_detection_results(all_clusters_info)

            if save_debug:
                print(f"\n💾 调试文件已保存到: {os.path.join(os.getcwd(), 'debug_pointclouds')}")
                print("   可以使用CloudCompare、MeshLab或Open3D查看这些PLY文件")

            return all_clusters_info

        except Exception as e:
            print(f"❌ 检测流程失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def display_detection_results(self, all_clusters_info):
        """显示详细的检测结果"""
        print(f"\n📊 检测结果汇总:")
        print("=" * 100)
        print(f"检测到 {len(all_clusters_info)} 个物体簇")

        if not all_clusters_info:
            print("❌ 未检测到任何物体")
            return

        print(f"\n📋 所有物体簇详细信息:")
        print("-" * 100)

        for i, cluster in enumerate(all_clusters_info):
            print(f"\n🔸 簇 {cluster['cluster_id']} ({'第 ' + str(i+1) + ' 个物体' if len(all_clusters_info) > 1 else '检测到的物体'}):")
            print(f"   🔢 点数量: {cluster['point_count']}")

            # 位置信息
            center_mm = cluster['camera_center_mm']
            print(f"   📍 相机坐标 (mm): X={center_mm[0]:7.1f}, Y={center_mm[1]:7.1f}, Z={center_mm[2]:7.1f}")

            # 尺寸信息
            aabb_mm = cluster['aabb_extent_mm']
            obb_mm = cluster['obb_extent_mm']
            print(f"   📏 AABB尺寸 (mm): {aabb_mm[0]:.1f} x {aabb_mm[1]:.1f} x {aabb_mm[2]:.1f}")
            print(f"   📐 OBB尺寸 (mm):  {obb_mm[0]:.1f} x {obb_mm[1]:.1f} x {obb_mm[2]:.1f}")

            # 体积和密度
            aabb_vol = cluster['aabb_volume_m3'] * 1e9  # 转换为mm³
            obb_vol = cluster['obb_volume_m3'] * 1e9
            print(f"   📦 体积 (mm³): AABB={aabb_vol:.1f}, OBB={obb_vol:.1f}")
            print(f"   � 点密度: {cluster['point_density_per_m3']:.0f} 点/m³")

            # 形状特征
            print(f"   📏 长宽比: {cluster['aspect_ratio']:.2f}")
            shape_desc = "立方体状" if cluster['is_cube_like'] else "扁平状" if cluster['is_flat_object'] else "不规则"
            print(f"   🔷 形状特征: {shape_desc}")

            # 颜色信息
            if cluster['color_info']:
                color_info = cluster['color_info']
                print(f"   🎨 颜色分析:")
                print(f"      亮度: {color_info['avg_brightness']:.2f}")
                print(f"      饱和度: {color_info['avg_saturation']:.2f}")
                print(f"      白色物体: {'是' if color_info['is_white_object'] else '否'}")
                rgb = color_info['dominant_color_rgb']
                print(f"      主色调 RGB: ({rgb[0]:.2f}, {rgb[1]:.2f}, {rgb[2]:.2f})")

            # 物体评估
            print(f"   🎯 物体评估:")

            # 尺寸评估（假设目标是5cm立方体）
            target_size = 50  # mm
            avg_size = np.mean(obb_mm)
            size_error = abs(avg_size - target_size)
            size_match = "很好" if size_error < 10 else "较好" if size_error < 20 else "一般" if size_error < 30 else "较差"
            print(f"      尺寸匹配 (目标50mm): {size_match} (误差 {size_error:.1f}mm)")

            # 形状评估
            shape_match = "很好" if cluster['is_cube_like'] else "一般" if not cluster['is_flat_object'] else "较差"
            print(f"      形状匹配: {shape_match}")

            # 颜色评估
            if cluster['color_info']:
                color_match = "很好" if cluster['color_info']['is_white_object'] else "一般"
                print(f"      颜色匹配 (目标白色): {color_match}")

            # 综合评分
            score = 0
            if size_error < 10: score += 3
            elif size_error < 20: score += 2
            elif size_error < 30: score += 1

            if cluster['is_cube_like']: score += 2
            elif not cluster['is_flat_object']: score += 1

            if cluster['color_info'] and cluster['color_info']['is_white_object']: score += 2

            confidence = min(score / 7.0, 1.0)  # 最高7分，转换为0-1
            confidence_desc = "很高" if confidence > 0.8 else "较高" if confidence > 0.6 else "中等" if confidence > 0.4 else "较低"
            print(f"      目标匹配度: {confidence:.2f} ({confidence_desc})")

        # 推荐最佳目标
        if len(all_clusters_info) > 1:
            print(f"\n🎯 推荐分析:")
            print("-" * 50)

            best_cluster = None
            best_score = -1

            for cluster in all_clusters_info:
                # 重新计算评分
                obb_mm = cluster['obb_extent_mm']
                avg_size = np.mean(obb_mm)
                size_error = abs(avg_size - 50)

                score = 0
                if size_error < 10: score += 3
                elif size_error < 20: score += 2
                elif size_error < 30: score += 1

                if cluster['is_cube_like']: score += 2
                elif not cluster['is_flat_object']: score += 1

                if cluster['color_info'] and cluster['color_info']['is_white_object']: score += 2

                if score > best_score:
                    best_score = score
                    best_cluster = cluster

            if best_cluster:
                center_mm = best_cluster['camera_center_mm']
                print(f"🏆 推荐目标: 簇 {best_cluster['cluster_id']}")
                print(f"   � 位置 (mm): X={center_mm[0]:.1f}, Y={center_mm[1]:.1f}, Z={center_mm[2]:.1f}")
                print(f"   🎯 匹配度: {best_score/7:.2f}")

        print("=" * 100)

    def cleanup(self):
        """清理资源"""
        if self.camera_pipeline:
            try:
                self.camera_pipeline.stop()
                print("✅ 相机已关闭")
            except:
                pass

def main():
    """主函数"""
    print("🚀 启动点云聚类相机识别目标物体系统")
    print("=" * 70)

    detector = PointCloudObjectDetector()

    try:
        # 初始化相机
        if not detector.initialize_camera():
            print("❌ 相机初始化失败")
            return 1

        print("\n" + "="*70)
        print("系统就绪！")
        print("✅ 相机检测模式")
        print("="*70)

        print("\n📋 使用说明:")
        print("1. 将目标物体放置在相机前方20-70cm处")
        print("2. 确保物体在桌面上，背景相对干净")
        print("3. 系统将使用点云聚类分析检测物体")
        print("4. 输出每个物体簇在相机坐标系下的XYZ坐标和尺寸信息")
        print("5. 调试模式会保存中间处理步骤的点云文件到 debug_pointclouds/ 目录")

        while True:
            print("\n" + "-"*70)
            print("选项:")
            print("  回车 - 开始检测（带调试文件保存）")
            print("  'n' - 开始检测（不保存调试文件）")
            print("  'q' - 退出程序")

            user_input = input("请选择: ").strip()

            if user_input.lower() == 'q':
                break

            # 确定是否保存调试文件
            save_debug = user_input.lower() != 'n'

            if save_debug:
                print("🔧 调试模式：将保存中间处理步骤的点云文件")
            else:
                print("🚀 快速模式：不保存调试文件")

            # 执行检测流程
            results = detector.detect_and_analyze_objects(save_debug=save_debug)

            if results:
                print(f"\n🎉 检测完成！发现 {len(results)} 个物体簇")
            else:
                print(f"\n❌ 检测失败或未发现物体")
                if save_debug:
                    print("💡 请检查 debug_pointclouds/ 目录中的点云文件来分析问题")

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
        detector.cleanup()

if __name__ == "__main__":
    try:
        exit_code = main()
        sys.exit(exit_code)
    except KeyboardInterrupt:
        print("\n🛑 程序终止")
        sys.exit(1)
