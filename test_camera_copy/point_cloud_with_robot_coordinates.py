#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
相机点云识别与机械臂坐标转换系统
功能：基于点云识别物体并显示在机械臂坐标系中的坐标
使用最新的10点标定变换矩阵
"""

import sys
import os
import time
import numpy as np
from pyorbbecsdk import *
import open3d as o3d

print("🚀 正在初始化相机点云识别与机械臂坐标转换系统...")

class CameraRobotCoordinateSystem:
    def __init__(self):
        self.camera_pipeline = None
        self.camera_intrinsics = None
        
        # 检测参数配置（优化后）
        self.min_depth = 200      # 20cm
        self.max_depth = 700      # 70cm  
        self.target_size = 50     # 5cm方块
        self.size_tolerance = 25  # ±25mm误差（稍微放宽）
        
        # 点云处理参数
        self.voxel_size = 0.005   # 5mm下采样
        self.statistical_nb_neighbors = 20
        self.statistical_std_ratio = 2.0
        self.plane_distance_threshold = 0.02  # 20mm
        self.dbscan_eps = 0.025   # 25mm聚类半径
        self.dbscan_min_points = 25  # 最小点数
        
        # 🎯 最新的手眼变换矩阵 (基于calculate_my_calibration.py的10点标定结果)
        self.hand_eye_transform = np.array([
            [-0.187698, -0.848607,  0.494606,    -356.87],
            [-0.980178,  0.194332, -0.038549,      82.13],
            [-0.063405, -0.492037, -0.868262,    -128.07],
            [ 0.000000,  0.000000,  0.000000,       1.00]
        ])
        
        print("✅ 系统初始化完成")
        print("🎯 使用最新10点标定变换矩阵")
    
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
            except:
                # 使用默认内参
                self.camera_intrinsics = type('obj', (object,), {
                    'fx': 500.0, 'fy': 500.0, 
                    'ppx': 320.0, 'ppy': 240.0,
                    'width': 640, 'height': 480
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
            height, width = depth_image.shape
            
            # 创建像素坐标网格
            u, v = np.meshgrid(np.arange(width), np.arange(height))
            
            # 转换为相机坐标系
            z = depth_image.astype(np.float32) / 1000.0  # mm -> m
            valid_mask = (depth_image > 0) & (depth_image < 5000)
            z = np.where(valid_mask, z, np.nan)
            
            # 计算x,y坐标
            x = (u - self.camera_intrinsics.ppx) * z / self.camera_intrinsics.fx
            y = (v - self.camera_intrinsics.ppy) * z / self.camera_intrinsics.fy
            
            # 创建点云数据
            points = np.stack([x[valid_mask], y[valid_mask], z[valid_mask]], axis=-1)
            colors = color_image[valid_mask].astype(np.float32) / 255.0
            
            # 创建Open3D点云
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(points)
            pcd.colors = o3d.utility.Vector3dVector(colors)
            
            return pcd
            
        except Exception as e:
            print(f"❌ 点云转换失败: {e}")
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
            if len(cluster_pcd.points) < 30:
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
            is_target_candidate = (
                size_error <= self.size_tolerance and 
                max_dim < 200 and min_dim > 10 and 
                max_dim / min_dim < 4.0
            )
            
            # 计算置信度
            confidence = max(0, 1 - (size_error / self.size_tolerance)) if size_error <= self.size_tolerance else 0
            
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
                'size_error_mm': size_error
            }
            
            return cluster_info
            
        except Exception as e:
            print(f"❌ 簇分析失败: {e}")
            return None
    
    def detect_and_convert_coordinates(self):
        """完整的检测和坐标转换流程"""
        print("\n🔍 开始物体检测和坐标转换...")
        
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
            print(f"   🤖 机械臂坐标 (mm): X={cluster['robot_coords_mm'][0]:7.1f}, Y={cluster['robot_coords_mm'][1]:7.1f}, Z={cluster['robot_coords_mm'][2]:7.1f}")
            print(f"   像素坐标: ({cluster['pixel_coords'][0]}, {cluster['pixel_coords'][1]})")
            print(f"   包围盒尺寸 (mm): {cluster['extent_mm'][0]:.1f} x {cluster['extent_mm'][1]:.1f} x {cluster['extent_mm'][2]:.1f}")
            print(f"   平均尺寸 (mm): {cluster['avg_size_mm']:.1f} (目标: {self.target_size}mm)")
            print(f"   体积 (mm³): {cluster['volume_mm3']:.1f}")
            print(f"   尺寸误差 (mm): {cluster['size_error_mm']:.1f}")
            
            if cluster['is_target_candidate']:
                print(f"   ✅ 置信度: {cluster['confidence']:.2f}")
            else:
                print(f"   ❌ 不符合目标要求")
        
        # 高亮显示最佳目标
        if target_candidates:
            best_target = max(target_candidates, key=lambda x: x['confidence'])
            print(f"\n🎯 推荐目标 (簇 {best_target['cluster_id']}):")
            print("=" * 50)
            print(f"🤖 机械臂坐标 (mm): X={best_target['robot_coords_mm'][0]:7.1f}, Y={best_target['robot_coords_mm'][1]:7.1f}, Z={best_target['robot_coords_mm'][2]:7.1f}")
            print(f"📷 相机坐标 (mm):   X={best_target['camera_center_mm'][0]:7.1f}, Y={best_target['camera_center_mm'][1]:7.1f}, Z={best_target['camera_center_mm'][2]:7.1f}")
            print(f"🖼️  像素坐标:        ({best_target['pixel_coords'][0]}, {best_target['pixel_coords'][1]})")
            print(f"📏 平均尺寸 (mm):    {best_target['avg_size_mm']:.1f}")
            print(f"🎯 置信度:          {best_target['confidence']:.2f}")
            print("=" * 50)
            
            print(f"\n💡 验证建议:")
            print(f"   在相机软件中查看像素位置 ({best_target['pixel_coords'][0]}, {best_target['pixel_coords'][1]}) 是否对应目标物体")
            
        else:
            print(f"\n❌ 未找到符合条件的目标物体")
            print(f"建议:")
            print(f"  1. 检查物体尺寸是否接近 {self.target_size}mm")
            print(f"  2. 确保物体在 {self.min_depth}-{self.max_depth}mm 距离范围内")
            print(f"  3. 检查光照和背景条件")
        
        print(f"\n🔧 使用的变换矩阵 (基于10点标定):")
        print("   [-0.187698, -0.848607,  0.494606,    -356.87]")
        print("   [-0.980178,  0.194332, -0.038549,      82.13]")
        print("   [-0.063405, -0.492037, -0.868262,    -128.07]")
        print("   [ 0.000000,  0.000000,  0.000000,       1.00]")
    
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
    print("🚀 启动相机点云识别与机械臂坐标转换系统")
    print("=" * 60)
    
    system = CameraRobotCoordinateSystem()
    
    try:
        # 初始化相机
        if not system.initialize_camera():
            print("❌ 相机初始化失败")
            return 1
        
        print("\n" + "="*60)
        print("系统就绪！")
        print("功能：点云物体识别 + 机械臂坐标转换")
        print("使用最新10点标定变换矩阵")
        print("="*60)
        
        print("\n📋 使用说明:")
        print("1. 将目标物体(推荐5cm立方体)放置在相机前方20-70cm处")
        print("2. 确保物体在桌面上，背景相对干净")
        print("3. 系统将自动检测物体并显示机械臂坐标系中的位置")
        print("4. 所有坐标单位为毫米(mm)")
        
        while True:
            print("\n" + "-"*60)
            user_input = input("按回车开始检测，输入'q'退出: ").strip()
            
            if user_input.lower() == 'q':
                break
            
            # 执行检测和坐标转换
            result = system.detect_and_convert_coordinates()
            
            if result and result['best_target']:
                best = result['best_target']
                print(f"\n🎉 检测成功！推荐使用以下机械臂坐标:")
                print(f"🤖 X = {best['robot_coords_mm'][0]:7.1f} mm")
                print(f"🤖 Y = {best['robot_coords_mm'][1]:7.1f} mm") 
                print(f"🤖 Z = {best['robot_coords_mm'][2]:7.1f} mm")
                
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
        system.cleanup()

if __name__ == "__main__":
    try:
        exit_code = main()
        sys.exit(exit_code)
    except KeyboardInterrupt:
        print("\n🛑 程序终止")
        sys.exit(1)