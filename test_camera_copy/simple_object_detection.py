#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
简化的点云物体检测系统
基于颜色过滤去除桌面，然后找最近点集
流程：获取点云 → 预处理 → 颜色过滤去除桌面 → 找最近点集 → 计算目标坐标
"""

import sys
import os
import time
import numpy as np
from pyorbbecsdk import *
import open3d as o3d

print("🚀 正在初始化简化的点云物体检测系统...")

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

            # 保存原始点云
            if save_debug:
                self.save_point_cloud_ply(pcd, "01_original_pointcloud.ply")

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

            if save_debug:
                self.save_point_cloud_ply(filtered_pcd, "02_depth_filtered.ply")

            # 统计滤波去噪
            cleaned_pcd, _ = filtered_pcd.remove_statistical_outlier(
                nb_neighbors=self.statistical_nb_neighbors,
                std_ratio=self.statistical_std_ratio
            )
            print(f"✅ 统计滤波后点数: {len(cleaned_pcd.points)}")

            if save_debug:
                self.save_point_cloud_ply(cleaned_pcd, "03_denoised.ply")

            # 下采样
            downsampled_pcd = cleaned_pcd.voxel_down_sample(voxel_size=self.voxel_size)
            print(f"✅ 下采样后点数: {len(downsampled_pcd.points)}")

            if save_debug:
                self.save_point_cloud_ply(downsampled_pcd, "04_downsampled.ply")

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
            # 根据您的数据：Y范围约200mm(-20到179.5)，桌面在150mm左右
            # 需要移除的大约是从150到179.5，约30mm，占总范围的15%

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

            # 保存调试文件
            if save_debug:
                # 保存移除的桌面点云
                if table_count > 0:
                    table_pcd = pcd.select_by_index(np.where(table_mask)[0])
                    self.save_point_cloud_ply(table_pcd, "05_removed_table_y_range.ply")

                # 保存保留的物体点云
                object_pcd = pcd.select_by_index(np.where(object_mask)[0])
                self.save_point_cloud_ply(object_pcd, "06_objects_after_table_removal.ply")
            else:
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

            # 保存目标点集用于调试
            if save_debug:
                target_pcd = o3d.geometry.PointCloud()
                target_pcd.points = o3d.utility.Vector3dVector(target_points)

                # 给目标点集着色（红色）
                target_colors = np.tile([1.0, 0.0, 0.0], (len(target_points), 1))
                target_pcd.colors = o3d.utility.Vector3dVector(target_colors)

                self.save_point_cloud_ply(target_pcd, "07_target_point_cluster.ply")

                # 创建目标坐标标记点
                marker_pcd = o3d.geometry.PointCloud()
                marker_pcd.points = o3d.utility.Vector3dVector([target_coords])
                marker_colors = np.array([[0.0, 1.0, 0.0]])  # 绿色标记
                marker_pcd.colors = o3d.utility.Vector3dVector(marker_colors)
                self.save_point_cloud_ply(marker_pcd, "08_target_coordinate.ply")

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

    def detect_target_object(self, save_debug=True):
        """完整的目标物体检测流程"""
        print("\n🔍 开始目标物体检测...")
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
                return None

            # 第三步：基于Y坐标范围智能去除桌面
            object_pcd = self.remove_table_by_y_range(processed_pcd, table_ratio=0.15, save_debug=save_debug)

            # 第四步：找最近点集并计算目标坐标
            target_result = self.find_nearest_point_cluster(object_pcd, save_debug)

            if target_result is None:
                print("❌ 未找到有效的目标点集")
                return None

            # 显示结果
            self.display_target_result(target_result)

            if save_debug:
                print(f"\n💾 调试文件已保存到: {os.path.join(os.getcwd(), 'debug_pointclouds')}")
                print("   可以使用CloudCompare、MeshLab或Open3D查看这些PLY文件")

            return target_result

        except Exception as e:
            print(f"❌ 检测流程失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def display_target_result(self, target_result):
        """显示目标检测结果"""
        print(f"\n🎯 目标检测结果:")
        print("=" * 50)

        coords_mm = target_result['target_coordinates_mm']
        print(f"📍 目标坐标 (相机坐标系):")
        print(f"   X = {coords_mm[0]:7.1f} mm")
        print(f"   Y = {coords_mm[1]:7.1f} mm")
        print(f"   Z = {coords_mm[2]:7.1f} mm (最近距离)")

        print(f"\n📊 检测统计:")
        print(f"   目标点集点数: {target_result['point_count']}")
        print(f"   Z轴搜索阈值: {target_result['z_threshold_used_mm']} mm")

        print(f"\n💡 说明:")
        print(f"   - X, Y坐标是目标点集的平均位置")
        print(f"   - Z坐标是目标点集中最近的点")
        print(f"   - 坐标系：相机为原点，Z轴向前，Y轴向下")
        print(f"   - 单位：毫米(mm)")

        print("=" * 50)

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
    print("🚀 启动简化的点云物体检测系统")
    print("=" * 70)

    detector = SimpleObjectDetector()

    try:
        # 初始化相机
        if not detector.initialize_camera():
            print("❌ 相机初始化失败")
            return 1

        print("\n" + "="*70)
        print("系统就绪！")
        print("✅ 基于颜色过滤的目标检测模式")
        print("="*70)

        print("\n📋 使用说明:")
        print("1. 将目标物体放置在相机前方20-70cm处")
        print("2. 系统将智能移除底部15%范围的点云（桌面）")
        print("3. 在剩余点云中找到最近的物体点集")
        print("4. 输出目标坐标：[平均X, 平均Y, 最小Z]")
        print("5. 坐标单位：毫米(mm)，相机坐标系")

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
            result = detector.detect_target_object(save_debug=save_debug)

            if result:
                print(f"\n🎉 检测成功！")
                coords_mm = result['target_coordinates_mm']
                print(f"🎯 目标坐标: X={coords_mm[0]:.1f}mm, Y={coords_mm[1]:.1f}mm, Z={coords_mm[2]:.1f}mm")
            else:
                print(f"\n❌ 检测失败")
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
