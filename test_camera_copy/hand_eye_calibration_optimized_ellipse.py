#!/usr/bin/env python3
"""
优化版基于OpenCV的手眼标定程序 (Eye-in-Hand) - 椭圆检测优化版
专门针对小角度拍摄导致的椭圆形状进行优化
使用轮廓检测替代HoughCircles来处理透视变形
"""

import cv2
import numpy as np
import os
import re
from typing import List, Tuple, Optional
import shutil
import time

def cv_imread_unicode(filepath):
    """
    解决OpenCV无法读取包含中文路径的图像问题
    """
    try:
        # 使用numpy读取图像数据
        with open(filepath, 'rb') as f:
            data = f.read()
        
        # 将数据转换为numpy数组
        data = np.frombuffer(data, dtype=np.uint8)
        
        # 使用cv2.imdecode解码图像
        image = cv2.imdecode(data, cv2.IMREAD_COLOR)
        return image
    except Exception as e:
        print(f"读取图像失败: {filepath}, 错误: {e}")
        return None

class HandEyeCalibrationEllipseOptimized:
    def __init__(self, circle_pattern_size=(4, 5), board_width=418.0, board_height=340.0):
        """
        初始化椭圆优化版手眼标定 - Eye-in-Hand
        
        Args:
            circle_pattern_size: 圆形排列 (cols, rows) - 非对称网格
            board_width: 标定板宽度 (mm) - 418mm
            board_height: 标定板高度 (mm) - 340mm
        """
        self.circle_pattern_size = circle_pattern_size  # 4x5 非对称排列 = 20个圆
        self.board_width = board_width
        self.board_height = board_height
        self.circle_diameter = 38.0  # 每个圆点直径38mm
        
        # OpenCV标定通常使用米作为单位，转换为米
        self.board_width_m = board_width / 1000.0  # 转换为米
        self.board_height_m = board_height / 1000.0  # 转换为米
        
        # 为非对称网格准备世界坐标点
        self.object_points = self._generate_asymmetric_circle_points()
        
        # 设置输出文件夹 - 使用绝对路径
        current_dir = os.path.dirname(os.path.abspath(__file__))
        self.output_dir = os.path.join(current_dir, "biaoding_ellipse_optimized")
        self._setup_output_directory()
        
        # 统计变量
        self.total_images = 0
        self.successful_detections = 0
        self.failed_detections = 0
        
    def _generate_asymmetric_circle_points(self):
        """
        生成非对称圆形标定板的世界坐标点
        排列: 4-3-4-3-4 (每行交替偏移)
        """
        points = []
        
        # 计算基本间距 (单位：米，供OpenCV使用)
        col_spacing = self.board_width_m / 3   # 0.418m / 3 = 0.139m
        row_spacing = self.board_height_m / 4  # 0.340m / 4 = 0.085m
        
        row = 0
        # 第1行: 4个圆 (0, 1, 2, 3)
        for col in range(4):
            x = col * col_spacing
            y = row * row_spacing
            points.append([x, y, 0])
        row += 1
        
        # 第2行: 3个圆，偏移 (0.5, 1.5, 2.5)
        for col in range(3):
            x = (col + 0.5) * col_spacing
            y = row * row_spacing
            points.append([x, y, 0])
        row += 1
        
        # 第3行: 4个圆 (0, 1, 2, 3)
        for col in range(4):
            x = col * col_spacing
            y = row * row_spacing
            points.append([x, y, 0])
        row += 1
        
        # 第4行: 3个圆，偏移 (0.5, 1.5, 2.5)
        for col in range(3):
            x = (col + 0.5) * col_spacing
            y = row * row_spacing
            points.append([x, y, 0])
        row += 1
        
        # 第5行: 4个圆 (0, 1, 2, 3)
        for col in range(4):
            x = col * col_spacing
            y = row * row_spacing
            points.append([x, y, 0])
        
        points_array = np.array(points, dtype=np.float32)
        
        # 使用已标定的相机内参矩阵
        self.camera_matrix = np.array([
            [1027.17, 0, 960],
            [0, 1032.69, 540],
            [0, 0, 1]
        ], dtype=np.float32)
        
        # 根据说明书畸变<1.5%，估算畸变参数 (1280x720分辨率)
        self.dist_coeffs = np.array([
            -0.018,  # k1: 主要径向畸变系数 (负值=桶形畸变，针对720p调整)
            0.003,   # k2: 径向畸变二阶项 
            0.0,     # p1: 切向畸变 (相机制造精良，通常忽略)
            0.0,     # p2: 切向畸变 
            0.0      # k3: 径向畸变三阶项 (1.5%畸变下可忽略)
        ], dtype=np.float32)
        
        return points_array
    
    def _setup_output_directory(self):
        """设置输出目录，清理旧文件"""
        # 如果目录存在，删除并重新创建
        if os.path.exists(self.output_dir):
            shutil.rmtree(self.output_dir)
            print(f"已删除旧的输出目录: {self.output_dir}")
        
        # 创建新的输出目录
        os.makedirs(self.output_dir, exist_ok=True)
        print(f"创建输出目录: {self.output_dir}")
        
    def parse_pose_from_filename(self, filename: str) -> Optional[np.ndarray]:
        """
        从文件名中解析机械臂位姿
        
        Args:
            filename: 文件名，格式如 "[186.4, -11.9, -466.8, 93.7, 49.5, -70.2]_Color.png"
            
        Returns:
            位姿数组 [x, y, z, rx, ry, rz] 或 None
        """
        pattern = r'\[([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+)\]'
        match = re.search(pattern, filename)
        
        if match:
            pose = [float(x) for x in match.groups()]
            return np.array(pose)
        return None
    
    def pose_to_transformation_matrix(self, pose: np.ndarray) -> np.ndarray:
        """
        将位姿转换为4x4变换矩阵
        
        Args:
            pose: [x, y, z, rx, ry, rz] (位置单位mm，角度单位度)
            
        Returns:
            4x4变换矩阵
        """
        x, y, z, rx, ry, rz = pose
        
        # 转换为弧度
        rx_rad = np.radians(rx)
        ry_rad = np.radians(ry)
        rz_rad = np.radians(rz)
        
        # 计算旋转矩阵 (ZYX欧拉角)
        cos_rx, sin_rx = np.cos(rx_rad), np.sin(rx_rad)
        cos_ry, sin_ry = np.cos(ry_rad), np.sin(ry_rad)
        cos_rz, sin_rz = np.cos(rz_rad), np.sin(rz_rad)
        
        R_x = np.array([
            [1, 0, 0],
            [0, cos_rx, -sin_rx],
            [0, sin_rx, cos_rx]
        ])
        
        R_y = np.array([
            [cos_ry, 0, sin_ry],
            [0, 1, 0],
            [-sin_ry, 0, cos_ry]
        ])
        
        R_z = np.array([
            [cos_rz, -sin_rz, 0],
            [sin_rz, cos_rz, 0],
            [0, 0, 1]
        ])
        
        # 组合旋转矩阵
        R = R_z @ R_y @ R_x
        
        # 构造4x4变换矩阵 
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [x/1000.0, y/1000.0, z/1000.0]  # 位置单位：mm转换为米(供OpenCV使用)
        
        return T
    
    def detect_ellipse_centers(self, image_path: str) -> Tuple[bool, Optional[np.ndarray]]:
        """
        使用轮廓检测椭圆中心 - 专门优化小角度拍摄
        
        Args:
            image_path: 图像路径
            
        Returns:
            (是否找到, 椭圆中心坐标)
        """
        image = cv_imread_unicode(image_path)
        if image is None:
            print(f"无法加载图像: {image_path}")
            self.failed_detections += 1
            return False, None
            
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        
        # 椭圆检测算法
        print(f"  使用轮廓检测椭圆中心...")
        image_name = os.path.basename(image_path).replace('.png', '')
        centers = self._ellipse_contour_detection(gray, image, image_name)
        
        # 检查检测结果
        if centers is not None:
            ret = True
            if len(centers) == 20:
                print(f"  ✓ 完美检测，找到{len(centers)}个椭圆中心")
                self.successful_detections += 1
            elif 18 <= len(centers) <= 22:
                print(f"  ⚠ 检测到{len(centers)}个椭圆中心，在可接受范围内")
                self.successful_detections += 1
            else:
                print(f"  ✗ 检测到{len(centers)}个椭圆中心，数量不合适")
                ret = False
                self.failed_detections += 1
        else:
            ret = False
            self.failed_detections += 1
        
        if ret:
            # 亚像素精度优化
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            centers = cv2.cornerSubPix(gray, centers, (11, 11), (-1, -1), criteria)
            
            # 可视化检测结果
            vis_image = image.copy()
            cv2.drawChessboardCorners(vis_image, self.circle_pattern_size, centers, ret)
            
            # 标记每个椭圆中心
            for i, center in enumerate(centers):
                cv2.circle(vis_image, tuple(center[0].astype(int)), 5, (0, 255, 0), 2)
                cv2.putText(vis_image, str(i), tuple(center[0].astype(int)), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)
            
            vis_filename = f"{image_name}_ellipses_detected.png"
            vis_path = os.path.join(self.output_dir, vis_filename)
            cv2.imwrite(vis_path, vis_image)
            print(f"椭圆标定板检测成功: {image_path}")
            print(f"  检测到 {len(centers)} 个椭圆中心")
            print(f"  可视化结果保存至: {vis_path}")
            
            return True, centers
        else:
            print(f"未能检测到椭圆标定板: {image_path}")
            return False, None
    
    def _ellipse_contour_detection(self, gray_image, color_image, image_name="unknown"):
        """
        使用轮廓检测白色椭圆形状 - 针对小角度拍摄优化
        """
        try:
            print("  开始椭圆轮廓检测...")
            
            # 1. 多阈值白色区域提取
            white_masks = []
            
            # 不同的白色阈值，适应不同的光照条件
            thresholds = [200, 190, 180, 210, 170]
            for thresh in thresholds:
                _, mask = cv2.threshold(gray_image, thresh, 255, cv2.THRESH_BINARY)
                white_masks.append(mask)
            
            # 组合所有阈值的结果
            combined_mask = np.zeros_like(gray_image)
            for mask in white_masks:
                combined_mask = cv2.bitwise_or(combined_mask, mask)
            
            # 2. 形态学操作：清理噪声，连接断开的椭圆
            # 使用椭圆内核更适合椭圆形状
            ellipse_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
            combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_OPEN, ellipse_kernel)
            combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_CLOSE, ellipse_kernel)
            
            # 3. 寻找轮廓
            contours, _ = cv2.findContours(combined_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            print(f"  找到{len(contours)}个轮廓")
            
            # 4. 过滤轮廓并拟合椭圆
            ellipse_centers = []
            debug_image = color_image.copy()
            
            for i, contour in enumerate(contours):
                # 计算轮廓面积
                area = cv2.contourArea(contour)
                
                # 面积过滤：椭圆应该有一定的面积
                if area < 100 or area > 8000:  # 调整面积范围以适应不同距离
                    continue
                
                # 需要至少5个点来拟合椭圆
                if len(contour) < 5:
                    continue
                
                try:
                    # 拟合椭圆
                    ellipse = cv2.fitEllipse(contour)
                    center, axes, angle = ellipse
                    
                    # 椭圆参数过滤
                    major_axis = max(axes)
                    minor_axis = min(axes)
                    aspect_ratio = major_axis / minor_axis
                    
                    # 椭圆长短轴比例应该合理（透视变形导致的椭圆）
                    if aspect_ratio > 5.0:  # 过于扁的椭圆可能是噪声
                        continue
                    
                    # 椭圆大小应该合理
                    if major_axis < 15 or major_axis > 200:  # 调整大小范围
                        continue
                    if minor_axis < 8 or minor_axis > 150:
                        continue
                    
                    # 检查轮廓的凸性（椭圆应该是凸的）
                    hull = cv2.convexHull(contour)
                    hull_area = cv2.contourArea(hull)
                    if hull_area > 0:
                        solidity = area / hull_area
                        if solidity < 0.7:  # 椭圆应该相对饱满
                            continue
                    
                    # 检查椭圆中心区域的平均亮度
                    cx, cy = int(center[0]), int(center[1])
                    if 0 <= cx < gray_image.shape[1] and 0 <= cy < gray_image.shape[0]:
                        # 在椭圆中心周围采样
                        sample_radius = int(min(minor_axis, major_axis) // 4)
                        y1 = max(0, cy - sample_radius)
                        y2 = min(gray_image.shape[0], cy + sample_radius)
                        x1 = max(0, cx - sample_radius)
                        x2 = min(gray_image.shape[1], cx + sample_radius)
                        
                        center_region = gray_image[y1:y2, x1:x2]
                        if center_region.size > 0:
                            avg_brightness = center_region.mean()
                            # 只保留亮度高的区域（白色椭圆）
                            if avg_brightness < 160:  # 放宽白色阈值
                                continue
                    
                    # 通过所有过滤条件，添加到结果
                    ellipse_centers.append([center[0], center[1]])
                    
                    # 在调试图像上绘制椭圆
                    cv2.ellipse(debug_image, ellipse, (0, 255, 0), 2)
                    cv2.circle(debug_image, (int(center[0]), int(center[1])), 3, (0, 0, 255), -1)
                    cv2.putText(debug_image, str(len(ellipse_centers)-1), 
                               (int(center[0])-10, int(center[1])-10), 
                               cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)
                    
                except Exception as e:
                    continue
            
            print(f"  过滤后得到{len(ellipse_centers)}个有效椭圆")
            
            # 保存调试图像
            debug_path = os.path.join(self.output_dir, f"debug_ellipses_{image_name}.png")
            cv2.imwrite(debug_path, debug_image)
            
            # 保存白色掩码图像
            mask_path = os.path.join(self.output_dir, f"white_mask_{image_name}.png")
            cv2.imwrite(mask_path, combined_mask)
            
            print(f"  椭圆检测结果保存: {debug_path}")
            print(f"  白色掩码保存: {mask_path}")
            
            # 检查数量是否合适
            if 18 <= len(ellipse_centers) <= 22:
                # 如果数量超过20，选择最佳的20个
                if len(ellipse_centers) > 20:
                    # 根据椭圆大小和位置选择最佳的20个
                    ellipse_centers = self._select_best_ellipses(ellipse_centers, contours, 20)
                    print(f"  筛选最佳椭圆后: {len(ellipse_centers)}个")
                
                # 排序椭圆中心
                try:
                    sorted_centers = self._sort_ellipse_centers(ellipse_centers)
                    
                    # 转换为OpenCV标定所需的格式
                    centers = np.array(sorted_centers, dtype=np.float32)
                    centers = centers.reshape(-1, 1, 2)  # OpenCV需要的格式: (n, 1, 2)
                    
                    return centers
                except Exception as e:
                    print(f"  椭圆排序失败: {e}")
                    return None
            else:
                print(f"  椭圆数量不合适，期望18-22个，实际{len(ellipse_centers)}个")
                return None
            
        except Exception as e:
            print(f"  椭圆轮廓检测失败: {e}")
            return None
    
    def _select_best_ellipses(self, centers, contours, target_count):
        """
        从候选椭圆中选择最佳的目标数量个椭圆
        """
        if len(centers) <= target_count:
            return centers
            
        # 简单策略：按照面积选择最大的椭圆
        center_areas = []
        for center in centers:
            # 找到最近的轮廓
            min_dist = float('inf')
            best_contour = None
            for contour in contours:
                if len(contour) >= 5:
                    try:
                        ellipse = cv2.fitEllipse(contour)
                        ellipse_center = ellipse[0]
                        dist = ((ellipse_center[0] - center[0])**2 + (ellipse_center[1] - center[1])**2)**0.5
                        if dist < min_dist:
                            min_dist = dist
                            best_contour = contour
                    except:
                        continue
            
            if best_contour is not None:
                area = cv2.contourArea(best_contour)
                center_areas.append((center, area))
        
        # 按面积排序，选择最大的
        center_areas.sort(key=lambda x: x[1], reverse=True)
        return [center for center, _ in center_areas[:target_count]]
    
    def _sort_ellipse_centers(self, centers):
        """
        按照非对称网格模式排序椭圆中心
        排列: 4-3-4-3-4 (从上到下，从左到右)
        """
        # 按Y坐标分组(行)
        centers_sorted_y = sorted(centers, key=lambda c: c[1])
        
        # 确定行分组
        rows = []
        current_row = [centers_sorted_y[0]]
        
        for center in centers_sorted_y[1:]:
            # 如果Y坐标差异较小，认为是同一行
            if abs(center[1] - current_row[-1][1]) < 40:  # 增大阈值以适应椭圆
                current_row.append(center)
            else:
                rows.append(current_row)
                current_row = [center]
        rows.append(current_row)
        
        print(f"  检测到{len(rows)}行椭圆，每行数量: {[len(row) for row in rows]}")
        
        # 对每行按X坐标排序
        sorted_centers = []
        for row in rows:
            row_sorted = sorted(row, key=lambda c: c[0])
            sorted_centers.extend(row_sorted)
        
        return sorted_centers
    
    def calculate_board_pose(self, corners: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        计算标定板在相机坐标系中的位姿
        
        Args:
            corners: 检测到的角点
            
        Returns:
            (旋转向量, 平移向量)
        """
        # 确保object_points数量与corners匹配
        n_corners = len(corners)
        if n_corners != len(self.object_points):
            print(f"  警告: 检测到{n_corners}个点，但标定板定义了{len(self.object_points)}个点")
            if n_corners < len(self.object_points):
                # 使用前n个object_points
                object_points_used = self.object_points[:n_corners]
                print(f"  使用前{n_corners}个标定点进行PnP求解")
            else:
                # corners太多，这不应该发生，但防御性编程
                corners = corners[:len(self.object_points)]
                object_points_used = self.object_points
                print(f"  截取前{len(self.object_points)}个检测点")
        else:
            object_points_used = self.object_points
        
        success, rvec, tvec = cv2.solvePnP(
            object_points_used, corners, self.camera_matrix, self.dist_coeffs
        )
        
        if not success:
            raise ValueError("PnP求解失败")
            
        return rvec, tvec
    
    def calibrate_hand_eye_ellipse_optimized(self, image_folder: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        执行椭圆优化版手眼标定 (Eye-in-Hand)
        
        Args:
            image_folder: 标定图像文件夹路径
            
        Returns:
            (旋转矩阵, 平移向量, 变换矩阵) - 相机到机械臂末端执行器的变换
        """
        print("="*60)
        print("椭圆优化版手眼标定 - 专门处理小角度拍摄")
        print("="*60)
        
        # 查找所有标定图像
        print(f"搜索标定图像文件夹: {image_folder}")
        
        if not os.path.exists(image_folder):
            raise ValueError(f"图像文件夹不存在: {image_folder}")
        
        # 列出文件夹中的所有文件进行调试
        all_files = os.listdir(image_folder)
        print(f"文件夹中的所有文件: {all_files}")
        
        image_files = []
        for filename in all_files:
            if filename.endswith(('.png', '.jpg', '.jpeg')) and '[' in filename:
                full_path = os.path.join(image_folder, filename)
                if os.path.exists(full_path):
                    image_files.append(filename)
                    print(f"  ✓ 找到图像: {filename}")
                else:
                    print(f"  ✗ 文件不存在: {filename}")
        
        self.total_images = len(image_files)
        print(f"\n总共找到{self.total_images}张标定图像")
        
        if self.total_images < 3:
            raise ValueError(f"需要至少3张标定图像，当前只有{self.total_images}张")
        
        # 收集所有有效数据
        valid_data = []
        
        print("\n" + "="*50)
        print("第一阶段：使用椭圆检测处理所有图片")
        print("="*50)
        
        # 第一步：收集所有有效的标定数据
        for i, filename in enumerate(image_files):
            image_path = os.path.join(image_folder, filename)
            print(f"\n处理图片 {i+1}/{self.total_images}: {filename}")
            
            # 解析机械臂位姿
            pose = self.parse_pose_from_filename(filename)
            if pose is None:
                print(f"无法解析位姿: {filename}")
                continue
            
            # 检测椭圆标定板
            ret, centers = self.detect_ellipse_centers(image_path)
            if not ret:
                continue
            
            try:
                # 计算标定板在相机坐标系中的位姿
                rvec, tvec = self.calculate_board_pose(centers)
                
                # 转换机械臂位姿为变换矩阵
                T_gripper_abs = self.pose_to_transformation_matrix(pose)
                
                # 保存有效数据
                valid_data.append({
                    'filename': filename,
                    'pose': pose,
                    'T_gripper_abs': T_gripper_abs,
                    'rvec': rvec,
                    'tvec': tvec
                })
                
                print(f"  ✓ 处理成功")
                print(f"    机械臂位姿: {pose}")
                print(f"    标定板在相机中的位置: {tvec.flatten()}")
                
            except Exception as e:
                print(f"  ✗ 处理失败: {e}")
                continue
        
        if len(valid_data) < 3:
            raise ValueError(f"有效数据不足，需要至少3组，当前只有{len(valid_data)}组")
        
        print("\n" + "="*50)
        print("第二阶段：计算手眼标定")
        print("="*50)
        
        print(f"\n🔧 开始计算相对变换矩阵，使用{len(valid_data)}组有效数据...")
        print(f"成功检测: {self.successful_detections}/{self.total_images}")
        print(f"检测失败: {self.failed_detections}/{self.total_images}")
        
        # 使用第一个位姿作为参考，计算相对变换
        reference_T = valid_data[0]['T_gripper_abs']
        reference_T_inv = np.linalg.inv(reference_T)
        
        print(f"参考位姿（第一个）: {valid_data[0]['filename']}")
        print(f"参考变换矩阵平移部分: {reference_T[:3, 3] * 1000}")  # 转换为mm显示
        
        # 存储相对变换矩阵 (Eye-in-Hand标定需要的格式)
        R_gripper2base = []  # 机械臂相对于参考位姿的旋转
        t_gripper2base = []  # 机械臂相对于参考位姿的平移
        R_target2cam = []    # 标定板在相机坐标系中的旋转
        t_target2cam = []    # 标定板在相机坐标系中的平移
        
        for i, data in enumerate(valid_data):
            # 计算相对于参考位姿的变换
            T_relative = reference_T_inv @ data['T_gripper_abs']
            
            R_relative = T_relative[:3, :3]
            t_relative = T_relative[:3, 3].reshape(3, 1)
            
            # 标定板在相机坐标系中的位姿
            R_target2cam_i, _ = cv2.Rodrigues(data['rvec'])
            
            # 添加到列表
            R_gripper2base.append(R_relative)
            t_gripper2base.append(t_relative)
            R_target2cam.append(R_target2cam_i)
            t_target2cam.append(data['tvec'])
            
            print(f"数据{i+1}: {data['filename']}")
            print(f"  相对平移: {t_relative.flatten() * 1000}")  # 转换为mm显示
        
        print(f"\n开始Eye-in-Hand手眼标定，使用{len(valid_data)}组相对变换数据...")
        
        # 执行椭圆优化版手眼标定
        R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
            R_gripper2base, t_gripper2base,
            R_target2cam, t_target2cam,
            method=cv2.CALIB_HAND_EYE_TSAI
        )
        
        # 将平移向量从米转换回毫米（实际应用中使用毫米）
        t_cam2gripper_mm = t_cam2gripper * 1000.0
        
        print("\n" + "="*50)
        print("🎉 椭圆优化版手眼标定完成！")
        print("="*50)
        
        # 设置numpy打印选项，不使用科学计数法
        np.set_printoptions(suppress=True, precision=6, floatmode='fixed')
        
        print(f"相机到机械臂末端执行器的旋转矩阵:")
        print(R_cam2gripper)
        print(f"相机到机械臂末端执行器的平移向量 (单位: mm):")
        print(t_cam2gripper_mm.flatten())
        
        # 计算完整的变换矩阵（使用毫米单位）
        T_cam2gripper = np.eye(4)
        T_cam2gripper[:3, :3] = R_cam2gripper
        T_cam2gripper[:3, 3] = t_cam2gripper_mm.flatten()
        
        print(f"相机到机械臂末端执行器的变换矩阵 (旋转+平移，平移单位: mm):")
        print(T_cam2gripper)
        
        print(f"\n📊 标定统计:")
        print(f"  总图片数: {self.total_images}")
        print(f"  成功检测: {self.successful_detections}")
        print(f"  检测失败: {self.failed_detections}")
        print(f"  用于标定: {len(valid_data)}")
        print(f"  成功率: {(self.successful_detections/self.total_images*100):.1f}%")
        
        print(f"\n📋 重要说明：")
        print(f"- 🎯 椭圆优化：专门处理小角度拍摄导致的椭圆形状")
        print(f"- ✅ 轮廓检测：替代HoughCircles，更好处理透视变形")
        print(f"- 🔧 多阈值：适应不同光照条件")
        print(f"- 📐 使用方法: robot_point = T_cam2gripper @ camera_point_homogeneous")
        
        return R_cam2gripper, t_cam2gripper_mm, T_cam2gripper

def main():
    """主函数"""
    print("="*60)
    print("椭圆优化版手眼标定程序 - 专门处理小角度拍摄")
    print("="*60)
    
    # 设置标定参数 - 非对称圆形标定板 (正确尺寸)
    calibrator = HandEyeCalibrationEllipseOptimized(
        circle_pattern_size=(4, 5),  # 4x5非对称排列=20个圆形
        board_width=418.0,          # 标定板宽度 (mm) - 修正为418mm
        board_height=340.0          # 标定板高度 (mm) - 修正为340mm
    )
    
    # 你的图像文件夹路径 - 自动检测Windows和WSL环境
    import platform
    if platform.system() == "Windows":
        # Windows环境
        image_folder = r"C:\Users\Administrator\Desktop\相机图片标定板"
    else:
        # WSL或Linux环境
        image_folder = "/mnt/c/Users/Administrator/Desktop/相机图片标定板"
    
    try:
        # 执行椭圆优化版手眼标定
        R_cam2gripper, t_cam2gripper, T_cam2gripper = calibrator.calibrate_hand_eye_ellipse_optimized(image_folder)
        
        # 保存结果到输出目录
        output_dir = calibrator.output_dir
        
        R_path = os.path.join(output_dir, 'hand_eye_calibration_R_ellipse_optimized.npy')
        t_path = os.path.join(output_dir, 'hand_eye_calibration_t_ellipse_optimized.npy')
        T_path = os.path.join(output_dir, 'hand_eye_calibration_T_ellipse_optimized.npy')
        
        np.save(R_path, R_cam2gripper)
        np.save(t_path, t_cam2gripper)
        np.save(T_path, T_cam2gripper)
        
        # 保存可读的文本格式
        result_txt_path = os.path.join(output_dir, 'hand_eye_calibration_result_ellipse_optimized.txt')
        
        # 设置numpy打印选项，保存时也使用固定小数格式
        with np.printoptions(suppress=True, precision=6, floatmode='fixed'):
            with open(result_txt_path, 'w', encoding='utf-8') as f:
                f.write("椭圆优化版手眼标定结果 (Eye-in-Hand)\n")
                f.write("="*60 + "\n\n")
                
                f.write("🎯 椭圆优化说明:\n")
                f.write("- 使用轮廓检测替代HoughCircles\n")
                f.write("- 专门处理小角度拍摄导致的椭圆形状\n")
                f.write("- 多阈值白色区域提取，适应不同光照\n")
                f.write("- 椭圆拟合和形状过滤，提高检测精度\n\n")
                
                f.write(f"📊 标定统计:\n")
                f.write(f"  总图片数: {calibrator.total_images}\n")
                f.write(f"  成功检测: {calibrator.successful_detections}\n")
                f.write(f"  检测失败: {calibrator.failed_detections}\n")
                f.write(f"  成功率: {(calibrator.successful_detections/calibrator.total_images*100):.1f}%\n\n")
                
                f.write("相机到机械臂末端执行器的旋转矩阵:\n")
                f.write(np.array2string(R_cam2gripper, separator=', ', max_line_width=100))
                f.write("\n\n")
                
                f.write("相机到机械臂末端执行器的平移向量 (单位: mm):\n")
                f.write(np.array2string(t_cam2gripper.flatten(), separator=', ', max_line_width=100))
                f.write("\n\n")
                
                f.write("相机到机械臂末端执行器的变换矩阵 (旋转+平移，平移单位: mm):\n")
                f.write(np.array2string(T_cam2gripper, separator=', ', max_line_width=100))
                f.write("\n\n")
                
                f.write("单位说明:\n")
                f.write("- 该变换矩阵将相机坐标系中的点(mm)转换为机械臂末端执行器坐标系中的点(mm)\n")
                f.write("- 平移向量单位为毫米(mm)\n")
                f.write("- Eye-in-Hand模式：相机安装在机械臂末端\n")
                f.write("- 使用方法: robot_point = T_cam2gripper @ camera_point_homogeneous\n\n")
                
                f.write(f"标定时间: {time.strftime('%Y-%m-%d %H:%M:%S')}\n\n")
                
                # 添加实用的变换矩阵Python代码格式
                f.write("\n" + "="*60 + "\n")
                f.write("Python代码中可直接使用的变换矩阵:\n\n")
                f.write("import numpy as np\n\n")
                f.write("# 椭圆优化版手眼标定变换矩阵 (相机坐标 -> 机械臂末端执行器坐标)\n")
                f.write("T_cam2gripper_ellipse_optimized = np.array([\n")
                for i in range(4):
                    f.write("    [")
                    for j in range(4):
                        f.write(f"{T_cam2gripper[i,j]:12.6f}")
                        if j < 3:
                            f.write(", ")
                    f.write("]")
                    if i < 3:
                        f.write(",")
                    f.write("\n")
                f.write("])\n")
        
        print(f"\n🎉 椭圆优化版手眼标定成功完成！")
        print(f"所有结果已保存到目录: {output_dir}")
        print(f"  - 旋转矩阵: {R_path}")
        print(f"  - 平移向量: {t_path}")
        print(f"  - 变换矩阵: {T_path}")
        print(f"  - 结果摘要: {result_txt_path}")
        
        # 显示关键改进
        print(f"\n🎯 椭圆优化关键改进:")
        print(f"  ✅ 轮廓检测：处理透视变形的椭圆形状")
        print(f"  ✅ 多阈值：适应不同光照条件")
        print(f"  ✅ 形状过滤：准确识别白色椭圆")
        print(f"  ✅ 椭圆拟合：精确定位椭圆中心")
        
    except Exception as e:
        print(f"标定失败: {e}")
        import traceback
        traceback.print_exc()

if __name__ == "__main__":
    main()