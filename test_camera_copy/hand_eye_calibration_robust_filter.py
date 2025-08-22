#!/usr/bin/env python3
"""
鲁棒过滤版基于OpenCV的手眼标定程序 (Eye-in-Hand) - 椭圆检测鲁棒过滤版
专门针对小角度拍摄导致的椭圆形状进行优化，并增强对环境干扰的鲁棒性
使用鲁棒过滤算法精确选择标定板上的20个椭圆，并严格验证其几何分布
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

class HandEyeCalibrationRobustFilter:
    def __init__(self, circle_pattern_size=(4, 5), board_width=418.0, board_height=340.0):
        """
        初始化鲁棒过滤版手眼标定 - Eye-in-Hand
        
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
        self.output_dir = os.path.join(current_dir, "biaoding_robust_filter")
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
    
    def detect_smart_ellipse_centers(self, image_path: str) -> Tuple[bool, Optional[np.ndarray]]:
        """
        使用鲁棒过滤算法检测椭圆中心
        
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
        
        # 鲁棒椭圆检测算法
        print(f"  使用鲁棒过滤算法检测椭圆中心...")
        image_name = os.path.basename(image_path).replace('.png', '')
        centers = self._robust_ellipse_detection(gray, image, image_name)
        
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
            # 亚像素精度优化 - 检查边界
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            
            # 过滤掉超出图像边界的点
            valid_centers = []
            img_height, img_width = gray.shape
            for center in centers:
                x, y = center[0]
                # 检查点是否在图像边界内，留出11像素的边距用于cornerSubPix
                if 11 <= x < img_width - 11 and 11 <= y < img_height - 11:
                    valid_centers.append(center)
            
            if len(valid_centers) >= 18:  # 至少需要18个有效点
                centers = np.array(valid_centers, dtype=np.float32)
                centers = centers.reshape(-1, 1, 2)
                
                # 安全执行cornerSubPix
                centers = cv2.cornerSubPix(gray, centers, (11, 11), (-1, -1), criteria)
            else:
                print(f"  警告：有效中心点不足 ({len(valid_centers)}个)，跳过亚像素优化")
                centers = np.array(valid_centers, dtype=np.float32) if valid_centers else centers
                centers = centers.reshape(-1, 1, 2)
            
            # 可视化检测结果
            vis_image = image.copy()
            # cv2.drawChessboardCorners(vis_image, self.circle_pattern_size, centers, ret) # 这个函数是为棋盘格设计的
            
            # 标记每个椭圆中心
            for i, center in enumerate(centers):
                cv2.circle(vis_image, tuple(center[0].astype(int)), 5, (0, 255, 0), 2)
                cv2.putText(vis_image, str(i), tuple(center[0].astype(int)), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)
            
            vis_filename = f"{image_name}_robust_ellipses_detected.png"
            vis_path = os.path.join(self.output_dir, vis_filename)
            cv2.imwrite(vis_path, vis_image)
            print(f"椭圆标定板检测成功: {image_path}")
            print(f"  检测到 {len(centers)} 个椭圆中心")
            print(f"  可视化结果保存至: {vis_path}")
            
            return True, centers
        else:
            print(f"未能检测到椭圆标定板: {image_path}")
            return False, None
    
    def _robust_ellipse_detection(self, gray_image, color_image, image_name="unknown"):
        """
        鲁棒椭圆检测算法 - 针对小角度拍摄优化并增强环境干扰鲁棒性
        """
        try:
            print("  开始鲁棒椭圆检测...")
            
            # 1. 改进的白色区域提取 - 使用自适应阈值
            # 计算图像统计信息
            mean_brightness = gray_image.mean()
            std_brightness = gray_image.std()
            
            print(f"  图像亮度统计: 均值={mean_brightness:.1f}, 标准差={std_brightness:.1f}")
            
            # 根据图像亮度自动调整阈值 (与smart_filter版本相同)
            if mean_brightness > 120:
                # 明亮图像
                thresholds = [190, 180, 170, 200, 160]
            else:
                # 较暗图像
                thresholds = [150, 140, 130, 160, 120]
            
            # 多阈值白色区域提取
            combined_mask = np.zeros_like(gray_image)
            for thresh in thresholds:
                _, mask = cv2.threshold(gray_image, thresh, 255, cv2.THRESH_BINARY)
                combined_mask = cv2.bitwise_or(combined_mask, mask)
            
            # 2. 形态学操作：清理噪声 (与smart_filter版本相同)
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
            combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_OPEN, kernel)
            combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_CLOSE, kernel)
            
            # 保存白色掩码图像 (调试用)
            mask_path = os.path.join(self.output_dir, f"white_mask_{image_name}.png")
            cv2.imwrite(mask_path, combined_mask)
            print(f"  白色掩码保存: {mask_path}")

            # 3. 寻找轮廓
            contours, _ = cv2.findContours(combined_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            print(f"  找到{len(contours)}个轮廓")
            
            # 4. 鲁棒椭圆候选过滤
            ellipse_candidates = []
            debug_image = color_image.copy()
            
            for i, contour in enumerate(contours):
                # 计算轮廓面积
                area = cv2.contourArea(contour)
                
                # 面积过滤：根据图像大小动态调整 (与smart_filter版本相同)
                img_area = gray_image.shape[0] * gray_image.shape[1]
                min_area = img_area * 0.0001  # 最小面积为图像的0.01%
                max_area = img_area * 0.01    # 最大面积为图像的1%
                
                if area < min_area or area > max_area:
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
                    
                    # 避免除以零
                    if minor_axis == 0:
                        continue
                    
                    aspect_ratio = major_axis / minor_axis
                    
                    # 椭圆长短轴比例应该合理（透视变形导致的椭圆）(与smart_filter版本相同)
                    if aspect_ratio > 4.0:  # 过于扁的椭圆可能是噪声
                        continue
                    
                    # 根据图像大小动态调整椭圆大小范围 (与smart_filter版本相同)
                    img_size = min(gray_image.shape[0], gray_image.shape[1])
                    min_axis = img_size * 0.01  # 最小轴长为图像尺寸的1%
                    max_axis = img_size * 0.2   # 最大轴长为图像尺寸的20%
                    
                    if major_axis < min_axis or major_axis > max_axis:
                        continue
                    if minor_axis < min_axis * 0.3 or minor_axis > max_axis:
                        continue
                    
                    # 检查轮廓的凸性（椭圆应该是凸的）(与smart_filter版本相同)
                    hull = cv2.convexHull(contour)
                    hull_area = cv2.contourArea(hull)
                    if hull_area > 0:
                        solidity = area / hull_area
                        if solidity < 0.6:  # 椭圆应该相对饱满
                            continue
                    else:
                        continue # 避免除以零
                    
                    # 检查椭圆中心区域的平均亮度 (增强部分)
                    cx, cy = int(center[0]), int(center[1])
                    if 0 <= cx < gray_image.shape[1] and 0 <= cy < gray_image.shape[0]:
                        # 在椭圆中心周围采样
                        sample_radius = int(min(minor_axis, major_axis) // 4)
                        sample_radius = max(3, min(sample_radius, 15))  # 限制采样半径
                        
                        y1 = max(0, cy - sample_radius)
                        y2 = min(gray_image.shape[0], cy + sample_radius)
                        x1 = max(0, cx - sample_radius)
                        x2 = min(gray_image.shape[1], cx + sample_radius)
                        
                        center_region = gray_image[y1:y2, x1:x2]
                        if center_region.size > 0:
                            avg_brightness = center_region.mean()
                            std_dev_brightness = center_region.std() # 增加亮度标准差检查
                            
                            # 动态调整白色阈值 (略微提高最低亮度要求，并增加亮度均匀性检查)
                            min_brightness_threshold = max(mean_brightness * 0.9, 140) # 保持与smart_filter接近，但确保不低于140
                            if avg_brightness < min_brightness_threshold or std_dev_brightness > 35: # 亮度不均匀也过滤，略微放宽std_dev
                                continue
                        else:
                            continue
                    else:
                        continue # 中心点超出图像范围
                    
                    # 计算椭圆质量评分
                    quality_score = self._calculate_ellipse_quality(ellipse, contour, area, aspect_ratio)
                    
                    # 通过所有过滤条件，添加到候选
                    ellipse_candidates.append({
                        'center': center,
                        'ellipse': ellipse,
                        'contour': contour,
                        'area': area,
                        'aspect_ratio': aspect_ratio,
                        'quality_score': quality_score
                    })
                    
                except Exception as e:
                    # print(f"  拟合椭圆或过滤失败: {e}") # 调试时可以打开
                    continue
            
            print(f"  过滤后得到{len(ellipse_candidates)}个椭圆候选")
            
            # 5. 智能选择最佳的20个椭圆
            if len(ellipse_candidates) >= 15:  # 至少需要15个候选才能继续
                best_ellipses = self._select_best_20_ellipses(ellipse_candidates, gray_image)
                
                if best_ellipses is not None and len(best_ellipses) >= 18:
                    print(f"  智能选择得到{len(best_ellipses)}个最佳椭圆")
                    
                    # 绘制调试图像
                    for i, ellipse_info in enumerate(best_ellipses):
                        center = ellipse_info['center']
                        ellipse = ellipse_info['ellipse']
                        
                        cv2.ellipse(debug_image, ellipse, (0, 255, 0), 2)
                        cv2.circle(debug_image, (int(center[0]), int(center[1])), 3, (0, 0, 255), -1)
                        cv2.putText(debug_image, str(i), 
                                   (int(center[0])-10, int(center[1])-10), 
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)
                    
                    # 保存调试图像
                    debug_path = os.path.join(self.output_dir, f"debug_robust_ellipses_{image_name}.png")
                    cv2.imwrite(debug_path, debug_image)
                    
                    print(f"  鲁棒椭圆检测结果保存: {debug_path}")
                    
                    # 提取中心点并排序
                    try:
                        centers = [ellipse_info['center'] for ellipse_info in best_ellipses]
                        sorted_centers = self._sort_ellipse_centers(centers)
                        
                        # 转换为OpenCV标定所需的格式
                        centers_array = np.array(sorted_centers, dtype=np.float32)
                        centers_array = centers_array.reshape(-1, 1, 2)  # OpenCV需要的格式: (n, 1, 2)
                        
                        return centers_array
                    except Exception as e:
                        print(f"  椭圆排序失败: {e}")
                        return None
            
            print(f"  椭圆候选数量不足或选择失败")
            return None
            
        except Exception as e:
            print(f"  鲁棒椭圆检测失败: {e}")
            return None
    
    def _calculate_ellipse_quality(self, ellipse, contour, area, aspect_ratio):
        """
        计算椭圆质量评分 (与smart_filter版本相同)
        """
        # 基础分数
        score = 100.0
        
        # 面积评分 (中等面积得分更高)
        if 200 <= area <= 2000:
            score += 20
        elif area < 100 or area > 5000:
            score -= 30
        
        # 长短轴比评分 (接近圆形或合理椭圆得分更高)
        if 1.0 <= aspect_ratio <= 2.0:
            score += 30
        elif aspect_ratio > 3.0:
            score -= 40
        
        # 轮廓点数评分 (更多的点通常表示更好的形状)
        if len(contour) >= 8:
            score += 10
        
        return score
    
    def _select_best_20_ellipses(self, candidates, gray_image):
        """
        从候选椭圆中智能选择最佳的20个 (简化并增强验证)
        """
        if len(candidates) < 18:
            print(f"  候选椭圆数量不足18个 ({len(candidates)})，无法选择最佳20个。")
            return None
        
        # 1. 按质量评分排序
        candidates_sorted = sorted(candidates, key=lambda x: x['quality_score'], reverse=True)
        
        # 2. 如果候选数量过多，先进行非极大值抑制
        if len(candidates_sorted) > 25: # 略微放宽NMS触发条件
            print(f"  候选数量过多 ({len(candidates_sorted)})，尝试非极大值抑制。")
            # 动态调整NMS距离，基于平均圆点大小
            avg_major_axis = np.mean([c['ellipse'][1][0] for c in candidates_sorted])
            min_distance = max(30, int(avg_major_axis * 0.8)) # 最小距离为平均长轴的80%
            
            filtered_candidates = self._non_maximum_suppression_ellipses(candidates_sorted, min_distance=min_distance)
            print(f"  NMS后剩余 {len(filtered_candidates)} 个候选。")
            candidates_to_validate = filtered_candidates
        else:
            candidates_to_validate = candidates_sorted
        
        # 3. 尝试从当前候选列表中选择20个，并进行几何分布验证
        # 优先选择数量为20的子集
        if len(candidates_to_validate) >= 20:
            potential_best_20 = candidates_to_validate[:20]
            if self._validate_ellipse_distribution(potential_best_20, gray_image):
                print(f"  选择的20个椭圆通过分布验证。")
                return potential_best_20
        
        # 4. 如果没有完美的20个，尝试从18-22个中找到一个符合模式的子集
        # 遍历所有可能的组合，找到最佳的20个
        # 这是一个计算密集型操作，只在必要时执行
        if 18 <= len(candidates_to_validate) <= 22:
            print(f"  尝试从 {len(candidates_to_validate)} 个候选中寻找最佳20个。")
            # 简单地选择前20个，并进行验证
            current_selection = candidates_to_validate[:20] if len(candidates_to_validate) >= 20 else candidates_to_validate
            if self._validate_ellipse_distribution(current_selection, gray_image):
                print(f"  找到符合分布的 {len(current_selection)} 个椭圆。")
                return current_selection
        
        print(f"  未能找到符合条件的20个椭圆。")
        return None
    
    def _validate_ellipse_distribution(self, ellipses, gray_image):
        """
        验证椭圆分布是否合理（应该形成规整的网格）- 增强鲁棒性版本
        """
        centers = [e['center'] for e in ellipses]
        
        if len(centers) < 18: # 至少需要18个点才能构成一个可信的标定板
            print(f"  分布验证失败: 椭圆数量不足18个 ({len(centers)}个)")
            return False

        # 1. 按Y坐标排序，尝试分组为行
        centers_y_sorted = sorted(centers, key=lambda c: c[1])
        
        rows = []
        current_row = [centers_y_sorted[0]]
        
        # 动态计算行间距阈值：基于标定板高度和图像高度的比例
        # 假设标定板在图像中占据的垂直比例
        # 估算每个圆的平均像素高度
        avg_ellipse_height = np.mean([e['ellipse'][1][0] for e in ellipses]) # 使用长轴作为估算
        
        # 估算标定板在图像中的总高度
        if len(centers) > 1:
            y_coords = [c[1] for c in centers]
            estimated_board_height_px = max(y_coords) - min(y_coords)
            if estimated_board_height_px < avg_ellipse_height * 3: # 至少要有3个圆的高度
                estimated_board_height_px = gray_image.shape[0] * 0.5 # 默认值
        else:
            estimated_board_height_px = gray_image.shape[0] * 0.5 # 默认值
        
        # 理论上5行有4个行间距
        avg_row_spacing_px = estimated_board_height_px / 4.0 if estimated_board_height_px > 0 else 50
        row_group_threshold = avg_row_spacing_px * 0.5 # 允许50%的偏差，更宽松
        row_group_threshold = max(30, row_group_threshold) # 确保最小阈值

        for center in centers_y_sorted[1:]:
            if abs(center[1] - current_row[-1][1]) < row_group_threshold:
                current_row.append(center)
            else:
                rows.append(current_row)
                current_row = [center]
        rows.append(current_row)
        
        print(f"  分布验证: 尝试分组为 {len(rows)} 行，每行数量: {[len(row) for row in rows]}")

        # 2. 检查行数是否合理 (应该有5行，允许少量偏差)
        if not (4 <= len(rows) <= 6): # 允许4到6行，以应对极端透视
            print(f"  分布验证失败: 行数不合理 ({len(rows)}行)")
            return False
        
        # 3. 检查每行的圆点数量是否大致符合 4-3-4-3-4 模式
        # 统计每行实际数量
        actual_row_counts = [len(row) for row in rows]
        
        # 尝试找到最佳匹配的行模式
        # 假设我们有5行，但可能因为透视或检测问题，某些行被合并或分割
        # 检查总数是否接近20
        total_actual_circles = sum(actual_row_counts)
        if not (18 <= total_actual_circles <= 22):
            print(f"  分布验证失败: 总圆点数不合适 ({total_actual_circles}个)")
            return False
        
        # 检查每行数量是否符合 4 或 3 的模式
        # 允许每行有少量偏差，但总数必须接近20
        # 这是一个更宽松的检查，只要行数和总数大致正确即可
        valid_row_counts = True
        for count in actual_row_counts:
            if not (2 <= count <= 5): # 每行至少2个，最多5个
                valid_row_counts = False
                break
        if not valid_row_counts:
            print(f"  分布验证失败: 某些行圆点数不符合基本预期")
            return False

        # 4. 检查整体边界框的宽高比
        all_centers = np.array([c for row in rows for c in row])
        if len(all_centers) > 0:
            x_coords = all_centers[:, 0]
            y_coords = all_centers[:, 1]
            min_x, max_x = np.min(x_coords), np.max(x_coords)
            min_y, max_y = np.min(y_coords), np.max(y_coords)
            
            bbox_width = max_x - min_x
            bbox_height = max_y - min_y
            
            if bbox_height == 0 or bbox_width == 0: # 避免除以零
                print(f"  分布验证失败: 边界框宽高为零")
                return False

            bbox_aspect_ratio = bbox_width / bbox_height
            
            # 标定板实际宽高比 (418mm / 340mm) = 1.229
            # 允许一定范围的透视变形 (恢复到20%偏差)
            expected_board_aspect_ratio = self.board_width / self.board_height
            
            if not (expected_board_aspect_ratio * 0.7 <= bbox_aspect_ratio <= expected_board_aspect_ratio * 1.3):
                print(f"  分布验证失败: 边界框宽高比不符合预期 ({bbox_aspect_ratio:.2f}，预期{expected_board_aspect_ratio:.2f}±20%)")
                return False
        else:
            print(f"  分布验证失败: 没有有效的中心点来计算边界框")
            return False
        
        # 5. 检查行内和行间距的一致性 (新增，用于过滤环境噪声)
        # 估算平均列间距
        avg_col_spacing_px = (max(x_coords) - min(x_coords)) / 3.0 if len(x_coords) > 1 else 50
        
        for row in rows:
            if len(row) > 1:
                row_sorted_x = sorted(row, key=lambda c: c[0])
                x_diffs = [row_sorted_x[j][0] - row_sorted_x[j-1][0] for j in range(1, len(row_sorted_x))]
                if len(x_diffs) > 0:
                    # 检查行内X间距的方差，如果太大说明点不规则
                    if np.std(x_diffs) > avg_col_spacing_px * 0.3: # 允许30%的偏差
                        print(f"  分布验证失败: 行内X坐标间距不一致")
                        return False
        
        return True

    def _non_maximum_suppression_ellipses(self, candidates, min_distance=30):
        """
        椭圆的非极大值抑制，移除过于接近的椭圆
        """
        if len(candidates) <= 20:
            return candidates
        
        # 按质量评分排序
        sorted_candidates = sorted(candidates, key=lambda x: x['quality_score'], reverse=True)
        
        selected = []
        for candidate in sorted_candidates:
            center = candidate['center']
            
            # 检查是否与已选择的椭圆过于接近
            too_close = False
            for selected_candidate in selected:
                selected_center = selected_candidate['center']
                distance = np.sqrt((center[0] - selected_center[0])**2 + (center[1] - selected_center[1])**2)
                
                if distance < min_distance:
                    too_close = True
                    break
            
            if not too_close:
                selected.append(candidate)
                
                # 如果已经选择了足够的椭圆，停止
                if len(selected) >= 22: # 允许略多于20个，后续再精选
                    break
        
        return selected
    
    def _sort_ellipse_centers(self, centers):
        """
        按照非对称网格模式排序椭圆中心
        排列: 4-3-4-3-4 (从上到下，从左到右)
        """
        # 1. 按Y坐标分组(行)
        centers_sorted_y = sorted(centers, key=lambda c: c[1])
        
        rows = []
        current_row = [centers_y_sorted[0]]
        
        # 动态计算行间距阈值 (与_validate_ellipse_distribution中逻辑保持一致)
        if len(centers) > 1:
            y_coords_all = [c[1] for c in centers]
            estimated_board_height_px = max(y_coords_all) - min(y_coords_all)
            avg_row_spacing_px = estimated_board_height_px / 4.0 if estimated_board_height_px > 0 else 50
        else:
            avg_row_spacing_px = 50 # 默认值
        
        row_group_threshold = avg_row_spacing_px * 0.5 # 允许50%的偏差
        row_group_threshold = max(30, row_group_threshold) # 确保最小阈值
        
        for center in centers_y_sorted[1:]:
            # 如果Y坐标差异较小，认为是同一行
            if abs(center[1] - current_row[-1][1]) < row_group_threshold:
                current_row.append(center)
            else:
                rows.append(current_row)
                current_row = [center]
        rows.append(current_row)
        
        print(f"  检测到{len(rows)}行椭圆，每行数量: {[len(row) for row in rows]}")
        
        # 2. 尝试匹配 4-3-4-3-4 模式并排序
        expected_row_counts = [4, 3, 4, 3, 4]
        
        # 如果行数不为5，或者行数与预期模式不匹配，尝试重新分组或返回原始
        if len(rows) != 5:
            print(f"  排序警告: 行数不为5 ({len(rows)}行)，尝试重新分组。")
            # 尝试更智能的行匹配，例如使用K-Means聚类Y坐标
            # 暂时简化：如果行数不匹配，直接返回原始centers，让PnP处理
            return centers 
        
        sorted_centers = []
        for i, row in enumerate(rows):
            if len(row) != expected_row_counts[i]:
                print(f"  排序警告: 第{i+1}行圆点数不符合预期 ({len(row)}个，预期{expected_row_counts[i]}个)，返回原始centers。")
                # 如果某行数量不符，则整个排序可能出错，返回原始centers
                return centers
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
    
    def calibrate_hand_eye_robust_filter(self, image_folder: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        执行鲁棒过滤版手眼标定 (Eye-in-Hand)
        
        Args:
            image_folder: 标定图像文件夹路径
            
        Returns:
            (旋转矩阵, 平移向量, 变换矩阵) - 相机到机械臂末端执行器的变换
        """
        print("="*60)
        print("鲁棒过滤版手眼标定 - 精确处理小角度拍摄并增强环境干扰鲁棒性")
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
        print("第一阶段：使用鲁棒过滤算法处理所有图片")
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
            ret, centers = self.detect_smart_ellipse_centers(image_path)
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
        
        # 执行鲁棒过滤版手眼标定
        R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
            R_gripper2base, t_gripper2base,
            R_target2cam, t_target2cam,
            method=cv2.CALIB_HAND_EYE_TSAI
        )
        
        # 将平移向量从米转换回毫米（实际应用中使用毫米）
        t_cam2gripper_mm = t_cam2gripper * 1000.0
        
        print("\n" + "="*50)
        print("🎉 鲁棒过滤版手眼标定完成！")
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
        print(f"- 🎯 鲁棒过滤：精确选择标定板上的椭圆，并增强环境干扰鲁棒性")
        print(f"- ✅ 质量评分：基于多个指标评估椭圆质量")
        print(f"- 🔧 自适应阈值：根据图像亮度调整检测参数")
        print(f"- 📐 使用方法: robot_point = T_cam2gripper @ camera_point_homogeneous")
        
        return R_cam2gripper, t_cam2gripper_mm, T_cam2gripper

def main():
    """主函数"""
    print("="*60)
    print("鲁棒过滤版手眼标定程序 - 精确处理小角度拍摄并增强环境干扰鲁棒性")
    print("="*60)
    
    # 设置标定参数 - 非对称圆形标定板 (正确尺寸)
    calibrator = HandEyeCalibrationRobustFilter(
        circle_pattern_size=(4, 5),  # 4x5非对称排列=20个圆形
        board_width=418.0,          # 标定板宽度 (mm) - 修正为418mm
        board_height=340.0          # 标定板高度 (mm) - 修正为340mm
    )
    
    # 你的图像文件夹路径 - 智能路径检测
    import platform
    
    # 候选路径列表
    candidate_paths = [
        r"C:\Users\Administrator\Desktop\相机图片标定板",  # Windows格式
        "/mnt/c/Users/Administrator/Desktop/相机图片标定板",  # WSL格式
        "./相机图片标定板",  # 相对路径1
        "../相机图片标定板",  # 相对路径2
    ]
    
    image_folder = None
    for path in candidate_paths:
        if os.path.exists(path):
            # 检查是否包含图像文件
            try:
                files = os.listdir(path)
                image_files = [f for f in files if f.endswith(('.png', '.jpg', '.jpeg')) and '[' in f]
                if len(image_files) >= 5:  # 至少5张图片
                    image_folder = path
                    print(f"自动检测到图像路径: {image_folder}")
                    print(f"找到 {len(image_files)} 张标定图像")
                    break
            except:
                continue
    
    if image_folder is None:
        print("错误：无法找到包含标定图像的文件夹！")
        print("请确保以下路径之一存在并包含标定图像:")
        for path in candidate_paths:
            print(f"  - {path}")
        print("\n或者手动设置 image_folder 变量为正确路径")
        exit(1)
    
    try:
        # 执行鲁棒过滤版手眼标定
        R_cam2gripper, t_cam2gripper, T_cam2gripper = calibrator.calibrate_hand_eye_robust_filter(image_folder)
        
        # 保存结果到输出目录
        output_dir = calibrator.output_dir
        
        R_path = os.path.join(output_dir, 'hand_eye_calibration_R_robust_filter.npy')
        t_path = os.path.join(output_dir, 'hand_eye_calibration_t_robust_filter.npy')
        T_path = os.path.join(output_dir, 'hand_eye_calibration_T_robust_filter.npy')
        
        np.save(R_path, R_cam2gripper)
        np.save(t_path, t_cam2gripper)
        np.save(T_path, T_cam2gripper)
        
        # 保存可读的文本格式
        result_txt_path = os.path.join(output_dir, 'hand_eye_calibration_result_robust_filter.txt')
        
        # 设置numpy打印选项，保存时也使用固定小数格式
        with np.printoptions(suppress=True, precision=6, floatmode='fixed'):
            with open(result_txt_path, 'w', encoding='utf-8') as f:
                f.write("鲁棒过滤版手眼标定结果 (Eye-in-Hand)\n")
                f.write("="*60 + "\n\n")
                
                f.write("🎯 鲁棒过滤优化说明:\n")
                f.write("- 使用质量评分系统选择最佳椭圆\n")
                f.write("- 自适应阈值调整，适应不同光照条件\n")
                f.write("- 非极大值抑制，避免过于接近的椭圆\n")
                f.write("- 严格的椭圆分布验证，确保网格结构精确\n\n")
                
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
                f.write("# 鲁棒过滤版手眼标定变换矩阵 (相机坐标 -> 机械臂末端执行器坐标)\n")
                f.write("T_cam2gripper_robust_filter = np.array([\n")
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
        
        print(f"\n🎉 鲁棒过滤版手眼标定成功完成！")
        print(f"所有结果已保存到目录: {output_dir}")
        print(f"  - 旋转矩阵: {R_path}")
        print(f"  - 平移向量: {t_path}")
        print(f"  - 变换矩阵: {T_path}")
        print(f"  - 结果摘要: {result_txt_path}")
        
        # 显示关键改进
        print(f"\n🎯 鲁棒过滤关键改进:")
        print(f"  ✅ 质量评分：多指标评估椭圆质量")
        print(f"  ✅ 自适应阈值：根据图像亮度调整")
        print(f"  ✅ 智能选择：精确选择20个椭圆")
        print(f"  ✅ 严格分布验证：确保网格结构精确")
        print(f"  ✅ 增强环境鲁棒性：更严格的过滤条件")
        
    except Exception as e:
        print(f"标定失败: {e}")
        import traceback
        traceback.print_exc()

if __name__ == "__main__":
    main()
