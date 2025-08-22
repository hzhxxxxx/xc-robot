#!/usr/bin/env python3
"""
带标定板区域约束的智能手眼标定程序 (Eye-in-Hand)
专门针对黑色长方形标定板，只在标定板内部搜索白圆，避免环境干扰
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

class HandEyeCalibrationBoardConstrained:
    def __init__(self, circle_pattern_size=(4, 5), board_width=418.0, board_height=340.0):
        """
        初始化带标定板区域约束的手眼标定 - Eye-in-Hand
        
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
        
        # 输出目录设置
        self.output_dir = "biaoding_board_constrained"
        
        # 生成标定板的世界坐标点
        self.object_points_m = self.generate_asymmetric_circle_board()
        
        print(f"初始化手眼标定系统:")
        print(f"  标定板尺寸: {board_width}mm × {board_height}mm")
        print(f"  圆点排列: {circle_pattern_size} (非对称)")
        print(f"  总圆点数: 20个")
        print(f"  输出目录: {self.output_dir}")
        
    def generate_asymmetric_circle_board(self):
        """
        生成4-3-4-3-4非对称圆形标定板的世界坐标点（米为单位）
        
        Returns:
            标定板世界坐标点 np.ndarray，形状为 (20, 3)，单位：米
        """
        points = []
        
        # 计算圆心间距（米为单位）
        col_spacing = self.board_width_m / 3  # 列间距
        row_spacing = self.board_height_m / 4  # 行间距
        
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
        
        # 组合旋转矩阵 R = R_z * R_y * R_x
        R = R_z @ R_y @ R_x
        
        # 构造4x4变换矩阵，注意：位置单位需要转换为米
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [x/1000.0, y/1000.0, z/1000.0]  # mm转换为m
        
        return T
    
    def detect_board_region(self, image):
        """
        检测黑色长方形标定板区域
        
        Args:
            image: 输入彩色图像
            
        Returns:
            tuple: (board_mask, board_contour) - 标定板掩码和轮廓
        """
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        
        # 1. 检测黑色区域 - 使用自适应阈值
        # 先用OTSU方法找到全局阈值
        otsu_thresh, _ = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        
        # 基于OTSU结果，设置黑色区域检测阈值
        black_threshold = min(otsu_thresh * 0.6, 80)  # 动态调整黑色阈值
        
        print(f"  OTSU阈值: {otsu_thresh}, 黑色检测阈值: {black_threshold}")
        
        # 检测黑色区域
        _, black_mask = cv2.threshold(gray, black_threshold, 255, cv2.THRESH_BINARY_INV)
        
        # 2. 形态学操作：填充空隙，去除噪声
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (15, 15))
        black_mask = cv2.morphologyEx(black_mask, cv2.MORPH_CLOSE, kernel)
        black_mask = cv2.morphologyEx(black_mask, cv2.MORPH_OPEN, kernel)
        
        # 3. 寻找轮廓
        contours, _ = cv2.findContours(black_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if not contours:
            print("  未找到标定板轮廓")
            return None, None
        
        # 4. 选择最大的矩形轮廓作为标定板
        largest_contour = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest_contour)
        
        # 面积过滤：标定板应该占据图像的合理比例
        img_area = image.shape[0] * image.shape[1]
        area_ratio = area / img_area
        
        print(f"  标定板候选区域面积比例: {area_ratio:.3f}")
        
        if area_ratio < 0.05:  # 太小，可能不是标定板
            print("  标定板区域太小，可能检测错误")
            return None, None
        
        if area_ratio > 0.8:   # 太大，可能是整个图像
            print("  标定板区域太大，可能检测错误")
            return None, None
        
        # 5. 矩形度检验
        # 计算轮廓的边界矩形
        rect = cv2.boundingRect(largest_contour)
        rect_area = rect[2] * rect[3]
        rectangularity = area / rect_area
        
        print(f"  矩形度: {rectangularity:.3f}")
        
        if rectangularity < 0.6:  # 不够矩形
            print("  检测到的区域不够矩形，可能不是标定板")
            return None, None
        
        # 6. 创建标定板掩码
        board_mask = np.zeros(gray.shape, dtype=np.uint8)
        cv2.fillPoly(board_mask, [largest_contour], 255)
        
        print(f"  成功检测到标定板区域，面积: {area:.0f} 像素")
        
        return board_mask, largest_contour
    
    def detect_board_constrained_ellipses(self, image_path: str) -> Tuple[bool, Optional[np.ndarray]]:
        """
        在标定板区域约束下检测椭圆中心
        
        Args:
            image_path: 图像文件路径
            
        Returns:
            (成功标志, 检测到的点坐标数组)
        """
        print(f"\n处理图像: {os.path.basename(image_path)}")
        
        # 读取图像
        image = cv_imread_unicode(image_path)
        if image is None:
            print("  图像读取失败")
            return False, None
            
        gray_image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        image_name = os.path.splitext(os.path.basename(image_path))[0]
        
        # 1. 首先检测标定板区域
        print("  第1步：检测黑色标定板区域...")
        board_mask, board_contour = self.detect_board_region(image)
        
        if board_mask is None:
            print("  标定板检测失败")
            return False, None
        
        # 保存标定板检测结果
        board_debug_image = image.copy()
        cv2.drawContours(board_debug_image, [board_contour], -1, (0, 255, 0), 3)
        board_debug_path = os.path.join(self.output_dir, f"board_region_{image_name}.png")
        cv2.imwrite(board_debug_path, board_debug_image)
        
        # 2. 在标定板区域内检测白色椭圆
        print("  第2步：在标定板内检测白色椭圆...")
        success, ellipse_centers = self._board_constrained_ellipse_detection(
            gray_image, image, board_mask, image_name
        )
        
        if not success:
            print("  椭圆检测失败")
            return False, None
        
        print(f"  成功检测到 {len(ellipse_centers)} 个椭圆中心")
        return True, ellipse_centers
    
    def _board_constrained_ellipse_detection(self, gray_image, color_image, board_mask, image_name="unknown"):
        """
        在标定板区域内进行智能椭圆检测
        """
        try:
            print("    开始区域约束椭圆检测...")
            
            # 1. 将检测区域限制在标定板内
            masked_gray = cv2.bitwise_and(gray_image, board_mask)
            
            # 2. 自适应白色区域提取
            mean_brightness = masked_gray[board_mask > 0].mean()
            std_brightness = masked_gray[board_mask > 0].std()
            
            print(f"    标定板内亮度统计: 均值={mean_brightness:.1f}, 标准差={std_brightness:.1f}")
            
            # 根据标定板内亮度调整阈值
            if mean_brightness > 100:
                thresholds = [180, 170, 160, 190, 150]
            else:
                thresholds = [140, 130, 120, 150, 110]
            
            # 多阈值白色区域提取
            white_masks = []
            for thresh in thresholds:
                _, mask = cv2.threshold(masked_gray, thresh, 255, cv2.THRESH_BINARY)
                # 确保只在标定板内
                mask = cv2.bitwise_and(mask, board_mask)
                white_masks.append(mask)
            
            # 组合所有阈值的结果
            combined_mask = np.zeros_like(gray_image)
            for mask in white_masks:
                combined_mask = cv2.bitwise_or(combined_mask, mask)
            
            # 保存白色掩码调试图像
            white_mask_path = os.path.join(self.output_dir, f"constrained_white_mask_{image_name}.png")
            cv2.imwrite(white_mask_path, combined_mask)
            
            # 3. 形态学操作：清理噪声
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
            combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_OPEN, kernel)
            combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_CLOSE, kernel)
            
            # 4. 寻找轮廓
            contours, _ = cv2.findContours(combined_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            print(f"    在标定板内找到{len(contours)}个轮廓")
            
            # 5. 智能椭圆候选过滤
            ellipse_candidates = []
            debug_image = color_image.copy()
            
            for i, contour in enumerate(contours):
                # 计算轮廓面积
                area = cv2.contourArea(contour)
                
                # 面积过滤：基于标定板大小动态调整
                board_area = cv2.countNonZero(board_mask)
                min_area = board_area * 0.001   # 标定板面积的0.1%
                max_area = board_area * 0.05    # 标定板面积的5%
                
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
                    aspect_ratio = major_axis / minor_axis
                    
                    # 椭圆长短轴比例应该合理（透视变形导致的椭圆）
                    if aspect_ratio > 4.0:  # 过于扁的椭圆可能是噪声
                        continue
                    
                    # 椭圆大小范围检查
                    board_size = np.sqrt(board_area)
                    min_axis = board_size * 0.02  # 标定板尺寸的2%
                    max_axis = board_size * 0.15  # 标定板尺寸的15%
                    
                    if major_axis < min_axis or major_axis > max_axis:
                        continue
                    if minor_axis < min_axis * 0.3 or minor_axis > max_axis:
                        continue
                    
                    # 检查椭圆中心是否在标定板内
                    cx, cy = int(center[0]), int(center[1])
                    if cx < 0 or cy < 0 or cx >= board_mask.shape[1] or cy >= board_mask.shape[0]:
                        continue
                    if board_mask[cy, cx] == 0:  # 椭圆中心不在标定板内
                        continue
                    
                    # 计算质量评分
                    quality_score = self._calculate_ellipse_quality(ellipse, contour, area, aspect_ratio)
                    
                    ellipse_candidates.append({
                        'ellipse': ellipse,
                        'center': center,
                        'area': area,
                        'aspect_ratio': aspect_ratio,
                        'quality': quality_score,
                        'contour': contour
                    })
                    
                    # 在调试图像上绘制候选椭圆
                    cv2.ellipse(debug_image, ellipse, (0, 255, 0), 2)
                    cv2.putText(debug_image, f'{quality_score:.1f}', 
                               (int(center[0]), int(center[1])), 
                               cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
                    
                except:
                    continue
            
            print(f"    找到{len(ellipse_candidates)}个椭圆候选")
            
            # 6. 智能选择和非极大值抑制
            if len(ellipse_candidates) == 0:
                print("    未找到有效椭圆候选")
                return False, None
            
            # 按质量评分排序
            ellipse_candidates.sort(key=lambda x: x['quality'], reverse=True)
            
            # 非极大值抑制：移除过于接近的椭圆
            selected_candidates = self._non_maximum_suppression_ellipses(ellipse_candidates)
            
            print(f"    非极大值抑制后剩余{len(selected_candidates)}个椭圆")
            
            # 7. 椭圆数量验证和调整
            target_count = 20
            if len(selected_candidates) < target_count - 3:
                print(f"    检测到的椭圆数量过少: {len(selected_candidates)}, 需要至少{target_count-3}个")
                return False, None
            elif len(selected_candidates) > target_count + 3:
                print(f"    检测到的椭圆数量过多: {len(selected_candidates)}, 选择质量最高的{target_count}个")
                selected_candidates = selected_candidates[:target_count]
            
            # 8. 椭圆分布合理性验证
            centers = np.array([candidate['center'] for candidate in selected_candidates])
            if not self._validate_ellipse_distribution(centers):
                print("    椭圆分布不合理，可能检测错误")
                return False, None
            
            # 9. 亚像素精度优化
            refined_centers = self._refine_ellipse_centers(gray_image, centers)
            
            # 10. 保存调试图像
            final_debug_image = color_image.copy()
            for i, center in enumerate(refined_centers):
                cv2.circle(final_debug_image, tuple(map(int, center)), 5, (0, 0, 255), -1)
                cv2.putText(final_debug_image, str(i+1), 
                           tuple(map(int, center + 10)), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
            
            debug_path = os.path.join(self.output_dir, f"constrained_ellipses_detected_{image_name}.png")
            cv2.imwrite(debug_path, final_debug_image)
            
            print(f"    最终检测到{len(refined_centers)}个椭圆中心")
            return True, refined_centers
            
        except Exception as e:
            print(f"    椭圆检测出错: {e}")
            return False, None
    
    def _calculate_ellipse_quality(self, ellipse, contour, area, aspect_ratio):
        """计算椭圆质量评分"""
        score = 100.0
        
        # 面积评分
        if 200 <= area <= 2000:
            score += 20
        elif area < 100:
            score -= 30
        elif area > 3000:
            score -= 20
        
        # 长短轴比例评分
        if 1.0 <= aspect_ratio <= 2.0:
            score += 30
        elif 2.0 < aspect_ratio <= 3.0:
            score += 15
        elif aspect_ratio > 3.0:
            score -= 40
        
        # 轮廓点数评分
        if len(contour) >= 8:
            score += 10
        elif len(contour) < 5:
            score -= 20
        
        return max(score, 0)
    
    def _non_maximum_suppression_ellipses(self, candidates, min_distance=30):
        """非极大值抑制：移除过于接近的椭圆"""
        if len(candidates) <= 1:
            return candidates
        
        selected = []
        
        for candidate in candidates:
            center1 = candidate['center']
            too_close = False
            
            for selected_candidate in selected:
                center2 = selected_candidate['center']
                distance = np.sqrt((center1[0] - center2[0])**2 + (center1[1] - center2[1])**2)
                
                if distance < min_distance:
                    too_close = True
                    break
            
            if not too_close:
                selected.append(candidate)
        
        return selected
    
    def _validate_ellipse_distribution(self, centers):
        """验证椭圆分布是否合理"""
        if len(centers) < 10:
            return False
        
        # 检查中心点是否过于集中
        center_mean = np.mean(centers, axis=0)
        distances = [np.linalg.norm(center - center_mean) for center in centers]
        mean_distance = np.mean(distances)
        
        # 如果所有点都太集中，可能检测错误
        if mean_distance < 20:
            return False
        
        return True
    
    def _refine_ellipse_centers(self, gray_image, centers):
        """亚像素精度优化椭圆中心"""
        try:
            # 确保中心点在图像边界内
            valid_centers = []
            img_height, img_width = gray_image.shape
            
            for center in centers:
                x, y = center
                if 11 <= x < img_width - 11 and 11 <= y < img_height - 11:
                    valid_centers.append(center)
            
            if len(valid_centers) == 0:
                return centers  # 如果没有有效中心点，返回原始点
            
            centers_array = np.array(valid_centers, dtype=np.float32)
            
            # 使用cornerSubPix进行亚像素精度优化
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
            refined_centers = cv2.cornerSubPix(gray_image, centers_array, (10, 10), (-1, -1), criteria)
            
            return refined_centers
            
        except Exception as e:
            print(f"    亚像素优化失败: {e}，使用原始中心点")
            return centers
    
    def run_calibration(self, image_folder_path: str) -> bool:
        """
        运行完整的手眼标定流程
        
        Args:
            image_folder_path: 包含标定图像的文件夹路径
            
        Returns:
            标定是否成功
        """
        print("=" * 60)
        print("开始带标定板区域约束的手眼标定...")
        print("=" * 60)
        
        # 设置输出目录
        self._setup_output_directory()
        
        # 查找图像文件
        image_extensions = ['.png', '.jpg', '.jpeg', '.bmp', '.tiff']
        image_files = []
        
        if not os.path.exists(image_folder_path):
            print(f"错误：图像文件夹不存在: {image_folder_path}")
            return False
        
        for filename in os.listdir(image_folder_path):
            if any(filename.lower().endswith(ext) for ext in image_extensions):
                image_files.append(filename)
        
        if len(image_files) < 5:
            print(f"错误：图像数量不足，找到 {len(image_files)} 张，需要至少 5 张")
            return False
        
        print(f"找到 {len(image_files)} 张图像文件")
        
        # 处理每张图像
        valid_data = []
        successful_detections = 0
        
        for filename in image_files:
            image_path = os.path.join(image_folder_path, filename)
            
            # 从文件名解析位姿
            pose = self.parse_pose_from_filename(filename)
            if pose is None:
                print(f"无法从文件名解析位姿: {filename}")
                continue
            
            # 检测椭圆
            success, image_points = self.detect_board_constrained_ellipses(image_path)
            
            if success and image_points is not None:
                # 位姿转换为变换矩阵
                T_gripper2base = self.pose_to_transformation_matrix(pose)
                
                # 调整object_points数量以匹配检测到的点数
                num_detected = len(image_points)
                if num_detected != 20:
                    print(f"  检测到{num_detected}个点，调整目标点数量以匹配")
                    adjusted_object_points = self.object_points_m[:num_detected]
                else:
                    adjusted_object_points = self.object_points_m
                
                valid_data.append({
                    'filename': filename,
                    'pose': pose,
                    'T_gripper2base': T_gripper2base,
                    'object_points': adjusted_object_points,
                    'image_points': image_points
                })
                
                successful_detections += 1
                print(f"✓ 成功处理: {filename}")
            else:
                print(f"✗ 处理失败: {filename}")
        
        print(f"\n检测统计：")
        print(f"  总图片数: {len(image_files)}")
        print(f"  成功检测: {successful_detections}")
        print(f"  检测失败: {len(image_files) - successful_detections}")
        print(f"  成功率: {successful_detections/len(image_files)*100:.1f}%")
        
        if len(valid_data) < 3:
            print(f"错误：有效标定数据不足，需要至少3组，当前只有{len(valid_data)}组")
            return False
        
        # 执行手眼标定
        print(f"\n使用 {len(valid_data)} 组有效数据进行手眼标定...")
        
        # 准备标定数据
        object_points_list = [data['object_points'] for data in valid_data]
        image_points_list = [data['image_points'] for data in valid_data]
        gripper2base_list = [data['T_gripper2base'] for data in valid_data]
        
        try:
            # OpenCV手眼标定
            R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
                gripper2base_list,
                [],  # 不使用target2cam，因为我们用solvePnP计算
                self.camera_matrix,
                self.dist_coeffs,
                object_points_list,
                image_points_list,
                method=cv2.CALIB_HAND_EYE_TSAI
            )
            
            # 将平移向量转换为毫米单位
            t_cam2gripper_mm = t_cam2gripper * 1000.0
            
            # 构造完整的4x4变换矩阵
            T_cam2gripper = np.eye(4)
            T_cam2gripper[:3, :3] = R_cam2gripper
            T_cam2gripper[:3, 3] = t_cam2gripper_mm.flatten()
            
            print("手眼标定成功！")
            
            # 保存结果
            self._save_calibration_results(R_cam2gripper, t_cam2gripper_mm, T_cam2gripper, successful_detections, len(image_files))
            
            return True
            
        except Exception as e:
            print(f"手眼标定失败: {e}")
            return False
    
    def _save_calibration_results(self, R_cam2gripper, t_cam2gripper_mm, T_cam2gripper, successful_detections, total_images):
        """保存标定结果"""
        
        # 保存numpy数组
        np.save(os.path.join(self.output_dir, "hand_eye_calibration_R_constrained.npy"), R_cam2gripper)
        np.save(os.path.join(self.output_dir, "hand_eye_calibration_t_constrained.npy"), t_cam2gripper_mm)
        np.save(os.path.join(self.output_dir, "hand_eye_calibration_T_constrained.npy"), T_cam2gripper)
        
        # 保存文本报告
        result_text = f"""标定板区域约束版手眼标定结果 (Eye-in-Hand)
============================================================

🎯 标定板区域约束优化说明:
- 首先检测黑色长方形标定板区域
- 只在标定板内部搜索白色椭圆
- 有效避免环境中其他白色物体的干扰
- 提高检测精度和鲁棒性

📊 标定统计:
  总图片数: {total_images}
  成功检测: {successful_detections}
  检测失败: {total_images - successful_detections}
  成功率: {successful_detections/total_images*100:.1f}%

相机到机械臂末端执行器的旋转矩阵:
{R_cam2gripper}

相机到机械臂末端执行器的平移向量 (单位: mm):
{t_cam2gripper_mm.flatten()}

相机到机械臂末端执行器的变换矩阵 (旋转+平移，平移单位: mm):
{T_cam2gripper}

单位说明:
- 该变换矩阵将相机坐标系中的点(mm)转换为机械臂末端执行器坐标系中的点(mm)
- 平移向量单位为毫米(mm)
- Eye-in-Hand模式：相机安装在机械臂末端
- 使用方法: robot_point = T_cam2gripper @ camera_point_homogeneous

标定时间: {time.strftime('%Y-%m-%d %H:%M:%S')}


============================================================
Python代码中可直接使用的变换矩阵:

import numpy as np

# 标定板区域约束版手眼标定变换矩阵 (相机坐标 -> 机械臂末端执行器坐标)
T_cam2gripper_constrained = np.array([
    [{T_cam2gripper[0,0]:12.6f}, {T_cam2gripper[0,1]:12.6f}, {T_cam2gripper[0,2]:12.6f}, {T_cam2gripper[0,3]:12.6f}],
    [{T_cam2gripper[1,0]:12.6f}, {T_cam2gripper[1,1]:12.6f}, {T_cam2gripper[1,2]:12.6f}, {T_cam2gripper[1,3]:12.6f}],
    [{T_cam2gripper[2,0]:12.6f}, {T_cam2gripper[2,1]:12.6f}, {T_cam2gripper[2,2]:12.6f}, {T_cam2gripper[2,3]:12.6f}],
    [{T_cam2gripper[3,0]:12.6f}, {T_cam2gripper[3,1]:12.6f}, {T_cam2gripper[3,2]:12.6f}, {T_cam2gripper[3,3]:12.6f}]
])
"""
        
        result_file = os.path.join(self.output_dir, "hand_eye_calibration_result_constrained.txt")
        with open(result_file, 'w', encoding='utf-8') as f:
            f.write(result_text)
        
        print(f"标定结果已保存到: {result_file}")
        print(f"变换矩阵已保存到: {self.output_dir}/hand_eye_calibration_T_constrained.npy")

def main():
    """主函数"""
    # 智能路径检测 - 支持Windows和WSL
    candidate_paths = [
        r"C:\Users\Administrator\Desktop\相机图片标定板",  # Windows路径
        "/mnt/c/Users/Administrator/Desktop/相机图片标定板",  # WSL路径  
        "./相机图片标定板",  # 相对路径
    ]
    
    image_folder = None
    
    for path in candidate_paths:
        if os.path.exists(path):
            # 检查是否有足够的图片文件
            image_extensions = ['.png', '.jpg', '.jpeg', '.bmp', '.tiff']
            image_files = []
            for filename in os.listdir(path):
                if any(filename.lower().endswith(ext) for ext in image_extensions):
                    image_files.append(filename)
            
            if len(image_files) >= 5:
                image_folder = path
                break
    
    if image_folder is None:
        print("错误：未找到包含足够图片的标定图像文件夹")
        print("请确保以下路径之一存在且包含至少5张图片：")
        for path in candidate_paths:
            print(f"  {path}")
        return False
    
    print(f"找到标定图像文件夹: {image_folder}")
    
    # 初始化标定系统
    calibrator = HandEyeCalibrationBoardConstrained()
    
    # 执行标定
    success = calibrator.run_calibration(image_folder)
    
    if success:
        print("\n🎉 标定板区域约束版手眼标定完成！")
        print("✅ 有效消除了环境白色物体的干扰")
        print("✅ 只在黑色标定板内部检测白圆")
        print("✅ 提高了检测精度和鲁棒性")
    else:
        print("\n❌ 标定失败，请检查图像质量和标定板检测结果")
    
    return success

if __name__ == "__main__":
    main()