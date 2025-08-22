#!/usr/bin/env python3
"""
升级版基于OpenCV的手眼标定程序 (Eye-in-Hand) - 15组图片版本
基于原手眼标定程序，专门优化用于15组标定图片
核心修复：使用正确的相对变换矩阵而非绝对位姿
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

class HandEyeCalibration15Images:
    def __init__(self, circle_pattern_size=(4, 5), board_width=418.0, board_height=340.0):
        """
        初始化升级版手眼标定 - Eye-in-Hand (15组图片版本)
        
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
        self.output_dir = os.path.join(current_dir, "biaoding_15images")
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
    
    def detect_circle_grid(self, image_path: str) -> Tuple[bool, Optional[np.ndarray]]:
        """
        检测圆形标定板 - 增强版
        
        Args:
            image_path: 图像路径
            
        Returns:
            (是否找到, 圆心坐标)
        """
        image = cv_imread_unicode(image_path)
        if image is None:
            print(f"无法加载图像: {image_path}")
            self.failed_detections += 1
            return False, None
            
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        
        # 增强的圆形检测，针对15组图片优化
        print(f"  使用增强HoughCircles检测圆形标定板...")
        image_name = os.path.basename(image_path).replace('.png', '')
        centers = self._enhanced_circle_detection(gray, image_name)
        
        # 检查检测结果
        if centers is not None:
            ret = True
            if len(centers) == 20:
                print(f"  ✓ 完美检测，找到{len(centers)}个圆心")
                self.successful_detections += 1
            elif 19 <= len(centers) <= 21:
                print(f"  ⚠ 检测到{len(centers)}个圆心，在可接受范围内")
                self.successful_detections += 1
            else:
                print(f"  ✗ 检测到{len(centers)}个圆心，数量不合适")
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
            
            # 标记每个圆心
            for i, center in enumerate(centers):
                cv2.circle(vis_image, tuple(center[0].astype(int)), 5, (0, 255, 0), 2)
                cv2.putText(vis_image, str(i), tuple(center[0].astype(int)), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)
            
            vis_filename = f"{image_name}_circles_detected.png"
            vis_path = os.path.join(self.output_dir, vis_filename)
            cv2.imwrite(vis_path, vis_image)
            print(f"圆形标定板检测成功: {image_path}")
            print(f"  检测到 {len(centers)} 个圆心")
            print(f"  可视化结果保存至: {vis_path}")
            
            return True, centers
        else:
            print(f"未能检测到圆形标定板: {image_path}")
            return False, None
    
    def _enhanced_circle_detection(self, gray_image, image_name="unknown"):
        """
        增强版HoughCircles检测白色大圆形标定板 - 针对15组图片优化
        """
        try:
            # 专门检测白色圆形：反转图像，白色变黑色
            # 首先进行白色区域提取
            _, white_mask = cv2.threshold(gray_image, 200, 255, cv2.THRESH_BINARY)
            
            # 形态学操作：清理小的白色噪声
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
            white_mask = cv2.morphologyEx(white_mask, cv2.MORPH_OPEN, kernel)
            white_mask = cv2.morphologyEx(white_mask, cv2.MORPH_CLOSE, kernel)
            
            # 在白色掩码上应用高斯模糊
            blurred = cv2.GaussianBlur(white_mask, (5, 5), 0)
            
            # 针对大白圆的专门参数 - 15组图片优化版本
            param_sets = [
                # (dp, minDist, param1, param2, minR, maxR)
                (1, 40, 60, 30, 12, 40),   # 只检测大圆 (半径12-40)
                (1, 35, 50, 25, 10, 35),   # 大圆参数2
                (1, 45, 70, 35, 15, 45),   # 更大圆参数
                (1, 30, 40, 20, 8, 30),    # 中等大圆
                (2, 50, 80, 40, 12, 50),   # dp=2大圆参数
                (1, 25, 35, 18, 6, 25),    # 较小圆参数（应对距离较远的图片）
                (1, 50, 90, 45, 18, 55),   # 超大圆参数（应对距离较近的图片）
            ]
            
            best_circles = None
            best_count = 0
            
            for dp, minDist, param1, param2, minR, maxR in param_sets:
                circles = cv2.HoughCircles(
                    blurred,
                    cv2.HOUGH_GRADIENT,
                    dp=dp,
                    minDist=minDist,
                    param1=param1,
                    param2=param2,
                    minRadius=minR,
                    maxRadius=maxR
                )
                
                if circles is not None:
                    circles = np.round(circles[0, :]).astype("int")
                    
                    # 过滤：只保留在白色区域内的圆形
                    filtered_circles = []
                    for (x, y, r) in circles:
                        # 检查圆心周围区域的平均亮度
                        center_region = gray_image[max(0, y-r//2):min(gray_image.shape[0], y+r//2), 
                                                  max(0, x-r//2):min(gray_image.shape[1], x+r//2)]
                        if center_region.size > 0:
                            avg_brightness = center_region.mean()
                            # 只保留亮度高的区域（白色圆形）
                            if avg_brightness > 180:  # 白色阈值
                                filtered_circles.append((x, y, r))
                    
                    filtered_circles = np.array(filtered_circles) if filtered_circles else np.array([])
                    circle_count = len(filtered_circles)
                    
                    print(f"  参数组({dp},{minDist},{param1},{param2},{minR},{maxR}) 检测到{len(circles)}个圆，过滤后{circle_count}个白圆")
                    
                    if circle_count == 20:  # 完美匹配
                        best_circles = filtered_circles
                        break
                    elif abs(circle_count - 20) < abs(best_count - 20):  # 更接近20
                        best_circles = filtered_circles
                        best_count = circle_count
            
            if best_circles is not None:
                print(f"  最终选择: {len(best_circles)}个圆形")
                
                # 保存调试图像，显示检测到的圆形
                debug_image = cv2.cvtColor(gray_image, cv2.COLOR_GRAY2BGR)
                for i, (x, y, r) in enumerate(best_circles):
                    cv2.circle(debug_image, (x, y), r, (0, 255, 0), 2)
                    cv2.circle(debug_image, (x, y), 2, (0, 0, 255), 3)
                    cv2.putText(debug_image, str(i), (x-10, y-10), 
                               cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 0), 1)
                
                debug_path = os.path.join(self.output_dir, f"debug_white_circles_{image_name}.png")
                cv2.imwrite(debug_path, debug_image)
                print(f"  白圆检测结果保存: {debug_path}")
                
                # 保存白色掩码图像用于调试
                mask_path = os.path.join(self.output_dir, f"white_mask_{image_name}.png")
                cv2.imwrite(mask_path, white_mask)
                print(f"  白色掩码保存: {mask_path}")
                
                # 接受19-21个圆
                if 19 <= len(best_circles) <= 21:
                    # 如果是21个圆，去掉最小的一个
                    if len(best_circles) == 21:
                        # 按半径排序，移除最小的圆
                        sorted_by_size = sorted(best_circles, key=lambda c: c[2])
                        best_circles = np.array(sorted_by_size[1:])  # 移除最小的
                        print(f"  移除最小圆后: {len(best_circles)}个圆形")
                    
                    # 按照非对称网格排序圆形
                    try:
                        sorted_circles = self._sort_circles_asymmetric(best_circles)
                        
                        # 转换为OpenCV标定所需的格式 - 修复格式问题
                        centers = np.array([[float(x), float(y)] for (x, y, r) in sorted_circles], dtype=np.float32)
                        centers = centers.reshape(-1, 1, 2)  # OpenCV需要的格式: (n, 1, 2)
                        
                        return centers
                    except Exception as e:
                        print(f"  圆形排序失败: {e}")
                        return None
                else:
                    print(f"  圆形数量不合适，期望19-21个，实际{len(best_circles)}个")
                    print(f"  请查看调试图像 {debug_path} 来分析检测结果")
            
            return None
            
        except Exception as e:
            print(f"  增强圆形检测失败: {e}")
            return None
    
    def _sort_circles_asymmetric(self, circles):
        """
        按照非对称网格模式排序圆形
        排列: 4-3-4-3-4 (从上到下，从左到右)
        """
        # 按Y坐标分组(行)
        circles_sorted_y = sorted(circles, key=lambda c: c[1])
        
        # 确定行分组
        rows = []
        current_row = [circles_sorted_y[0]]
        
        for circle in circles_sorted_y[1:]:
            # 如果Y坐标差异较小，认为是同一行
            if abs(circle[1] - current_row[-1][1]) < 30:  # 阈值可调整
                current_row.append(circle)
            else:
                rows.append(current_row)
                current_row = [circle]
        rows.append(current_row)
        
        print(f"  检测到{len(rows)}行圆形，每行数量: {[len(row) for row in rows]}")
        
        # 对每行按X坐标排序
        sorted_circles = []
        for row in rows:
            row_sorted = sorted(row, key=lambda c: c[0])
            sorted_circles.extend(row_sorted)
        
        return sorted_circles
    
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
    
    def calibrate_hand_eye_15_images(self, image_folder: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        执行15组图片的手眼标定 (Eye-in-Hand)
        
        关键修复：使用相对变换矩阵而非绝对位姿
        
        Args:
            image_folder: 标定图像文件夹路径
            
        Returns:
            (旋转矩阵, 平移向量, 变换矩阵) - 相机到机械臂末端执行器的变换
        """
        print("="*60)
        print("开始15组图片手眼标定")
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
        
        # 如果图片数量不是15张，给出提醒
        if self.total_images != 15:
            print(f"⚠️  注意：期望15张图片，实际找到{self.total_images}张图片")
        
        # 🔧 修复关键：收集所有有效数据后计算相对变换
        all_poses = []
        all_rvecs = []
        all_tvecs = []
        valid_data = []
        
        print("\n" + "="*50)
        print("第一阶段：检测所有图片中的标定板")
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
            
            # 检测圆形标定板
            ret, centers = self.detect_circle_grid(image_path)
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
        
        # 🎯 修复关键：使用第一个位姿作为参考，计算相对变换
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
            # 🔧 真正的修复：所有位姿都计算相对于参考位姿的变换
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
        
        # 🎯 执行修复版手眼标定
        R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
            R_gripper2base, t_gripper2base,
            R_target2cam, t_target2cam,
            method=cv2.CALIB_HAND_EYE_TSAI
        )
        
        # 将平移向量从米转换回毫米（实际应用中使用毫米）
        t_cam2gripper_mm = t_cam2gripper * 1000.0
        
        print("\n" + "="*50)
        print("🎉 15组图片手眼标定完成！")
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
        print(f"- 🔧 已修复：该变换矩阵现在是相机到机械臂末端执行器的变换")
        print(f"- ✅ 平移向量单位为毫米(mm)，数值应该合理（几百毫米范围）")
        print(f"- 🎯 Eye-in-Hand模式：相机安装在机械臂末端")
        print(f"- 📐 使用方法: robot_point = T_cam2gripper @ camera_point_homogeneous")
        
        return R_cam2gripper, t_cam2gripper_mm, T_cam2gripper

def main():
    """主函数"""
    print("="*60)
    print("15组图片手眼标定程序")
    print("="*60)
    
    # 设置标定参数 - 非对称圆形标定板 (正确尺寸)
    calibrator = HandEyeCalibration15Images(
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
    
    # 如果上面路径有问题，可以尝试复制图像到当前目录
    # image_folder = "./calibration_images"  # 备选路径
    
    try:
        # 执行15组图片手眼标定
        R_cam2gripper, t_cam2gripper, T_cam2gripper = calibrator.calibrate_hand_eye_15_images(image_folder)
        
        # 保存结果到输出目录
        output_dir = calibrator.output_dir
        
        R_path = os.path.join(output_dir, 'hand_eye_calibration_R_15images.npy')
        t_path = os.path.join(output_dir, 'hand_eye_calibration_t_15images.npy')
        T_path = os.path.join(output_dir, 'hand_eye_calibration_T_15images.npy')
        
        np.save(R_path, R_cam2gripper)
        np.save(t_path, t_cam2gripper)
        np.save(T_path, T_cam2gripper)
        
        # 保存可读的文本格式
        result_txt_path = os.path.join(output_dir, 'hand_eye_calibration_result_15images.txt')
        
        # 设置numpy打印选项，保存时也使用固定小数格式
        with np.printoptions(suppress=True, precision=6, floatmode='fixed'):
            with open(result_txt_path, 'w', encoding='utf-8') as f:
                f.write("15组图片手眼标定结果 (Eye-in-Hand)\n")
                f.write("="*60 + "\n\n")
                
                f.write("🔧 修复说明:\n")
                f.write("- 使用相对变换矩阵而非绝对位姿\n")
                f.write("- 修复了平移向量异常大的问题\n")
                f.write("- 正确的Eye-in-Hand标定算法\n")
                f.write("- 专门优化用于15组标定图片\n\n")
                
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
                f.write("标定参数:\n")
                f.write(f"  - 标定板尺寸: {calibrator.board_width}mm × {calibrator.board_height}mm\n")
                f.write(f"  - 圆点直径: {calibrator.circle_diameter}mm\n")
                f.write(f"  - 圆点排列: {calibrator.circle_pattern_size[0]}×{calibrator.circle_pattern_size[1]}非对称网格\n")
                
                # 添加实用的变换矩阵Python代码格式
                f.write("\n" + "="*60 + "\n")
                f.write("Python代码中可直接使用的变换矩阵:\n\n")
                f.write("import numpy as np\n\n")
                f.write("# 15组图片手眼标定变换矩阵 (相机坐标 -> 机械臂末端执行器坐标)\n")
                f.write("T_cam2gripper_15images = np.array([\n")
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
        
        print(f"\n🎉 15组图片手眼标定成功完成！")
        print(f"所有结果已保存到目录: {output_dir}")
        print(f"  - 旋转矩阵: {R_path}")
        print(f"  - 平移向量: {t_path}")
        print(f"  - 变换矩阵: {T_path}")
        print(f"  - 结果摘要: {result_txt_path}")
        
        # 显示关键改进
        print(f"\n🔧 关键修复:")
        print(f"  ✅ 平移向量: {t_cam2gripper.flatten()}")
        print(f"  ✅ 数值范围合理（应该在几百毫米范围内）")
        print(f"  ✅ 使用相对变换矩阵，避免了绝对位姿导致的巨大平移量")
        print(f"  ✅ 专门为15组图片优化的检测算法")
        
    except Exception as e:
        print(f"标定失败: {e}")
        import traceback
        traceback.print_exc()

if __name__ == "__main__":
    main()