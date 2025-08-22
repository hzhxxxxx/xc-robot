#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
基于EasyHandEye算法的手眼标定工具
集成现有的标定板检测功能，支持AX=XB和AX=ZB两种标定模式
基于项目现有经验：非对称圆形标定板 (418mm×340mm, 20个白色圆点)
"""

import cv2
import numpy as np
import os
import re
from typing import List, Tuple, Optional, Dict
import shutil
import json
from datetime import datetime
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares

class EasyHandEyeCalibrator:
    """
    基于EasyHandEye算法的手眼标定器
    
    支持两种标定模式：
    - AX=XB: Eye-to-Hand (相机固定，机械臂移动)
    - AX=ZB: Eye-in-Hand (相机安装在机械臂末端)
    """
    
    def __init__(self, calibration_mode='AX=ZB', circle_pattern_size=(4, 5), 
                 board_width=418.0, board_height=340.0):
        """
        初始化EasyHandEye标定器
        
        Args:
            calibration_mode: 标定模式 'AX=XB' 或 'AX=ZB'
            circle_pattern_size: 圆形排列 (cols, rows) - 非对称网格
            board_width: 标定板宽度 (mm) - 418mm
            board_height: 标定板高度 (mm) - 340mm
        """
        self.calibration_mode = calibration_mode
        self.circle_pattern_size = circle_pattern_size
        self.board_width = board_width
        self.board_height = board_height
        self.circle_diameter = 38.0
        
        # 转换为米单位 (OpenCV标准)
        self.board_width_m = board_width / 1000.0
        self.board_height_m = board_height / 1000.0
        
        # 生成标定板世界坐标点
        self.object_points = self._generate_asymmetric_circle_points()
        
        # 相机内参 (基于项目现有数据)
        self.camera_matrix = np.array([
            [1027.17, 0, 960],
            [0, 1032.69, 540],
            [0, 0, 1]
        ], dtype=np.float32)
        
        # 畸变参数
        self.dist_coeffs = np.array([
            -0.018, 0.003, 0.0, 0.0, 0.0
        ], dtype=np.float32)
        
        # 标定数据存储
        self.calibration_data = []
        self.hand_eye_transform = None
        
        # 设置输出文件夹
        current_dir = os.path.dirname(os.path.abspath(__file__))
        self.output_dir = os.path.join(current_dir, "easy_hand_eye_calibration")
        self._setup_output_directory()
        
        print(f"✅ EasyHandEye标定器初始化完成")
        print(f"📊 标定模式: {calibration_mode}")
        print(f"📏 标定板尺寸: {board_width}×{board_height}mm")
        print(f"🔵 圆形数量: {len(self.object_points)}个")
    
    def _generate_asymmetric_circle_points(self):
        """生成非对称圆形标定板的世界坐标点 (4-3-4-3-4模式)"""
        points = []
        
        # 计算基本间距 (单位：米)
        col_spacing = self.board_width_m / 3
        row_spacing = self.board_height_m / 4
        
        # 4-3-4-3-4模式
        patterns = [4, 3, 4, 3, 4]
        for row, count in enumerate(patterns):
            offset = 0.5 if count == 3 else 0.0
            for col in range(count):
                x = (col + offset) * col_spacing
                y = row * row_spacing
                points.append([x, y, 0])
        
        return np.array(points, dtype=np.float32)
    
    def _setup_output_directory(self):
        """设置输出目录"""
        if os.path.exists(self.output_dir):
            shutil.rmtree(self.output_dir)
        os.makedirs(self.output_dir, exist_ok=True)
        print(f"📁 创建输出目录: {self.output_dir}")
    
    def detect_calibration_board(self, image_path: str, debug: bool = False) -> Optional[Dict]:
        """
        检测标定板圆形点 (基于项目现有经验)
        
        Args:
            image_path: 图像路径
            debug: 是否保存调试图像
            
        Returns:
            包含检测结果的字典或None
        """
        try:
            # 读取图像
            image = cv2.imread(image_path)
            if image is None:
                print(f"❌ 无法读取图像: {image_path}")
                return None
            
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            
            # 1. 白色区域提取
            _, white_mask = cv2.threshold(gray, 200, 255, cv2.THRESH_BINARY)
            
            # 2. 形态学操作清理噪声
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
            white_mask = cv2.morphologyEx(white_mask, cv2.MORPH_OPEN, kernel)
            
            # 3. HoughCircles检测
            blurred = cv2.GaussianBlur(gray, (9, 9), 2)
            circles = cv2.HoughCircles(
                blurred, cv2.HOUGH_GRADIENT,
                dp=1, minDist=40, param1=60, param2=30,
                minRadius=12, maxRadius=40
            )
            
            if circles is None:
                print(f"❌ 未检测到圆形: {image_path}")
                return None
            
            circles = np.uint16(np.around(circles[0]))
            filtered_circles = []
            
            # 4. 白色验证
            for (x, y, r) in circles:
                # 检查圆心区域是否为白色
                center_region = gray[max(0, y-r//2):min(gray.shape[0], y+r//2),
                                   max(0, x-r//2):min(gray.shape[1], x+r//2)]
                if center_region.size > 0 and center_region.mean() > 180:
                    filtered_circles.append((x, y, r))
            
            # 5. 容错处理
            n_detected = len(filtered_circles)
            n_expected = len(self.object_points)
            
            # 更宽松的容错范围：接受15-22个圆
            if n_detected < 15 or n_detected > 22:
                print(f"⚠️ 圆形数量不符: 检测到{n_detected}个，期望15-22个")
                return None
            
            # 6. 排序和过滤
            if n_detected > n_expected:
                # 移除最小的圆 (可能是噪声)
                filtered_circles.sort(key=lambda c: c[2], reverse=True)
                filtered_circles = filtered_circles[:n_expected]
            
            # 按Y坐标排序，然后按X坐标排序
            filtered_circles.sort(key=lambda c: (c[1], c[0]))
            
            # 7. 可视化
            if debug:
                debug_img = image.copy()
                for (x, y, r) in filtered_circles:
                    cv2.circle(debug_img, (x, y), r, (0, 255, 0), 2)
                    cv2.circle(debug_img, (x, y), 2, (0, 0, 255), 3)
                
                debug_path = os.path.join(self.output_dir, f"debug_{os.path.basename(image_path)}")
                cv2.imwrite(debug_path, debug_img)
                print(f"📸 调试图像已保存: {debug_path}")
            
            # 8. PnP求解
            image_points = np.array([[c[0], c[1]] for c in filtered_circles], dtype=np.float32)
            
            # 动态调整object_points以匹配检测到的点
            n_detected = len(image_points)
            if n_detected <= len(self.object_points):
                object_points_matched = self.object_points[:n_detected]
            else:
                # 如果检测到的点比预期的多，使用前面的点
                object_points_matched = self.object_points
                image_points = image_points[:len(self.object_points)]
            
            success, rvec, tvec = cv2.solvePnP(
                object_points_matched, image_points,
                self.camera_matrix, self.dist_coeffs,
                flags=cv2.SOLVEPNP_ITERATIVE
            )
            
            if not success:
                print(f"❌ PnP求解失败: {image_path}")
                return None
            
            # 转换为4x4变换矩阵
            R, _ = cv2.Rodrigues(rvec)
            T = np.eye(4)
            T[:3, :3] = R
            T[:3, 3] = tvec.flatten()
            
            print(f"✅ 标定板检测成功: {image_path}")
            print(f"   检测到 {len(filtered_circles)} 个圆形")
            
            return {
                'image_path': image_path,
                'image_points': image_points,
                'object_points': object_points_matched,
                'rvec': rvec,
                'tvec': tvec,
                'transform': T,
                'circles': filtered_circles
            }
            
        except Exception as e:
            print(f"❌ 标定板检测异常: {e}")
            return None
    
    def parse_robot_pose(self, pose_string: str) -> Optional[np.ndarray]:
        """解析机械臂位姿字符串"""
        try:
            # 支持多种格式
            if '[' in pose_string and ']' in pose_string:
                # [x, y, z, rx, ry, rz] 格式
                numbers = re.findall(r'[-+]?\d*\.?\d+', pose_string)
                pose = [float(x) for x in numbers[:6]]
            else:
                # 空格分隔格式
                pose = [float(x) for x in pose_string.split()[:6]]
            
            if len(pose) == 6:
                return np.array(pose)
            else:
                print(f"❌ 位姿格式错误: {pose_string}")
                return None
                
        except Exception as e:
            print(f"❌ 位姿解析失败: {e}")
            return None
    
    def pose_to_transform_matrix(self, pose: np.ndarray) -> np.ndarray:
        """将机械臂位姿转换为4x4变换矩阵"""
        x, y, z, rx, ry, rz = pose
        
        # 欧拉角转旋转矩阵 (ZYZ顺序)
        R = Rotation.from_euler('zyz', [rz, ry, rx], degrees=True)
        R_matrix = R.as_matrix()
        
        T = np.eye(4)
        T[:3, :3] = R_matrix
        T[:3, 3] = [x, y, z]
        
        return T
    
    def add_calibration_pair(self, image_path: str, robot_pose: str) -> bool:
        """
        添加标定数据对
        
        Args:
            image_path: 标定板图像路径
            robot_pose: 机械臂位姿字符串
        """
        # 检测标定板
        board_result = self.detect_calibration_board(image_path, debug=True)
        if board_result is None:
            return False
        
        # 解析机械臂位姿
        pose = self.parse_robot_pose(robot_pose)
        if pose is None:
            return False
        
        # 转换为变换矩阵
        robot_transform = self.pose_to_transform_matrix(pose)
        
        # 添加到标定数据
        calibration_pair = {
            'image_path': image_path,
            'robot_pose': pose.tolist(),
            'robot_transform': robot_transform.tolist(),
            'board_transform': board_result['transform'].tolist(),
            'timestamp': datetime.now().isoformat()
        }
        
        self.calibration_data.append(calibration_pair)
        
        print(f"✅ 添加标定数据对 {len(self.calibration_data)}:")
        print(f"   图像: {os.path.basename(image_path)}")
        print(f"   机械臂位姿: {pose}")
        
        return True
    
    def solve_ax_xb(self, A_matrices: List[np.ndarray], B_matrices: List[np.ndarray]) -> np.ndarray:
        """
        求解 AX = XB 问题 (Eye-to-Hand模式)
        
        Args:
            A_matrices: 机器人末端变换矩阵列表
            B_matrices: 相机观测变换矩阵列表
            
        Returns:
            手眼变换矩阵 X
        """
        if len(A_matrices) != len(B_matrices):
            raise ValueError("A和B矩阵数量必须相同")
        
        n = len(A_matrices)
        if n < 3:
            raise ValueError("至少需要3组标定数据")
        
        # 使用Tsai的两步法
        M = np.zeros((3, 3))
        C = np.zeros((3, 3))
        
        for i in range(n):
            # 旋转部分
            Ra = A_matrices[i][:3, :3]
            Rb = B_matrices[i][:3, :3]
            
            # 计算旋转轴和角度
            theta_a = np.arccos((np.trace(Ra) - 1) / 2)
            theta_b = np.arccos((np.trace(Rb) - 1) / 2)
            
            if abs(theta_a) > 1e-6 and abs(theta_b) > 1e-6:
                # 旋转轴
                ra = np.array([Ra[2, 1] - Ra[1, 2], 
                              Ra[0, 2] - Ra[2, 0], 
                              Ra[1, 0] - Ra[0, 1]]) / (2 * np.sin(theta_a))
                rb = np.array([Rb[2, 1] - Rb[1, 2], 
                              Rb[0, 2] - Rb[2, 0], 
                              Rb[1, 0] - Rb[0, 1]]) / (2 * np.sin(theta_b))
                
                # 构建M矩阵
                M += np.outer(rb, ra)
                C += np.outer(rb, rb)
        
        # 求解旋转矩阵
        MtM = M.T @ M
        MtC = M.T @ C
        
        # 特征值分解
        eigenvalues, eigenvectors = np.linalg.eig(MtM)
        X_rot = eigenvectors[:, np.argmax(eigenvalues)]
        
        # 构建旋转矩阵
        X_rot = X_rot.reshape(3, 3)
        
        # 使用SVD确保正交性
        U, _, Vt = np.linalg.svd(X_rot)
        X_rot = U @ Vt
        
        # 求解平移部分
        A_list = []
        b_list = []
        
        for i in range(n):
            Ra = A_matrices[i][:3, :3]
            Rb = B_matrices[i][:3, :3]
            ta = A_matrices[i][:3, 3]
            tb = B_matrices[i][:3, 3]
            
            A_list.append(np.eye(3) - Ra)
            b_list.append(Ra @ X_rot @ tb - ta)
        
        A_total = np.vstack(A_list)
        b_total = np.vstack(b_list)
        
        # 最小二乘求解
        X_trans = np.linalg.lstsq(A_total, b_total, rcond=None)[0].flatten()
        
        # 构建完整的变换矩阵
        X = np.eye(4)
        X[:3, :3] = X_rot
        X[:3, 3] = X_trans
        
        return X
    
    def solve_ax_zb(self, A_matrices: List[np.ndarray], B_matrices: List[np.ndarray]) -> np.ndarray:
        """
        求解 AX = ZB 问题 (Eye-in-Hand模式)
        
        Args:
            A_matrices: 机器人基座变换矩阵列表
            B_matrices: 相机观测变换矩阵列表
            
        Returns:
            手眼变换矩阵 X
        """
        if len(A_matrices) != len(B_matrices):
            raise ValueError("A和B矩阵数量必须相同")
        
        n = len(A_matrices)
        if n < 3:
            raise ValueError("至少需要3组标定数据")
        
        # 转换为AX=XB形式
        # AX = ZB  =>  A = X B X^{-1}
        # 使用相对变换方法
        
        # 计算相对变换
        A_rel = []
        B_rel = []
        
        for i in range(1, n):
            A_rel.append(A_matrices[i] @ np.linalg.inv(A_matrices[0]))
            B_rel.append(B_matrices[i] @ np.linalg.inv(B_matrices[0]))
        
        # 使用OpenCV的calibrateHandEye函数
        A_rot = []
        A_trans = []
        B_rot = []
        B_trans = []
        
        for A_rel_mat, B_rel_mat in zip(A_rel, B_rel):
            A_rot.append(A_rel_mat[:3, :3])
            A_trans.append(A_rel_mat[:3, 3])
            B_rot.append(B_rel_mat[:3, :3])
            B_trans.append(B_rel_mat[:3, 3])
        
        # 转换为OpenCV格式
        R_gripper2base = A_rot
        t_gripper2base = A_trans
        R_target2cam = B_rot
        t_target2cam = B_trans
        
        # 使用OpenCV的手眼标定函数
        R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
            R_gripper2base, t_gripper2base,
            R_target2cam, t_target2cam,
            method=cv2.CALIB_HAND_EYE_TSAI
        )
        
        # 构建完整的变换矩阵
        X = np.eye(4)
        X[:3, :3] = R_cam2gripper
        X[:3, 3] = t_cam2gripper.flatten()
        
        return X
    
    def calibrate(self) -> bool:
        """
        执行手眼标定
        
        Returns:
            是否标定成功
        """
        if len(self.calibration_data) < 3:
            print(f"❌ 标定数据不足: {len(self.calibration_data)}/3")
            return False
        
        print(f"🔧 开始{self.calibration_mode}手眼标定...")
        print(f"📊 使用 {len(self.calibration_data)} 组标定数据")
        
        # 提取变换矩阵
        A_matrices = [np.array(data['robot_transform']) for data in self.calibration_data]
        B_matrices = [np.array(data['board_transform']) for data in self.calibration_data]
        
        try:
            if self.calibration_mode == 'AX=XB':
                # Eye-to-Hand模式
                self.hand_eye_transform = self.solve_ax_xb(A_matrices, B_matrices)
            elif self.calibration_mode == 'AX=ZB':
                # Eye-in-Hand模式
                self.hand_eye_transform = self.solve_ax_zb(A_matrices, B_matrices)
            else:
                print(f"❌ 不支持的标定模式: {self.calibration_mode}")
                return False
            
            print(f"✅ 手眼标定完成!")
            print(f"📊 标定模式: {self.calibration_mode}")
            print(f"🔧 变换矩阵:")
            print(self.hand_eye_transform)
            
            # 保存结果
            self.save_calibration_results()
            
            return True
            
        except Exception as e:
            print(f"❌ 标定失败: {e}")
            return False
    
    def save_calibration_results(self):
        """保存标定结果"""
        if self.hand_eye_transform is None:
            print("❌ 没有标定结果可保存")
            return
        
        # 保存变换矩阵
        np.save(os.path.join(self.output_dir, 'hand_eye_transform.npy'), self.hand_eye_transform)
        
        # 保存标定数据
        results = {
            'calibration_mode': self.calibration_mode,
            'hand_eye_transform': self.hand_eye_transform.tolist(),
            'calibration_data': self.calibration_data,
            'timestamp': datetime.now().isoformat(),
            'num_pairs': len(self.calibration_data)
        }
        
        results_path = os.path.join(self.output_dir, 'calibration_results.json')
        with open(results_path, 'w', encoding='utf-8') as f:
            json.dump(results, f, indent=2, ensure_ascii=False)
        
        print(f"✅ 标定结果已保存到: {results_path}")
    
    def load_calibration_results(self, filename: str) -> bool:
        """加载标定结果"""
        filepath = os.path.join(self.output_dir, filename)
        
        try:
            with open(filepath, 'r', encoding='utf-8') as f:
                data = json.load(f)
            
            self.calibration_mode = data['calibration_mode']
            self.hand_eye_transform = np.array(data['hand_eye_transform'])
            self.calibration_data = data['calibration_data']
            
            print(f"✅ 标定结果已加载: {filepath}")
            print(f"📊 标定模式: {self.calibration_mode}")
            print(f"📊 标定数据对: {len(self.calibration_data)}")
            
            return True
            
        except Exception as e:
            print(f"❌ 加载标定结果失败: {e}")
            return False
    
    def transform_camera_to_robot(self, camera_point: np.ndarray) -> np.ndarray:
        """
        将相机坐标转换为机械臂坐标
        
        Args:
            camera_point: 相机坐标系中的点 (x, y, z)
            
        Returns:
            机械臂坐标系中的点
        """
        if self.hand_eye_transform is None:
            print("❌ 请先执行标定")
            return None
        
        # 转换为齐次坐标
        if camera_point.shape == (3,):
            camera_homo = np.append(camera_point, 1)
        else:
            camera_homo = camera_point
        
        # 应用变换
        robot_homo = self.hand_eye_transform @ camera_homo
        
        return robot_homo[:3]
    
    def validate_calibration(self) -> Dict:
        """验证标定精度"""
        if self.hand_eye_transform is None or len(self.calibration_data) < 3:
            return {'error': 'No calibration data available'}
        
        errors = []
        
        for data in self.calibration_data:
            # 获取标定板在相机坐标系中的位置
            board_transform = np.array(data['board_transform'])
            board_position = board_transform[:3, 3]
            
            # 转换为机械臂坐标系
            predicted_robot_pos = self.transform_camera_to_robot(board_position)
            
            # 获取实际的机械臂位置
            actual_robot_pos = np.array(data['robot_transform'])[:3, 3]
            
            # 计算误差
            error = np.linalg.norm(predicted_robot_pos - actual_robot_pos)
            errors.append(error)
        
        errors = np.array(errors)
        
        validation_result = {
            'mean_error': np.mean(errors),
            'std_error': np.std(errors),
            'max_error': np.max(errors),
            'min_error': np.min(errors),
            'median_error': np.median(errors),
            'num_samples': len(errors)
        }
        
        print(f"📊 标定验证结果:")
        print(f"   平均误差: {validation_result['mean_error']:.3f}m")
        print(f"   标准差: {validation_result['std_error']:.3f}m")
        print(f"   最大误差: {validation_result['max_error']:.3f}m")
        print(f"   最小误差: {validation_result['min_error']:.3f}m")
        
        return validation_result

def demo_calibration():
    """演示标定过程"""
    print("🚀 EasyHandEye标定演示")
    print("=" * 50)
    
    # 创建标定器 (Eye-in-Hand模式)
    calibrator = EasyHandEyeCalibrator(calibration_mode='AX=ZB')
    
    # 模拟添加标定数据
    print("📝 添加标定数据 (演示数据)...")
    
    # 这里应该是真实的图像路径和机械臂位姿
    # 为了演示，我们创建一些虚拟数据
    demo_data = [
        {
            'image_path': 'demo_image_1.jpg',
            'robot_pose': '[100, 200, 300, 0, 0, 0]'
        },
        {
            'image_path': 'demo_image_2.jpg', 
            'robot_pose': '[150, 250, 350, 5, 5, 5]'
        },
        {
            'image_path': 'demo_image_3.jpg',
            'robot_pose': '[200, 300, 400, 10, 10, 10]'
        }
    ]
    
    for data in demo_data:
        # 注意：这里需要真实的图像文件
        # calibrator.add_calibration_pair(data['image_path'], data['robot_pose'])
        print(f"   添加: {data['image_path']} - {data['robot_pose']}")
    
    print("📋 演示完成，实际使用时请提供真实的图像文件和机械臂位姿")
    print("🔧 实际使用方法:")
    print("1. 准备标定板图像和对应的机械臂位姿")
    print("2. 使用 add_calibration_pair() 添加数据")
    print("3. 使用 calibrate() 执行标定")
    print("4. 使用 validate_calibration() 验证精度")
    print("5. 使用 save_calibration_results() 保存结果")

if __name__ == "__main__":
    demo_calibration()