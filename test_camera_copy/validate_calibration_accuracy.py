#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
相机标定精度验证脚本
验证内参矩阵和畸变参数的重投影误差
"""

import numpy as np
import cv2
import glob
import os
from typing import List, Tuple, Optional

class CalibrationValidator:
    """相机标定精度验证器"""
    
    def __init__(self, camera_matrix: np.ndarray, dist_coeffs: np.ndarray):
        """
        初始化验证器
        
        Args:
            camera_matrix: 相机内参矩阵
            dist_coeffs: 畸变参数
        """
        self.camera_matrix = camera_matrix
        self.dist_coeffs = dist_coeffs
        
    def load_chessboard_images(self, pattern_size: Tuple[int, int] = (9, 6), 
                             image_dir: str = ".", image_pattern: str = "*.jpg") -> List[np.ndarray]:
        """
        加载棋盘格图像
        
        Args:
            pattern_size: 棋盘格内角点数量 (宽, 高)
            image_dir: 图像目录
            image_pattern: 图像文件模式
            
        Returns:
            图像列表
        """
        image_paths = glob.glob(os.path.join(image_dir, image_pattern))
        images = []
        
        for path in image_paths:
            img = cv2.imread(path)
            if img is not None:
                images.append(img)
                
        print(f"📷 加载了 {len(images)} 张图像")
        return images
    
    def detect_chessboard_corners(self, images: List[np.ndarray], 
                                pattern_size: Tuple[int, int] = (9, 6)) -> Tuple[List[np.ndarray], List[np.ndarray]]:
        """
        检测棋盘格角点
        
        Args:
            images: 图像列表
            pattern_size: 棋盘格内角点数量
            
        Returns:
            (obj_points, img_points) 世界坐标系和图像坐标系点
        """
        obj_points = []  # 世界坐标系点
        img_points = []  # 图像坐标系点
        
        # 创建世界坐标系点 (假设棋盘格方块大小为10mm)
        objp = np.zeros((pattern_size[0] * pattern_size[1], 3), np.float32)
        objp[:, :2] = np.mgrid[0:pattern_size[0], 0:pattern_size[1]].T.reshape(-1, 2)
        objp *= 10.0  # 10mm方块大小
        
        successful_images = 0
        
        for i, img in enumerate(images):
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            
            # 查找棋盘格角点
            ret, corners = cv2.findChessboardCorners(gray, pattern_size, None)
            
            if ret:
                # 亚像素优化
                criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
                corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
                
                obj_points.append(objp)
                img_points.append(corners2)
                successful_images += 1
                
                # 可视化
                cv2.drawChessboardCorners(img, pattern_size, corners2, ret)
                cv2.imwrite(f"debug_corners_{i}.jpg", img)
                
        print(f"✅ 成功检测角点: {successful_images}/{len(images)} 张图像")
        return obj_points, img_points
    
    def calculate_reprojection_error(self, obj_points: List[np.ndarray], 
                                   img_points: List[np.ndarray]) -> Tuple[float, List[float]]:
        """
        计算重投影误差
        
        Args:
            obj_points: 世界坐标系点列表
            img_points: 图像坐标系点列表
            
        Returns:
            (平均误差, 每帧误差列表)
        """
        if len(obj_points) != len(img_points):
            raise ValueError("obj_points 和 img_points 长度不匹配")
            
        total_error = 0
        errors = []
        
        print("🔍 计算重投影误差...")
        
        for i in range(len(obj_points)):
            # 计算重投影点
            img_points_reprojected, _ = cv2.projectPoints(
                obj_points[i], np.zeros(3), np.zeros(3), 
                self.camera_matrix, self.dist_coeffs
            )
            
            # 计算误差
            error = cv2.norm(img_points[i], img_points_reprojected, cv2.NORM_L2) / len(img_points[i])
            errors.append(error)
            total_error += error
            
            if i < 5:  # 打印前5帧的详细信息
                print(f"帧 {i+1}: 误差 = {error:.4f} 像素")
        
        mean_error = total_error / len(obj_points)
        return mean_error, errors
    
    def validate_calibration(self, images: List[np.ndarray] = None, 
                           pattern_size: Tuple[int, int] = (9, 6)) -> dict:
        """
        验证标定精度
        
        Args:
            images: 图像列表 (如果为None，需要用户提供图像目录)
            pattern_size: 棋盘格内角点数量
            
        Returns:
            验证结果字典
        """
        print("🎯 开始相机标定精度验证")
        print("=" * 50)
        
        # 打印相机参数
        print("📷 相机参数:")
        print(f"内参矩阵:\n{self.camera_matrix}")
        print(f"畸变参数: {self.dist_coeffs.flatten()}")
        print()
        
        if images is None:
            print("⚠️  未提供图像，请提供棋盘格图像进行验证")
            print("使用方法:")
            print("1. 准备多张不同角度的棋盘格图像")
            print("2. 调用 load_chessboard_images() 加载图像")
            print("3. 调用此方法进行验证")
            return {"status": "need_images"}
        
        # 检测角点
        obj_points, img_points = self.detect_chessboard_corners(images, pattern_size)
        
        if len(obj_points) == 0:
            print("❌ 未能检测到棋盘格角点")
            return {"status": "no_corners"}
        
        # 计算重投影误差
        mean_error, errors = self.calculate_reprojection_error(obj_points, img_points)
        
        # 分析结果
        print("\n📊 验证结果:")
        print(f"平均重投影误差: {mean_error:.4f} 像素")
        print(f"最大误差: {max(errors):.4f} 像素")
        print(f"最小误差: {min(errors):.4f} 像素")
        print(f"标准差: {np.std(errors):.4f} 像素")
        
        # 评估精度等级
        if mean_error <= 0.1:
            grade = "🏆 优秀 (工业级)"
        elif mean_error <= 0.5:
            grade = "✅ 良好 (工业级)"
        elif mean_error <= 1.0:
            grade = "⚠️  一般 (可用)"
        else:
            grade = "❌ 需要重新标定"
            
        print(f"精度等级: {grade}")
        
        return {
            "status": "completed",
            "mean_error": mean_error,
            "max_error": max(errors),
            "min_error": min(errors),
            "std_error": np.std(errors),
            "grade": grade,
            "num_images": len(obj_points),
            "errors": errors
        }

def main():
    """主函数 - 演示如何使用验证器"""
    
    # 您提供的相机参数
    camera_matrix = np.array([
        [1027.17, 0, 960],
        [0, 1032.69, 540],
        [0, 0, 1]
    ], dtype=np.float32)
    
    dist_coeffs = np.array([
        -0.018,  # k1: 桶形畸变
        0.003,   # k2: 二阶项
        0.0,     # p1: 切向畸变
        0.0,     # p2: 切向畸变
        0.0      # k3: 三阶项
    ], dtype=np.float32)
    
    # 创建验证器
    validator = CalibrationValidator(camera_matrix, dist_coeffs)
    
    print("🔍 相机标定精度验证工具")
    print("=" * 60)
    print()
    print("使用说明:")
    print("1. 准备多张不同角度的棋盘格图像")
    print("2. 将图像放在指定目录")
    print("3. 运行验证程序")
    print()
    
    # 检查是否有图像
    image_dir = input("请输入棋盘格图像目录 (留空跳过图像验证): ").strip()
    
    if image_dir and os.path.exists(image_dir):
        # 加载图像并验证
        images = validator.load_chessboard_images(image_dir=image_dir)
        if images:
            result = validator.validate_calibration(images)
        else:
            print("❌ 未找到图像文件")
    else:
        # 仅显示参数信息
        print("📋 当前相机参数:")
        print(f"内参矩阵:\n{camera_matrix}")
        print(f"畸变参数: {dist_coeffs.flatten()}")
        print()
        print("💡 建议:")
        print("- 准备10-20张不同角度的棋盘格图像")
        print("- 确保棋盘格在图像中完整可见")
        print("- 覆盖图像的不同区域和角度")
        print("- 使用良好的光照条件")

if __name__ == "__main__":
    main()